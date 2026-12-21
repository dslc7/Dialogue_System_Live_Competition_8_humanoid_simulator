#!/usr/bin/env python3
"""api.py — **参加者向けの robot 操作 API** (user_avatar/api.py の robot 側対応物)。

競技では参加者のプログラムがこの API だけでロボットを扱えるようにする。
内部実装 (DDS/仮想リモコン/arm_sdk/GT 閉ループ) を知る必要はない。

    import sys; sys.path.insert(0, "src/mjlab_ctrl")
    from api import Robot

    r = Robot.attach()                  # 動作中の公式スタックへ接続 (必要なら起立)

    # ---- 取得系 ----
    r.position()                        # {'x','y','yaw_deg'}
    r.motion_status()                   # {'state':'idle'|'playing', 'motion', 'elapsed', 'duration'}
    r.list_motions()                    # 実行可能な動作 ID 一覧 (アルファベット順)
    r.session()                         # 対話セッション (システムリセット → 5 分) の状態

    # ---- 指令系 ----
    # waypoint = 床の青い円 (1m 格子) すべて。名前付きの特別な点は無く、
    # 座標をそのまま指定する (原点=入口, x=+東, y=+店の奥)。
    r.goto(1.5, 3.0, facing=90)         # world 座標へ移動 (GT 閉ループ, blocking)
    r.stop_move()                       # 進行中の goto を別スレッドから停止
    r.play_motion("wave")               # 動作 ID で再生 (既定 non-blocking)
    r.play_motion("banzai", wait=True)  # 終了まで待つ
    r.play_frames(jp)                   # kimodo が実時間生成した動作 (T,29) を再生
    r.wait_motion()                     # 再生完了まで待つ

事前条件: 公式スタックが動いていること
    bash scripts/core/run_sim.sh
    bash scripts/core/run_deploy.sh

`play_frames` の入力は data/motions/*.npz の "jp" と同じ規約:
float32[T, 29], 50fps, **IsaacLab 関節順**, ラジアン。関節限位は内部で
自動クランプされる。再生中の身振りは上半身 (腕+腰yaw) のみで、
脚は常に平衡ポリシー (v1_armsdk) が保つ。
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.join(_REPO, "src", "tour"))
sys.path.insert(0, os.path.join(_REPO, "src", "motion"))
sys.path.insert(0, os.path.join(_REPO, "src", "safety"))

import mjlab_move  # noqa: E402

# ---- 実行状態の配信 (status_view.py 等の観測用。居なければ黙って捨てられる) ----
_STATUS_ADDR = ("127.0.0.1", 5573)
_status_sock = None


def _notify(**kw) -> None:
    """API の実行状態 (移動/動作の開始・終了) を UDP JSON で撒く。"""
    global _status_sock
    try:
        import socket as _sock  # noqa: PLC0415
        if _status_sock is None:
            _status_sock = _sock.socket(_sock.AF_INET, _sock.SOCK_DGRAM)
        kw["t"] = time.time()
        _status_sock.sendto(json.dumps(kw).encode(), _STATUS_ADDR)
    except OSError:
        pass


def _load_tour():
    """身振り再生機構 (gesture_player) を遅延 import。
    旧: tour_demo(主催者デモ一式)を借りていたが、参賽者配布物を tour に
    依存させないため抽出した (2026-08-17)。"""
    import gesture_player as T  # noqa: PLC0415
    T.HOLD = False
    return T


def _require_venv() -> None:
    """使っている python が正しいかを**先に**確かめる。

    別の venv (conda / .venv_mjlab_train など) が activate された状態で
    `python src/examples/...` と打つ事故が多い。そのまま進むと起立の途中で
    `ModuleNotFoundError: No module named 'unitree_sdk2py'` が出るが、
    これでは「python を間違えた」と気付けないので、入口で止めて理由を書く。
    """
    import importlib.util as _ilu  # noqa: PLC0415
    if _ilu.find_spec("unitree_sdk2py") is not None:
        return
    _repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    _repo = os.path.dirname(_repo)
    _venv = os.path.join(_repo, ".venv", "bin", "python")
    raise RuntimeError(
        f"この python では動きません: {sys.executable}\n"
        f"  unitree_sdk2py が見つかりません。**リポジトリの .venv** で実行してください:\n"
        f"      {_venv} <あなたのプログラム>\n"
        f"  (conda や別の venv が activate されていても、上のフルパスなら影響を受けません。\n"
        f"   別環境を使いたい場合は MJLAB_PY で指定します)")


class Robot:
    """公式スタック (sim/実機共通プロトコル) のロボットを操作する高水準 API。"""

    def __init__(self, mover: "mjlab_move.MjlabMover"):
        self.mv = mover
        self._T = _load_tour()
        self._mstate = {"state": "idle", "motion": None, "t0": 0.0, "duration": 0.0}
        self._mthread: threading.Thread | None = None
        self._custom_i = 0
        self._real = False        # 実機ブリッジ経由か (attach が判定)
        self._gate_state = None

    # ------------------------------------------------------------ 接続
    @classmethod
    def attach(cls, host: str | None = None, startup: bool = True,
               reset: bool = False, verbose: bool = False) -> "Robot":
        """動作中の公式スタックへ接続する。

        host: シミュレータが動いている PC の IP。**別の PC から使う場合に指定**する。
            省略時は環境変数 ``MJLAB_HOST``、それも無ければ ``127.0.0.1``。

                r = Robot.attach("192.168.10.125")   # sim が動いている PC
                MJLAB_HOST=192.168.10.125 python your_program.py  # でも同じ

        reset=True は **sim 専用の便利機能** (原点へテレポートして再起立)。
        実機には効かないので、競技コードでは使わないこと。
        """
        try:
            _require_venv()
            _venv_err = None
        except RuntimeError as _e:
            # 実機ブリッジ相手なら unitree_sdk2py は不要 (Mac 等でも動く)。
            # sim 相手だと後で必要になるので、判定後に改めて raise する。
            _venv_err = _e
        host = host or os.environ.get("MJLAB_HOST") or "127.0.0.1"
        mv = mjlab_move.MjlabMover(host=host, verbose=verbose)
        # ★ 先に一声かける。テレメトリ (UDP) は sim が **指令をくれた相手** へ
        #   送り返す仕組みなので、何も送らずに待つと別 PC には永久に届かない。
        try:
            mv.js.ping(retries=3)
        except Exception:  # noqa: BLE001
            pass
        st = mv.state(timeout=5.0)
        if st is None:
            raise RuntimeError(
                f"テレメトリ未受信 (接続先 {host}) — 公式スタック (sim+ctrl) を"
                "先に起動してください。別の PC から使う場合は "
                "Robot.attach(\"<sim の PC の IP>\") か MJLAB_HOST を指定します。")
        r = cls(mv)
        r._host = host            # 実機の mic ストリーム (ZMQ 5595) 接続先
        # ★ 実機ブリッジ (src/bridge/real_bridge.py) が相手なら、移動は航点導航へ
        #   委ねる。参賽者のコードは何も変わらない (2026-08-25)。
        r._real = bool(st.get("real"))
        if r._real:
            if verbose:
                print("[api] 実機ブリッジを検出 — 移動は官方導航へ委譲します", flush=True)
            return r
        if _venv_err is not None:
            raise _venv_err
        if reset:
            try:
                mv.js.reset()
                time.sleep(0.8)
            except Exception:  # noqa: BLE001
                pass
        # 必ず startup を通す: 直後の sim は「物理停止+Passive」で立って見えるため、
        # 立位判定でスキップすると FSM が Velocity に入らず一切動けない (踏んだ罠)。
        if startup:
            mv.startup(stand_settle=3.0, settle=2.5)
            r._T.ensure_idle_hold()
            try:      # 残留した速度指令を確実に消す
                mv.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
            except Exception:  # noqa: BLE001
                pass
        return r

    # ------------------------------------------------------------ 取得系
    def position(self) -> dict:
        """現在位置 (world 座標 [m] と向き [度])。"""
        st = self.mv.state(timeout=2.0)
        if st is None:
            raise RuntimeError("テレメトリ喪失")
        return {"x": round(st["pos"][0], 3), "y": round(st["pos"][1], 3),
                "yaw_deg": round(math.degrees(st["rpy"][2]), 1)}

    def motion_status(self) -> dict:
        """{'state': 'idle'|'playing', 'motion': str|None, 'elapsed': s, 'duration': s}"""
        s = dict(self._mstate)
        if s["state"] == "playing":
            s["elapsed"] = round(time.time() - s["t0"], 2)
        else:
            s["elapsed"] = 0.0
        s.pop("t0", None)
        return s

    def session(self) -> dict | None:
        """対話セッションの状態 (sim / 実機の橋が管理。無い古い sim では None)。

            {'state': 'idle'|'active', 'reset_seq': n, 'reset_t': epoch,
             'remaining_s': 残り秒, 'duration_s': 300}

        システムリセット (Backspace / RESET ボタン / 会場では発話) で **その瞬間に reset_seq が進み**
        'resetting' (アナウンス中。say は捨てられる) になる → 進行中の対話はここで打ち切ること。
        鳴り終わると state='active' (= 対話開始。5 分の計時と主催者の記録はここから)。
        時間切れで 'closing' (新しい発話は捨てられ、話し終えた分だけ流れる) → 'idle'
        (say は捨てられ mic は無音) になる。"""
        st = self.mv.state(timeout=2.0) or {}
        return st.get("session")

    def _session_state(self, fresh: bool = False) -> str | None:
        """ローカル sim でも橋と同じ遮断をするための現在の session 状態 (無い sim では None)。"""
        # fresh: speaker の open/close の判断用。長い write の後は peek が古い状態を返す (peek_fresh 参照)
        st = self.mv.peek_fresh() if fresh else self.mv.peek()
        return ((st or {}).get("session") or {}).get("state")

    def _gate_notice(self, state: str) -> None:
        if state == self._gate_state:
            return
        self._gate_state = state
        print("[api] " + {"closing": "対話時間終了: 話し終えた分だけ流し、新しい発話は捨てます",
                          "resetting": "システムリセット: 発話は捨てられます (アナウンス後に対話開始)"}
              .get(state, "対話時間外: say は捨てられ、mic は無音です (システムリセットで開始)"),
              flush=True)

    def list_motions(self) -> list[str]:
        """再生可能な動作 ID (data/motions のうちブラックリスト外)。"""
        import importlib.util  # noqa: PLC0415
        spec = importlib.util.spec_from_file_location(
            "ag", os.path.join(_REPO, "src", "motion", "arm_sdk_gesture.py"))
        ag = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ag)
        names = []
        for d in sorted(os.listdir(os.path.join(_REPO, "data", "motions"))):
            if d in ag.BLOCKED:
                continue
            if os.path.exists(os.path.join(_REPO, "data", "motions", d, "sample_1.npz")):
                names.append(d)
        return names

    # ------------------------------------------------------------ 指令系: 移動
    def goto(self, x: float, y: float, facing: float | None = None, **kw) -> dict:
        """world 座標へ GT 閉ループで移動 (blocking)。facing は度。

        店内の什器 (棚・カウンタ) は自動で迂回する (mjlab_move.plan_legs)。
        直線 goto だと棚に正面から突っ込んで座礁する (実測: entrance→exhibit で
        (0.84,1.77) の棚縁に停止)。

        **立入禁止域 (床の赤い円 / 什器の中) は最初から断る。** 押し続けても
        届かないので timeout まで待たせず、理由をつけて即座に返す。"""
        if getattr(self, "_real", False):
            # 実会場の検証 (2026-08-28 主催者仕様)。机 (keepout) は橋が判定して
            # reason="keepout" を返す (机の位置は橋の REAL_TABLE が単一真源)。
            # sim の什器 clearance は
            # 実会場には存在しないので通さない (通すと sim 棚位置 (0,-1) 等が
            # 実会場でも瞬時拒否される — 実測で発生した罠)。
            if abs(float(x) - round(x)) > 1e-6 or abs(float(y) - round(y)) > 1e-6:
                return {"ok": False, "reason": "invalid_target", "pos_err_max": None,
                        "error": f"({x}, {y}) — 実会場の waypoint は整数のみです "
                                 f"(例: goto(2, 1))。"}
            xi, yi = int(round(x)), int(round(y))
            cxi, cyi = min(7, max(0, xi)), min(2, max(-2, yi))
            if (cxi, cyi) != (xi, yi):
                # 会場外は**端まで**歩く (拒否しない; 橋も同じ規則で二重に守る)
                print(f"[api] goto({xi},{yi}) は実会場の外 → ({cxi},{cyi}) に制限して移動",
                      flush=True)
                xi, yi = cxi, cyi
            st = self.mv.state(timeout=2.0)
            if st is None:
                return {"ok": False, "error": "no telemetry"}
            _notify(kind="move", state="start", target=[xi, yi], facing=facing)
            return self._goto_real(float(xi), float(yi), facing)
        if mjlab_move._clearance(float(x), float(y))[0] < mjlab_move.CLEAR_R:
            return {"ok": False, "reason": "keepout", "pos_err_max": None,
                    "error": f"({x}, {y}) へは行けません — 立入禁止域です "
                             f"(床の赤い円 / 什器の中)。歩けるのは床の青い円です。"}
        st = self.mv.state(timeout=2.0)
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        _notify(kind="move", state="start", target=[round(float(x), 2), round(float(y), 2)],
                facing=facing)
        # done 通知は try/finally で**必ず**出す。以前は正常完了時のみ送って
        # いたため、Ctrl+C や途中の例外 (テレメトリ瞬断など) で通知が欠け、
        # status_view が RUNNING のまま固まった (2026-08-19 利用者報告)。
        res: dict = {"ok": False}
        try:
            pts = mjlab_move.plan_legs([(st["pos"][0], st["pos"][1]), (x, y)])
            legs = [tuple(p) for p in pts[1:]]
            if legs:
                legs[-1] = (legs[-1][0], legs[-1][1], facing)
            # 到着判定は緩め (0.25m): 円の見た目 (0.18m) より大きい容錯を取り、
            # 詰め直しの足踏みを出さない (2026-08-19 利用者要望)。
            kw.setdefault("pos_tol", 0.25)
            # route が受けない引数 (timeout など) は黙って落とす。旧 API から
            # 移した人が r.goto(x, y, timeout=30) と書いても TypeError にしない。
            _ok = {"vx", "wz", "pos_tol", "hold"}
            _drop = [k for k in kw if k not in _ok]
            for k in _drop:
                kw.pop(k)
            res = self.mv.route(legs, **kw)
            res["ok"] = all(l.get("ok") for l in res.get("legs", [])) if "legs" in res else res.get("ok", True)
            return res
        finally:
            reached = None
            try:
                _p = self.position()
                reached = [_p["x"], _p["y"]]
            except Exception:  # noqa: BLE001  (通知のために例外は握りつぶさない)
                pass
            _notify(kind="move", state="done", ok=bool(res.get("ok")),
                    target=[round(float(x), 2), round(float(y), 2)],
                    reached=reached)

    def _goto_real(self, x, y, facing=None, timeout=180.0, tol=0.30) -> dict:  # 机迂回は最長8脚≈2分
        """実機ブリッジ経由の移動 — 官方導航へ航点を投げ、到着するまで見張る。

        戻り値の形は sim と同じ (`ok` / `pos_err_max` / `legs` …) なので、
        参賽者のコードは sim と実機で分岐しなくてよい。"""
        # 新しい移動指令は前回の stop_move() を引き継がない (sim の _move_entry と
        # 同じ意味論。実機経路はデコレータを通らないのでここで下ろす)
        self.mv.cancel_ev.clear()
        payload = {"cmd": "goto", "x": float(x), "y": float(y)}
        if facing is not None:
            payload["facing"] = float(facing)   # 到着後の転向は橋が発行する
        rep = self.mv.js.send(payload)
        if not rep or not rep.get("ok"):
            res = {"ok": False, "error": (rep or {}).get("error", "bridge 応答なし"),
                   "reason": (rep or {}).get("reason"),
                   "waypoints": 1, "completed": 0, "legs": []}
            _notify(kind="move", state="done", ok=False,
                    target=[round(float(x), 2), round(float(y), 2)], reached=None)
            return res
        t0 = time.time()
        moved = False
        hist: list[tuple[float, float, float]] = []
        while time.time() - t0 < timeout:
            if self.mv.cancel_ev.is_set():
                # stop_move された。機体側の停止は stop_move が送っている
                p = self.position()
                res = {"ok": False, "reason": "canceled",
                       "pos_err_max": math.hypot(p["x"] - x, p["y"] - y),
                       "waypoints": 1, "completed": 0, "legs": []}
                _notify(kind="move", state="done", ok=False,
                        target=[round(float(x), 2), round(float(y), 2)], reached=None)
                return res
            time.sleep(0.5)
            p = self.position()
            hist.append((time.time(), p["x"], p["y"]))
            if math.hypot(p["x"] - x, p["y"] - y) <= tol:
                break
            if len(hist) >= 2 and math.hypot(hist[-1][1] - hist[0][1],
                                             hist[-1][2] - hist[0][2]) > 0.10:
                moved = True
            recent = [h for h in hist if h[0] > time.time() - 3.5]
            if moved and len(recent) >= 5 and max(
                    math.hypot(recent[i][1] - recent[i - 1][1],
                               recent[i][2] - recent[i - 1][2])
                    for i in range(1, len(recent))) < 0.02:
                break        # 止まった = 到着 (官方導航は到着で停止する)
        p = self.position()
        err = math.hypot(p["x"] - x, p["y"] - y)
        leg = {"index": 1, "target": [x, y], "reached": [p["x"], p["y"]],
               "pos_err": err, "ok": err <= max(tol * 2.5, 0.20)}
        res = {"waypoints": 1, "completed": 1, "legs": [leg],
               "pos_err_mean": err, "pos_err_max": err,
               "yaw_err_mean": None, "yaw_err_max": None,
               "ok": leg["ok"], "wp": rep.get("wp"), "snap_cm": rep.get("snap_cm"),
               "elapsed": time.time() - t0}
        _notify(kind="move", state="done", ok=bool(res["ok"]),
                target=[round(float(x), 2), round(float(y), 2)],
                reached=[p["x"], p["y"]])
        return res

    def stop_move(self) -> None:
        """進行中の goto を停止する (別スレッドから呼ぶ)。
        blocking 中の goto は reason='canceled' で戻る。"""
        self.mv.cancel_move()
        if getattr(self, "_real", False):
            # ★ 実機では機体側の導航にも止まれと伝える。これが無いと
            #   クライアントの待ちだけが抜けて、ロボットは歩き続ける。
            try:
                self.mv.js.send({"cmd": "stop"})
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------ 音声 (sim/実機 同型)
    def speaker(self) -> "SpeakerStream":
        """robot の声の **streaming 出力口** を開く。

            spk = r.speaker()
            for chunk in tts_chunks():   # 16kHz mono int16 の塊が届くたび
                spk.write(chunk)         # すぐ書く (再生はほぼ実時間で追従)
            spk.close()

        sim  : このプログラムが動いている PC のスピーカーで鳴る。
        実機 : 会場の G1 の胸のスピーカーで鳴る (橋→機体へ転送)。
        """
        return SpeakerStream(self)

    def say(self, pcm: bytes, rate: int = 16000) -> None:
        """16kHz mono int16 PCM をまとめて再生する (streaming 不要な短文向け)。"""
        if rate != 16000:
            raise ValueError("say() は 16kHz mono int16 のみ (リサンプルしてから渡す)")
        spk = self.speaker()
        try:
            spk.write(bytes(pcm))
        finally:
            spk.close()

    def mic_chunks(self, chunk_ms: int = 100):
        """マイク音声 (16kHz mono int16) を chunk ごとに yield する無限ジェネレータ。

        sim  : このプログラムが動いている PC のマイク。
        実機 : **会場のマイク** (操作 PC に接続; 橋が ZMQ 5595 で配信)。
        for chunk in r.mic_chunks(): ... で回し、要らなくなったら break。
        """
        n = max(160, int(16000 * chunk_ms / 1000))
        if getattr(self, "_real", False):
            import zmq  # noqa: PLC0415
            sub = zmq.Context.instance().socket(zmq.SUB)
            sub.setsockopt(zmq.SUBSCRIBE, b"mic")
            sub.setsockopt(zmq.RCVTIMEO, 3000)
            sub.connect(f"tcp://{getattr(self, '_host', '127.0.0.1')}:5595")
            buf = b""
            warned = False
            t0 = time.time()
            try:
                while True:
                    try:
                        _, data = sub.recv_multipart()
                    except zmq.Again:
                        # 3 秒 recv 超時 ×2 = 約 6 秒無受信 → 原因を 1 回だけ知らせる
                        if not warned and time.time() - t0 > 6.0:
                            warned = True
                            print("[api] ⚠ 会場マイクの流れが届いていません "
                                  "(橋のマイク中継が停止している可能性; 主催者へ)",
                                  flush=True)
                        continue            # 回線が復活すれば続きから流れる
                    t0 = time.time(); warned = False
                    buf += data
                    while len(buf) >= n * 2:
                        yield buf[:n * 2]
                        buf = buf[n * 2:]
            finally:
                sub.close(0)
            return
        import pyaudio  # noqa: PLC0415
        pa = pyaudio.PyAudio()
        st = pa.open(format=pyaudio.paInt16, channels=1, rate=16000,
                     input=True, frames_per_buffer=n)
        try:
            while True:
                chunk = st.read(n, exception_on_overflow=False)
                state = self._session_state()
                if state in (None, "active"):
                    yield chunk
                else:
                    self._gate_notice(state)
                    yield bytes(len(chunk))
        finally:
            st.stop_stream(); st.close(); pa.terminate()

    # ------------------------------------------------------------ 指令系: 身振り
    def play_motion(self, motion_id: str, wait: bool = False,
                    speed: float | None = None) -> dict:
        """動作 ID (data/motions の名前) を再生。既定 non-blocking。"""
        if getattr(self, "_real", False):
            # 実機: 名前の存在だけ確認 (黒名単/限位は機体側が正)。extern の
            # XML を読む _load_motion を避ける — 遠隔 PC (Mac 等) は
            # submodule 無しで動けるように (2026-08-28)。
            if motion_id not in self.list_motions():
                raise KeyError(f"動作 '{motion_id}' が無い/ブラックリスト。list_motions() 参照")
            # ★ まず機体へ小さな "motion" 指令で直接依頼する。以前は "motions"
            #   一覧 (~3KB 応答) で在庫確認していたが、MTU 超えの UDP は IP 分片に
            #   なり WSL2 の NAT が黙って落とす → 一覧が空に見え、全動作が
            #   frames 転送へ流れて「無反応」になっていた (2026-08-31)。
            _notify(kind="motion", state="start", motion=motion_id, duration=0.0)
            rep = self.mv.js.send({"cmd": "motion", "name": motion_id}) or {}
            reply = str(rep.get("reply", ""))
            if "ありません" in reply:
                # 機体に無い名前 = 参賽者の自作動作。中身 (jp) をそのまま転送して
                # 再生 (sim と同じデータが同じ変換で機体で再生される)。
                _notify(kind="motion", state="done", motion=motion_id)
                p = os.path.join(_REPO, "data", "motions", motion_id, "sample_1.npz")
                jp = np.load(p)["jp"].astype(np.float32)
                return self._send_frames_real(jp, motion_id, wait)
            _notify(kind="motion", state="done", motion=motion_id)
            return {"state": "idle", "motion": motion_id, "elapsed": 0.0,
                    "duration": 0.0, "reply": reply}
        if self._T._load_motion(motion_id) is None:
            raise KeyError(f"動作 '{motion_id}' が無い/ブラックリスト。list_motions() 参照")
        return self._start(motion_id, speed=speed, wait=wait)

    def _robot_motions(self) -> set:
        """機体側に実在する動作名 (橋の "motions"; 初回だけ照会)。"""
        if not hasattr(self, "_robot_motion_set"):
            rep = self.mv.js.send({"cmd": "motions"}) or {}
            self._robot_motion_set = set(rep.get("motions") or [])
        return self._robot_motion_set

    def _send_frames_real(self, jp: "np.ndarray", name: str, wait: bool) -> dict:
        """(T,29) float32 IsaacLab 順を橋経由で機体へ転送して再生 (実機用)。"""
        import base64, uuid  # noqa: PLC0415
        if jp.ndim != 2 or jp.shape[1] != 29:
            raise ValueError(f"jp は (T,29) が必要 (got {jp.shape})")
        raw = np.ascontiguousarray(jp, dtype=np.float32).tobytes()
        CH = 900        # 1 datagram を MTU 内に (IP 分片は WSL2 NAT が落とす; macOS 9KB 上限も充足)
        chunks = [raw[i:i + CH] for i in range(0, len(raw), CH)] or [b""]
        fid = uuid.uuid4().hex[:12]
        _notify(kind="motion", state="start", motion=name, duration=len(jp) / 50.0)
        rep = None
        for i, c in enumerate(chunks):
            rep = self.mv.js.send({"cmd": "frames", "id": fid, "seq": i, "total": len(chunks),
                                   "name": name, "b64": base64.b64encode(c).decode()})
            if not rep or not rep.get("ok"):
                _notify(kind="motion", state="done", motion=name)
                return {"state": "idle", "motion": name, "elapsed": 0.0, "duration": 0.0,
                        "ok": False, "reply": (rep or {}).get("error") or (rep or {}).get("reply", "")}
        dur = len(jp) / 50.0
        if wait:
            time.sleep(dur + 2.5)               # 機体側 緩入 0.8 + 保持 0.3 + 緩出 1.0 + 余裕
        _notify(kind="motion", state="done", motion=name)
        return {"state": "idle", "motion": name, "elapsed": 0.0, "duration": dur,
                "ok": True, "reply": (rep or {}).get("reply", "")}

    def play_frames(self, jp: "np.ndarray", wait: bool = False,
                    speed: float | None = None) -> dict:
        """kimodo が実時間生成した動作をそのまま再生する。

        jp: float32[T, 29] (IsaacLab 関節順, 50fps, rad)。
        data/motions/*.npz の "jp" と同一規約。限位クランプ+硬件順への変換は内部で行う。
        """
        if getattr(self, "_real", False):
            return self._send_frames_real(np.asarray(jp, dtype=np.float32), "live", wait)
        jp = np.asarray(jp, dtype=np.float64)
        if jp.ndim != 2 or jp.shape[1] != 29:
            raise ValueError(f"jp は (T,29) が必要 (受領 {jp.shape})")
        import importlib.util  # noqa: PLC0415
        spec = importlib.util.spec_from_file_location(
            "ag", os.path.join(_REPO, "src", "motion", "arm_sdk_gesture.py"))
        ag = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ag)
        guard = ag.JointLimitGuard()
        jp = np.stack([guard.clamp_frame(f)[0] for f in jp])
        hw = np.empty_like(jp)
        hw[:, ag.MUJOCO_TO_ISAACLAB] = jp
        self._custom_i += 1
        name = f"__live_{self._custom_i}__"
        self._T._MOTION_CACHE[name] = hw
        return self._start(name, speed=speed, wait=wait, display="(live frames)")

    def wait_motion(self, timeout: float = 30.0) -> dict:
        t = self._mthread
        if t is not None:
            t.join(timeout=timeout)
        return self.motion_status()

    # ------------------------------------------------------------ 内部
    def _start(self, name: str, speed=None, wait=False, display=None) -> dict:
        if self._mthread is not None and self._mthread.is_alive():
            raise RuntimeError("別の動作を再生中 (wait_motion() で待ってから)")
        hw = self._T._load_motion(name)
        dur = len(hw) / 50.0 / (speed or 0.85) + 1.2
        self._mstate = {"state": "playing", "motion": display or name,
                        "t0": time.time(), "duration": round(dur, 2)}
        _notify(kind="motion", state="start", motion=display or name,
                duration=round(dur, 2))

        def run():
            try:
                self._T.play_gesture(name, self.mv, speed=speed,
                                     entry=0.6, exit_s=0.6)
            finally:
                self._mstate = {"state": "idle", "motion": None,
                                "t0": 0.0, "duration": 0.0}
                _notify(kind="motion", state="done", motion=display or name)
                self._T._MOTION_CACHE.pop(name, None) if name.startswith("__live_") else None

        self._mthread = threading.Thread(target=run, daemon=True)
        self._mthread.start()
        if wait:
            return self.wait_motion(timeout=dur + 20.0)
        return self.motion_status()


if __name__ == "__main__":
    # 簡易デモ: 状態表示 → 移動 → 動作 → 実時間 frames
    r = Robot.attach()
    print("position :", r.position())
    r.goto(0.0, 1.0)
    print("goto     :", r.position())
    print("motions  :", len(r.list_motions()), "本")
    r.play_motion("wave", wait=True)
    print("status   :", r.motion_status())
    # 実時間 frames (kimodo 実時間生成と同形式)。同梱 npz の jp を frames として流す例
    import numpy as np  # noqa: PLC0415
    jp = np.load(os.path.join(_REPO, "data/motions/wave/sample_1.npz"))["jp"]
    r.play_frames(jp, wait=True)
    print("frames   :", r.motion_status())

class SpeakerStream:
    """robot の声の streaming 出力 (Robot.speaker() が返す)。

    write(chunk): 16kHz mono int16 PCM を追記。塊の大きさは自由 (TTS の
    delta をそのまま流してよい)。sim はこの PC のスピーカー、実機は G1 の
    胸のスピーカーで、どちらもほぼ実時間で再生される。
    """

    def __init__(self, robot: "Robot"):
        self._r = robot
        self._real = bool(getattr(robot, "_real", False))
        self._pa = self._st = None
        self._closed = False
        # 対話中に開いた stream は closing 中も最後まで流す (進行中の発話)。
        # closing 後に開いたものは新しい発話なので捨てる
        self._opened_active = self._real or robot._session_state(fresh=True) in (None, "active")
        if not self._real:
            # sim に「参賽者の音声が流れ始めた」を知らせる (閉じた時に sim が待ちを終える)
            robot.mv.js.send({"cmd": "speaker_open"}, expect_reply=False)
            import pyaudio  # noqa: PLC0415
            self._pa = pyaudio.PyAudio()
            self._st = self._pa.open(format=pyaudio.paInt16, channels=1,
                                     rate=16000, output=True,
                                     frames_per_buffer=1600)

    def write(self, pcm: bytes) -> None:
        if not pcm:
            return
        if self._real:
            import base64  # noqa: PLC0415
            # 1 datagram を MTU (1472B) 内に収める: b64 1.33 倍 + JSON 外套で
            # ~1.3KB。大きくすると IP 分片になり WSL2 の NAT が黙って落とす
            # (say/speaker だけ無音になる罠 2026-08-31; macOS の 9KB 上限も満たす)。
            CH = 900
            for i in range(0, len(pcm), CH):
                self._r.mv.js.send({"cmd": "say",
                                    "pcm": base64.b64encode(pcm[i:i + CH]).decode()})
            return
        state = self._r._session_state()
        if state not in (None, "active") and not (state == "closing" and self._opened_active):
            self._r._gate_notice(state)
            return
        self._st.write(bytes(pcm))      # デバイスの実時間で消化される

    def close(self) -> None:
        if self._st is not None:
            try:
                self._st.stop_stream(); self._st.close(); self._pa.terminate()
            except Exception:  # noqa: BLE001
                pass
            self._st = self._pa = None
        if self._closed:
            return
        self._closed = True
        r = self._r
        # 音声が止まった → sim に知らせる (時間切れ / リセット後の待ちを終える。会場では橋が
        # 再生完了を見る)。待つかどうかは sim が自分の状態で決めるので、ここでは状態を読まない
        if not self._real:
            try:
                r.mv.js.send({"cmd": "speaker_close"}, expect_reply=False)
            except Exception:  # noqa: BLE001
                pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
