#!/usr/bin/env python3
"""real_bridge.py — **実機を simulation と同じ協議で見せるブリッジ** (PC で動かす)。

参賽者のプログラムからは sim と実機の区別がつかない。同じ `api.Robot` が
そのまま実機を動かす:

    # 参賽者のコード (sim と 1 文字も違わない)
    from api import Robot
    r = Robot.attach()
    r.goto(3.0, 0.0)
    r.play_motion("wave")

**この PC 側で** 事前に:

    python3 src/bridge/real_bridge.py            # 実機 10.182.212.234 へ接続
    python3 src/bridge/real_bridge.py --g1 <IP>  # 別の機体

## 何をしているか

| 参賽者から見える口 (sim と同一) | 実機側の実体 |
|---|---|
| UDP 5571 テレメトリ (位置・姿勢) | 官方SLAM の `/state.json` (HTTP 8092) |
| ZMQ 5560 `b"gt"` | 同上 |
| UDP 5570 仮想リモコン `ping` / `vel` / `fsm` | 応答だけ返す (実機は官方運控が常駐) |
| UDP 5570 `goto`  ← api.Robot が使う | `/nav?c=wp <最寄り航点>` (HTTP 8092) |
| UDP 5570 `motion` ← api.Robot が使う | `play <名前>` (TCP 5572) |
| UDP 5570 `say`   ← 音声再生 | 16k PCM を実機スピーカーへ (TCP 5570) |

`goto` は連続座標で受けるが、実機側は**航点単位**なので最寄りの航点へ丸める
(丸めた距離はログに出る)。これは昨日実機で検証済みの官方SLAM導航をそのまま
使うためで、位置精度は官方導航の実力 (実測 30cm 未満) に従う。

## 実機に無いもの

一人称カメラ (ZMQ 5555) は実機側に配信元が無いため中継しない。
`UserModel.camera()` は sim 専用。
"""
from __future__ import annotations

import argparse
import json
import os
import math
import socket
import struct
import sys
import threading
import time
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from mjlab_ctrl.dialogue_session import DialogueSession  # noqa: E402
from session_recorder import SessionRecorder   # セッション全記録 (logs/sessions/<日時>_s<seq>/)
from voice_trigger import VOICE_RESET, VoiceTrigger  # noqa: E402

DEF_G1 = "10.182.212.234"
JOY_PORT = 5570          # 参賽者 → ブリッジ (sim の仮想リモコンと同じ口)
TELE_PORT = 5571         # ブリッジ → 参賽者 (sim のテレメトリと同じ口)
GT_ZMQ = 5560            # ブリッジ → 参賽者 (b"gt")
ROBOT_GESTURE = 5572     # 実機の手勢サーバ
ROBOT_SPEAKER = 5570     # 実機のスピーカー
ROBOT_GUI = 8092         # 実機の官方SLAM Web/HTTP

# ---- 机 (既定 (4,0); REAL_TABLE) の絶対回避 (2026-08-28 実機で長い横断脚が机に接触した教訓) ----
# 会場ラベル空間で机の周囲 |x-tx|<1.0 ∧ |y-ty|<1.0 を危険帯とする
#   (2026-09-02 隣接 waypoint の中心まで拡大 — 誤差で机に接触した対策)。
#   (机横 y=±1 行の横断はこれとは別に経路グラフのエッジ側で常に禁止)
#   * y=±1 行の横断でも歩容の側漂 (長脚で ~0.3m 実測) が余白を食い潰す。
#   * goto の直線がここを掠める場合は整数格子上で経路計画して迂回する。
#   * 机の周囲では 1 マスずつ刻む (短脚なら漂いは ~0.1m — 掃引実測)。
_TABLE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "..", "..", "configs", "real_table.json")

def _load_table():
    """机の位置: env REAL_TABLE > configs/real_table.json (窓で設定した値) > (5,0)。"""
    if os.environ.get("REAL_TABLE"):
        t = os.environ["REAL_TABLE"].split(",")
        return (float(t[0]), float(t[1]))
    try:
        d = json.load(open(_TABLE_FILE))
        return (float(d["x"]), float(d["y"]))
    except Exception:  # noqa: BLE001
        return (5.0, 0.0)

def set_table(x, y):
    """机の位置を変える (status 窓から)。迂回計画/keepout/表示すべてに即反映+永続化。"""
    global TABLE
    TABLE = (float(round(x)), float(round(y)))
    try:
        json.dump({"x": TABLE[0], "y": TABLE[1]}, open(_TABLE_FILE, "w"))
    except OSError:
        pass
    return TABLE

TABLE = _load_table()            # ★机の位置 (会場ラベル整数)。単一真源: 橋。
_LX, _LY = 0.9492, 0.5075        # ラベル 1 目盛の実距離 [m] (経路長の重み)

def _seg_near_table(x0, y0, x1, y1, mx=1.0, my=1.0):
    """線分が机の危険帯 |x-5|<mx ∧ |y|<my に入るか (0.1 目盛刻みで判定)。"""
    steps = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1))
    for i in range(steps + 1):
        t = i / steps
        if (abs(x0 + (x1 - x0) * t - TABLE[0]) < mx
                and abs(y0 + (y1 - y0) * t - TABLE[1]) < my):
            return True
    return False

def _plan_detour(cx, cy, tx, ty):
    """会場ラベル整数格子 (x 0..6 × y -2..2, (5,0) 無し) で安全経路を計画。

    禁止エッジ: 机の上下 1 行での机の左右 1 マス横断 (衝突実績のある幾何)。
    机の真上/真下のマスへは、さらに 1 つ外側のマスからの縦 1 マスのみ。
    戻り値は経由点リスト (現在位置は含まず、終端 = 目標の整数格子点)。"""
    import heapq
    tx_, ty_ = int(round(TABLE[0])), int(round(TABLE[1]))
    nodes = {(x, y) for x in range(8) for y in range(-2, 3)} - {(tx_, ty_)}
    start = (min(7, max(0, round(cx))), min(2, max(-2, round(cy))))
    goal = (int(round(tx)), int(round(ty)))
    if start == goal:
        return [goal]

    def edges(n):
        x, y = n
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            m = (x + dx, y + dy)
            if m not in nodes:
                continue
            if (dy == 0 and abs(y - ty_) == 1
                    and {x, x + dx} in ({tx_ - 1, tx_}, {tx_, tx_ + 1})):
                continue                      # 机横の横断エッジは張らない
            yield m, (_LX if dy == 0 else _LY)

    dist, prev = {start: 0.0}, {}
    pq = [(0.0, start)]
    while pq:
        d, n = heapq.heappop(pq)
        if n == goal:
            break
        if d > dist.get(n, 1e18):
            continue
        for m, w in edges(n):
            nd = d + w
            if nd < dist.get(m, 1e18):
                dist[m], prev[m] = nd, n
                heapq.heappush(pq, (nd, m))
    if goal not in dist:                      # 起こり得ないが安全側
        return [goal]
    path, n = [goal], goal
    while n != start:
        n = prev[n]
        path.append(n)
    path.reverse()                            # start … goal
    path = path[1:]                           # start は含めない

    # 収縮: 一直線の並びは 1 本の go に。ただし机の近傍 (|x-5|<1.7 ∧ |y|<1.5
    # を掠める線分) は刻んだまま残す — 長脚の側漂で膨らむのはここが致命的。
    out, i, cur = [], 0, (cx, cy)
    while i < len(path):
        j = i
        while j + 1 < len(path):
            a, b = path[i], path[j + 1]
            straight = (a[0] == b[0]) or (a[1] == b[1])
            if straight and not _seg_near_table(cur[0], cur[1], b[0], b[1],
                                                mx=1.7, my=1.8):
                j += 1
            else:
                break
        out.append(path[j])
        cur = path[j]
        i = j + 1
    return out


class Real:
    """実機側の口をまとめた薄いクライアント。"""

    def __init__(self, g1: str):
        self.g1 = g1
        self.base = f"http://{g1}:{ROBOT_GUI}"
        self._wps: dict | None = None
        # ── 会場座標系 ⇄ 地図座標系 ─────────────────────────────────────
        # SLAM の地図原点 = 建図を開始した場所。会場の座標系 (参加者が使う) と
        # 一致させるため、「地図原点が会場のどこか」を REAL_ORIGIN で与える。
        #   例: 建図を会場 (0,-2) で +x 向きに開始 → REAL_ORIGIN="0,-2,0"
        # 変換はこの境界 (pose 読み / nav 送り / wps 読み) だけで行い、
        # 橋の内部と参加者側は常に会場座標系。
        import math as _m
        _o = os.environ.get("REAL_ORIGIN", "0,0,0").split(",")
        self.ox, self.oy = float(_o[0]), float(_o[1])
        self.oyaw = _m.radians(float(_o[2])) if len(_o) > 2 else 0.0
        # 会場ラベル→地図の 2x2 行列 (角の実測から標定)。REAL_CAL="a,b,c,d" で
        #   map = A・(label - origin)。無指定なら恒等 (= 平行移動のみ)。
        _c = os.environ.get("REAL_CAL", "1,0,0,1").split(",")
        self.A = ((float(_c[0]), float(_c[1])), (float(_c[2]), float(_c[3])))
        _det = self.A[0][0]*self.A[1][1] - self.A[0][1]*self.A[1][0]
        self.Ai = ((self.A[1][1]/_det, -self.A[0][1]/_det),
                   (-self.A[1][0]/_det, self.A[0][0]/_det))
        if (self.ox, self.oy, self.oyaw) != (0.0, 0.0, 0.0):
            print(f"[bridge] 会場座標系: 地図原点 = 会場 ({self.ox:+.2f},{self.oy:+.2f},"
                  f"{_m.degrees(self.oyaw):+.0f}°)  [REAL_ORIGIN]", flush=True)

    def map2venue(self, mx, my, myaw=0.0):
        lx = self.ox + self.Ai[0][0] * mx + self.Ai[0][1] * my
        ly = self.oy + self.Ai[1][0] * mx + self.Ai[1][1] * my
        return (lx, ly, myaw + self.oyaw)

    def venue2map(self, vx, vy, vyaw=0.0):
        dx, dy = vx - self.ox, vy - self.oy
        return (self.A[0][0] * dx + self.A[0][1] * dy,
                self.A[1][0] * dx + self.A[1][1] * dy, vyaw - self.oyaw)

    def _get(self, path: str, timeout=6.0):
        with urllib.request.urlopen(self.base + path, timeout=timeout) as f:
            return json.load(f)

    def waypoints(self) -> dict:
        if self._wps is None:
            raw = self._get("/wps.json", timeout=8)
            # ★ 官方SLAM の /wps.json は航点に加えて "__map__": "<地図名>" を
            #   混ぜてくる (g1_onboard/slam_web.py:1252)。機体側の Web UI も
            #   delete している。除かないと nearest_wp が文字列に ["x"] して
            #   TypeError → goto が **必ず** 失敗する。
            self._wps = {}
            for k, v in raw.items():
                if isinstance(v, dict) and "x" in v and "y" in v:
                    vx, vy, _ = self.map2venue(float(v["x"]), float(v["y"]))
                    self._wps[k] = {"x": vx, "y": vy}       # ★会場座標系
        return self._wps

    def pose(self):
        """(x, y, yaw_rad) — 官方SLAM の現在位姿。取れなければ None。"""
        try:
            st = self._get("/state.json")
            p = st.get("pose")
            if not p:
                return None
            mx, my = float(p[0]), float(p[1])
            myaw = float(p[2]) if len(p) > 2 else 0.0
            return self.map2venue(mx, my, myaw)     # ★会場座標系で返す
        except Exception:  # noqa: BLE001
            return None

    def nav_wp(self, name: str) -> str:
        return self._get("/nav?c=" + urllib.parse.quote(f"wp {name}"), timeout=10).get("msg", "")

    def nav(self, cmd: str) -> None:
        """導航プロセス (g1_official_nav, UDP 5578) へ直接指令を送る。

        受け付ける指令 (機体側ソースで確認済み):
          s            … 停止 (歩行ループ内で毎周期見ている = **中途で止まれる**)
          go <x> <y>   … 連続座標へ (sim の goto と同じ意味論)
          wp <名>      … 航点へ
          face <deg>   … その方位へ閉ループ転向
          f/b/l/r      … 前後/転向の小距離
        新しい目標を割り込ませるときは "s" → 新指令 の 2 発
        (キューは s 以外を保持するので、この順で確実に切り替わる)。"""
        if not hasattr(self, "_nav_sock"):
            self._nav_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._nav_sock.sendto(cmd.encode(), (self.g1, 5578))

    def nearest_wp(self, x: float, y: float):
        """(x, y) に最も近い航点名と、その距離。"""
        wps = self.waypoints()
        if not wps:
            raise RuntimeError(
                "機体に航点が 1 つも登録されていません — 官方SLAM で地図と航点を"
                "先に用意してください (run_official_slam.sh)")
        best, bd = None, 1e9
        for name, w in wps.items():
            d = math.hypot(w["x"] - x, w["y"] - y)
            if d < bd:
                best, bd = name, d
        return best, bd

    def gesture(self, name: str) -> str:
        with socket.create_connection((self.g1, ROBOT_GESTURE), timeout=10) as s:
            s.sendall(f"play {name}\n".encode())
            s.settimeout(8)
            try:
                return s.recv(256).decode(errors="replace").strip()
            except OSError:
                return ""

    def gesture_list(self) -> list:
        """実機で再生できる動作名 (機体側黒名単は既に除外済み)。"""
        with socket.create_connection((self.g1, ROBOT_GESTURE), timeout=10) as s:
            s.sendall(b"list\n")
            s.settimeout(6)
            buf = b""
            try:
                while len(buf) < 200000:
                    d = s.recv(65536)
                    if not d:
                        break
                    buf += d
            except OSError:
                pass
        return sorted(buf.decode(errors="replace").split())

    def gesture_stop(self) -> str:
        """動作を中断して腕を官方運控へ返す (gesture server の stop)。"""
        with socket.create_connection((self.g1, ROBOT_GESTURE), timeout=10) as s:
            s.sendall(b"stop\n")
            s.settimeout(5)
            try:
                return s.recv(256).decode(errors="replace").strip()
            except OSError:
                return ""

    def speak_pcm(self, pcm: bytes) -> None:
        """16k mono PCM を機体スピーカーへ。接続は使い回す (塊ごとの再接続は
        再生が途切れる)。3 秒無音でこちらから閉じる (janitor は poll_pose)。"""
        lk = getattr(self, "_spk_lock", None)
        if lk is None:
            lk = self._spk_lock = threading.Lock()
            self._spk = None
            self._spk_t = 0.0
        with lk:
            for attempt in (0, 1):
                try:
                    if self._spk is None:
                        self._spk = socket.create_connection(
                            (self.g1, ROBOT_SPEAKER), timeout=8)
                    # 機体 g1_speaker の協議: [4B長(BE)][PCM] の繰り返し
                    self._spk.sendall(struct.pack(">I", len(pcm)) + pcm)
                    self._spk_t = time.time()
                    return
                except OSError:
                    try:
                        if self._spk is not None:
                            self._spk.close()
                    except OSError:
                        pass
                    self._spk = None
                    if attempt:
                        raise

    def spk_janitor(self) -> None:
        """無音 3 秒でスピーカー接続を閉じる (機体側の受け口を塞がない)。"""
        lk = getattr(self, "_spk_lock", None)
        if lk is None:
            return
        with lk:
            if self._spk is not None and time.time() - self._spk_t > 3.0:
                try:
                    self._spk.close()
                except OSError:
                    pass
                self._spk = None


class Bridge:
    def __init__(self, g1: str, verbose: bool = True):
        self.peer = None        # 最後に指令をくれたクライアント
        self.peers: dict = {}   # 直近に指令をくれた全クライアント {ip: 最終時刻}
                                # ★最後の 1 人だけに送ると、status 窓の定期 ping が
                                #   「返し先」を奪い、別 PC の goto が位置を見えず
                                #   永久に待つ (Mac で実発した罠 2026-08-28)
        self.tele_peers: dict = {}  # tele_hello の送信元 {(ip, port): 最終時刻}
                                # ★Windows/WSL の防火墙・NAT は固定 5571 宛の
                                #   入站 UDP を落とす → 客が自分で開けた口へ返す
        self._facing_pending = None   # goto(facing=…) の到着後転向の予約
        self._route: list = []        # 机迂回の残り経由点
        self._cur_leg = None          # 今歩いている脚 (経由点)
                                # (テレメトリの返し先。別 PC 対応)
        self.r = Real(g1)
        self.verbose = verbose
        self.pose = (0.0, 0.0, 0.0)
        self.pose_t = 0.0
        self._nav_thread: threading.Thread | None = None
        self._nav_target = None
        import queue  # noqa: PLC0415
        self._say_q: queue.Queue = queue.Queue(maxsize=600)   # ≈60s 分
        threading.Thread(target=self._say_writer, daemon=True).start()
        self._gt_pub = None
        try:
            import zmq  # noqa: PLC0415
            ctx = zmq.Context.instance()
            self._gt_pub = ctx.socket(zmq.PUB)
            self._gt_pub.bind(f"tcp://*:{GT_ZMQ}")
            self.log(f"GT ZMQ : tcp://*:{GT_ZMQ} (topic b'gt')")
        except Exception as e:  # noqa: BLE001
            self.log(f"GT ZMQ 無効 ({type(e).__name__}: {e}) — UDP テレメトリのみ")
        # 予選の対話セッション (システムリセット → 5 分 → 強制終了)。
        # 実機は初期配置へ戻せないので、受理 = 進行中の導航を止める + アナウンス
        self._spk_until = 0.0        # 機体へ送った音声の再生が終わる見込み時刻
        self._last_say_t = 0.0       # 最後に受理した say の時刻 (closing 中の発話継続判定)
        self.rec = SessionRecorder(tag="real", log=self.log)
        # 機体スピーカーの再生遅延 (TCP + 機体側バッファ)。記録の robot_voice.wav を耳に届く時刻へ寄せる。
        self._voice_latency = float(os.environ.get("DSLC8_VOICE_LATENCY", "0.15"))
        self.session = DialogueSession(
            speak=self._say_enqueue, clear_speech=self._say_clear,
            on_start=self._on_session_start,        # 受理: 導航停止 + 前回の記録を締める
            on_active=self._on_session_active,      # 対話開始: ここから記録 (計時と同じ起点)
            on_end=lambda: self.rec.stop("time_over"),
            on_await_quiet=lambda phase: threading.Thread(target=self._drain_then_end, args=(phase,),
                                                         daemon=True).start(),
            log=self.log)
        if VOICE_RESET:
            self.session.voice = VoiceTrigger(
                request_reset=lambda: self.session.reset("voice"),
                is_idle=lambda: not self.session.active(), speak=self._say_enqueue,
                log=self.log, guide_pcm=self.session.audio["guide"])
        else:
            self.log("音声トリガ OFF (既定)。「システムリセット」の発話で始めるには DSLC8_VOICE_RESET=1 "
                     "(マイク音声を OpenAI transcription へ送り続けるため課金あり)")

    def _on_session_start(self) -> None:
        """リセット受理: 進行中の導航を止め、前回の記録が開いていれば締める (記録開始は active から)。"""
        self.handle({"cmd": "stop"})
        if self.rec.dir:
            self.rec.stop("reset")

    def _on_session_active(self) -> None:
        """対話開始 (受理アナウンス終了): この回の全記録フォルダを開く。"""
        self.rec.start(self.session.reset_seq, meta={
            "g1": self.r.g1, "table": [round(TABLE[0]), round(TABLE[1])],
            "vol": getattr(self, "_vol", 80), "duration_s": self.session.duration_s})

    def _sess_snap(self) -> dict:
        """session.snapshot() + 記録先 (status 窓が自動録画の保存先に使う)。"""
        d = self.session.snapshot()
        d["rec_dir"] = self.rec.dir
        return d

    def _drain_then_end(self, phase: str) -> None:
        """resetting / closing: 機体の音声が止まったら session へ知らせる。
        closing では進行中の発話 (1 秒以内に続くチャンク) を最後まで流す。"""
        want = "resetting" if phase == "reset" else "closing"
        while self.session.state == want:
            now = time.time()
            quiet = self._say_q.empty() and now >= self._spk_until + 0.3
            if quiet and (phase == "reset" or now - self._last_say_t > 1.0):
                self.session.drained()
                return
            time.sleep(0.2)

    def _say_clear(self) -> None:
        """再生待ちの robot 音声を捨てる (セッションの開始/終了で発話を打ち切る)。"""
        with self._say_q.mutex:
            self._say_q.queue.clear()

    def _say_enqueue(self, pcm: bytes) -> bool:
        """スピーカーへの送信キューに積む (直書きすると serve が逆圧で止まる)。"""
        try:
            self._say_q.put_nowait(pcm)
            return True
        except Exception:  # noqa: BLE001
            return False

    def _say_writer(self):
        """say キュー → 機体スピーカー (TCP 5570)。逆圧はこのスレッドだけが受ける。
        録画用に同じ PCM を tcp://*:5597 (b"spk") へも横流しする (NOBLOCK=落とすだけ)。"""
        spk_pub = None
        try:
            import zmq  # noqa: PLC0415
            spk_pub = zmq.Context.instance().socket(zmq.PUB)
            spk_pub.setsockopt(zmq.SNDHWM, 16)
            spk_pub.bind("tcp://*:5597")
        except Exception:  # noqa: BLE001
            spk_pub = None
        while True:
            pcm = self._say_q.get()
            self.rec.robot_voice(pcm, latency_s=self._voice_latency)
            if spk_pub is not None:
                try:
                    import zmq  # noqa: PLC0415
                    spk_pub.send_multipart([b"spk", pcm], zmq.NOBLOCK)
                except Exception:  # noqa: BLE001
                    pass
            try:
                self._spk_until = max(self._spk_until, time.time()) + len(pcm) / 32000
                self.r.speak_pcm(pcm)
            except Exception as e:  # noqa: BLE001
                self.log(f"speaker 送信失敗: {e}")

    def log(self, *a):
        if self.verbose:
            print("[bridge]", *a, flush=True)
        rec = getattr(self, "rec", None)
        if rec is not None:
            rec.logline(" ".join(str(x) for x in a))

    # ---------------------------------------------------------- 位姿の取り込み
    def poll_pose(self):
        """実機の位姿を読み続け、sim と同じ形で UDP 5571 / ZMQ 5560 へ流す。"""
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        miss = 0
        while True:
            p = self.r.pose()
            # 机迂回の経由点: 今歩いている脚に着いたら次の脚を発行
            rt = getattr(self, "_route", None)
            cl = getattr(self, "_cur_leg", None)
            if p is not None and rt and cl is not None:
                if math.hypot(p[0] - cl[0], p[1] - cl[1]) <= 0.45:
                    nxt = rt.pop(0)
                    self._cur_leg = nxt
                    try:
                        mx, my, _ = self.r.venue2map(*nxt)
                        self.r.nav("s")
                        self.r.nav(f"go {mx:.3f} {my:.3f}")
                        self.log(f"迂回経由 → go ({nxt[0]:+.1f},{nxt[1]:+.1f}) 残 {len(rt)}")
                    except OSError:
                        pass
            # 到着後の facing: goto(facing=…) の予約があれば、目標近傍で 1 回発行
            fp = getattr(self, "_facing_pending", None)
            if p is not None and fp is not None:
                if math.hypot(p[0] - fp[0], p[1] - fp[1]) <= 0.35:
                    try:
                        _, _, _myaw = self.r.venue2map(0.0, 0.0, math.radians(fp[2]))
                        self.r.nav(f"face {math.degrees(_myaw):.1f}")
                        self.log(f"到着 → face {fp[2]:+.0f}° を発行")
                    except OSError:
                        pass
                    self._facing_pending = None
            if p is None:
                miss += 1
                if miss in (1, 20):
                    self.log("⚠ 実機の位姿が取れません — SLAM/導航は起動していますか "
                             f"(http://{self.r.g1}:{ROBOT_GUI})")
                time.sleep(0.5)
                continue
            miss = 0
            self.r.spk_janitor()
            self.pose, self.pose_t = p, time.time()
            x, y, yaw = p
            # sim のテレメトリと同じキー構成 (api.Robot が読むのは pos / rpy)
            msg = {
                "t": time.time(), "wall": time.time(),
                "pos": [x, y, 0.78], "rpy": [0.0, 0.0, yaw],
                "quat": [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)],
                "vel": [0.0, 0.0, 0.0], "qj": [], "feet_z": [0.0, 0.0],
                "tau_leg": [], "tau_leg_use": [],
                "paused": False, "cmd_seen": True, "band": False,
                "joy": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
                "real": True,          # 実機である印 (api.Robot が見る)
                "session": self._sess_snap(),
            }
            self.rec.telemetry(msg)
            # ★ 指令をくれたクライアントへ返す。参加者のプログラムは**別 PC**で
            #   動くので、127.0.0.1 固定だと位置情報が一切届かない (sim と同じ設計)。
            now_t = time.time()
            dsts = {(ip, TELE_PORT) for ip, t in list(self.peers.items()) if now_t - t < 600.0}   # goto 中は受信だけの客も居る
            dsts.add(("127.0.0.1", TELE_PORT))
            # tele_hello をくれた客にはその送信元 (IP, port) へも返す。
            # Windows/WSL は固定 5571 宛が防火墙/NAT に落ちるので、こちらが本命。
            dsts |= {ep for ep, t in list(self.tele_peers.items()) if now_t - t < 600.0}
            if len(self.tele_peers) > 64:   # NAT 端口は客の起動ごとに変わるので間引く
                self.tele_peers = {ep: t for ep, t in self.tele_peers.items()
                                   if now_t - t < 600.0}
            payload = json.dumps(msg).encode()
            for dst in dsts:
                try:
                    tx.sendto(payload, dst)
                except OSError:
                    pass
            if self._gt_pub is not None:
                # b"gt" + <7f: x y z qw qx qy qz  (sim と同じバイナリ)
                self._gt_pub.send(b"gt" + struct.pack(
                    "<7f", x, y, 0.78, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
            time.sleep(0.05)

    # ---------------------------------------------------------- カメラ中継
    def mic_relay(self):
        """この PC のマイク → tcp://*:5595 に (b"mic", 16k mono int16) で配信。

        sim ではマイクは各自の PC ローカル (pyaudio) なので中継は実機だけの
        仕組みだが、参賽者からは api.Robot.mic_chunks() で同一に見える。
        デバイスは REAL_MIC (pyaudio の番号 or 名前の部分一致、既定 default)。"""
        try:
            import pyaudio  # noqa: PLC0415
            import zmq      # noqa: PLC0415
        except ImportError as e:
            self.log(f"マイク中継 無効 ({e})")
            return
        try:
            want = os.environ.get("REAL_MIC", "default")
            idx = pa = None
            # ★前の橋を kill した直後は ALSA が装置を放しておらず、枚挙から
            #   一時的に消える (再起動競態)。最大 ~12 秒リトライしてから諦める。
            for attempt in range(6):
                if pa is not None:
                    pa.terminate(); time.sleep(2.0)
                pa = pyaudio.PyAudio()
                for i in range(pa.get_device_count()):
                    d = pa.get_device_info_by_index(i)
                    if d["maxInputChannels"] <= 0:
                        continue
                    if want.isdigit() and i == int(want):
                        idx = i; break
                    if want.lower() in str(d["name"]).lower():
                        idx = i; break
                if idx is not None:
                    break
            if idx is None:
                # 指定デバイスが見つからない (USB 挿し直しで名前が変わる等) →
                # 既定入力へフォールバック (中継を黙って殺さない; 2026-08-31)
                self.log(f"⚠ REAL_MIC={want} に合う入力なし → 既定入力で続行")
                for i in range(pa.get_device_count()):
                    d = pa.get_device_info_by_index(i)
                    if d["maxInputChannels"] > 0 and d["name"] in ("default", "pulse"):
                        idx = i
                        break
                if idx is None:
                    for i in range(pa.get_device_count()):
                        if pa.get_device_info_by_index(i)["maxInputChannels"] > 0:
                            idx = i
                            break
            if idx is None:
                self.log("マイク中継 無効 (入力デバイスが 1 つもない)")
                return
            info = pa.get_device_info_by_index(idx)
            name = info["name"]
            # 裸 ALSA デバイスは 16k を受けないことがある → 原生レートで開いて
            # こちらで 16k へ落とす (例: USB マイク 48k → 1/3)。
            import numpy as np  # noqa: PLC0415
            rate = 16000
            try:
                st = pa.open(format=pyaudio.paInt16, channels=1, rate=rate,
                             input=True, input_device_index=idx,
                             frames_per_buffer=1600)
            except OSError:
                rate = int(info["defaultSampleRate"])
                st = pa.open(format=pyaudio.paInt16, channels=1, rate=rate,
                             input=True, input_device_index=idx,
                             frames_per_buffer=rate // 10)
            pub = zmq.Context.instance().socket(zmq.PUB)
            pub.bind("tcp://*:5595")
            self.log(f"マイク中継: {name} ({rate}Hz→16k) → tcp://*:5595 (b'mic')")
        except Exception as e:  # noqa: BLE001
            self.log(f"マイク中継 無効 ({type(e).__name__}: {e})")
            return
        nread = 1600 if rate == 16000 else rate // 10
        zero_since = None
        while True:
            try:
                data = st.read(nread, exception_on_overflow=False)
                if rate != 16000:
                    x = np.frombuffer(data, dtype=np.int16).astype(np.float32)
                    m = int(len(x) * 16000 / rate)
                    xi = np.interp(np.linspace(0, len(x) - 1, m),
                                   np.arange(len(x)), x)
                    data = xi.astype(np.int16).tobytes()
                # ★kill 直後の再開でデバイスが「開けるが全零」に固まることがある
                #   (実測 2026-08-31)。5 秒連続で完全零なら開き直す。
                if max(data[:64], default=1) == 0 and not any(data):
                    if zero_since is None:
                        zero_since = time.time()
                    elif time.time() - zero_since > 5.0:
                        self.log("マイクが全零 5 秒 → デバイスを開き直します")
                        try:
                            st.stop_stream(); st.close()
                        except Exception:  # noqa: BLE001
                            pass
                        time.sleep(1.0)
                        st = pa.open(format=pyaudio.paInt16, channels=1, rate=rate,
                                     input=True, input_device_index=idx,
                                     frames_per_buffer=nread)
                        zero_since = None
                        continue
                else:
                    zero_since = None
                if self.session.voice is not None:
                    self.session.voice.feed_mic(data)
                self.rec.mic(data)
                # 対話時間外は無音を流す (配信は止めない = 参賽者側の受信警告を出さない)
                pub.send_multipart([b"mic", data if self.session.active() else bytes(len(data))])
            except Exception:  # noqa: BLE001
                time.sleep(0.5)

    def joint_relay(self):
        """機体の関節監視 (5596, b"joints") を購読し、最新を ping 応答に載せる。"""
        try:
            import zmq  # noqa: PLC0415
        except ImportError:
            return
        sub = zmq.Context.instance().socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"joints")
        sub.setsockopt(zmq.RCVTIMEO, 3000)
        # ★ CONFLATE は multipart 非対応 (libzmq が !_more で abort する) — 使わない
        sub.connect(f"tcp://{self.r.g1}:5596")
        self.joints = None
        last_trip = ""
        while True:
            try:
                _, data = sub.recv_multipart()
            except Exception:  # noqa: BLE001
                continue
            try:
                d = json.loads(data.decode())
            except ValueError:
                continue
            self.joints = d
            self.rec.joints(d)
            if d.get("trip") and d["trip"] != last_trip:
                last_trip = d["trip"]
                self.log(f"★機体保護 {last_trip}")
                self._route, self._cur_leg = [], None
                self._facing_pending = None

    def camera_relay(self):
        """機体の C920 (g1_cam_stream.py, tcp://機体:5591, 生JPEG) を購読し、
        **sim の一人称カメラと同一の形式** (msgpack, {"images":{"ego_view":b64}})
        で tcp://*:5555 に配り直す。参賽者の UserModel.camera() は無改造で映る。
        """
        import base64
        import zmq
        try:
            import msgpack
        except ImportError:
            self.log("⚠ msgpack 無し — カメラ中継は無効")
            return
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"jpg")
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.setsockopt(zmq.RCVTIMEO, 1000)
        sub.connect(f"tcp://{self.r.g1}:5591")
        pub = ctx.socket(zmq.PUB)
        pub.setsockopt(zmq.SNDHWM, 4)
        try:
            pub.bind("tcp://*:5555")
        except zmq.ZMQError as e:
            self.log(f"⚠ 5555 を開けません ({e}) — カメラ中継は無効")
            return
        # 高清 (機体 720p 生JPEG) は 5598 topic b"hd" で録画用に横流し。
        # PUB は満杯なら黙って落とすだけで、中継/操作系を一切待たせない。
        pub_hd = ctx.socket(zmq.PUB)
        pub_hd.setsockopt(zmq.SNDHWM, 4)
        try:
            pub_hd.bind("tcp://*:5598")
        except zmq.ZMQError:
            pub_hd = None
        import cv2  # noqa: PLC0415
        import numpy as np  # noqa: PLC0415
        self.log("カメラ中継: 機体:5591 (C920 720p) → tcp://*:5555 (512, sim 同形式) / :5598 (hd)")
        first = True
        while True:
            try:
                m = sub.recv()
            except zmq.Again:
                continue
            t = time.time()
            raw = m[3:]
            if pub_hd is not None:
                try:
                    pub_hd.send_multipart([b"hd", raw], zmq.NOBLOCK)
                except zmq.Again:
                    pass
            # 参賽者向け 512x512 (従来の機体側切り出しを橋で実施 — 契約不変)
            try:
                frm = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
                h, w = frm.shape[:2]
                side = min(h, w)
                sq = frm[(h - side) // 2:(h + side) // 2, (w - side) // 2:(w + side) // 2]
                sq = cv2.resize(sq, (512, 512), interpolation=cv2.INTER_AREA)
                ok2, jb = cv2.imencode(".jpg", sq, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                ego = jb.tobytes() if ok2 else raw
            except Exception:  # noqa: BLE001
                ego = raw                      # 万一の失敗時は生を流す (旧挙動)
            pub.send(msgpack.packb({
                "timestamps": {"ego_view": t},
                "images": {"ego_view": base64.b64encode(ego).decode()},
            }, use_bin_type=True))
            if first:
                first = False
                self.log("カメラ中継: 1 枚目を配信")

    # ---------------------------------------------------------- 指令の受け口
    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        bind_host = os.environ.get("MJLAB_BIND", "0.0.0.0")
        srv.bind((bind_host, JOY_PORT))
        self.log(f"仮想リモコン互換: udp://{bind_host}:{JOY_PORT}  "
                 f"テレメトリ: udp://<指令元>:{TELE_PORT}  "
                 f"(別 PC の参加者は Robot.attach(\"<この PC の IP>\"))")
        while True:
            try:
                data, addr = srv.recvfrom(65536)
                self._peer = addr
                req = json.loads(data.decode())
                if isinstance(req, dict) and req.get("cmd") == "tele_hello":
                    # 受信専用の登録: peer (指令の返し先) は動かさない
                    self.tele_peers[(addr[0], addr[1])] = time.time()
                else:
                    self.peer = addr        # テレメトリの返し先 (別 PC 対応)
                    self.peers[addr[0]] = time.time()
            except (OSError, ValueError):
                continue
            _t_rq = time.time()
            try:
                rep = self.handle(req, addr)
            except Exception as e:  # noqa: BLE001
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            self.rec.api(addr, req, rep, (time.time() - _t_rq) * 1000.0)
            if rep is not None:
                try:
                    srv.sendto(json.dumps(rep).encode(), addr)
                except OSError:
                    pass

    def handle(self, req: dict, peer=None):
        cmd = req.get("cmd")

        if cmd == "tele_hello":
            # テレメトリ返し先の登録は受信ループ側で済んでいる
            return {"ok": True, "tele": True}

        if cmd == "ui_event":                 # status 窓の操作 (クリック/キー) の記録のみ
            self.rec.input("status_window", **{k: v for k, v in req.items() if k != "cmd"})
            return {"ok": True}

        if cmd == "ping":
            fresh = (time.time() - self.pose_t) < 2.0
            return {"ok": True, "pong": True, "real": True, "session": self._sess_snap(),
                    "state": {"vx": 0.0, "vy": 0.0, "wz": 0.0, "keys": [], "seq": "",
                              "real": True, "vol": getattr(self, "_vol", 80),
                              "table": [round(TABLE[0]), round(TABLE[1])],
                              "reanchor": getattr(self, "_reanchor", ""),
                              "joints": getattr(self, "joints", None)},
                    "sim": {"t": time.time(), "paused": False, "cmd_seen": fresh,
                            "cmd_count": 0, "band": False, "base_z": 0.78}}

        # 速度指令は実機では使わない (官方導航が歩く)。受けて捨てる。
        if cmd == "stop":
            # ★ 停止は実機へ届かせる (歩行ループが毎周期見ているので中途で止まる)。
            #   以前はここで握り潰しており、stop_move してもロボットが歩き続けた。
            try:
                self.r.nav("s")
                self._facing_pending = None
                self._route, self._cur_leg = [], None
                return {"ok": True, "sent": "s"}
            except OSError as e:
                return {"ok": False, "error": f"nav へ届かず: {e}"}
        if cmd == "motions":
            # status 窓の下拉列表用: 実機で実際に再生できる動作名 (初回のみ照会)
            if not hasattr(self, "_motion_cache") or not self._motion_cache:
                try:
                    self._motion_cache = self.r.gesture_list()
                except Exception as e:  # noqa: BLE001
                    return {"ok": False, "error": f"手勢サーバ未応答: {e}"}
                self.log(f"動作庫: {len(self._motion_cache)} 個")
            return {"ok": True, "motions": self._motion_cache}

        if cmd == "turn":
            # その場で相対転向 (status 窓の矢印ボタン)。deg>0 = 左回り。
            deg = float(req.get("deg", 90.0))
            p = self.pose if time.time() - self.pose_t < 2.0 else self.r.pose()
            if p is None:
                return {"ok": False, "error": "位姿が取れません (SLAM?)"}
            tgt = math.degrees(p[2]) + deg
            try:
                _, _, myaw = self.r.venue2map(0.0, 0.0, math.radians(tgt))
                self.r.nav(f"face {math.degrees(myaw):.1f}")
            except OSError as e:
                return {"ok": False, "error": f"nav へ届かず: {e}"}
            self._facing_pending = None
            self.log(f"turn {deg:+.0f}° → face {tgt:+.0f}° (会場)")
            return {"ok": True, "face": round(tgt, 1)}

        if cmd == "volume":
            # status 窓の Vol ボタン。delta (±10) か v (絶対値 0-100)。
            cur = getattr(self, "_vol", 80)
            v = int(req.get("v", cur + int(req.get("delta", 0))))
            v = max(0, min(100, v))
            try:
                u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                u.settimeout(2.0)
                u.sendto(f"vol {v}".encode(), (self.r.g1, 5573))
                rep = u.recv(64).decode().strip()
                u.close()
            except OSError as e:
                return {"ok": False, "error": f"喇叭の音量口 5573 へ届かず: {e}"}
            self._vol = v
            # 柔らかい確認音 (523Hz 正弦 0.25s, 立上り 20ms + 減衰 — 刺さらない)
            try:
                import numpy as np  # noqa: PLC0415
                t = np.arange(int(16000 * 0.25)) / 16000.0
                env = np.minimum(t / 0.02, 1.0) * np.exp(-t * 7)
                self._say_enqueue((np.sin(2 * np.pi * 523 * t) * 7000 * env)
                                  .astype(np.int16).tobytes())
            except Exception:  # noqa: BLE001
                pass
            self.log(f"音量 → {v} ({rep})")
            return {"ok": True, "vol": v}

        if cmd == "reanchor":
            # RE-ANCHOR ボタン: 機体を会場(0,0)朝(6,0) に置いた状態で押される。
            # scripts/real/reanchor.sh を別スレッドで走らせる (serve は塞がない)。
            if getattr(self, "_reanchor", "") == "running":
                return {"ok": False, "error": "reanchor は実行中です"}
            import subprocess  # noqa: PLC0415
            sh = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "..", "..", "scripts", "real", "reanchor.sh")
            def _run():
                self._reanchor = "running"
                self.log("★RE-ANCHOR 開始 (約90秒。移動指令は効かない)")
                try:
                    r = subprocess.run(["bash", sh], env={**os.environ, "G1": self.r.g1},
                                       capture_output=True, text=True, timeout=300)
                    ok = r.returncode == 0
                    tail = (r.stdout or "").strip().splitlines()[-1:] or [""]
                    self._reanchor = ("done " if ok else "FAILED ") + time.strftime("%H:%M:%S")
                    self.log(f"★RE-ANCHOR {'完了' if ok else '失敗'}: {tail[0]}")
                except Exception as e:  # noqa: BLE001
                    self._reanchor = "FAILED " + time.strftime("%H:%M:%S")
                    self.log(f"★RE-ANCHOR 失敗: {e}")
            threading.Thread(target=_run, daemon=True).start()
            self._route, self._cur_leg = [], None
            self._facing_pending = None
            return {"ok": True, "started": True}

        if cmd == "estop":
            # 急停: 移動即停 + 迂回キュー破棄 + 動作中断 (腕は官方が引き取り
            # 立位へ戻る)。status 窓の赤ボタンから飛んでくる。
            err = None
            try:
                for _ in range(3):
                    self.r.nav("s")
            except OSError as e:
                err = f"nav へ届かず: {e}"
            self._route, self._cur_leg = [], None
            self._facing_pending = None
            try:
                self.r.gesture_stop()
            except Exception as e:  # noqa: BLE001
                err = err or f"gesture stop 失敗: {e}"
            self.log("★急停: 移動停止 / 迂回破棄 / 動作中断→立位")
            return {"ok": err is None, "estop": True, **({"error": err} if err else {})}

        if cmd in ("vel", "velocity"):
            return {"ok": True, "ignored": "実機では goto / stop を使います"}

        # FSM 系は実機の官方運控が常駐しているので何もしない
        if cmd in ("fsm", "startup", "damp", "reset", "rehome", "pause", "resume"):
            return {"ok": True, "noop": True, "real": True}

        if cmd == "goto":
            print(f"[bridge] goto 受信 ({req.get('x')},{req.get('y')}) from {getattr(self, '_peer', ('?', 0))[0]}", flush=True)
            x, y = float(req["x"]), float(req["y"])
            facing = req.get("facing")
            # ★会場の範囲制限は橋で (旧 api の客も含めて必ず効く): 整数へ丸め、
            #   x 0..6 / y -2..2 に**クランプ** (拒否ではなく端まで行く — 主催者仕様)。
            #   以前は (7,0) がそのまま導航へ渡り、会場の外へ歩いた。
            cx = float(min(7, max(0, round(x)))); cy = float(min(2, max(-2, round(y))))
            clamped = (cx, cy) != (x, y)
            if clamped:
                self.log(f"goto({x:g},{y:g}) は会場外/非整数 → ({cx:g},{cy:g}) に制限")
            x, y = cx, cy
            if (round(x), round(y)) == (round(TABLE[0]), round(TABLE[1])):
                return {"ok": False, "reason": "keepout",
                        "error": f"({round(x)}, {round(y)}) には机があり進入・通過できません。"}
            # ★ 連続座標 `go x y` を使う (sim と同じ意味論。丸め無し)。
            #   前の移動が残っていても "s" → "go" の順で確実に割り込める
            #   (nav のキューは s 以外を保持する)。
            #   机 (5,0) を掠める直線は格子経路に分解して迂回する (絶対回避)。
            cur = self.pose if time.time() - self.pose_t < 2.0 else None
            if cur is None:
                cur = self.r.pose()
            if cur is None:
                return {"ok": False, "error": "位姿が取れず経路を引けません (SLAM?)"}
            legs = [(x, y)]
            if _seg_near_table(cur[0], cur[1], x, y):
                legs = [(float(px), float(py))
                        for px, py in _plan_detour(cur[0], cur[1], x, y)]
                if math.hypot(legs[-1][0] - x, legs[-1][1] - y) > 1e-6:
                    legs.append((x, y))
                self.log(f"机迂回: {len(legs)} 脚 {legs}")
            try:
                mx, my, _ = self.r.venue2map(*legs[0])
                self.r.nav("s")
                self.r.nav(f"go {mx:.3f} {my:.3f}")
            except OSError as e:
                return {"ok": False, "error": f"nav へ届かず: {e}"}
            self._route = legs[1:]            # 残り脚は poll_pose が順に発行
            self._cur_leg = legs[0]
            # 到着後に向く方位は橋が見張って発行する (api 側は sim と同じまま)
            self._facing_pending = (x, y, float(facing)) if facing is not None else None
            self.log(f"goto({x:+.2f},{y:+.2f}"
                     + (f", facing={facing:+.0f}°" if facing is not None else "")
                     + (f") → nav: go ×{len(legs)}" if len(legs) > 1 else ") → nav: go"))
            return {"ok": True, "mode": "go", "msg": "go 発行", "legs": len(legs),
                    **({"clamped": [x, y]} if clamped else {})}

        if cmd == "set_table":
            tx, ty = int(round(float(req["x"]))), int(round(float(req["y"])))
            if not (0 <= tx <= 7 and -2 <= ty <= 2):
                return {"ok": False, "error": "机は会場内 (x 0..6, y -2..2) に置いてください"}
            set_table(tx, ty)
            self.log(f"★机の位置 → ({tx},{ty}) (configs/real_table.json に保存)")
            return {"ok": True, "table": [tx, ty]}

        if cmd == "wps":
            # status_view などが航点一覧を取りに来る (机のセルは行けないので除く)
            try:
                wps = {k: v for k, v in self.r.waypoints().items()
                       if (round(v["x"]), round(v["y"])) != (round(TABLE[0]), round(TABLE[1]))}
                return {"ok": True, "real": True, "wps": wps}
            except Exception as e:  # noqa: BLE001
                return {"ok": False, "real": True, "error": f"SLAM 未起動? {e}"}

        if cmd == "arrived":       # 到着したか (api.Robot の閉ループが問い合わせる)
            x, y = float(req["x"]), float(req["y"])
            px, py, _ = self.pose
            return {"ok": True, "dist": math.hypot(px - x, py - y)}

        if cmd == "motion":
            name = req.get("name", "")
            out = self.r.gesture(name)
            self.log(f"motion {name} → {out[:60]}")
            return {"ok": True, "reply": out}

        if cmd == "frames":
            # play_frames / 未登録動作の転送。float32 (N,29) IsaacLab 順を base64 で
            # 分割受信 (UDP 1 発 ≤ 6KB: macOS 対策) → 揃ったら機体の手勢サーバへ
            # "frames <名前> <base64>" で渡す。変換は機体側 (play_motion と同一)。
            fid, seq, total = str(req.get("id")), int(req.get("seq", 0)), int(req.get("total", 1))
            buf = getattr(self, "_frames_buf", None)
            if buf is None:
                buf = self._frames_buf = {}
            parts = buf.setdefault(fid, {})
            parts[seq] = req.get("b64", "")
            if len(parts) < total:
                return {"ok": True, "partial": len(parts), "total": total}
            b64 = "".join(parts[i] for i in range(total))
            del buf[fid]
            name = str(req.get("name", "frames"))[:40]
            try:
                with socket.create_connection((self.r.g1, ROBOT_GESTURE), timeout=15) as s:
                    s.sendall(f"frames {name} {b64}\n".encode())
                    s.settimeout(10)
                    rep = s.recv(256).decode(errors="replace").strip()
            except OSError as e:
                return {"ok": False, "error": f"手勢サーバへ届かず: {e}"}
            self.log(f"frames {name} ({total} 分割, {len(b64)*3//4} B) → {rep[:60]}")
            return {"ok": rep.startswith("ok"), "reply": rep}

        if cmd == "system_reset":
            # 主催者操作 (status 窓 / 運営スクリプト) 専用。参賽者 PC からの再開始を防ぐ
            if peer is not None and peer[0] != "127.0.0.1":
                return {"ok": False, "error": "system_reset は橋と同じ PC からのみ"}
            self.session.reset("cmd")
            return {"ok": True, "requested": True}

        if cmd == "session_drained":
            return {"ok": True, "noop": True}     # 実機では橋が再生完了を見る

        if cmd == "say":           # base64 の 16k mono PCM (streaming 可)
            state = self.session.state
            # closing 中は進行中の発話 (1 秒以内に続くチャンク) だけ通し、新しい発話は捨てる
            if state != "active" and not (state == "closing" and time.time() - self._last_say_t < 1.0):
                return {"ok": False, "reason": "session_closed",
                        "error": "対話時間外です (システムリセットで開始)"}
            self._last_say_t = time.time()
            import base64  # noqa: PLC0415
            pcm = base64.b64decode(req.get("pcm", ""))
            if not self._say_enqueue(pcm):
                return {"ok": False, "error": "speaker キュー満杯 (60s 分たまっています)"}
            return {"ok": True, "queued": len(pcm)}

        return {"ok": False, "error": f"未知のコマンド {cmd!r}"}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--g1", default=DEF_G1, help=f"実機の IP (既定 {DEF_G1})")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    b = Bridge(a.g1, verbose=not a.quiet)
    print(f"[bridge] 実機 {a.g1} へ接続します", flush=True)
    try:
        wps = b.r.waypoints()
        print(f"[bridge] 航点 {len(wps)} 個: {', '.join(sorted(wps)[:8])}"
              + (" …" if len(wps) > 8 else ""), flush=True)
    except Exception as e:  # noqa: BLE001
        # ★ SLAM が未起動でも橋は立てる (カメラ中継などは使える)。
        #   goto / position は SLAM 起動後に自然に生きる。
        print(f"[bridge] ⚠ SLAM (Web {ROBOT_GUI}) にまだ繋がりません "
              f"({type(e).__name__}) — カメラ中継のみで開始します。\n"
              f"         機体側: ssh unitree@{a.g1} "
              f"'bash ~/g1_onboard/run_official_slam.sh status'", flush=True)

    threading.Thread(target=b.poll_pose, daemon=True).start()
    threading.Thread(target=b.camera_relay, daemon=True).start()
    threading.Thread(target=b.mic_relay, daemon=True).start()
    threading.Thread(target=b.joint_relay, daemon=True).start()

    # ── 実機でも sim の M キーと同じ status 窓を**自動で**開く ──────────────
    #   (俯瞰マップ + 実機の航点 + 位姿 + 実行状態 + C920 の映像)。
    #   REAL_STATUS=0 で抑止。DISPLAY が無い環境では黙って諦める。
    _status_proc = None
    if os.environ.get("REAL_STATUS", "1") != "0" and os.environ.get("DISPLAY"):
        try:
            import subprocess as _sp
            _status_proc = _sp.Popen(
                [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                              "..", "mjlab_ctrl", "status_view.py")])
            print("[bridge] status 窓を開きました (閉じるのは M / q)", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[bridge] status 窓を開けません ({e})", flush=True)
    time.sleep(0.6)
    if b.pose_t == 0.0:
        print("[bridge] ⚠ まだ位姿を受け取れていません (SLAM の起動待ち?)", flush=True)
    print("[bridge] 準備完了 — 参賽者のプログラムは sim と同じまま動きます", flush=True)
    try:
        b.serve()
    except KeyboardInterrupt:
        print("\n[bridge] 終了", flush=True)
    finally:
        if _status_proc is not None and _status_proc.poll() is None:
            _status_proc.terminate()
    return 0


if __name__ == "__main__":
    sys.exit(main())
