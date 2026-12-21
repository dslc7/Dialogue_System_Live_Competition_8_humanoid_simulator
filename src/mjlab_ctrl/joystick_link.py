"""公式コントローラ用「仮想リモコン」チャンネル（UDP / 標準ライブラリのみ）。

`mjlab_sim.py` が UDP サーバ (既定 127.0.0.1:5570) を開き、受け取った指令を
LowState.wireless_remote に載せて publish する。クライアント側（対話・ナビ・
テスト）は本モジュールの `MjlabJoystick` を使うだけでよい。

ZMQ ではなく UDP + 標準ライブラリにしてあるのは、公式スタック側の Python 環境
(mujoco / unitree_sdk2py / pygame) に pyzmq が無くても動くようにするため。

指令（JSON 1 行 / 1 datagram）:

    {"cmd":"vel",   "vx":0.4, "vy":0, "wz":0, "ttl":1.0}
    {"cmd":"stop"}
    {"cmd":"frame", "lx":0, "ly":0.4, "rx":0, "ry":0, "keys":["A"], "ttl":0.5}
    {"cmd":"press", "hold":["L2"], "tap":["up"], "hold_ms":300, "tap_ms":200}
    {"cmd":"ping"}

応答（要求元へ sendto）: {"ok":true, ...}
"""

from __future__ import annotations

import json
import os
import socket
import sys
import threading
import time
from typing import Optional, Sequence

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wireless_remote as wr  # noqa: E402

DEFAULT_HOST = "127.0.0.1"
DEFAULT_JOY_PORT = 5570
DEFAULT_TELEMETRY_PORT = 5571

# FSM 遷移マクロ。extern/unitree_rl_mjlab/deploy/robots/g1/config/config.yaml の
# transitions（LT+up.on_pressed など）と 1:1 で対応する。
FSM_MACROS: dict[str, dict] = {
    "fixstand": {"hold": ["L2"], "tap": ["up"], "desc": "Passive -> FixStand (L2 + up)"},
    "velocity": {"hold": ["R2"], "tap": ["A"], "desc": "FixStand -> Velocity (R2 + A)"},
    "mimic": {"hold": ["R1"], "tap": ["A"], "desc": "Velocity -> Mimic_Dance1 (R1 + A)"},
    "passive": {"hold": ["L2"], "tap": ["B"], "desc": "* -> Passive (L2 + B)"},
}


class JoystickState:
    """仮想リモコンの現在値。`payload()` が 40 バイトを返す。

    - 速度指令（スティック）は TTL 付きでラッチする。TTL 切れで中立に戻すので、
      クライアントが落ちてもロボットが歩き続けない。
    - ボタンは `press()` で「押し下げシーケンス」として時間展開する。
      公式 FSM は `.on_pressed`（立ち上がりエッジ）を見るため、
      修飾キー保持 → タップ → 解放 を正しい順序で作る必要がある。
    """

    def __init__(self, default_ttl: float = 1.0) -> None:
        self.default_ttl = default_ttl
        # sim 側の補助フラグ。mjlab_sim.py が参照する（実機では無関係）。
        self.band_enabled = True
        self.paused = False
        self._lx = 0.0
        self._ly = 0.0
        self._rx = 0.0
        self._ry = 0.0
        self._axes_deadline: Optional[float] = None  # None = 無期限ラッチ
        self._seq: list[tuple[float, int]] = []      # [(終了時刻, keys mask), ...]
        self._seq_desc = ""

    # ---------- スティック ----------
    def set_axes(
        self,
        lx: float = 0.0,
        ly: float = 0.0,
        rx: float = 0.0,
        ry: float = 0.0,
        ttl: Optional[float] = None,
        now: Optional[float] = None,
    ) -> None:
        now = time.monotonic() if now is None else now
        self._lx, self._ly, self._rx, self._ry = lx, ly, rx, ry
        ttl = self.default_ttl if ttl is None else ttl
        self._axes_deadline = None if ttl <= 0 else now + ttl

    def set_velocity(
        self,
        vx: float = 0.0,
        vy: float = 0.0,
        wz: float = 0.0,
        ttl: Optional[float] = None,
        now: Optional[float] = None,
    ) -> None:
        """vx/vy/wz を公式 observation の逆写像でスティックに変換して設定する。"""
        self.set_axes(lx=-vy, ly=vx, rx=-wz, ry=0.0, ttl=ttl, now=now)

    def stop(self, now: Optional[float] = None) -> None:
        self.set_axes(0.0, 0.0, 0.0, 0.0, ttl=0.0, now=now)

    # ---------- ボタン ----------
    def press(
        self,
        hold: Sequence[str] = (),
        tap: Sequence[str] = (),
        hold_ms: int = 300,
        tap_ms: int = 200,
        release_ms: int = 120,
        desc: str = "",
        now: Optional[float] = None,
    ) -> float:
        """修飾キー保持 → タップ → 解放 のシーケンスを予約し、総所要秒を返す。

        `hold_ms` は修飾キー（L2/R2 など）の先行保持時間。dds_wrapper 側で
        L2/R2 は Axis 扱い（smooth=0.03, threshold=0.5）なので、1kHz 更新でも
        しきい値を超えるまで数十 ms かかる。既定 300ms は十分なマージン。
        """
        now = time.monotonic() if now is None else now
        hold_mask = wr.keys_to_mask(hold)
        tap_mask = wr.keys_to_mask(tap)
        t = now
        seq: list[tuple[float, int]] = []
        if hold_mask:
            t += hold_ms / 1000.0
            seq.append((t, hold_mask))
        t += tap_ms / 1000.0
        seq.append((t, hold_mask | tap_mask))
        t += release_ms / 1000.0
        seq.append((t, hold_mask))          # タップだけ離す（立ち下がりを明示）
        t += release_ms / 1000.0
        seq.append((t, 0))                  # 全解放
        self._seq = seq
        self._seq_desc = desc or f"hold={list(hold)} tap={list(tap)}"
        return t - now

    def press_fsm(self, target: str, **kw) -> float:
        """`fixstand` / `velocity` / `mimic` / `passive` の FSM 遷移を発行する。"""
        key = target.lower()
        if key not in FSM_MACROS:
            raise KeyError(f"unknown fsm target {target!r} (known: {sorted(FSM_MACROS)})")
        macro = FSM_MACROS[key]
        return self.press(hold=macro["hold"], tap=macro["tap"], desc=macro["desc"], **kw)

    def busy(self, now: Optional[float] = None) -> bool:
        now = time.monotonic() if now is None else now
        return any(deadline > now for deadline, _ in self._seq)

    # ---------- 出力 ----------
    def keys_mask(self, now: Optional[float] = None) -> int:
        now = time.monotonic() if now is None else now
        for deadline, mask in self._seq:
            if now < deadline:
                return mask
        if self._seq:
            self._seq = []
        return 0

    def axes(self, now: Optional[float] = None) -> tuple[float, float, float, float]:
        now = time.monotonic() if now is None else now
        if self._axes_deadline is not None and now >= self._axes_deadline:
            self._lx = self._ly = self._rx = self._ry = 0.0
            self._axes_deadline = None
        return self._lx, self._ly, self._rx, self._ry

    def payload(self, now: Optional[float] = None) -> bytes:
        now = time.monotonic() if now is None else now
        lx, ly, rx, ry = self.axes(now)
        return wr.pack(lx=lx, ly=ly, rx=rx, ry=ry, keys=self.keys_mask(now))

    def describe(self, now: Optional[float] = None) -> dict:
        now = time.monotonic() if now is None else now
        lx, ly, rx, ry = self.axes(now)
        return {
            "vx": ly,
            "vy": -lx,
            "wz": -rx,
            "keys": wr.mask_to_keys(self.keys_mask(now)),
            "seq": self._seq_desc if self.busy(now) else "",
        }


class JoystickServer:
    """UDP で指令を受け、`JoystickState` を更新する（`mjlab_sim.py` が使用）。"""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_JOY_PORT,
        default_ttl: float = 1.0,
        state: Optional[JoystickState] = None,
    ) -> None:
        self.state = state or JoystickState(default_ttl=default_ttl)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.addr = self.sock.getsockname()
        self.last_cmd: dict = {}
        # ★ 最後に指令をくれたクライアントのアドレス。テレメトリ (5571) は
        #   ここへ返す。参加者のプログラムが**別 PC**で動く構成のため、
        #   宛先を 127.0.0.1 に固定すると位置情報が一切届かない。
        self.peer: Optional[tuple] = None
        # ★ tele_hello の送信元 {(ip, port): 最終時刻}。Windows/WSL の防火墙・NAT は
        #   固定 5571 宛の「頼んでいない入站 UDP」を落とすため、クライアントが
        #   テレメトリ socket から自分で開けた口へ返す (UDP 打洞)。
        self.tele_peers: dict = {}
        # sim 側が設定するステータス取得関数（ping 応答に載せる）
        self.status_provider = None
        # sim 固有コマンド（reset など）のハンドラ: fn(cmd, msg) -> dict | None
        self.command_hook = None

    def poll(self, max_msgs: int = 32) -> int:
        """溜まっている datagram を処理する。処理件数を返す（非ブロッキング）。"""
        handled = 0
        for _ in range(max_msgs):
            try:
                data, peer = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break
            # tele_hello は受信専用の登録なので peer (テレメトリの既定返し先) を
            # 奪わせない (status 窓の ping が返し先を奪った罠と同型)。
            if b"tele_hello" not in data:
                self.peer = peer
            reply = self._handle(data, peer)
            handled += 1
            try:
                self.sock.sendto(json.dumps(reply).encode(), peer)
            except OSError:
                pass
        return handled

    def _handle(self, data: bytes, peer: Optional[tuple] = None) -> dict:
        try:
            msg = json.loads(data.decode("utf-8"))
        except Exception as exc:  # noqa: BLE001 - 壊れた datagram は無視して報告
            return {"ok": False, "error": f"bad json: {exc}"}
        if not isinstance(msg, dict):
            return {"ok": False, "error": "payload must be a JSON object"}
        cmd = str(msg.get("cmd", "")).lower()
        if cmd == "tele_hello":
            # テレメトリの返し先登録 (TelemetryReader が送る)。指令ではない。
            if peer is not None:
                self.tele_peers[(peer[0], peer[1])] = time.time()
            return {"ok": True, "tele": True}
        self.last_cmd = msg
        try:
            if cmd == "ping":
                reply = {"ok": True, "pong": True, "state": self.state.describe()}
                if self.status_provider is not None:
                    reply["sim"] = self.status_provider()
                return reply
            if cmd == "vel":
                self.state.set_velocity(
                    float(msg.get("vx", 0.0)),
                    float(msg.get("vy", 0.0)),
                    float(msg.get("wz", 0.0)),
                    ttl=msg.get("ttl"),
                )
                return {"ok": True, "state": self.state.describe()}
            if cmd == "stop":
                self.state.stop()
                return {"ok": True, "state": self.state.describe()}
            if cmd == "frame":
                self.state.set_axes(
                    float(msg.get("lx", 0.0)),
                    float(msg.get("ly", 0.0)),
                    float(msg.get("rx", 0.0)),
                    float(msg.get("ry", 0.0)),
                    ttl=msg.get("ttl"),
                )
                keys = msg.get("keys") or []
                if keys:
                    self.state.press(tap=keys, hold_ms=0,
                                     tap_ms=int(msg.get("tap_ms", 200)))
                return {"ok": True, "state": self.state.describe()}
            if cmd == "press":
                dur = self.state.press(
                    hold=msg.get("hold") or [],
                    tap=msg.get("tap") or [],
                    hold_ms=int(msg.get("hold_ms", 300)),
                    tap_ms=int(msg.get("tap_ms", 200)),
                )
                return {"ok": True, "duration": dur, "state": self.state.describe()}
            if cmd == "fsm":
                dur = self.state.press_fsm(
                    str(msg.get("target", "")),
                    hold_ms=int(msg.get("hold_ms", 300)),
                    tap_ms=int(msg.get("tap_ms", 200)),
                )
                return {"ok": True, "duration": dur, "state": self.state.describe()}
            if cmd == "band":
                # sim の吊り紐 (--drop-band) の ON/OFF。実機では無関係。
                self.state.band_enabled = bool(msg.get("enable", False))
                return {"ok": True, "band": self.state.band_enabled}
            if cmd in ("pause", "resume"):
                # sim の物理ステップを止める/再開する。実機では無関係。
                # 公式 g1_ctrl が接続して Passive に入るまで物理を止めておけば、
                # 起立コマンド前に自壊しない（吊り紐で物理を歪めずに済む）。
                self.state.paused = (cmd == "pause")
                return {"ok": True, "paused": self.state.paused}
            if self.command_hook is not None:
                reply = self.command_hook(cmd, msg)
                if reply is not None:
                    return reply
        except Exception as exc:  # noqa: BLE001 - クライアント起因の失敗を返す
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        return {"ok": False, "error": f"unknown cmd {cmd!r}"}

    def close(self) -> None:
        self.sock.close()


class MjlabJoystick:
    """クライアント側 API。標準ライブラリのみなのでどの環境からでも使える。

        js = MjlabJoystick()
        js.fsm("fixstand"); js.wait(3)
        js.fsm("velocity"); js.wait(2)
        js.drive(vx=0.4, seconds=5)   # 内部で 20Hz ストリーム
        js.stop()
    """

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_JOY_PORT,
        timeout: float = 0.5,
    ) -> None:
        self.target = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)

    # ---------- 低レベル ----------
    def send(self, msg: dict, expect_reply: bool = True) -> Optional[dict]:
        self.sock.sendto(json.dumps(msg).encode(), self.target)
        if not expect_reply:
            return None
        try:
            data, _ = self.sock.recvfrom(4096)
            return json.loads(data.decode("utf-8"))
        except (socket.timeout, OSError, ValueError):
            return None

    def ping(self, retries: int = 1) -> bool:
        for _ in range(max(1, retries)):
            reply = self.send({"cmd": "ping"})
            if reply and reply.get("ok"):
                return True
        return False

    def wait_ready(self, timeout: float = 30.0) -> bool:
        """sim の joystick サーバが立ち上がるまで待つ。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.ping():
                return True
            time.sleep(0.3)
        return False

    # ---------- 高レベル ----------
    def fsm(self, target: str, wait: bool = True, **kw) -> Optional[dict]:
        reply = self.send({"cmd": "fsm", "target": target, **kw})
        if wait and reply and reply.get("duration"):
            time.sleep(float(reply["duration"]) + 0.1)
        return reply

    def velocity(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
                 ttl: Optional[float] = None) -> Optional[dict]:
        msg = {"cmd": "vel", "vx": vx, "vy": vy, "wz": wz}
        if ttl is not None:
            msg["ttl"] = ttl
        return self.send(msg)

    def stop(self) -> Optional[dict]:
        return self.send({"cmd": "stop"})

    def band(self, enable: bool) -> Optional[dict]:
        """sim の吊り紐 (--drop-band) を ON/OFF する（実機では無効）。"""
        return self.send({"cmd": "band", "enable": bool(enable)})

    def pause(self) -> Optional[dict]:
        """sim の物理を止める（実機では無効）。"""
        return self.send({"cmd": "pause"})

    def resume(self) -> Optional[dict]:
        """sim の物理を再開する（実機では無効）。"""
        return self.send({"cmd": "resume"})

    def status(self) -> Optional[dict]:
        reply = self.send({"cmd": "ping"})
        return reply if reply and reply.get("ok") else None

    def rehome(self) -> Optional[dict]:
        """基座の x/y/yaw だけ初期値へ戻す (物理は止めない。起立後の整定流れ対策)。"""
        return self.send({"cmd": "rehome"})

    def reset(self) -> Optional[dict]:
        """sim を初期姿勢（既定姿勢で接地）に戻して一時停止する（実機では無効）。

        転倒後に `reset()` → `startup()` で立て直せるので、
        身振りの安定性スイープなどをプロセス再起動なしで繰り返せる。
        """
        return self.send({"cmd": "reset"})

    def wait_for_ctrl(self, timeout: float = 60.0) -> bool:
        """公式 g1_ctrl が lowcmd を出し始める（= 接続完了）まで待つ。

        sim 側が rt/lowcmd を 1 通でも受け取ったかを ping 応答で見る。
        実機／C++ シムなど sim ステータスを返さない相手の場合は True を返す。
        """
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            st = self.status()
            if st is None:
                time.sleep(0.3)
                continue
            sim = st.get("sim")
            if sim is None:
                return True
            if sim.get("cmd_seen"):
                return True
            time.sleep(0.3)
        return False

    def drive(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
              seconds: float = 1.0, rate_hz: float = 20.0,
              on_tick=None) -> None:
        """指定秒数だけ速度を送り続ける（TTL より短い周期で更新）。"""
        period = 1.0 / max(1.0, rate_hz)
        ttl = max(0.3, period * 5)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.velocity(vx, vy, wz, ttl=ttl)
            if on_tick is not None:
                on_tick()
            time.sleep(period)

    def startup(
        self,
        stand_settle: float = 3.0,
        settle: float = 2.0,
        wait_ctrl: float = 60.0,
        log=print,
    ) -> bool:
        """Passive → FixStand → Velocity を確定的な順序で実行する。

        公式 FixStand は単純な関節 PD 保持でバランス制御を持たないため、
        scene_g1.xml では 1 秒強しか自立できない（公式 gains のまま実測）。
        自立させるのは Velocity 状態の RL ポリシーの役目なので、
        `mjlab_sim.py --start-paused`（既定）と組み合わせて

          1) sim は物理を止めた「既定姿勢で接地した状態」で lowstate を流す
          2) 公式 g1_ctrl が接続し Passive で lowcmd を出し始める
          3) 物理停止のまま L2+up → FixStand、R2+A → Velocity と入れる
          4) 物理を再開 → 最初のステップから RL ポリシーがバランスを取る

        という順序にする。これで「起立指令が届く前に転ぶ」窓が無くなる。
        物理が止まっていない場合（実機 / C++ シム / --no-start-paused）は
        従来どおり FixStand で待ってから Velocity に入る。
        """
        if not self.wait_ready(timeout=wait_ctrl):
            log("[startup] sim の仮想リモコンに到達できません")
            return False
        if not self.wait_for_ctrl(timeout=wait_ctrl):
            log("[startup] 公式 g1_ctrl からの lowcmd を検出できません "
                "(run_deploy.sh は起動していますか？)")
            return False

        st = self.status() or {}
        paused = bool((st.get("sim") or {}).get("paused"))

        reply = self.fsm("fixstand")
        if not reply or not reply.get("ok"):
            log(f"[startup] FixStand 送信失敗: {reply}")
            return False
        log(f"[startup] {FSM_MACROS['fixstand']['desc']}")

        if not paused:
            time.sleep(stand_settle)

        reply = self.fsm("velocity")
        if not reply or not reply.get("ok"):
            log(f"[startup] Velocity 送信失敗: {reply}")
            return False
        log(f"[startup] {FSM_MACROS['velocity']['desc']}")

        if paused:
            self.resume()
            log("[startup] 物理を再開しました（RL ポリシーが初手からバランスを取る）")
        time.sleep(settle)
        return True

    @staticmethod
    def wait(seconds: float) -> None:
        time.sleep(seconds)

    def close(self) -> None:
        self.sock.close()


class TelemetryReader:
    """`mjlab_sim.py` が流す GT テレメトリ (JSON/UDP) の受信側。"""

    HELLO_REFRESH = 20.0   # tele_hello 再送間隔 (NAT 映射の維持)

    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_TELEMETRY_PORT,
                 timeout: float = 1.0, hello_port: int = DEFAULT_JOY_PORT) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # ★ 受信は **自分側の全インタフェース** で待つ。host は「sim がどこか」で
        #   あって「自分のどのアドレスで待つか」ではない。別 PC から使うとき
        #   ここに sim の IP を bind すると自分のアドレスではないので必ず失敗する。
        self.sock.bind(("0.0.0.0", port))
        self._timeout = timeout
        self.sock.settimeout(timeout)
        # ★ Windows/WSL 対応: 固定 5571 宛の「頼んでいない入站 UDP」は防火墙や
        #   WSL2 の NAT に落とされる。そこで **この socket から** サーバへ
        #   tele_hello を送り、サーバはその送信元 (IP, port) へもテレメトリを
        #   返す (UDP 打洞)。自分が開けた流れの返程は防火墙/NAT を通る。
        self._hello_dst = (host, hello_port) if host not in ("", "0.0.0.0") else None
        self._hello_t = 0.0
        # ★ 複数スレッド (goto の制御ループ + 橋の中継 / session 監視) が同じ socket を読む。
        #   排他が無いと、片方の drain (非ブロッキング読み) 中にもう片方が setblocking(True) へ
        #   戻し、50Hz で届き続けるテレメトリを永久に読み続けて固まる (会場 sim の橋で実発)
        self._lock = threading.RLock()
        self._hello()

    def _hello(self) -> None:
        if self._hello_dst is None:
            return
        try:
            self.sock.sendto(json.dumps({"cmd": "tele_hello"}).encode(),
                             self._hello_dst)
        except OSError:
            pass
        self._hello_t = time.monotonic()

    def _refresh_hello(self) -> None:
        if time.monotonic() - self._hello_t > self.HELLO_REFRESH:
            self._hello()

    @staticmethod
    def _parse(data: bytes) -> Optional[dict]:
        # tele_hello への応答 ({"ok": ...}) も同じ socket に届くため、
        # テレメトリ ("pos" を持つ) 以外は読み捨てる。
        try:
            d = json.loads(data.decode("utf-8"))
        except ValueError:
            return None
        return d if isinstance(d, dict) and "pos" in d else None

    def read_nowait(self) -> Optional[dict]:
        """**一切待たずに**、溜まっている最新の 1 件を返す(無ければ None)。

        `read()` は最初の recvfrom が 1 秒のブロッキング待ちになるため、
        50Hz の再生ループから呼ぶと 1 フレームに最大 1 秒かかる
        (実測 344ms/回 → 身振り 6s が 24.5s に伸びた)。"""
        with self._lock:
            self._refresh_hello()
            return self._drain(None)

    def _drain(self, latest: Optional[dict]) -> Optional[dict]:
        """溜まっている datagram を捨てて最新の 1 件にする (呼び出し側が _lock を持つ)。
        読み続ける上限を設け、万一 blocking に戻されても固まらない。"""
        self.sock.setblocking(False)
        try:
            for _ in range(256):
                try:
                    data, _ = self.sock.recvfrom(8192)
                    d = self._parse(data)
                    if d is not None:
                        latest = d
                except (BlockingIOError, OSError):
                    break
        finally:
            self.sock.setblocking(True)
            self.sock.settimeout(self._timeout)
        return latest

    def read(self, drain: bool = True, timeout: Optional[float] = None) -> Optional[dict]:
        """最新のテレメトリを 1 件返す（drain=True で溜まった分を捨てて最新化）。
        timeout はこの 1 回の待ち上限 (None なら生成時の値)。"""
        with self._lock:
            self._refresh_hello()
            latest = None
            if timeout is not None:
                self.sock.settimeout(timeout)
            try:
                while latest is None:   # hello 応答など非テレメトリは読み飛ばす
                    data, _ = self.sock.recvfrom(8192)
                    latest = self._parse(data)
            except (socket.timeout, OSError):
                # 届かないままの timeout → 打洞を張り直す (サーバ再起動からの復帰も兼ねる)
                self._hello()
                return None
            finally:
                if timeout is not None:
                    self.sock.settimeout(self._timeout)
            return self._drain(latest) if drain else latest

    def close(self) -> None:
        self.sock.close()
