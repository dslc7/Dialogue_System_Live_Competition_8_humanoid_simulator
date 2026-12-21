#!/usr/bin/env python3
"""公式 velocity ポリシーを閉ループで動かす移動 API / テストツール。

公式 g1_ctrl の `Velocity` 状態は「速度指令追従」ポリシーなので、位置決めは
こちら側でやる必要がある。gear-sonic 側の nav（src/move）と同じ考え方で、
GT フィードバック（mjlab_sim.py の UDP テレメトリ）を見ながら
速度を出し続け、目標に入ったら止める離散＋閉ループ方式。

前提: 別ターミナルで
    bash scripts/core/run_sim.sh      # 公式 MuJoCo シム
    bash scripts/core/run_deploy.sh     # 公式 g1_ctrl

例:
    python src/mjlab_ctrl/mjlab_move.py state
    python src/mjlab_ctrl/mjlab_move.py startup
    python src/mjlab_ctrl/mjlab_move.py forward --dist 1.0
    python src/mjlab_ctrl/mjlab_move.py turn --deg 90
    python src/mjlab_ctrl/mjlab_move.py demo
"""

from __future__ import annotations

import argparse
import functools
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import joystick_link as jl  # noqa: E402


# ---------------------------------------------------------------- 速度プロファイル
# 5 段階。実測(5区間ルート)は直進速度を上げても総時間がほとんど縮まらず
# (0.35→0.80 で 79s→85s)、支配的なのは区間頭の原地旋回と停止待ちだった。
# そこで各段は「直進速度・旋回速度・停止待ち」をまとめて動かす。
# 既定は L3。従来の既定は L1 相当で明らかに遅かった。
#   段 | vx   wz   停止待ち | 実測(5区間ルート)
#   L1 | 0.35 0.60 0.30/0.60 | 79s / 平均 4.1cm  (従来既定・遅い)
#   L2 | 0.45 0.75 0.25/0.45 |
#   L3 | 0.55 0.90 0.20/0.35 | 既定
#   L4 | 0.70 1.00 0.15/0.25 |
#   L5 | 0.85 1.00 0.10/0.20 | 最速。精度は 10cm 前後まで悪化
# wz は 2026-08-21 に約 2 倍へ引き上げ (利用者要望: 転向が遅い)。上限は
# L6/L7 で実測済みの 2.0 rad/s (turn() のランプ/テーパが立位→歩行の飛びを吸収)。
SPEED_LEVELS = {
    1: {"vx": 0.35, "wz": 1.20, "hold": 0.30, "route_hold": 0.60, "pos_tol": 0.08},
    2: {"vx": 0.45, "wz": 1.50, "hold": 0.25, "route_hold": 0.45, "pos_tol": 0.08},
    3: {"vx": 0.55, "wz": 1.80, "hold": 0.20, "route_hold": 0.35, "pos_tol": 0.09},
    4: {"vx": 0.70, "wz": 2.00, "hold": 0.15, "route_hold": 0.25, "pos_tol": 0.10},
    5: {"vx": 0.85, "wz": 2.00, "hold": 0.10, "route_hold": 0.20, "pos_tol": 0.12},
    6: {"vx": 1.10, "wz": 2.00, "hold": 0.10, "route_hold": 0.20, "pos_tol": 0.12},
    7: {"vx": 0.90, "wz": 2.00, "hold": 0.10, "route_hold": 0.20, "pos_tol": 0.11},
}
DEFAULT_SPEED_LEVEL = 3


def speed_profile(level=None):
    """速度段(1-5)を辞書で返す。level=None なら環境変数 MJLAB_SPEED か既定 L3。"""
    if level is None:
        try:
            level = int(os.environ.get("MJLAB_SPEED", DEFAULT_SPEED_LEVEL))
        except ValueError:
            level = DEFAULT_SPEED_LEVEL
    level = max(1, min(7, int(level)))
    p = dict(SPEED_LEVELS[level])
    p["level"] = level
    return p


# ── 店内什器の回避 ─────────────────────────────────────────────────────────
# 航点間の直線が什器を横切らなくても、追従制御は旋回してから弧を描くので実際の経路は
# 膨らむ(実測: S1→S2 で理想線から 41cm 外れ、入口脇の棚へ 14cm めり込んだ)。
# そこで ①航点間が直進可能かを事前に判定し、塞がるなら迂回点を挿入 ②走行中は
# 什器から離れる横方向の速度を足す、の 2 段構えにする。
# 矩形表は user_avatar と共有する(二重管理を避ける)。
CLEAR_R = 0.45          # m これより近づいたら押し戻す(機体半径 0.32 + 余裕)

# 原地旋回の立ち上がり/終端をなめらかにする定数 (turn() 参照)。
TURN_RAMP_S = 0.15          # 0 → 指令 wz まで掛ける秒数
TURN_TAPER_RAD = 0.28      # 残り角がこれ以下から減速を始める [rad]
TURN_MIN_SCALE = 0.70      # 減速の下限倍率 (下げすぎると |cmd|<0.1 で止まる)
_RECTS_CACHE = None


def obstacles():
    """店内の静的什器(x0,x1,y0,y1)の一覧。user_avatar の表をそのまま使う。"""
    global _RECTS_CACHE
    if _RECTS_CACHE is None:
        try:
            _ua = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "user_avatar")
            if _ua not in sys.path:
                sys.path.insert(0, _ua)
            import user_avatar as _u
            _RECTS_CACHE = list(_u._RECTS)
        except Exception as exc:  # noqa: BLE001
            # ★ 黙って空にしてはいけない。ここが空になると path_clear /
            #   plan_legs / _clearance_field が全部無効になり、goto が
            #   什器へ正面から突っ込むのに **エラーは一切出ない**。
            print(f"[mjlab_move] !! 什器リストを読めません ({exc}) — "
                  f"goto の什器回避が無効になります", file=sys.stderr)
            _RECTS_CACHE = []
    return _RECTS_CACHE


_CYLS_CACHE = None


def keepouts():
    """円形の立入禁止域 (cx, cy, r)。user_avatar の表をそのまま使う。

    床に描いてある赤い円がこれ。矩形 (obstacles) だけだと円の内側まで
    入れてしまうので、回避判定・経路判定・走行中の斥力の全てがこれも見る。
    """
    global _CYLS_CACHE
    if _CYLS_CACHE is None:
        try:
            _ua = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "user_avatar")
            if _ua not in sys.path:
                sys.path.insert(0, _ua)
            import user_avatar as _u
            _CYLS_CACHE = list(_u._CYLS)
        except Exception as exc:  # noqa: BLE001
            print(f"[mjlab_move] !! 立入禁止円を読めません ({exc}) — "
                  f"円形の禁止域が無効になります", file=sys.stderr)
            _CYLS_CACHE = []
    return _CYLS_CACHE


def _clearance(x, y):
    """(x,y) から最も近い什器までの距離と、離れる方向 (dx,dy)。"""
    best = (1e9, 0.0, 0.0)
    for x0, x1, y0, y1 in obstacles():
        cx = min(max(x, x0), x1); cy = min(max(y, y0), y1)
        dx, dy = x - cx, y - cy
        d = math.hypot(dx, dy)
        if d < best[0]:
            if d < 1e-6:                       # 矩形の内側: 最も近い辺へ抜ける
                cand = [(x - x0, -1.0, 0.0), (x1 - x, 1.0, 0.0),
                        (y - y0, 0.0, -1.0), (y1 - y, 0.0, 1.0)]
                _, ux, uy = min(cand)
                best = (0.0, ux, uy)
            else:
                best = (d, dx / d, dy / d)
    for cx, cy, r in keepouts():            # 円形の禁止域 (床の赤い円)
        # r は**床に描いてある最終的な禁止半径**。呼び出し側は clearance >= CLEAR_R
        # で通行可否を見るので、ここで CLEAR_R を引いておかないと二重に広がる
        # (0.70 の円が実効 1.15m になってしまう)。
        dx, dy = x - cx, y - cy
        d = math.hypot(dx, dy) - max(0.0, r - CLEAR_R)
        if d < best[0]:
            n = math.hypot(dx, dy)
            if n < 1e-6:
                best = (d, 1.0, 0.0)            # 中心に居る → 適当な向きへ抜ける
            else:
                best = (d, dx / n, dy / n)
    return best


def _clearance_field(x, y, r=CLEAR_R):
    """CLEAR_R 内の**全**什器からの斥力和と、最近傍距離を返す。

    最近接 1 個だけを見る `_clearance` を回避制御にそのまま使うと、通路
    (両側に什器) で法線が離散的に反転して指令方位がチャタリングし、さらに
    「目標が什器の向こう側」にあると合成ベクトルが目標と逆を向いて原地旋回
    から抜けられなくなる (2026-08-19 の多角解析+ロールアウトで確認。実測は
    什器帯に入った状態で 20 秒以上その場旋回 → timeout, 到達誤差 2.7m)。
    斥力を**和**にすると通路では対向法線が相殺し、接線方向へ自然に抜ける。
    """
    cl = 1e9
    fx = fy = 0.0
    for x0, x1, y0, y1 in obstacles():
        cx = min(max(x, x0), x1); cy = min(max(y, y0), y1)
        dx, dy = x - cx, y - cy
        d = math.hypot(dx, dy)
        if d < cl:
            cl = d
        if d < r:
            if d < 1e-6:                       # 矩形の内側: 最も近い辺へ抜ける
                cand = [(x - x0, -1.0, 0.0), (x1 - x, 1.0, 0.0),
                        (y - y0, 0.0, -1.0), (y1 - y, 0.0, 1.0)]
                _, ux, uy = min(cand)
                w = 1.0
            else:
                ux, uy = dx / d, dy / d
                w = (r - d) / r
            fx += ux * w; fy += uy * w
    for cx, cy, kr in keepouts():               # 円形の禁止域 (床の赤い円)
        dx, dy = x - cx, y - cy
        n = math.hypot(dx, dy)
        d = n - max(0.0, kr - CLEAR_R)          # CLEAR_R の二重加算を避ける
        if d < cl:
            cl = d
        if d < r:
            if n < 1e-6:
                ux, uy, w = 1.0, 0.0, 1.0       # 中心に居る → 適当な向きへ抜ける
            else:
                ux, uy = dx / n, dy / n
                w = 1.0 if d <= 0.0 else (r - d) / r
            fx += ux * w; fy += uy * w
    return cl, fx, fy


def path_clear(p, q, r=CLEAR_R, n=120):
    """線分 p→q が全ての什器から r 以上離れているか。"""
    for i in range(n + 1):
        t = i / n
        x = p[0] + (q[0] - p[0]) * t; y = p[1] + (q[1] - p[1]) * t
        if _clearance(x, y)[0] < r:
            return False
    return True


def plan_legs(waypoints, r=CLEAR_R):
    """航点列を「直進できる区間」に分解し、塞がる区間には迂回点を挿入して返す。

    どの区間が直進可能かはここで一括判定する。塞がる場合は、その区間を跨ぐ
    什器の四隅を r だけ外へ膨らませた点を候補にし、**両端から見通せる**最短の
    1 点を中継地として入れる(それでも駄目なら元の直線のまま返す)。"""
    out = [tuple(waypoints[0])]
    for a, b in zip(waypoints, waypoints[1:]):
        a = tuple(a); b = tuple(b)
        if path_clear(a, b, r):
            out.append(b); continue
        best = None
        for x0, x1, y0, y1 in obstacles():
            for cx, cy in ((x0 - r, y0 - r), (x0 - r, y1 + r), (x1 + r, y0 - r), (x1 + r, y1 + r)):
                if not (path_clear(a, (cx, cy), r) and path_clear((cx, cy), b, r)):
                    continue
                L = math.hypot(cx - a[0], cy - a[1]) + math.hypot(b[0] - cx, b[1] - cy)
                if best is None or L < best[0]:
                    best = (L, (cx, cy))
        if best is not None:
            out.append(best[1])
        out.append(b)
    return out


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _move_entry(fn):
    """移動 API の入口。**最外層のときだけ**前回の stop_move() を破棄する。

    内層 (goto→turn_to→turn / route→goto) や、別スレッドの移動がまだ走って
    いる最中に旗を下ろすと、取り消したはずの移動ループが復活して 2 つの制御
    ループが同じ機体を奪い合い、機体が明後日の方向へ走って転倒する (実測)。
    進行中の移動が 0 本のときだけ旗を下ろす。
    """
    @functools.wraps(fn)
    def _wrap(self, *a, **kw):
        with self._active_lock:
            if self._active == 0:
                self.cancel_ev.clear()
            self._active += 1
        try:
            return fn(self, *a, **kw)
        finally:
            with self._active_lock:
                self._active = max(0, self._active - 1)
    return _wrap


class MjlabMover:
    """仮想リモコン（指令）＋ UDP テレメトリ（観測）で閉ループ移動する。"""

    def __init__(
        self,
        host: str = jl.DEFAULT_HOST,
        joy_port: int = jl.DEFAULT_JOY_PORT,
        tele_port: int = jl.DEFAULT_TELEMETRY_PORT,
        rate_hz: float = 20.0,
        verbose: bool = True,
        speed_level=None,
    ) -> None:
        self.prof = speed_profile(speed_level)
        self.js = jl.MjlabJoystick(host=host, port=joy_port)
        self.tele = jl.TelemetryReader(host=host, port=tele_port)
        self.rate_hz = rate_hz
        self.period = 1.0 / max(1.0, rate_hz)
        self.verbose = verbose
        self._last: dict | None = None
        # 別スレッドからの停止要求 (cancel_move)。goto/route/turn 系の
        # 制御ループが毎周期見て、立っていれば速度 0 で即座に抜ける。
        self.cancel_ev = threading.Event()
        # 進行中の移動ループ数 (最外層の判定用。_move_entry を参照)
        self._active = 0
        self._active_lock = threading.Lock()

    def cancel_move(self) -> None:
        """進行中の移動 (goto/route/forward/turn) を止める。blocking 呼び出しは
        reason='canceled' で戻る。次の移動指令 (route/goto) が旗を自動で下ろす。"""
        self.cancel_ev.set()

    # ---------- 観測 ----------
    def peek(self) -> dict | None:
        """**待たずに**最新のテレメトリを返す(無ければ直前の値)。

        50Hz の再生ループから毎フレーム呼ぶ用。`state()` は届くまで回るので、
        ループに入れると再生が遅くなる(実測: 身振り 8s が 24.5s に伸びた)。"""
        msg = self.tele.read_nowait()
        # read_nowait は 1 回 256 件まで。長い speaker.write の後はそれ以上溜まっているので
        # 空になるまで読む (state() が次の新しい 1 件を受け取れるようにする)
        while msg:
            self._last = msg
            msg = self.tele.read_nowait()
        return self._last

    def peek_fresh(self, timeout: float = 0.2) -> dict | None:
        """溜まった分を捨ててから**次の新着 1 件**を待って返す (無ければ timeout 後に直前の値)。

        長い speaker.write の間に受信バッファが満杯になると以後の datagram は捨てられ、
        peek() では write 前の状態しか得られない。state() は lock を持ったまま recvfrom で
        最長 1 秒塞ぐので、50Hz の再生ループを止めないよう非ブロッキングで短く待つ。"""
        self.peek()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = self.tele.read_nowait()
            if msg:
                self._last = msg
                return msg
            time.sleep(0.005)
        return self._last

    def state(self, timeout: float = 2.0) -> dict | None:
        """**今**のテレメトリを 1 件返す (届くまで最長 timeout 待つ)。"""
        # 呼び出し間隔が空くと受信バッファが満杯になり以後の datagram が落ちる。read() は最古から
        # 返すので、溜まった分を先に捨てないと数十秒前の状態 (session 等) を返してしまう
        self.peek()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            # 捨てた直後は必ず recvfrom で待つので、socket の 1 秒ではなく残り時間で区切る
            msg = self.tele.read(timeout=max(0.05, deadline - time.monotonic()))
            if msg:
                self._last = msg
                return msg
        return self._last

    def pose(self, timeout: float = 2.0) -> tuple[float, float, float] | None:
        st = self.state(timeout)
        if not st:
            return None
        return st["pos"][0], st["pos"][1], st["rpy"][2]

    def wait_ready(self, timeout: float = 60.0) -> bool:
        """sim の仮想リモコンとテレメトリの両方が生きるまで待つ。"""
        if not self.js.wait_ready(timeout=timeout):
            print("[move] 仮想リモコンに到達できません", file=sys.stderr)
            return False
        if self.state(timeout=5.0) is None:
            print("[move] テレメトリを受信できません", file=sys.stderr)
            return False
        return True

    # ---------- FSM ----------
    def startup(self, stand_settle: float = 3.0, settle: float = 2.0) -> bool:
        """Passive → FixStand →（物理再開）→ Velocity。詳細は joystick_link を参照。"""
        return self.js.startup(
            stand_settle=stand_settle,
            settle=settle,
            log=(print if self.verbose else (lambda *a, **k: None)),
        )

    def passive(self) -> None:
        self.js.stop()
        self.js.fsm("passive")

    # ---------- 移動 ----------
    def _run_loop(self, seconds: float, cmd_fn, done_fn=None, label: str = "") -> dict:
        """cmd_fn(state)->(vx,vy,wz) を rate_hz で送り続ける。done_fn で早期終了。"""
        t0 = time.monotonic()
        ttl = max(0.3, self.period * 5)
        last_log = 0.0
        result = {"reason": "timeout", "elapsed": 0.0}
        while True:
            elapsed = time.monotonic() - t0
            if elapsed >= seconds:
                result["reason"] = "timeout"
                break
            if self.cancel_ev.is_set():
                result["reason"] = "canceled"
                break
            st = self.state(timeout=0.3)
            if st is None:
                result["reason"] = "no-telemetry"
                break
            if done_fn is not None and done_fn(st):
                result["reason"] = "reached"
                break
            vx, vy, wz = cmd_fn(st)
            self.js.velocity(vx, vy, wz, ttl=ttl)
            if self.verbose and elapsed - last_log > 1.0:
                last_log = elapsed
                p = st["pos"]
                print(f"[move] {label} t={elapsed:5.1f}s pos=({p[0]:+.3f},{p[1]:+.3f}) "
                      f"yaw={math.degrees(st['rpy'][2]):+7.2f}° "
                      f"cmd=({vx:+.2f},{vy:+.2f},{wz:+.2f})")
            time.sleep(self.period)
        self.js.stop()
        result["elapsed"] = time.monotonic() - t0
        return result

    @_move_entry
    def forward(self, dist: float, vx: float | None = None, tol: float = 0.06,
                timeout: float | None = None, hold: float | None = None) -> dict:
        """現在の進行方向へ dist [m] だけ歩く（後退は vx<0 相当を許可）。"""
        vx = self.prof["vx"] if vx is None else vx
        hold = self.prof["hold"] if hold is None else hold
        st = self.state()
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        x0, y0 = st["pos"][0], st["pos"][1]
        yaw0 = st["rpy"][2]
        target = abs(dist)
        sign = 1.0 if dist >= 0 else -1.0
        speed = abs(vx) * sign
        if timeout is None:
            timeout = max(6.0, target / max(0.05, abs(vx)) * 3.5 + 4.0)

        def progressed(state) -> float:
            dx = state["pos"][0] - x0
            dy = state["pos"][1] - y0
            # 出発時の進行方向への射影（横滑りは距離に数えない）
            return sign * (dx * math.cos(yaw0) + dy * math.sin(yaw0))

        def cmd(state):
            remain = target - progressed(state)
            v = speed if remain > tol else 0.0
            # 直進性の維持: 出発 yaw に対する偏差を軽く補正
            wz = max(-0.4, min(0.4, 1.0 * wrap_pi(yaw0 - state["rpy"][2])))
            return v, 0.0, wz

        res = self._run_loop(timeout, cmd,
                             done_fn=lambda s: progressed(s) >= target - tol,
                             label=f"forward {dist:+.2f}m")
        if hold > 0:
            time.sleep(hold)
        st2 = self.state()
        moved = progressed(st2) if st2 else 0.0
        res.update({
            "ok": abs(moved - target) <= max(tol * 3, 0.25),
            "requested": dist,
            "achieved": sign * moved,
            "error": sign * moved - dist,
            "start": [x0, y0, yaw0],
            "end": [st2["pos"][0], st2["pos"][1], st2["rpy"][2]] if st2 else None,
        })
        if self.verbose:
            print(f"[move] forward 結果: 要求 {dist:+.3f}m / 実測 {res['achieved']:+.3f}m "
                  f"(誤差 {res['error']:+.3f}m, {res['reason']})")
        return res

    @_move_entry
    def turn(self, deg: float, wz: float | None = None, tol_deg: float = 6.0,
             timeout: float | None = None, hold: float | None = None) -> dict:
        """その場で deg [度] 旋回する（左旋回 = 正）。"""
        wz = self.prof["wz"] if wz is None else wz
        hold = self.prof["hold"] if hold is None else hold
        st = self.state()
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        yaw0 = st["rpy"][2]
        target = math.radians(deg)
        tol = math.radians(tol_deg)
        if timeout is None:
            timeout = max(6.0, abs(target) / max(0.1, abs(wz)) * 3.5 + 4.0)
        # 累積角（±π をまたいでも数え続ける）
        acc = {"yaw": yaw0, "sum": 0.0}
        # ★ 原地保持の錨 (2026-08-21): 旋回歩容は平移を伴い 10〜27cm 流れる
        #   (実測)。旋回中、起点へ戻す小さな並進を混ぜて「その場で回る」に近づける。
        ax, ay = st["pos"][0], st["pos"][1]

        def turned(state) -> float:
            y = state["rpy"][2]
            acc["sum"] += wrap_pi(y - acc["yaw"])
            acc["yaw"] = y
            return acc["sum"]

        t_ramp = {"t0": None}

        def cmd(state):
            remain = target - turned(state)
            if abs(remain) <= tol:
                return 0.0, 0.0, 0.0
            # その場旋回でも什器へ寄ることがあるので、離れる横速度を足しておく
            vy_a = 0.0
            cl, ux, uy = _clearance(state["pos"][0], state["pos"][1])
            if cl < CLEAR_R:
                yw = state["rpy"][2]; c, sn = math.cos(yw), math.sin(yw)
                vy_a = (-ux * sn + uy * c) * 0.45 * min(1.0, (CLEAR_R - cl) / CLEAR_R)
            # ★ wz を段付きで出さない。ポリシーの gait_phase 観測は |cmd|<0.1 のとき
            #   [0,0](立位モード)、超えると歩行位相になるので、静止から 1.0rad/s を
            #   いきなり出すと立位→歩行の飛びで転ぶ(実測: 身振り無しの対照でも
            #   -63° 要求に対し実測 +32° と逆回りして転倒)。立ち上がりを鈍らせて
            #   境界をなめらかに跨ぎ、終端は減速して行き過ぎと揺り戻しを防ぐ。
            if t_ramp["t0"] is None:
                t_ramp["t0"] = time.time()
            ramp = min(1.0, (time.time() - t_ramp["t0"]) / TURN_RAMP_S)
            taper = max(TURN_MIN_SCALE, min(1.0, abs(remain) / TURN_TAPER_RAD))
            # 錨点への戻し (機体系へ回転、小さく混ぜる)
            ex, ey = ax - state["pos"][0], ay - state["pos"][1]
            yw = state["rpy"][2]
            c, sn = math.cos(yw), math.sin(yw)
            kvx = max(-0.30, min(0.30, 2.0 * (c * ex + sn * ey)))
            kvy = max(-0.30, min(0.30, 2.0 * (-sn * ex + c * ey)))
            return kvx, kvy + vy_a, math.copysign(abs(wz) * ramp * taper, remain)

        res = self._run_loop(timeout, cmd,
                             done_fn=lambda s: abs(target - acc["sum"]) <= tol,
                             label=f"turn {deg:+.1f}°")
        # ★ 帰位 (2026-08-21 利用者要望「旋回は必ず原地」): 旋回歩容の平移流出が
        #   錨点保持後も 1 割強残る (実測 最大 17cm)。角度到達後、起点から 8cm 超
        #   ずれていれば短く戻す (最大 1.5s)。向きは保ったまま。
        st_r = self.state()
        if st_r is not None and math.hypot(st_r["pos"][0] - ax, st_r["pos"][1] - ay) > 0.08:
            yaw_t = st_r["rpy"][2]

            def cmd_back(state):
                ex, ey = ax - state["pos"][0], ay - state["pos"][1]
                yw = state["rpy"][2]
                c, sn = math.cos(yw), math.sin(yw)
                vx_b = max(-0.35, min(0.35, 2.2 * (c * ex + sn * ey)))
                vy_b = max(-0.35, min(0.35, 2.2 * (-sn * ex + c * ey)))
                wz_b = max(-0.5, min(0.5, 1.4 * wrap_pi(yaw_t - yw)))
                return vx_b, vy_b, wz_b

            self._run_loop(2.0, cmd_back,
                           done_fn=lambda s: math.hypot(s["pos"][0] - ax,
                                                        s["pos"][1] - ay) <= 0.06,
                           label="turn 帰位")
        if hold > 0:
            time.sleep(hold)
        st2 = self.state()
        if st2:
            turned(st2)
        achieved = math.degrees(acc["sum"])
        res.update({
            "ok": abs(achieved - deg) <= max(tol_deg * 2.5, 15.0),
            "requested": deg,
            "achieved": achieved,
            "error": achieved - deg,
        })
        if self.verbose:
            print(f"[move] turn 結果: 要求 {deg:+.1f}° / 実測 {achieved:+.1f}° "
                  f"(誤差 {res['error']:+.1f}°, {res['reason']})")
        return res

    @_move_entry
    def hold_position(self, seconds: float, x: float | None = None,
                      y: float | None = None, yaw_deg: float | None = None,
                      tol: float = 0.04, yaw_tol_deg: float = 5.0,
                      vmax: float = 0.35, wmax: float = 0.5,
                      stop_flag=None) -> dict:
        """その場に留まり続ける（定点保持）。身振り中のドリフト対策。

        公式 velocity ポリシーは上半身を外部に渡すと、腕の動きによる重心移動を
        脚で吸収しようとして数十 cm〜数 m 流れることがある（転びはしない）。
        身振り再生と並行してこれを回すと、目標点に引き戻し続けるので定位置を保てる。

        `stop_flag` に callable を渡すと True を返した時点で終了する。
        """
        st = self.state()
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        tx = st["pos"][0] if x is None else x
        ty = st["pos"][1] if y is None else y
        tyaw = st["rpy"][2] if yaw_deg is None else math.radians(yaw_deg)
        t0 = time.monotonic()
        max_err = 0.0
        ttl = max(0.3, self.period * 5)
        while time.monotonic() - t0 < seconds:
            if stop_flag is not None and stop_flag():
                break
            s = self.state(timeout=0.3)
            if s is None:
                break
            dx, dy = tx - s["pos"][0], ty - s["pos"][1]
            dist = math.hypot(dx, dy)
            max_err = max(max_err, dist)
            yaw_err = wrap_pi(tyaw - s["rpy"][2])
            vx = vy = wz = 0.0
            # ★ ヒステリシス (2026-08-18): 0.15m/s 未満の指令は歩容が空転して
            #   進まないのに足踏みだけ出る。ずれが tol*2 を超えたら実効速度
            #   (≥0.18m/s) で戻し、tol 未満に入ったら完全停止する。
            if dist > tol * 2.0 or (getattr(self, "_hold_engaged", False) and dist > tol):
                self._hold_engaged = True
                c, sn = math.cos(s["rpy"][2]), math.sin(s["rpy"][2])
                bx, by = dx * c + dy * sn, -dx * sn + dy * c
                k = min(vmax, max(0.18, 1.8 * dist)) / max(dist, 1e-6)
                vx, vy = bx * k, by * k
            else:
                self._hold_engaged = False
            if abs(yaw_err) > math.radians(yaw_tol_deg):
                wz = max(-wmax, min(wmax, 1.2 * yaw_err))
            self.js.velocity(vx, vy, wz, ttl=ttl)
            time.sleep(self.period)
        self.js.stop()
        s = self.state(timeout=1.0)
        final = math.hypot(tx - s["pos"][0], ty - s["pos"][1]) if s else float("nan")
        res = {"ok": final <= max(tol * 3, 0.15), "target": [tx, ty],
               "final_err": final, "max_err": max_err,
               "elapsed": time.monotonic() - t0}
        if self.verbose:
            print(f"[move] 定点保持: 最大ずれ {max_err * 100:.1f}cm / "
                  f"終了時 {final * 100:.1f}cm")
        return res

    @_move_entry
    def turn_to(self, yaw_deg: float, **kw) -> dict:
        """絶対方位 yaw_deg [度] を向く。"""
        st = self.state()
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        delta = math.degrees(wrap_pi(math.radians(yaw_deg) - st["rpy"][2]))
        return self.turn(delta, **kw)

    @_move_entry
    def goto(self, x: float, y: float, facing_deg: float | None = None,
             vx: float | None = None, wz: float | None = None,
             pos_tol: float | None = None,
             timeout: float | None = None, hold: float | None = None) -> dict:
        """world 座標 (x, y) [m] へ GT 閉ループで移動する（必要なら最後に向きも合わせる）。

        方位誤差が大きいときは原地旋回、それ以外は前進しながら方位補正する
        純追尾。公式 Velocity ポリシーは歩幅が安定しているので、
        gear-sonic のような歩幅較正は不要で、GT 誤差がそのまま収束する。
        """
        vx = self.prof["vx"] if vx is None else vx
        wz = self.prof["wz"] if wz is None else wz
        pos_tol = self.prof["pos_tol"] if pos_tol is None else pos_tol
        hold = self.prof["hold"] if hold is None else hold
        st = self.state()
        if st is None:
            return {"ok": False, "error": "no telemetry"}
        x0, y0 = st["pos"][0], st["pos"][1]
        dist0 = math.hypot(x - x0, y - y0)
        if timeout is None:
            # 区間頭の原地旋回にかかる時間を必ず足す。これを入れないと
            # 「短い区間 + 大きな向き変え」(例: 最奥での 1m 横移動) で
            # 旋回に予算を食われ、最後の 15cm を詰める前に timeout する
            # (2026-07-27 の 10 停止点ツアーで S5/S6 が 15/16cm で timeout)。
            head_err = abs(wrap_pi(math.atan2(y - y0, x - x0) - st["rpy"][2]))
            turn_s = head_err / max(0.1, abs(wz)) * 2.5
            timeout = max(12.0, dist0 / max(0.05, vx) * 3.5 + turn_s + 10.0)

        def remaining(state) -> float:
            return math.hypot(x - state["pos"][0], y - state["pos"][1])

        # 最終接近域: この半径に入ったら「向き直して前進」をやめ、機体座標の
        # 前後+横移動(vy)で詰める。前進のみ+最低速度 0.15m/s だと必ず行き過ぎ、
        # 行き過ぎると目標が背後(方位誤差 180°)→原地旋回→再び行き過ぎ…の
        # 極限環になり、**目標点の周りを 20-30 回まわる**(実測: 0.6-1.2m の
        # 短区間で経路長が直線の 3.6-4.2 倍、所要 20s、誤差 14-16cm)。
        # 定点保持(hold_position)が横移動で 5cm に収まるのと同じ方式にする。
        FINAL_R = 0.40
        # ★ 最終接近のストール検出 (2026-08-18): 0.15m/s 未満の微小指令はこの
        #   ポリシーの実効推進域を下回り、歩容だけ回って進まない (=到着間際に
        #   「原地足踏み」が数十秒続く実測: vx-0.13 で 19s 粘着)。3s 進捗が
        #   なければその場を到着として確定する (誤差は max(pos_tol*2.5,0.20)
        #   の合格判定内に収まる範囲でのみ発動)。
        _stall = {"t": None, "d": None, "done": False}

        def cmd(state):
            dx, dy = x - state["pos"][0], y - state["pos"][1]
            dist = math.hypot(dx, dy)
            if dist <= pos_tol:
                return 0.0, 0.0, 0.0
            now = time.monotonic()
            if dist < 0.20:
                if _stall["t"] is None or dist < _stall["d"] - 0.02:
                    _stall["t"], _stall["d"] = now, dist
                elif now - _stall["t"] > 3.0:
                    _stall["done"] = True
                    return 0.0, 0.0, 0.0
            else:
                _stall["t"] = None
                _stall["d"] = None
            yaw = state["rpy"][2]
            if dist < FINAL_R:                         # 最終接近: 旋回せず横移動で詰める
                c, sn = math.cos(yaw), math.sin(yaw)
                bx = dx * c + dy * sn
                by = -dx * sn + dy * c
                # 最低 0.25m/s: 低速指令は歩容が空転し「微步」になる (2026-08-19
                # 利用者報告: 短区間で双脚が開かない)。容錯 (pos_tol 0.25) が広いので
                # 強めに寄せてよい。
                k = min(0.40, max(0.25, 2.0 * dist)) / max(dist, 1e-6)
                return bx * k, by * k, 0.0
            # ★ 什器の回避は **進む向きを曲げる** ことで行う。
            #   横速度(vy)で押し戻す実装は効かなかった: 実測で指令が 0.08m/s しか出ず、
            #   前進 0.35m/s に対して無力(棚へ 15cm めり込んだまま)。この歩行方策は
            #   横移動より旋回の追従が速いので、目標方位そのものを外側へ振る方が効く。
            vy_a = 0.0
            tx_, ty_ = dx / max(dist, 1e-6), dy / max(dist, 1e-6)
            cl, fx, fy = _clearance_field(state["pos"][0], state["pos"][1])
            nf = math.hypot(fx, fy)
            if cl < CLEAR_R and nf > 1e-6:
                ux, uy = fx / nf, fy / nf                             # 全什器の斥力和の向き
                push = min(1.0, (CLEAR_R - cl) / CLEAR_R) ** 0.5      # 近いほど急に強く
                # 接線 (什器に沿って滑る) を目標側の回り込む向きで足す。純斥力だけだと
                # 目標が什器の向こう側にあるとき合成が目標の逆を向いて詰む。
                sx, sy = -uy, ux
                if sx * tx_ + sy * ty_ < 0.0:
                    sx, sy = uy, -ux
                mx = tx_ + ux * (1.0 * push) + sx * (1.2 * push)      # 目標項は残したまま加算
                my = ty_ + uy * (1.0 * push) + sy * (1.2 * push)
                proj = mx * tx_ + my * ty_
                if proj < 0.0:                 # ★ 目標の逆を向かせない (詰みの直接原因)
                    mx -= proj * tx_; my -= proj * ty_
                n_ = math.hypot(mx, my)
                if n_ > 1e-6:
                    tx_, ty_ = mx / n_, my / n_
                c, sn = math.cos(yaw), math.sin(yaw)
                vy_a = (-ux * sn + uy * c) * 0.35 * push               # 補助的に横も
            err = wrap_pi(math.atan2(ty_, tx_) - yaw)
            if abs(err) > math.radians(50.0):          # まず向く（横滑りは回避のみ）
                return 0.0, vy_a, math.copysign(min(abs(wz), 0.45 + abs(err) * 0.3), err)
            # 減速勾配 1.2×残距離 / 最低 0.25m/s: 旧 (0.75×, 最低0.15) は短区間で
            # 一度も歩幅が出ず「微步」で這う (2026-08-19)。容錯が広いので強気に歩く。
            v = max(0.25, min(abs(vx), 1.2 * dist))
            # ★ 什器から離れる横速度を足す。航点間の直線が空いていても、追従は
            #   「向いてから弧を描く」ので経路が膨らみ、入口脇の棚へ 14cm めり込んで
            #   いた(実測)。距離が CLEAR_R を切った分だけ横へ押し戻す。
            if cl < CLEAR_R:
                v *= (1.0 - 0.4 * min(1.0, (CLEAR_R - cl) / CLEAR_R))   # 近いほど減速
            # 歩行中の方位補正上限は速度段に追従させる (固定 0.5 だと vx1.1 で
            # 蛇行し実効 0.28m/s まで落ちた実測。L6/wz2.0 では ±1.2 まで許す)
            # 店内の短い区間では大きな歩行中補正が摆振を生む (L6実測: 63s→95s 悪化)。
            # 補正は小さく保ち、方位の大修正は 50° 閾値の原地旋回に任せる。
            wz_walk = 0.6
            return v, vy_a, max(-wz_walk, min(wz_walk, 1.4 * err))

        res = self._run_loop(timeout, cmd,
                             done_fn=lambda s: remaining(s) <= pos_tol or _stall["done"],
                             label=f"goto ({x:+.2f},{y:+.2f})")
        if hold > 0 and res["reason"] != "canceled":   # 停止要求時は即座に返す
            time.sleep(hold)
        st2 = self.state()
        pos_err = remaining(st2) if st2 else float("nan")
        res.update({
            "target": [x, y],
            "reached": [st2["pos"][0], st2["pos"][1]] if st2 else None,
            "pos_err": pos_err,
            "ok": pos_err <= max(pos_tol * 2.5, 0.20),
        })
        if res["reason"] == "canceled":
            res["ok"] = False
            res["canceled"] = True
            return res            # 停止要求時は向き直しもしない
        if facing_deg is not None and st2 is not None:
            # ★ 到着後の再調整は行わない (2026-08-18 利用者判断)。
            #   旧実装は「向き直しの平移流出 → 位置再接近 → 向き直し…」を最大 2 周
            #   回していたが、再接近は実効速度以下の微小指令で足踏みだけ生みがちな上、
            #   誤差もほぼ縮まない (実測 11cm→12cm 程度)。向き直しは 1 回だけ、
            #   流出を抑えるため中速 (wz≤1.2, 実測 ~10cm/90°) で行い、そのまま確定する。
            tr = self.turn_to(facing_deg, wz=2.0, hold=0.2)   # 高速優先 (2026-08-21 ×2 要望)
            if tr.get("reason") == "canceled":
                res["canceled"] = True
                res["ok"] = False
            st3 = self.state()
            res["yaw_err"] = (math.degrees(wrap_pi(math.radians(facing_deg) - st3["rpy"][2]))
                              if st3 else float("nan"))
            res["turn"] = tr
        elif st2 is not None:
            res["yaw_err"] = None
        if self.verbose:
            ye = res.get("yaw_err")
            print(f"[move] goto 結果: 目標({x:+.2f},{y:+.2f}) 到達誤差 {pos_err * 100:.1f}cm"
                  + (f" / 朝向誤差 {ye:+.1f}°" if ye is not None else "")
                  + f" ({res['reason']})")
        return res

    @_move_entry
    def route(self, waypoints, vx=None, wz=None, pos_tol=None, hold=None) -> dict:
        """waypoint 列 [(x, y) or (x, y, facing_deg), ...] を順に走破して精度を集計する。"""
        vx = self.prof["vx"] if vx is None else vx
        wz = self.prof["wz"] if wz is None else wz
        pos_tol = self.prof["pos_tol"] if pos_tol is None else pos_tol
        hold = self.prof["route_hold"] if hold is None else hold
        if self.verbose:
            print(f"[move] 速度段 L{self.prof['level']} "
                  f"(vx={vx} wz={wz} 停止待ち={hold}s)")
        legs = []
        self._in_route = True           # 区間中の goto に停止旗を消させない
        try:
            return self._route_body(waypoints, vx, wz, pos_tol, hold, legs)
        finally:
            self._in_route = False

    def _route_body(self, waypoints, vx, wz, pos_tol, hold, legs) -> dict:
        for i, wp in enumerate(waypoints, 1):
            x, y = float(wp[0]), float(wp[1])
            facing = float(wp[2]) if len(wp) > 2 and wp[2] is not None else None
            if self.verbose:
                print(f"\n[route] W{i}/{len(waypoints)} → ({x:+.2f},{y:+.2f})"
                      + (f" facing {facing:+.0f}°" if facing is not None else ""))
            r = self.goto(x, y, facing_deg=facing, vx=vx, wz=wz,
                          pos_tol=pos_tol, hold=hold)
            r["index"] = i
            legs.append(r)
            if r.get("canceled"):
                if self.verbose:
                    print("[route] 停止要求により残り区間を破棄します")
                break
            st = self.state()
            if st is not None and st["pos"][2] < 0.5:
                r["fallen"] = True
                print("[route] 転倒を検出したため中断します", file=sys.stderr)
                break
        errs = [l["pos_err"] for l in legs if l.get("pos_err") == l.get("pos_err")]
        yerrs = [abs(l["yaw_err"]) for l in legs if l.get("yaw_err") is not None]
        summary = {
            "waypoints": len(waypoints),
            "completed": len(legs),
            "pos_err_mean": sum(errs) / len(errs) if errs else None,
            "pos_err_max": max(errs) if errs else None,
            "yaw_err_mean": sum(yerrs) / len(yerrs) if yerrs else None,
            "yaw_err_max": max(yerrs) if yerrs else None,
            "legs": legs,
            "ok": all(l.get("ok") for l in legs) and len(legs) == len(waypoints),
        }
        if self.verbose:
            print("\n=== route 結果 ===")
            print(f"{'W':<4}{'目標':>16}{'到達':>18}{'位置誤差':>10}{'朝向誤差':>10}")
            for l in legs:
                t = l["target"]
                rp = l.get("reached") or [float('nan')] * 2
                ye = l.get("yaw_err")
                print(f"{l['index']:<4}({t[0]:+.2f},{t[1]:+.2f})   ({rp[0]:+.2f},{rp[1]:+.2f})"
                      f"{l['pos_err'] * 100:>9.1f}cm"
                      + (f"{ye:>9.1f}°" if ye is not None else f"{'-':>10}"))
            if errs:
                print(f"位置誤差: 平均 {summary['pos_err_mean'] * 100:.1f}cm / "
                      f"最大 {summary['pos_err_max'] * 100:.1f}cm")
            if yerrs:
                print(f"朝向誤差: 平均 {summary['yaw_err_mean']:.1f}° / "
                      f"最大 {summary['yaw_err_max']:.1f}°")
        return summary

    def close(self) -> None:
        self.js.close()
        self.tele.close()


# --------------------------- CLI ---------------------------

def cmd_state(mv: MjlabMover, args) -> int:
    st = mv.state(timeout=args.timeout)
    if st is None:
        print("[move] テレメトリなし（mjlab_sim.py は起動していますか？）",
              file=sys.stderr)
        return 1
    print(json.dumps(st, ensure_ascii=False, indent=2))
    return 0


def cmd_startup(mv: MjlabMover, args) -> int:
    if not mv.wait_ready():
        return 1
    return 0 if mv.startup(args.stand_settle, args.settle) else 1


def cmd_forward(mv: MjlabMover, args) -> int:
    if not mv.wait_ready():
        return 1
    res = mv.forward(args.dist, vx=args.vx, tol=args.tol)
    return 0 if res.get("ok") else 2


def cmd_turn(mv: MjlabMover, args) -> int:
    if not mv.wait_ready():
        return 1
    res = mv.turn(args.deg, wz=args.wz, tol_deg=args.tol_deg)
    return 0 if res.get("ok") else 2


def parse_waypoints(tokens: list[str]) -> list[tuple]:
    """"x,y" / "x,y,facing" の並びを waypoint 列にする。"""
    out = []
    for tok in tokens:
        parts = [p for p in tok.replace(";", ",").split(",") if p.strip()]
        if len(parts) < 2:
            raise SystemExit(f"waypoint '{tok}' は x,y[,facing] 形式で指定してください")
        out.append(tuple(float(p) for p in parts[:3]))
    return out


def cmd_goto(mv: MjlabMover, args) -> int:
    if not mv.wait_ready():
        return 1
    if args.startup and not mv.startup():
        return 1
    res = mv.goto(args.x, args.y, facing_deg=args.facing, vx=args.vx,
                  pos_tol=args.tol)
    return 0 if res.get("ok") else 2


def cmd_route(mv: MjlabMover, args) -> int:
    tokens = list(args.waypoints) + list(getattr(args, "wp", []))
    wps = parse_waypoints(tokens) if tokens else [
        (1.0, 0.0, 0.0), (1.0, 1.0, 90.0), (0.0, 1.0, 180.0), (0.0, 0.0, -90.0),
    ]
    if not mv.wait_ready():
        return 1
    if args.startup and not mv.startup():
        return 1
    summary = mv.route(wps, vx=args.vx, pos_tol=args.tol)
    if args.json:
        Path(args.json).write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary.get("ok") else 2


def cmd_demo(mv: MjlabMover, args) -> int:
    """起立 → 前進 → 旋回 → 前進 → 脱力（公式スタックの通し確認）。"""
    if not mv.wait_ready():
        return 1
    p0 = mv.pose()
    print(f"[demo] 初期姿勢: {p0}")
    if not mv.startup(args.stand_settle, args.settle):
        return 1
    results = {
        "stand_pose": mv.pose(),
        "forward1": mv.forward(args.dist, vx=args.vx),
        "turn": mv.turn(args.deg, wz=args.wz),
        "forward2": mv.forward(args.dist2, vx=args.vx),
    }
    st = mv.state()
    if st is not None and st["pos"][2] < 0.4:
        print("[demo] 転倒を検出しました (base z < 0.4)", file=sys.stderr)
        results["fallen"] = True
    mv.passive()
    print("\n=== demo 結果 ===")
    print(json.dumps(results, ensure_ascii=False, indent=2, default=str))
    ok = (results["forward1"].get("ok") and results["turn"].get("ok")
          and results["forward2"].get("ok") and not results.get("fallen"))
    print(f"=== 判定: {'PASS' if ok else 'FAIL'} ===")
    return 0 if ok else 2


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="公式 g1_ctrl (Velocity ポリシー) の閉ループ移動ツール",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--host", default=jl.DEFAULT_HOST)
    ap.add_argument("--joy-port", type=int, default=jl.DEFAULT_JOY_PORT)
    ap.add_argument("--tele-port", type=int, default=jl.DEFAULT_TELEMETRY_PORT)
    ap.add_argument("--rate", type=float, default=20.0, help="指令送信レート [Hz]")
    ap.add_argument("--speed", type=int, default=None, choices=[1, 2, 3, 4, 5],
                    help="速度段 1(遅)〜5(速)。既定 3 / 環境変数 MJLAB_SPEED でも指定可")
    ap.add_argument("--quiet", action="store_true")
    sub = ap.add_subparsers(dest="sub", required=True)

    p = sub.add_parser("state", help="最新のテレメトリを表示")
    p.add_argument("--timeout", type=float, default=2.0)
    p.set_defaults(func=cmd_state)

    p = sub.add_parser("startup", help="FixStand → Velocity")
    p.add_argument("--stand-settle", type=float, default=3.0)
    p.add_argument("--settle", type=float, default=2.0)
    p.set_defaults(func=cmd_startup)

    p = sub.add_parser("forward", help="前進（閉ループ）")
    p.add_argument("--dist", type=float, default=1.0)
    p.add_argument("--vx", type=float, default=0.5)
    p.add_argument("--tol", type=float, default=0.06)
    p.set_defaults(func=cmd_forward)

    p = sub.add_parser("turn", help="旋回（閉ループ）")
    p.add_argument("--deg", type=float, default=90.0)
    p.add_argument("--wz", type=float, default=0.9)
    p.add_argument("--tol-deg", type=float, default=6.0)
    p.set_defaults(func=cmd_turn)

    p = sub.add_parser("goto", help="world 座標へ移動（閉ループ）")
    p.add_argument("--x", type=float, required=True)
    p.add_argument("--y", type=float, required=True)
    p.add_argument("--facing", type=float, default=None, help="到達後の絶対方位 [度]")
    p.add_argument("--vx", type=float, default=0.5)
    p.add_argument("--tol", type=float, default=0.08)
    p.add_argument("--startup", action="store_true", help="先に起立させる")
    p.set_defaults(func=cmd_goto)

    p = sub.add_parser("route", help="waypoint 列を走破して精度を集計")
    p.add_argument("waypoints", nargs="*",
                   help='"x,y" または "x,y,facing" を並べる (既定: 1m 四方の正方形)。'
                        '負値を含む場合は --wp を使うか "--" の後に並べる')
    p.add_argument("--wp", action="append", default=[], dest="wp",
                   help='waypoint を 1 個ずつ指定 (負値でも安全): --wp -0.5,-1.5,180')
    p.add_argument("--vx", type=float, default=0.5)
    p.add_argument("--tol", type=float, default=0.08)
    p.add_argument("--startup", action="store_true", help="先に起立させる")
    p.add_argument("--json", default="", help="結果 JSON の出力先")
    p.set_defaults(func=cmd_route)

    p = sub.add_parser("demo", help="起立→前進→旋回→前進→脱力")
    p.add_argument("--stand-settle", type=float, default=3.0)
    p.add_argument("--settle", type=float, default=2.0)
    p.add_argument("--dist", type=float, default=1.0)
    p.add_argument("--dist2", type=float, default=0.5)
    p.add_argument("--deg", type=float, default=90.0)
    p.add_argument("--vx", type=float, default=0.5)
    p.add_argument("--wz", type=float, default=0.9)
    p.set_defaults(func=cmd_demo)

    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    mv = MjlabMover(host=args.host, joy_port=args.joy_port,
                       tele_port=args.tele_port, rate_hz=args.rate,
                       verbose=not args.quiet, speed_level=args.speed)
    try:
        return args.func(mv, args)
    finally:
        mv.close()


if __name__ == "__main__":
    raise SystemExit(main())
