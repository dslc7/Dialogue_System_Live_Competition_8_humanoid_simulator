#!/usr/bin/env python3
"""g1_move_test — **旧版 (gear-sonic) 移動 API の互換層**。

旧版のプログラムを **書き換えずに** 新スタック (unitree_rl_mjlab) で動かすための
薄いアダプタです。旧版と同じ名前・同じ引数で呼べて、内部では新しい
`api.Robot` (仮想リモコン = 公式 wireless_remote 経路) へ転送します。

    # 旧版のまま。1 文字も変えずに動きます
    sock = zmq.Context().socket(zmq.PUB); sock.connect("tcp://127.0.0.1:5556")
    walker = g1_move_test.WalkerController(sock)      # sock は無視されます
    walker.start_planner()
    grid = g1_move_test.build_grid()
    nav  = g1_move_test.GridNavigator(walker, grid, 0, 0)
    nav.goto(0, 3)                                    # → 実際にロボットが歩きます

## 座標の写像

旧版の格子は **xi = 左右 (-1..1) / yi = 店の奥行き (0..6)**、
新版の座標は **x = 店の奥行き (0..7) / y = 左右 (-2..2)** [m] なので、
軸を入れ替えて対応させます:

    旧 (xi, yi)  →  新 (x, y) = (yi, xi)

旧 20 セルのうち 17 セルはこの写像で新間取りの歩ける場所に落ちます。
残り 3 セルは新間取りでは什器の中になるため、最寄りの歩ける点へ寄せます
(`_REDIRECT` 参照)。**寄せた場合は必ずログに出ます。**

## 完全互換ではない点

* `facing_deg` は軸交換に伴い `90 - deg` へ近似写像します (真後ろ/真横の
  関係は保たれますが、旧間取りの「入口向き」と新間取りのそれは一致しません)。
* `send_planner()` など SONIC 固有の低レベル API は **使えません**
  (呼ぶと明示的に例外を投げます)。`goto` / `walk_*` / `turn_*` を使ってください。
* 歩数系 (`walk_forward(n)`) は旧版の実測歩幅 0.17m/歩 で距離に換算します。

**この互換層は移行を楽にするための一時的なものです。**新しく書くコードは
`src/mjlab_ctrl/api.py` の `Robot` を直接使ってください (MIGRATION.md)。
"""
from __future__ import annotations

import math
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "src", "mjlab_ctrl"))

# ---- 旧版と同じ名前の定数 (参賽者コードが参照している場合がある) ----
METERS_PER_STEP = 0.35   # 旧版と同値 (walk_forward(n) の距離が変わらないように)
GRID_STEP_M = 1.00
TURN_STEP_DEG = 15.0

#: 旧格子を軸交換した先が新間取りで塞がっている場合の寄せ先 (新 world 座標)
_REDIRECT = {
    (0.0, -1.0): (0.0, 0.0),    # 旧(-1,0): 新間取りでは玄関の上 → 入口前へ
    (1.0, -1.0): (1.0, 0.0),    # 旧(-1,1): 同上 → 通路へ
    (5.0, 0.0): (4.0, 0.0),     # 旧(0,5) : 丸テーブルの中心 → その手前へ
}

_ROBOT = None
_BANNER = False


def _robot():
    """新版 Robot への遅延接続 (import しただけでは sim を要求しない)。"""
    global _ROBOT, _BANNER
    if _ROBOT is None:
        if not _BANNER:
            _BANNER = True
            print("[compat] 旧版 (gear-sonic) の移動 API 互換層で動作しています。\n"
                  "         指令は新スタック (公式 wireless_remote) へ転送されます。\n"
                  "         座標は 旧(xi,yi) → 新(x,y)=(yi,xi) で写像します。\n"
                  "         新規開発は src/mjlab_ctrl/api.py の Robot を直接使ってください "
                  "(MIGRATION.md)。", flush=True)
        from api import Robot  # noqa: PLC0415
        _ROBOT = Robot.attach()
    return _ROBOT


def cell_to_world(xi, yi):
    """旧格子 (xi, yi) → 新 world 座標 (x, y) [m]。塞がっていれば寄せる。"""
    x, y = float(yi), float(xi)
    if (x, y) in _REDIRECT:
        nx, ny = _REDIRECT[(x, y)]
        print(f"[compat] 旧({xi},{yi}) の位置は新間取りでは什器の中です "
              f"→ 最寄りの ({nx:+.0f},{ny:+.0f}) へ寄せます", flush=True)
        return nx, ny
    return x, y


def world_to_cell(x, y):
    """新 world 座標 → 旧格子 (四捨五入)。位置報告を旧形式で返すため。"""
    return int(round(y)), int(round(x))


def _facing_old_to_new(deg):
    """旧 world 角度 → 新 world 角度 (軸交換に伴う近似写像)。"""
    return None if deg is None else (90.0 - float(deg))


# ---- 旧版と同じ形の関数 -------------------------------------------------
def build_grid() -> dict:
    """旧版の 20 セル表 {(xi,yi): (world_x, world_y)} を返す (旧座標のまま)。"""
    return {(xi, yi): (float(xi), float(yi))
            for xi in (-1, 0, 1) for yi in range(7)}


def nearest_grid(grid: dict, x: float, y: float):
    best, bd = None, 1e9
    for cell, (cx, cy) in grid.items():
        d = math.hypot(cx - x, cy - y)
        if d < bd:
            best, bd = cell, d
    return best


def _unsupported(name):
    raise NotImplementedError(
        f"{name}() は SONIC 固有の低レベル API のため互換層では使えません。\n"
        "  goto / walk_forward / walk_backward / turn_left / turn_right / stop は使えます。\n"
        "  それ以外は src/mjlab_ctrl/api.py の Robot へ移行してください (MIGRATION.md)。")


class WalkerController:
    """旧 WalkerController の互換。`sock` は受け取るだけで使いません。"""

    def __init__(self, sock=None):
        self._sock = sock
        self._facing_angle = 0.0

    # -- 旧コードが最初に呼ぶもの (新版では不要なので no-op) --
    def start_planner(self):
        _robot()
        return True

    def send_command(self, start=True, stop=False, planner=True):
        _robot()
        return True

    def settle_facing(self, settle_s=0.0):
        return True

    def micro_align(self):
        return True

    # -- 実際に動くもの --
    def walk_forward(self, steps: int = 1) -> bool:
        r = _robot()
        r.mv.forward(steps * METERS_PER_STEP)
        return True

    def walk_backward(self, steps: int = 1) -> bool:
        r = _robot()
        r.mv.forward(-steps * METERS_PER_STEP)
        return True

    def turn_left(self, steps: int = 1) -> bool:
        r = _robot()
        r.mv.turn(steps * TURN_STEP_DEG)
        return True

    def turn_right(self, steps: int = 1) -> bool:
        r = _robot()
        r.mv.turn(-steps * TURN_STEP_DEG)
        return True

    def stop(self):
        r = _robot()
        r.stop_move()
        return True

    # -- SONIC 固有 (使えない) --
    def send_planner(self, *a, **kw):
        _unsupported("send_planner")

    def run_action(self, *a, **kw):
        _unsupported("run_action")


class GridNavigator:
    """旧 GridNavigator の互換。格子指定の goto を新 world 座標へ転送する。"""

    def __init__(self, walker=None, grid=None, start_xi: int = 0, start_yi: int = 0):
        self._walker = walker if walker is not None else WalkerController()
        self._grid = grid if grid is not None else build_grid()
        self._xi, self._yi = int(start_xi), int(start_yi)

    @property
    def cell(self) -> tuple:
        return (self._xi, self._yi)

    @property
    def world_pos(self) -> tuple:
        """旧形式 (xi*1m, yi*1m) で返す (旧コードの表示が壊れないように)。"""
        return (float(self._xi), float(self._yi))

    def goto(self, xi: int, yi: int, facing_deg=None, dry_run: bool = False) -> bool:
        if (xi, yi) not in self._grid:
            print(f"[compat] ({xi},{yi}) は旧グリッド外です", flush=True)
            return False
        if dry_run:
            return True
        x, y = cell_to_world(xi, yi)
        r = _robot()
        res = r.goto(x, y, facing=_facing_old_to_new(facing_deg))
        ok = bool(res.get("ok"))
        p = r.position()
        self._xi, self._yi = world_to_cell(p["x"], p["y"])
        print(f"[compat] 旧goto({xi},{yi}) → 新goto({x:+.0f},{y:+.0f}) "
              f"到達={ok} 実位置=({p['x']:+.2f},{p['y']:+.2f})", flush=True)
        return ok

    def face_direction(self, target_deg: float) -> bool:
        r = _robot()
        r.mv.turn_to(_facing_old_to_new(target_deg))
        return True

    def reset_to(self, xi: int, yi: int):
        self._xi, self._yi = int(xi), int(yi)


def bfs_path(grid: dict, start: tuple, end: tuple):
    """4 近傍 BFS。旧版どおり**通過セルを全部**返す。

    旧コードは `len(path)-1` を 1m 区間数として ETA・進捗ナレーションに使うため、
    ここを `[始点, 終点]` で済ませると常に「1 区間」になって静かに壊れる。
    格子は新レイアウト (x 0..7, y -2..2) の walkable セルで作られる。
    """
    if start not in grid or end not in grid:
        return None
    if start == end:
        return [start]
    from collections import deque
    prev = {start: None}
    q = deque([start])
    while q:
        cur = q.popleft()
        if cur == end:
            path = []
            while cur is not None:
                path.append(cur)
                cur = prev[cur]
            return path[::-1]
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (cur[0] + dx, cur[1] + dy)
            if nb in grid and nb not in prev:
                prev[nb] = cur
                q.append(nb)
    return None


def group_path(path: list) -> list:
    """連続する同方向のステップをまとめる → [((dx,dy), 歩数), ...]

    旧版と**同じ形**で返す (`for (dx, dy), cnt in group_path(p):` が動く)。
    """
    if not path or len(path) < 2:
        return []
    segs = []
    cd = (path[1][0] - path[0][0], path[1][1] - path[0][1])
    cnt = 1
    for i in range(2, len(path)):
        d = (path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        if d == cd:
            cnt += 1
        else:
            segs.append((cd, cnt))
            cd, cnt = d, 1
    segs.append((cd, cnt))
    return segs


def plan_minimal_turns(grid: dict, start: tuple, end: tuple):
    """旧版どおり区間リスト [((dx,dy), 歩数), ...] を返す (経路が無ければ None)。"""
    path = bfs_path(grid, start, end)
    return group_path(path) if path else None


def check_connectivity(grid: dict, start: tuple):
    if start not in grid:
        return set()
    from collections import deque
    seen, q = {start}, deque([start])
    while q:
        cur = q.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (cur[0] + dx, cur[1] + dy)
            if nb in grid and nb not in seen:
                seen.add(nb)
                q.append(nb)
    return seen
