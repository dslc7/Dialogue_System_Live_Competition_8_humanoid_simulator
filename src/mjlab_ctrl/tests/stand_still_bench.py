#!/usr/bin/env python3
"""stand_still_bench.py — **身振り中に足が動くか**を定量する実験台。

なぜ要るか: 実機の G1 は公式運控で身振りをしても足は動かない。ところが公式
(unitree_rl_mjlab) の velocity ポリシーは足踏みを続けていた(録画実測: 機体が
ほぼ移動していない 298s の間に 191 回の離地・両足合計 22m のすり足)。

原因の仮説: ポリシーの `gait_phase` 観測は **|cmd| < 0.1 のとき [0,0](=静止)**、
それ以外は歩行位相を出す (observations.h)。定点保持 `mjlab_move.hold_position`
は tol=4cm・ゲイン1.8 なので **5.6cm ずれただけで |cmd|=0.1 を超え**、ポリシーが
歩行モードに入る → 足踏み → 行き過ぎ → また補正、という自励振動になっていた。

本ベンチは hold_position のパラメータを変えながら身振りを再生し、
  * 離地回数 (接地フラグの立ち下がり)
  * 足の総移動距離 (すり足量)
  * 機体の正味ドリフト
を測って比較する。sim + g1_ctrl が動いていることが前提。

    PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
    $PY src/mjlab_ctrl/tests/stand_still_bench.py --gestures wave,salute,clap \
        --profiles "cur:0.04:5" "wide:0.15:12" "off:0:0"
"""
from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import zmq

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl"))
import mjlab_move  # noqa: E402

GEST_TOOL = f"{REPO}/src/motion/arm_sdk_gesture.py"
GEST_PY = f"{REPO}/extern/GR00T-WholeBodyControl/.venv_sim/bin/python"


class FootLog:
    """sim の b"xq" (qpos50 + 両足 xyz + 接地フラグ) を購読して足の動きを記録する。"""

    def __init__(self, port=5560):
        self.ctx = zmq.Context.instance()
        self.s = self.ctx.socket(zmq.SUB)
        self.s.connect(f"tcp://127.0.0.1:{port}")
        self.s.setsockopt(zmq.SUBSCRIBE, b"xq")
        self.s.setsockopt(zmq.CONFLATE, 0)
        self.rows = []
        self.on = False
        self._stop = False
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        poller = zmq.Poller(); poller.register(self.s, zmq.POLLIN)
        while not self._stop:
            if not poller.poll(200):
                continue
            m = self.s.recv()
            if not self.on or not m.startswith(b"xq"):
                continue
            a = np.frombuffer(m[2:], np.float32)
            if len(a) < 58:
                continue
            # qpos[0:50] + 両足 xyz[6] + 接地[2]
            self.rows.append((time.time(), float(a[0]), float(a[1]), *[float(v) for v in a[50:58]]))

    def start(self):
        self.rows = []; self.on = True

    def stop(self):
        self.on = False
        return np.asarray(self.rows, float) if self.rows else np.zeros((0, 11))

    def close(self):
        self._stop = True


def metrics(a):
    """(離地回数, 足の正味移動L, 足の正味移動R, 機体の正味ドリフト) を返す。

    ★ 判定は **動作の前後で足の位置がずれたか** を主指標にする。
      離地回数は接地フラグの揺らぎを拾うことがあり、また「脚は振れたが足は
      その場のまま」という許容ケースを不合格にしてしまう。"""
    if len(a) < 5:
        return 0, 0.0, 0.0, 0.0
    bx, by = a[:, 1], a[:, 2]
    L = a[:, 3:5]; R = a[:, 6:8]; cL = a[:, 9]; cR = a[:, 10]
    def lifts(c):
        c = (c > 0.5).astype(int)
        return int(np.sum(np.diff(c) == -1))
    def path(P):
        return float(np.sum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1]))))
    drift = float(math.hypot(bx[-1] - bx[0], by[-1] - by[0]))
    # 正味移動 = 開始 20 サンプルの平均位置 → 終了 20 サンプルの平均位置
    def net(P):
        k = min(20, len(P) // 4)
        return float(math.hypot(P[-k:, 0].mean() - P[:k, 0].mean(),
                                P[-k:, 1].mean() - P[:k, 1].mean()))
    return lifts(cL) + lifts(cR), net(L), net(R), drift


def _tour():
    """tour_demo を副作用なしで読み込み、play_gesture をそのまま借りる。

    本番と**同一の再生経路**(rt/arm_sdk・同じ緩入/返却・同じ前処理)で測らないと
    意味がないので、subprocess の arm_sdk_gesture.py ではなくこちらを使う。"""
    import importlib.util
    argv = sys.argv[:]
    sys.argv = ["tour_demo.py", "/tmp/_bench_content", "/tmp/_bench_out"]
    try:
        spec = importlib.util.spec_from_file_location(
            "_tour_demo_bench", os.path.join(REPO, "src", "tour", "tour_demo.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.argv = argv
    return mod


TOUR = None
VAR = {"speed": 1.0, "amp": 1.0, "entry": None, "exit": None}


def main():
    global TOUR
    ap = argparse.ArgumentParser()
    ap.add_argument("--gestures", default="wave,salute,clap,shrug")
    ap.add_argument("--profiles", nargs="+",
                    default=["cur:0.04:5", "wide:0.15:12", "off:0:0"],
                    help="name:pos_tol_m:yaw_tol_deg  (tol=0 は定点保持そのものを切る)")
    ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--variants", nargs="*", default=[],
                    help="身振り側の緩和策: name:speed:amp:entry:exit:waist(1/0)")
    args = ap.parse_args()

    mover = mjlab_move.MjlabMover()
    st = mover.state(timeout=3.0)
    if st is None:
        print("sim/ctrl のテレメトリが取れません", file=sys.stderr)
        return 1
    if st["pos"][2] < 0.5:
        print("起立していません — mjlab_joystick.py startup を先に", file=sys.stderr)
        return 1

    TOUR = _tour()
    log = FootLog()
    gestures = [g for g in args.gestures.split(",") if g]
    print(f"{'profile':8s} {'gesture':12s} {'離地':>5s} {'足移動L':>8s} {'足移動R':>8s} {'ドリフト':>8s}")
    summary = {}
    global VAR
    combos = args.variants or ["base:1.0:1.0:0.6:0.5:1"]
    for vspec in combos:
      vn, vsp, vam, ven, vex, vwa = vspec.split(":")
      VAR = {"speed": float(vsp), "amp": float(vam),
             "entry": float(ven), "exit": float(vex)}
      TOUR._WAIST_HW = [12] if vwa == "1" else []      # 腰yawを凍結すると足踏みが減るか
      print(f"\n### 緩和策 {vn}: speed={vsp} amp={vam} entry={ven} exit={vex} waist={vwa}", flush=True)
      for prof in args.profiles:
          nm, tol_s, ytol_s = prof.split(":")
          tol = float(tol_s); ytol = float(ytol_s)
          tot = [0, 0.0, 0.0, 0.0]
          for g in gestures:
              time.sleep(args.settle)
              # ★ 転倒検出と復帰。これが無いと、ある動作で倒れた後の測定値が
              #   「床を滑る足」を拾って全部無意味になる(実測でそれに気付いた)。
              st_ = mover.state(timeout=1.0)
              if st_ is not None and st_["pos"][2] < 0.5:
                  print(f"{'':8s} {'(転倒 → 起立し直し)':12s}", flush=True)
                  mover.startup(stand_settle=3.0, settle=2.5)
                  time.sleep(1.5)
              s0 = mover.state(timeout=1.0)
              stop = {"v": False}
              th = None
              if tol > 0:
                  th = threading.Thread(
                      target=mover.hold_position,
                      kwargs=dict(seconds=30.0, x=s0["pos"][0], y=s0["pos"][1],
                                  yaw_deg=math.degrees(s0["rpy"][2]),
                                  tol=tol, yaw_tol_deg=ytol,
                                  stop_flag=lambda: stop["v"]),
                      daemon=True)
                  th.start()
              else:
                  mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
              log.start()
              TOUR.HOLD = False            # 保持はこのベンチ側で条件を変えて回す
              if g == "_none":
                  time.sleep(8.0)        # 対照: 身振りを一切出さずに立っているだけ
              else:
                  TOUR.play_gesture(g, mover, amp=VAR["amp"], speed=VAR["speed"],
                                    entry=VAR["entry"], exit_s=VAR["exit"])
              a = log.stop()
              stop["v"] = True
              if th is not None:
                  th.join(timeout=3.0)
              mover.js.velocity(0.0, 0.0, 0.0, ttl=1.0)
              st2_ = mover.state(timeout=1.0)
              fell = st2_ is not None and st2_["pos"][2] < 0.5
              n, pl, pr, dr = metrics(a)
              dur = (a[-1, 0] - a[0, 0]) if len(a) > 2 else 1.0
              tot[0] += n; tot[1] += pl; tot[2] += pr; tot[3] += dr
              print(f"{nm:8s} {g:26s} {n:5d} ({n/max(dur,0.1):4.1f}/s) "
                    f"{pl*100:5.1f}cm {pr*100:5.1f}cm {dr*100:5.1f}cm {dur:4.1f}s"
                    f"{'  ★転倒' if fell else ''}", flush=True)
          summary[f"{vn}/{nm}"] = tot
          print(f"{nm:8s} {'= 合計':12s} {tot[0]:5d} {tot[1]:7.2f}m {tot[2]:7.2f}m {tot[3]:7.2f}m\n", flush=True)
    log.close()
    print("== まとめ (離地回数が少ないほど実機に近い) ==")
    for nm, t in summary.items():
        print(f"  {nm:8s} 離地 {t[0]:3d} / すり足 {t[1] + t[2]:5.2f}m / ドリフト {t[3]:.2f}m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
