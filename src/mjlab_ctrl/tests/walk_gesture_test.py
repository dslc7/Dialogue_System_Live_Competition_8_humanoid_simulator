#!/usr/bin/env python3
"""歩行しながら身振り — v1_armsdk ポリシーの併用能力テスト+録画。

各セグメント: ナビ (mjlab_move の閉ループ歩行) と並行して
play_gesture を **mover=None** (純腕ストリーム) で流す。
station keeper は静止身振り専用のため、歩行中は掛けない。

出力: /tmp/walkgest/{traj.npz, showcase.json} — showcase_render.py がそのまま描画できる形式。
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl"))
import mjlab_move  # noqa: E402

sys.path.insert(0, os.path.join(REPO, "src", "tour"))
import tour_demo as T  # noqa: E402

OUT = "/tmp/walkgest"
os.makedirs(OUT, exist_ok=True)

T.HOLD = False

def main() -> int:
    logp = subprocess.Popen([sys.executable,
                             os.path.join(REPO, "src", "tour", "tencho_diag_log.py"),
                             "--out", f"{OUT}/traj.npz",
                             "--stop-file", f"{OUT}/stop",
                             "--t0-file", f"{OUT}/t0", "--max-sec", "600"])
    time.sleep(2.0)

    mv = mjlab_move.MjlabMover(verbose=False)
    mv.js.reset(); time.sleep(0.8)
    mv.startup(stand_settle=3.0, settle=2.5); time.sleep(1.0)

    recs = []

    def leg(name, desc, gesture, nav_fn):
        """nav_fn を実行しつつ gesture を並行再生し、区間を記録する。"""
        st0 = mv.state(timeout=2.0)
        t0 = time.time()
        gt = None
        if gesture:
            gt = threading.Thread(
                target=T.play_gesture,
                args=(gesture, None),                # mover=None = 純腕ストリーム
                kwargs=dict(entry=0.6, exit_s=0.6), daemon=True)
            time.sleep(0.4)
            gt.start()
        nav_fn()
        if gt is not None:
            gt.join(timeout=15.0)
        t1 = time.time()
        time.sleep(0.6)
        st1 = mv.state(timeout=2.0)
        fell = st1 is None or st1["pos"][2] < 0.5
        d = math.hypot(st1["pos"][0] - st0["pos"][0], st1["pos"][1] - st0["pos"][1]) if st1 else 0
        print(f"[{name}] 移動 {d:.2f}m 高さ {st1['pos'][2]:.2f} {'★転倒' if fell else 'OK'}", flush=True)
        recs.append(dict(name=name, desc=desc, t0=t0, t1=t1,
                         foot_L=0.0, foot_R=0.0, ok=not fell, tries=1))
        time.sleep(1.0)

    # 1) 手を振りながら前進
    leg("walk_wave", "手を振りながら 2m 前進", "wave", lambda: mv.forward(2.0))
    # 2) 「こちらへ」と差し招きながら前進
    leg("walk_beckon", "差し招きながら 1.5m 前進", "beckon", lambda: mv.forward(1.5))
    # 3) 前方を指差しながら前進
    leg("walk_point", "前方を指差しながら 1.5m 前進", "point_forward", lambda: mv.forward(1.5))
    # 4) 旋回しながら案内の手振り
    leg("turn_thisway", "旋回しながら『こちらです』", "this_way_left", lambda: mv.turn_to(180))
    # 5) 戻りながら万歳 (最重量級の頭上動作を歩行と併用)
    leg("walk_banzai", "万歳しながら 2m 前進", "banzai", lambda: mv.forward(2.0))
    # 6) 対照: 静止で挨拶
    leg("stand_bow_like", "静止して手を胸に", "hand_on_chest", lambda: time.sleep(0.5))

    open(f"{OUT}/stop", "w").write("1")
    logp.wait(timeout=15)
    json.dump({"motions": recs}, open(f"{OUT}/showcase.json", "w"), ensure_ascii=False, indent=1)
    ok = sum(1 for r in recs if r["ok"])
    print(f"== {ok}/{len(recs)} セグメント完走 ==", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
