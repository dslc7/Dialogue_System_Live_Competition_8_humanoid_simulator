#!/usr/bin/env python3
"""例2: 店内を巡回して、各地点で身振りをする。

移動と身振りは**同時に走らせない**こと (仮想リモコンを奪い合う)。
"""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from mjlab_ctrl.api import Robot

# 床の青い円が移動先。x=店の長手 0..7 / y=左右 -2..2
# ※ ここは **API の使い方を見せるための適当な 3 点** です。
#    どこをどの順に回るかは競技課題そのものなので、自分で決めてください。
ROUTE = [
    (3.0,  0.0, "arms_open",     "地点A"),
    (2.0,  1.0, "namaste",       "地点B"),
    (4.0, -2.0, "hand_on_chest", "地点C"),
]

r = Robot.attach()
for x, y, motion, name in ROUTE:
    res = r.goto(x, y)
    p = r.position()
    # res["pos_err_max"] は**経路全体の最大**誤差 (什器を迂回すると中継点の分も
    # 入る) なので、目的地そのものの誤差は実位置から測る。
    err = math.hypot(p["x"] - x, p["y"] - y)
    print(f"{name:12s} ({x:+.0f},{y:+.0f}) → 実位置 ({p['x']:+.2f},{p['y']:+.2f}) "
          f"誤差 {err*100:3.0f}cm  ok={res['ok']}")
    r.play_motion(motion, wait=True)      # 到着してから身振り (同時にしない)
print("巡回おわり")
