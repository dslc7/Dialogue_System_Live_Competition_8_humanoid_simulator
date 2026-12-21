#!/usr/bin/env python3
"""例1: いちばん短い — 接続して、歩いて、手を振る。

    bash scripts/core/run_sim.sh        # 端末1
    bash scripts/core/run_deploy.sh     # 端末2
    .venv/bin/python src/examples/01_hello_robot.py

**必ずリポジトリの `.venv/bin/python` で実行してください。** conda や別の venv が
activate されていても、このフルパスなら影響を受けません (ただの `python` だと
そちらが使われて unitree_sdk2py が見つからず落ちます)。
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from mjlab_ctrl.api import Robot

r = Robot.attach()                       # 接続 + 起立 (数秒かかる。起動時に 1 回だけ)
print("現在地:", r.position())           # {'x': .., 'y': .., 'yaw_deg': ..}

res = r.goto(3.0, 0.0)                   # world 座標 [m] へ。到着まで待つ
print("到着:", res["ok"], f"誤差 {res['pos_err_max']*100:.0f}cm")

r.play_motion("wave", wait=True)         # 手を振る (終わるまで待つ)
print("完了:", r.position())
