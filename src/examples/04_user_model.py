#!/usr/bin/env python3
"""例4: 自分のプログラムをテストするために部長を動かす。

本番では部長は主催者が操作します。これは**開発中のテスト用**です。
"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from mjlab_ctrl.api import Robot
from user_avatar.api import UserModel

r = Robot.attach()
u = UserModel.attach()

u.move_to(4.0, 1.0)                 # 部長を奥棚のあたりへ (什器と robot は自動で避ける)
time.sleep(5.0)
u.gesture("wave")                   # wave / open / think / agree

rp = r.position()
u.look_at(rp["x"], rp["y"])         # ロボットの方を見る (固定点なので動いたら呼び直す)
print("部長を配置しました。ここから自分のロボットプログラムを試します")

r.goto(3.0, 1.0)                    # 部長の近くへ寄ってみる
r.play_motion("hand_on_chest", wait=True)
print("完了:", r.position())
