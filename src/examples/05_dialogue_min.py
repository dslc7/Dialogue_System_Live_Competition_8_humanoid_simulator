#!/usr/bin/env python3
"""例5: 対話 → ロボットを動かす、の最小形。

LLM の返答から「行き先」と「身振り」を決めて実行するだけの骨組みです。
テキスト対話の最小結線は src/mjlab_ctrl/dialogue_demo.py が参考になります。
音声入出力や進行の設計は自分で作ってください (競技課題です)。
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from mjlab_ctrl.api import Robot

# 「言われたこと」→「どこへ行って何をするか」の対応。
# ここを LLM の function calling に置き換えると対話システムになります。
INTENT = {
    "奥":   ((7.0, 1.0), "sweep_palm_display"),
    "棚":   ((4.0, 2.0), "this_way_right"),
    "入口": ((0.0, 0.0), "namaste"),
    "中央": ((2.0, 0.0), "arms_open"),
}

r = Robot.attach()
print("行き先を入力 (奥 / 棚 / 入口 / 中央、q で終了)")
while True:
    try:
        line = input("> ").strip()
    except (EOFError, KeyboardInterrupt):
        break
    if line in ("q", "quit"):
        break
    hit = next((v for k, v in INTENT.items() if k in line), None)
    if hit is None:
        print("  分かりません:", ", ".join(INTENT))
        continue
    (x, y), motion = hit
    res = r.goto(x, y)
    if not res["ok"]:                       # ← dict なので ["ok"] で見る
        # 失敗の種類によっては pos_err_max が入らない
        # (例: テレメトリ未受信だと {"ok": False, "error": "no telemetry"})。
        err = res.get("pos_err_max")
        detail = f"誤差 {err*100:.0f}cm" if err is not None else res.get("error", "原因不明")
        print(f"  たどり着けませんでした ({detail})")
    r.play_motion(motion, wait=True)
    print("  完了:", r.position())
