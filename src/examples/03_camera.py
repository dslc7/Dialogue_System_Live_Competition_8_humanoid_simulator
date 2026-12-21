#!/usr/bin/env python3
"""例3: ロボットの一人称カメラで部長を探し、見つけたら向き直る。

**部長の位置は API では取れません** (`UserModel.pose()` は競技では使えない)。
見つける手段はこのカメラだけです。

ここでの見分け方 (実測値):
  * 部長の胴と脚は**明るい青** (HSV の V≈220)。
  * 背景の空も青いが**暗い** (V≈139) → V の下限 170 で切れる。
  * 床の青い円も明るい青だが**平たい** (縦横比 0.5) → 縦横比 1.5 以上で切れる。
  * 画角は 75° (視線から ±37°)。それより外の部長は写らないので、
    **見つからないときは回頭して探す**必要がある。
判定方法は自由です。これは一番素朴な例にすぎません。
"""
import os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import cv2, numpy as np
from mjlab_ctrl.api import Robot
from user_avatar.api import UserModel

FOV_DEG = 75.0                    # カメラ画角 (シーンの fovy=75、画像は正方形)
KERNEL = np.ones((5, 5), np.uint8)

def find_guest(img):
    """部長らしき塊を探す。見つかれば (面積, 中心x, 中心y, 幅, 高さ)、無ければ None。"""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (90, 60, 170), (130, 255, 255))   # 明るい青だけ = 空を除外
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)     # ごま塩ノイズを除去
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 300:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if h / max(w, 1) < 1.5:        # 平たい = 床の青い円 → 部長ではない
            continue
        if best is None or area > best[0]:
            best = (area, x + w / 2, y + h / 2, w, h)
    return best

def bearing(hit, img):
    """部長が視線から何度ずれているか。**+ が左** で yaw_deg と同符号なので、
    r.mv.turn_to(r.position()["yaw_deg"] + bearing(...)) でそのまま向き直せる。"""
    return (0.5 - hit[1] / img.shape[1]) * FOV_DEG

def look(cam, tries=3):
    """最新の 1 枚を見る (CONFLATE なので next() は常に最新)。

    数フレーム試すのは、機体が揺れた瞬間に取り逃すことがあるため。
    配信が 3 秒来ないと camera() は**終了する**ので next() の既定値で受ける
    (受けないと未捕捉 StopIteration でプログラムが落ちる)。"""
    img = None
    for _ in range(tries):
        img = next(cam, None)
        if img is None:
            print("一人称カメラの配信が来ていません "
                  "(run_sim.sh が動いているか、MJLAB_CAM=0 になっていないか確認)")
            sys.exit(1)
        hit = find_guest(img)
        if hit:
            return img, hit
    return img, None

r = Robot.attach()
cam = UserModel.camera()           # BGR ndarray 512x512 が流れてくる

# ── 見つかるまで回頭して探す ────────────────────────────────────────────
STEP = 30                          # 画角 75° なので 30° ずつなら見落とさない
hit = None
for i in range(360 // STEP + 1):
    img, hit = look(cam)
    if hit:
        print(f"[{i}] 発見 — 視線から {bearing(hit, img):+.1f}°")
        break
    print(f"[{i}] 見当たらない — {STEP}° 回頭して探す")
    r.mv.turn(STEP)
    time.sleep(0.4)                # 描画が追いつくのを待つ

if not hit:
    print("一周しても見つかりませんでした")
    sys.exit(0)

# ── 正面に来るまで向き直る ──────────────────────────────────────────────
for _ in range(4):
    img, hit = look(cam)
    if not hit:
        print("見失いました")
        break
    off = bearing(hit, img)
    if abs(off) < 8:
        area, cx, cy, w, h = hit
        print(f"正面に捉えました (視線から {off:+.1f}°, 大きさ {w}x{h}px)")
        break
    print(f"  {off:+.1f}° ずれ → 向き直る")
    r.mv.turn_to(r.position()["yaw_deg"] + off)
    time.sleep(0.4)
