#!/usr/bin/env python3
"""g1_cam_stream.py — 機体の USB カメラ (Logicool C920) を ZMQ で流す。

sim の一人称カメラと**同じ見た目の仕様**に合わせる:
  中央を正方形に切り出して 512x512 / JPEG q80 / 15fps
配るのは生 JPEG (topic b"jpg")。sim と同じ msgpack 形式への包装は
運営 PC の real_bridge.py が行う (機体に msgpack を入れないため)。

    python3 ~/g1_onboard/g1_cam_stream.py          # tcp://*:5591
"""
import os
import time

import cv2
import zmq

PORT = 5591
SIZE = 512
FPS = 30.0   # 上限 (実効は Jetson の encode 速度次第)

def _open_cam():
    """/dev/video* を走査して映るものを返す (無ければ None)。番号は挿抜で変わる。"""
    import glob
    for dev in sorted(glob.glob("/dev/video*")):
        idx = int(dev.replace("/dev/video", ""))
        c = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if c.isOpened():
            # ★設定は**最初の read の前**に。read してから FOURCC を替えると
            #   フォーマットは MJPG になっても帧間隔が YUYV 交渉時の 10fps の
            #   まま残る (実測でハマった)。MJPG 直通 = Jetson CPU ほぼゼロ。
            c.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)   # ★自動露出へ必ず戻す (V4L2 の
            #   手動設定はプロセスを跨いで残る — 過曝白画面事故 2026-08-31)
            # ★対焦も必ず戻す (V4L2 の focus_absolute はプロセスを跨いで残る → 全面ボケの真因 2026-09-03)
            #   REAL_CAM_FOCUS=<0..255> を与えると手動定焦 (0=無限遠寄り)。未指定なら自動対焦。
            _f = os.environ.get("REAL_CAM_FOCUS")
            if _f:
                c.set(cv2.CAP_PROP_AUTOFOCUS, 0)
                c.set(cv2.CAP_PROP_FOCUS, float(_f))
            else:
                c.set(cv2.CAP_PROP_AUTOFOCUS, 1)
            c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            c.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            c.set(cv2.CAP_PROP_FPS, 30)
            c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            c.set(cv2.CAP_PROP_CONVERT_RGB, 0)
            okf, _f = c.read()
            if okf:
                print(f"[cam] {dev} を使用 (MJPG 直通)", flush=True)
                return c
        c.release()
    return None


def main():
    # ★ カメラが無くても**終了しない**: 3 秒ごとに再走査し、挿抜されたら
    #   数秒で自動復帰する (2026-08-28 会場で挿抜→番号変化→死亡の教訓)。
    cap = _open_cam()
    warned = False
    while cap is None:
        if not warned:
            print("[cam] カメラが見つかりません — USB を挿し直せば自動で復帰します", flush=True)
            warned = True
        time.sleep(3.0)
        cap = _open_cam()
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 4)
    pub.bind(f"tcp://*:{PORT}")
    print(f"[cam] C920 → tcp://*:{PORT} (topic b'jpg', {SIZE}x{SIZE} {FPS:.0f}fps)", flush=True)
    period = 1.0 / FPS
    nxt = 0.0
    n = 0
    bad = 0
    while True:
        ok, frm = cap.read()
        if not ok:
            bad += 1
            if bad >= 30:                       # ~3 秒読めない = 抜かれた
                print("[cam] 読取不能 — 再走査します (挿し直し OK)", flush=True)
                cap.release()
                cap = _open_cam()
                while cap is None:
                    time.sleep(3.0)
                    cap = _open_cam()
                bad = 0
            time.sleep(0.1)
            continue
        bad = 0
        now = time.monotonic()
        if now < nxt:
            continue
        nxt = max(nxt + period, now - period)
        # ★高清フル 1280x720。CONVERT_RGB=0 ならカメラの MJPG をそのまま送る
        #   (frm は 1 次元バッファ)。だめな環境では従来どおり再エンコード。
        raw = frm.tobytes()
        if raw[:2] == b"\xff\xd8":                     # JPEG マジック = 直通
            pub.send(b"jpg" + raw)
        else:
            ok2, buf = cv2.imencode(".jpg", frm, [int(cv2.IMWRITE_JPEG_QUALITY), 65])
            if not ok2:
                continue
            pub.send(b"jpg" + buf.tobytes())
        n += 1
        if n == 1:
            print("[cam] 1 枚目を配信", flush=True)

if __name__ == "__main__":
    raise SystemExit(main())
