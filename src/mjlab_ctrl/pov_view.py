#!/usr/bin/env python3
"""pov_view.py — ロボット一人称 (ego_view) のライブ小窓。

sim のビューア窓で `P` を押すと開閉する (gear-sonic 時代の P キー再現)。
単体起動も可: .venv/bin/python src/mjlab_ctrl/pov_view.py
閉じる: この窓で Esc / q (sim には影響しない)。
"""
import base64
import os

import cv2
import msgpack
import numpy as np
import zmq

PORT = int(os.environ.get("MJLAB_CAM_PORT", 5555))


def main() -> int:
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB)
    sub.connect(f"tcp://127.0.0.1:{PORT}")
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.setsockopt(zmq.RCVTIMEO, 500)
    sub.setsockopt(zmq.CONFLATE, 1)
    win = "robot POV"
    try:                                   # Qt バックエンドのツールバー/ステータスバーを出さない
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    except Exception:  # noqa: BLE001
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    blank = np.full((512, 512, 3), 30, np.uint8)
    cv2.putText(blank, "waiting for camera stream (tcp:%d)..." % PORT,
                (20, 256), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
    frame = blank
    import time
    _n = 0; _t0 = time.time(); _fps = 0.0
    while True:
        try:
            m = msgpack.unpackb(sub.recv(), raw=False)
            v = m.get("images", {}).get("ego_view")
            if v:
                img = cv2.imdecode(np.frombuffer(base64.b64decode(v), np.uint8),
                                   cv2.IMREAD_COLOR)
                if img is not None:
                    frame = img
                    _n += 1
                    _el = time.time() - _t0
                    if _el >= 0.5:
                        _fps = _n / _el; _n = 0; _t0 = time.time()
        except Exception:  # noqa: BLE001
            pass
        disp = frame.copy()
        _txt = f"{_fps:4.1f} fps"
        cv2.putText(disp, _txt, (disp.shape[1]-118, 24), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.imshow(win, disp)
        k = cv2.waitKey(30) & 0xFF
        if k in (27, ord("q"), ord("p"), ord("P")):   # P = ビューア側の開閉キーと対応
            break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
