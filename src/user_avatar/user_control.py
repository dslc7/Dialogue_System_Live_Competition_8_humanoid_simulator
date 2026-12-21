#!/usr/bin/env python3
"""user_control.py — user model (部長) の**専用操控窓**。

MuJoCo ビューア窓のキー入力は、ビューア内蔵ショートカット (W=線框切替など) と
必ず二重に効いてしまう (mujoco.viewer の key_callback は内蔵機能を置換できない)。
そこでキー操作は**この小窓**で行う: キーはここでだけ効き、内蔵機能とは衝突しない。
MuJoCo ビューア窓は「眺める専用」(マウスでカメラ操作) になる。

    .venv/bin/python src/user_avatar/user_control.py

窓にはロボット一人称カメラ (tcp://5555) を表示する (無ければ操作説明のみ)。
キー: ↑/↓ or W/S=前進/後退  ←/→ or A/D=90°転向  Q/E=転頭  Space=180°反転
      1〜4=所作(=手柄A/B/X/Y)  PgUp/PgDn=高さ  Backspace=システムリセット
      Esc or q=この窓だけ終了 (sim は落ちない)
Xbox 手柄は sim 側で常時有効なので、この窓が無くても手柄操作はできる。
"""
import json
import os
import socket
import sys

import cv2
import numpy as np

HOST, PORT = "127.0.0.1", 5572
CAM_PORT = int(os.environ.get("MJLAB_CAM_PORT", 5555))

HELP = [
    "user model (部長) 操控窓  —  この窓にフォーカスして操作",
    "",
    "  ↑/↓ (W/S) : 前進 / 後退 (0.15m, 衝突判定つき)",
    "  ←/→ (A/D) : 左 / 右へ 90° 転向",
    "  Q / E      : 首を左 / 右 (15° 刻み ±75°)",
    "  Space      : 向きを 180° 反転",
    "  1 〜 4     : 所作 (手振り/双手を開く/思案/うなずき) = 手柄 A/B/X/Y",
    "  PgUp/PgDn  : 高さ調整 (デバッグ)",
    "  Backspace  : システムリセット (初期配置へ戻して対話開始)",
    "  Esc / q    : この窓を閉じる (sim は動き続ける)",
    "",
    "Xbox 手柄は sim 側で常時有効 (A/B/X/Y=所作)",
]

# cv2.waitKeyEx → sim の GLFW 互換キーコードへ
KEYMAP = {
    65362: 265, 65364: 264, 65361: 263, 65363: 262,       # ↑ ↓ ← →  (X11)
    2490368: 265, 2621440: 264, 2424832: 263, 2555904: 262,  # (Windows 系)
    65365: 266, 65366: 267,                               # PgUp PgDn
    8: 259, 65288: 259,                                   # Backspace (システムリセット)
    ord("w"): 87, ord("s"): 83, ord("a"): 65, ord("d"): 68,
    ord("W"): 87, ord("S"): 83, ord("A"): 65, ord("D"): 68,
    ord("q"): -2, ord("Q"): ord("Q"), ord("e"): ord("E"), ord("E"): ord("E"),
    32: 32,
}
for _n in range(1, 5):
    KEYMAP[ord(str(_n))] = ord(str(_n))


def main() -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_key(code):
        sock.sendto(json.dumps({"cmd": "key", "code": int(code)}).encode(), (HOST, PORT))

    # 一人称カメラ購読 (無ければ説明パネルのみ)
    sub = None
    try:
        import base64  # noqa: PLC0415
        import msgpack  # noqa: PLC0415
        import zmq  # noqa: PLC0415
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        sub.connect(f"tcp://127.0.0.1:{CAM_PORT}")
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.setsockopt(zmq.RCVTIMEO, 50)
        sub.setsockopt(zmq.CONFLATE, 1)
        _dec = (msgpack, base64)
    except Exception:  # noqa: BLE001
        sub = None

    win = "user model control"
    try:
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    except Exception:  # noqa: BLE001
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    panel = np.full((420, 640, 3), 40, np.uint8)
    for i, line in enumerate(HELP):
        cv2.putText(panel, line, (16, 40 + i * 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, (230, 230, 230), 1, cv2.LINE_AA)
    print("[user_control] 操作窓を開きました (Esc/q で終了)。", flush=True)
    import time as _time
    _n = 0; _t0 = _time.time(); _fps = 0.0
    while True:
        frame = panel
        if sub is not None:
            try:
                msgpack, base64 = _dec
                m = msgpack.unpackb(sub.recv(), raw=False)
                imgs = {}
                for _k, v in m.get("images", {}).items():
                    buf = np.frombuffer(base64.b64decode(v), np.uint8)
                    im = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                    if im is not None:
                        imgs[_k] = im
                if "store_view" in imgs:                     # 店舗全景を主画面に
                    big = cv2.resize(imgs["store_view"], (640, 640))
                    if "ego_view" in imgs:                   # POV を右下の小窓に
                        small = cv2.resize(imgs["ego_view"], (180, 180))
                        big[640-186:640-6, 640-186:640-6] = cv2.copyMakeBorder(
                            small, 0, 0, 0, 0, cv2.BORDER_CONSTANT)
                        cv2.rectangle(big, (640-187, 640-187), (640-5, 640-5), (0, 255, 255), 1)
                        cv2.putText(big, "robot POV", (640-184, 640-172),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1, cv2.LINE_AA)
                    cv2.putText(big, "ARROWS/WASD move  Q/E head  SPACE turn  1-4 gesture",
                                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
                    _n += 1
                    _el = _time.time() - _t0
                    if _el >= 0.5:
                        _fps = _n / _el; _n = 0; _t0 = _time.time()
                    cv2.putText(big, f"{_fps:4.1f} fps", (big.shape[1]-108, 40),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA)
                    frame = big
                elif "ego_view" in imgs:
                    img = cv2.resize(imgs["ego_view"], (512, 512))
                    cv2.putText(img, "robot POV | ARROWS/WASD move  Q/E head  SPACE turn  1-4 gesture",
                                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1, cv2.LINE_AA)
                    frame = img
            except Exception:  # noqa: BLE001
                pass
        cv2.imshow(win, frame)
        k = cv2.waitKeyEx(30)
        if k == -1:
            continue
        if k in (27,) or KEYMAP.get(k) == -2:          # Esc / q
            break
        code = KEYMAP.get(k)
        if code is not None and code > 0:
            send_key(code)
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
