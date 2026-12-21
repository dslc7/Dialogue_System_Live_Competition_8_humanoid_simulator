#!/usr/bin/env python3
"""stereo_view.py — USB 双眼 (side-by-side) カメラの実時間ビューア。

このPCに挿さっている Sunplus USB Camera (1bcf:0b15) は左右のレンズを
1枚の横長フレームに連結して出す方式:
    3840x1080 = 1920x1080 が 2枚   /  2560x720 = 1280x720 が 2枚
つまり左半分=左眼、右半分=右眼。ここでは掴んだフレームをそのまま、
または半分に割って表示する。

使い方:
    python3 src/camera/stereo_view.py                  # 自動検出 + 2560x720 窓表示
    python3 src/camera/stereo_view.py -r 3840x1080     # 高解像度
    python3 src/camera/stereo_view.py -d 0             # 内蔵ウェブカメラ (単眼)
    python3 src/camera/stereo_view.py --web            # 窓の代わりにブラウザ配信 :8099

窓のキー操作:
    q / ESC  終了      s  静止画を保存 (results/camera/)
    b        両眼      l  左眼のみ      r  右眼のみ      a  左右差分 (視差の確認)
    f        fps表示の切替
"""
import argparse
import os
import sys
import threading
import time

import cv2
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SHOT_DIR = os.path.join(REPO, "results", "camera")
V4L_DIR = "/sys/class/video4linux"


def list_cameras():
    """/dev/video* を走査して [(index, 名前)] を返す。物理カメラ1台につき
    複数ノードが出る (capture / metadata) ので、実際に掴めるものだけ残す。"""
    found = []
    for name in sorted(os.listdir(V4L_DIR), key=lambda n: int(n.replace("video", ""))):
        idx = int(name.replace("video", ""))
        try:
            with open(os.path.join(V4L_DIR, name, "name")) as f:
                label = f.read().strip()
        except OSError:
            continue
        found.append((idx, label))
    return found


def pick_stereo_device():
    """双眼カメラらしいノードを選ぶ。内蔵ウェブカメラ以外の最小 index。"""
    for idx, label in list_cameras():
        if "Integrated" in label:            # 内蔵ウェブカメラは単眼なので除外
            continue
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        ok = cap.isOpened() and cap.read()[0]
        cap.release()
        if ok:
            return idx, label
    return None, None


def open_camera(dev, width, height):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"/dev/video{dev} を開けませんでした (他のプロセスが掴んでいる?)")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # YUYV だと帯域が足りず激遅
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    # BUFFERSIZE は触らない (既定=4)。1 にすると採集と MJPEG デコードが直列化して
    # 33ms+5ms ではなく 62ms/枚 になり 30fps が 15fps に落ちる (実測)。
    # 遅延は Grabber 側で「最新の1枚だけ残す」ことで抑える。
    got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if got != (width, height):
        print(f"[warn] {width}x{height} は通らず {got[0]}x{got[1]} になりました")
    return cap, got


class Grabber:
    """採集専用スレッド。常に読み続けて「最新の1枚」だけ保持する。

    こうする理由: 表示ループから直接 read() すると、描画やキー処理の間に
    ドライバのキューへ古いフレームが溜まり、見た目が遅れる。かといって
    BUFFERSIZE=1 にすると採集とデコードが直列化して fps が半減する (実測 15fps)。
    採集を別スレッドに逃がせば、fps は 30 のまま、表示は常に最新を掴める。
    """

    def __init__(self, cap):
        self.cap = cap
        self.lock = threading.Lock()
        self.frame = None
        self.seq = 0                      # 何枚目か。表示側は変化を見て新着を判定する
        self.fps = 0.0                    # 採集スレッド側の実効 fps
        self.alive = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        last, miss = time.time(), 0
        while self.alive:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                miss += 1
                if miss > 60:
                    print("[err] フレームが 60 回続けて取れません。ケーブルを確認してください")
                    self.alive = False
                    return
                time.sleep(0.005)
                continue
            miss = 0
            now = time.time()
            self.fps = 0.9 * self.fps + 0.1 / max(now - last, 1e-6)
            last = now
            with self.lock:
                self.frame = frame        # 古いものは捨てる = 常に最新だけ
                self.seq += 1

    def latest(self, after=-1):
        """seq が after より新しければ (seq, frame) を返す。無ければ (after, None)。"""
        with self.lock:
            if self.frame is None or self.seq == after:
                return after, None
            return self.seq, self.frame

    def stop(self):
        self.alive = False
        self.thread.join(timeout=1.0)


def split(frame):
    """横長フレームを左右に割る。単眼 (横 < 縦の2倍) なら分割しない。"""
    h, w = frame.shape[:2]
    if w < 2 * h:
        return frame, None
    return frame[:, : w // 2], frame[:, w // 2:]


def compose(frame, mode):
    left, right = split(frame)
    if right is None:
        return frame
    if mode == "left":
        return left
    if mode == "right":
        return right
    if mode == "anaglyph":                                          # 左右差分 = 視差の可視化
        return cv2.absdiff(left, right)
    view = frame.copy()
    cv2.line(view, (view.shape[1] // 2, 0), (view.shape[1] // 2, view.shape[0]), (0, 255, 255), 2)
    return view


def annotate(img, fps, label, show_fps, cam_fps=None):
    """fps は右上に焼く (この repo の描画物の約束)。左上は状態表示。"""
    cv2.putText(img, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
    cv2.putText(img, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 128), 2)
    if show_fps:
        text = f"{fps:5.1f} fps" if cam_fps is None else f"{fps:5.1f} fps (cam {cam_fps:.1f})"
        (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 2)
        x = img.shape[1] - tw - 14
        cv2.putText(img, text, (x, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5)
        cv2.putText(img, text, (x, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    return img


def fit(img, max_w):
    if img.shape[1] <= max_w:
        return img
    s = max_w / img.shape[1]
    return cv2.resize(img, (max_w, int(img.shape[0] * s)), interpolation=cv2.INTER_AREA)


def save_shot(frame, tag):
    os.makedirs(SHOT_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = os.path.join(SHOT_DIR, f"{tag}_{stamp}.jpg")
    cv2.imwrite(path, frame)
    left, right = split(frame)
    if right is not None:
        cv2.imwrite(path.replace(".jpg", "_L.jpg"), left)
        cv2.imwrite(path.replace(".jpg", "_R.jpg"), right)
    print(f"[shot] {path}")


def run_window(cap, dev, size, max_w):
    mode, show_fps, fps = "both", True, 0.0
    win = "G1 stereo camera"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, min(size[0], max_w), int(size[1] * min(size[0], max_w) / size[0]))
    grab = Grabber(cap)
    seq, frame, last = -1, None, time.time()
    while grab.alive:
        seq, fresh = grab.latest(seq)
        if fresh is None:                                           # まだ次が来ていない
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
            continue
        frame = fresh
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - last, 1e-6)               # 指数移動平均で数字を落ち着かせる
        last = now

        view = fit(compose(frame, mode), max_w)
        label = f"/dev/video{dev}  {size[0]}x{size[1]}  [{mode}]  q:quit s:shot b/l/r/a f"
        cv2.imshow(win, annotate(view, fps, label, show_fps, grab.fps))

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("s"):
            save_shot(frame, f"video{dev}")
        elif key == ord("b"):
            mode = "both"
        elif key == ord("l"):
            mode = "left"
        elif key == ord("r"):
            mode = "right"
        elif key == ord("a"):
            mode = "anaglyph"
        elif key == ord("f"):
            show_fps = not show_fps
        if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:    # ×ボタンで閉じられた
            break
    grab.stop()
    cv2.destroyAllWindows()


def run_web(cap, dev, size, port, max_w):
    """窓が出せない環境 (ssh 等) 用: ブラウザに MJPEG で流す。"""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    grab = Grabber(cap)                 # 採集は1本。複数タブが read() を奪い合わない

    PAGE = f"""<!doctype html><meta charset=utf-8><title>G1 stereo camera</title>
<style>body{{margin:0;background:#111;color:#eee;font:14px system-ui}}
img{{width:100%;max-width:{max_w}px;display:block;margin:0 auto}}
p{{text-align:center;padding:8px}}</style>
<p>/dev/video{dev} &nbsp; {size[0]}x{size[1]} &nbsp; 左半分=左眼 / 右半分=右眼</p>
<img src="/stream">"""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path != "/stream":
                body = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            fps, last, seq = 0.0, time.time(), -1
            try:
                while grab.alive:
                    seq, frame = grab.latest(seq)
                    if frame is None:
                        time.sleep(0.002)
                        continue
                    now = time.time()
                    fps = 0.9 * fps + 0.1 / max(now - last, 1e-6)
                    last = now
                    view = annotate(fit(compose(frame, "both"), max_w), fps,
                                    f"/dev/video{dev} {size[0]}x{size[1]}", True, grab.fps)
                    ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 80])
                    if not ok:
                        continue
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: %d\r\n\r\n" % len(jpg))
                    self.wfile.write(jpg.tobytes())
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print(f"[web] http://localhost:{port}/  (Ctrl-C で終了)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        grab.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--device", type=int, default=None, help="/dev/videoN の N (既定=自動検出)")
    ap.add_argument("-r", "--res", default="2560x720", help="取得解像度 WxH (既定 2560x720)")
    ap.add_argument("--max-width", type=int, default=1600, help="表示時の最大幅 px")
    ap.add_argument("--web", action="store_true", help="窓ではなくブラウザに配信")
    ap.add_argument("--port", type=int, default=8099, help="--web のポート")
    ap.add_argument("--list", action="store_true", help="カメラ一覧を出して終了")
    args = ap.parse_args()

    if args.list:
        for idx, label in list_cameras():
            print(f"/dev/video{idx}\t{label}")
        return

    dev = args.device
    if dev is None:
        dev, label = pick_stereo_device()
        if dev is None:
            raise SystemExit("双眼カメラが見つかりません (--list で確認、-d で明示指定)")
        print(f"[auto] /dev/video{dev} = {label}")

    w, h = (int(v) for v in args.res.lower().split("x"))
    cap, size = open_camera(dev, w, h)
    try:
        if args.web or not os.environ.get("DISPLAY"):
            if not args.web:
                print("[info] DISPLAY が無いのでブラウザ配信に切替えます")
            run_web(cap, dev, size, args.port, args.max_width)
        else:
            run_window(cap, dev, size, args.max_width)
    finally:
        cap.release()


if __name__ == "__main__":
    main()
