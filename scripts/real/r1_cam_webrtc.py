#!/usr/bin/env python3
"""r1_cam_webrtc.py — R1 頭部カメラを **WebRTC (官方 App と同じ経路)** で受け、ZMQ で配る。

RTSP (rtsp://.161:8551/video) は機体側エンコーダの先読みで ~1-2 s 遅れる。官方 App が使う
WebRTC 経路 (:9991 con_notify → aiortc) は低遅延設定なので、こちらを取りに行く。

    .venv_webrtc/bin/python scripts/real/r1_cam_webrtc.py --aes-key <32hex>     # → tcp://*:5591 (topic b"jpg")
    UNITREE_AES_128_KEY=<32hex> .venv_webrtc/bin/python scripts/real/r1_cam_webrtc.py
    .venv/bin/python scripts/real/r1_monitor.py --cam-zmq tcp://127.0.0.1:5591   # 監視窓側

**AES-128 鍵 (必須)**: R1 は全機 `con_notify` が data2=3 (機体ごとの鍵で RSA 公開鍵を包む) なので、
鍵無しでは握手が始まらない。鍵は Unitree Explore アプリのアカウント (機体を bind した垢) から
1 回だけ取得して保存しておく:

    .venv_webrtc/bin/unitree-fetch-aes-key --email <app account> --password '<pw>' --device-type R1
    (中国で登録した垢なら --region cn を足す)

依存: .venv_webrtc (unitree_webrtc_connect 2.2.0 / aiortc / av / opencv-headless / pyzmq)。
表示専用: 送るのは握手と「映像 ON」の datachannel 要求のみ。
"""
from __future__ import annotations

import argparse
import asyncio
import logging
import os
import sys
import time

import cv2
import zmq

DEFAULT_IP = "192.168.123.161"
PORT = 5591


async def run(a) -> int:
    from unitree_webrtc_connect.webrtc_driver import UnitreeWebRTCConnection
    try:
        from unitree_webrtc_connect.constants import WebRTCConnectionMethod
    except ImportError:
        from unitree_webrtc_connect.webrtc_driver import WebRTCConnectionMethod

    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 4)
    pub.bind(f"tcp://*:{a.port}")

    stats = {"n": 0, "t0": 0.0, "fps": 0.0, "last": 0.0}

    async def on_track(track):
        n, t0 = 0, time.time()
        while True:
            frame = await track.recv()           # 常に最新を取り続ける (溜めない)
            img = frame.to_ndarray(format="bgr24")
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, a.quality])
            if ok:
                pub.send_multipart([b"jpg", jpg.tobytes()], flags=zmq.NOBLOCK)
            n += 1
            stats["n"] += 1
            stats["last"] = time.time()
            if stats["last"] - t0 >= 2.0:
                stats["fps"] = n / (stats["last"] - t0)
                print(f"[webrtc] {img.shape[1]}x{img.shape[0]}  {stats['fps']:4.1f} fps  total {stats['n']}", flush=True)
                n, t0 = 0, stats["last"]

    while True:
        conn = UnitreeWebRTCConnection(WebRTCConnectionMethod.LocalSTA, ip=a.ip,
                                       aes_128_key=a.aes_key, device_type="R1", region=a.region)
        try:
            t = time.time()
            await conn.connect()
            print(f"[webrtc] connected to {a.ip} in {time.time()-t:.1f}s", flush=True)
            conn.video.add_track_callback(on_track)
            conn.video.switchVideoChannel(True)
            while True:
                await asyncio.sleep(1.0)
                if stats["last"] and time.time() - stats["last"] > 5.0:
                    print("[webrtc] no frames for 5 s → reconnect", flush=True)
                    break
        except Exception as e:  # noqa: BLE001
            print(f"[webrtc] {type(e).__name__}: {e}", flush=True)
            if "AesKey" in type(e).__name__:
                return 2
        finally:
            try:
                conn.video.switchVideoChannel(False)
                await conn.disconnect()
            except Exception:  # noqa: BLE001
                pass
        if a.once:
            return 1
        await asyncio.sleep(2.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--aes-key", default=os.environ.get("UNITREE_AES_128_KEY"), help="32 hex chars (or env UNITREE_AES_128_KEY)")
    ap.add_argument("--region", default="global", help="global | cn (account region)")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--quality", type=int, default=85)
    ap.add_argument("--once", action="store_true", help="no reconnect loop")
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO if a.v else logging.WARNING, format="%(asctime)s %(levelname)s %(message)s")
    if not a.aes_key:
        print("[webrtc] AES-128 key not given (--aes-key / UNITREE_AES_128_KEY). R1 needs it — see docstring.", flush=True)
    print(f"[webrtc] → tcp://*:{a.port} (topic b'jpg')", flush=True)
    return asyncio.run(run(a))


if __name__ == "__main__":
    sys.exit(main())
