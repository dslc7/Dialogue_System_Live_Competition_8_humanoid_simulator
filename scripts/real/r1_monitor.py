#!/usr/bin/env python3
"""r1_monitor.py — Unitree R1 実機の **検収用ライブ監視窓** (関節 + カメラ)。

G1 の status_view / g1_joint_monitor と同じ流儀の cv2 1 窓。**表示専用**で、
機体へは一切コマンドを送らない (DDS は subscribe のみ / RTSP は受信のみ)。

    .venv/bin/python scripts/real/r1_monitor.py                 # 窓を開く
    .venv/bin/python scripts/real/r1_monitor.py --snapshot x.png  # 5 秒観測して 1 枚保存し終了
    .venv/bin/python scripts/real/r1_monitor.py --log logs/r1_monitor/temps.csv  # 1 秒毎に温度 CSV

  左上: 頭部カメラ (rtsp://192.168.123.161:8551/video, H264 1280x720 15fps) の実時間映像
        RTSP は機体側で ~1-2 s 遅れる → 低遅延にしたい時は r1_cam_webrtc.py (官方 WebRTC 経路) を
        起動して --cam-zmq tcp://127.0.0.1:5591 で受ける
  左下: IMU (rpy/gyro/温度) / 電池 (SOC・電圧・電流・セル・サイクル・SOH) / 主板 / 通信レート
  右  : 26 関節タイル — 角度 q / 速度 dq / 推定トルク / 温度 T0,T1 / 使能 mode / 故障 motorstate
        (緑 <45℃, 白 <65℃, 黄 <78℃, 赤 ≥78℃ / 灰=未使能 / 赤枠=故障ビット)

R1 の rt/lowstate (unitree_hg LowState_, 35 スロット) の実機配置 (2026-09-25 実測 +
extern/unitree_rl_mjlab/deploy/robots/r1/config/config.yaml の並びと一致):
    0-11 脚 (L: hip_p/r/y, knee, ankle_p/r → R 同順)   12 腰 roll   13 腰 yaw
    15-19 左腕 (sh_p/r/y, elbow, wrist_roll)   22-26 右腕 (同順)   29-30 頭部 2 軸
    14, 20-21, 27-28, 31-34 は空きスロット (G1 の waist_pitch / wrist_p,y の位置)

キー: q / Esc 終了, s スクリーンショット (logs/r1_monitor/), c カメラ静止画保存
"""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, "..", ".."))

RTSP_DEFAULT = "rtsp://192.168.123.161:8551/video"
WARN_TEMP, TRIP_TEMP = 65, 78     # g1_joint_monitor と同じ閾値 (電機自己保護 ~90℃ の手前)

# (slot, 表示名)。並びは腿→腰→腕→頭。名前は G1 監視と揃える。
GROUPS = [
    ("L LEG",  [(0, "L_hip_p"), (1, "L_hip_r"), (2, "L_hip_y"), (3, "L_knee"), (4, "L_ank_p"), (5, "L_ank_r")]),
    ("R LEG",  [(6, "R_hip_p"), (7, "R_hip_r"), (8, "R_hip_y"), (9, "R_knee"), (10, "R_ank_p"), (11, "R_ank_r")]),
    ("WAIST / HEAD", [(12, "W_roll"), (13, "W_yaw"), (29, "Head_a"), (30, "Head_b")]),
    ("L ARM",  [(15, "L_sh_p"), (16, "L_sh_r"), (17, "L_sh_y"), (18, "L_elbow"), (19, "L_wr_r")]),
    ("R ARM",  [(22, "R_sh_p"), (23, "R_sh_r"), (24, "R_sh_y"), (25, "R_elbow"), (26, "R_wr_r")]),
]
SLOTS = [s for _, g in GROUPS for s, _ in g]          # 26 個
NAME = {s: n for _, g in GROUPS for s, n in g}

# 色 (BGR)
C_BG, C_PANEL, C_TILE = (24, 24, 24), (36, 36, 36), (48, 48, 48)
C_TXT, C_DIM, C_HDR = (230, 230, 230), (150, 150, 150), (255, 200, 90)
C_OK, C_WARM, C_HOT, C_OFF, C_ERR = (90, 220, 90), (60, 210, 255), (60, 60, 255), (110, 110, 110), (0, 0, 255)


def detect_iface() -> str:
    """192.168.123.x を持つ NIC 名 (無ければ enp132s0)。"""
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True, timeout=3).stdout
        for line in out.splitlines():
            if " 192.168.123." in line:
                return line.split()[1]
    except Exception:  # noqa: BLE001
        pass
    return "enp132s0"


def temp_color(t: int, on: bool) -> tuple:
    if not on:
        return C_OFF
    if t >= TRIP_TEMP:
        return C_HOT
    if t >= WARN_TEMP:
        return C_WARM
    if t >= 45:
        return C_TXT
    return C_OK


class Feeds:
    """DDS (subscribe のみ) とカメラの最新値。"""

    def __init__(self, iface: str, rtsp: str | None, cam_zmq: str | None = None):
        self.lock = threading.Lock()
        self.cam_zmq = cam_zmq
        self.low = None
        self.bms = None
        self.mb = None
        self.low_t = deque(maxlen=400)        # 受信時刻 → レート
        self.low_last = 0.0
        self.peak = {s: 0 for s in SLOTS}      # 起動後の最高温度
        self.hist = {s: deque(maxlen=120) for s in SLOTS}   # (t, temp) 直近 ~60 s
        self.frame = None
        self.frame_t = 0.0
        self.cam_fps = 0.0
        self.cam_size = (0, 0)
        self.cam_state = "connecting" if (rtsp or cam_zmq) else "disabled"
        self.cam_frames = 0
        self.rtsp = cam_zmq or rtsp
        self._start_dds(iface)
        if cam_zmq:
            threading.Thread(target=self._zmq_loop, daemon=True).start()
        elif rtsp:
            threading.Thread(target=self._cam_loop, daemon=True).start()

    # ---- DDS ----
    def _start_dds(self, iface: str) -> None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_, LowState_, MainBoardState_
        ChannelFactoryInitialize(0, iface)
        self._subs = []
        for topic, typ, cb in (("rt/lowstate", LowState_, self._on_low),
                               ("rt/lf/bmsstate", BmsState_, self._on_bms),
                               ("rt/lf/mainboardstate", MainBoardState_, self._on_mb)):
            s = ChannelSubscriber(topic, typ)
            s.Init(cb, 10)
            self._subs.append(s)

    def _on_low(self, m) -> None:
        now = time.time()
        with self.lock:
            self.low = m
            self.low_last = now
            self.low_t.append(now)
            if len(self.low_t) % 50 == 0:      # 温度履歴は 50 msg に 1 回で十分
                for s in SLOTS:
                    t = int(max(m.motor_state[s].temperature))
                    self.peak[s] = max(self.peak[s], t)
                    h = self.hist[s]
                    if not h or now - h[-1][0] >= 0.5:
                        h.append((now, t))

    def _on_bms(self, m) -> None:
        with self.lock:
            self.bms = m

    def _on_mb(self, m) -> None:
        with self.lock:
            self.mb = m

    def low_rate(self) -> float:
        with self.lock:
            if len(self.low_t) < 2:
                return 0.0
            span = self.low_t[-1] - self.low_t[0]
            return (len(self.low_t) - 1) / span if span > 0 else 0.0

    # ---- camera (ZMQ SUB b"jpg" from r1_cam_webrtc.py = 官方 WebRTC 経路, 低遅延) ----
    def _zmq_loop(self) -> None:
        import zmq
        sub = zmq.Context().socket(zmq.SUB)
        sub.setsockopt(zmq.RCVHWM, 2)
        sub.setsockopt(zmq.CONFLATE, 0)
        sub.setsockopt(zmq.SUBSCRIBE, b"jpg")
        sub.connect(self.cam_zmq)
        n, t0 = 0, time.time()
        while True:
            if sub.poll(1000) == 0:
                self.cam_state = "waiting for r1_cam_webrtc.py"
                continue
            _, buf = sub.recv_multipart()
            while sub.poll(0):                       # 溜まっていたら最新だけ残す
                _, buf = sub.recv_multipart()
            frm = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)
            if frm is None:
                continue
            self.cam_state = "live (webrtc)"
            n += 1
            self.cam_frames += 1
            now = time.time()
            if now - t0 >= 1.0:
                self.cam_fps = n / (now - t0)
                n, t0 = 0, now
            with self.lock:
                self.frame = frm
                self.frame_t = now
                self.cam_size = (frm.shape[1], frm.shape[0])

    # ---- camera (RTSP → OpenCV/FFMPEG, TCP) ----
    def _cam_loop(self) -> None:
        # 低遅延側の設定 (2026-09-25 実測: 受信側の積み残しは無く 1 フレーム遅れ。残りの ~1 s は
        # 機体側エンコーダ/RTSP サーバ由来で PC からは詰められない)。環境変数で上書き可。
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS",
                              "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;0|reorder_queue_size;0|probesize;32|analyzeduration;0")
        while True:
            cap = cv2.VideoCapture(self.rtsp, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                self.cam_state = "no stream (retry)"
                cap.release()
                time.sleep(2.0)
                continue
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.cam_state = "live"
            n, t0, bad = 0, time.time(), 0
            while True:
                ok, frm = cap.read()
                if not ok:
                    bad += 1
                    if bad > 30:
                        break
                    time.sleep(0.02)
                    continue
                bad = 0
                n += 1
                self.cam_frames += 1
                now = time.time()
                if now - t0 >= 1.0:
                    self.cam_fps = n / (now - t0)
                    n, t0 = 0, now
                with self.lock:
                    self.frame = frm
                    self.frame_t = now
                    self.cam_size = (frm.shape[1], frm.shape[0])
            cap.release()
            self.cam_state = "lost (reconnect)"
            time.sleep(1.0)


# ---------------- 描画 ----------------
FONT = cv2.FONT_HERSHEY_SIMPLEX


def txt(img, s, xy, scale=0.5, color=C_TXT, thick=1):
    cv2.putText(img, s, (int(xy[0]), int(xy[1])), FONT, scale, color, thick, cv2.LINE_AA)


def draw(feeds: Feeds, W=1900, H=1000) -> np.ndarray:
    img = np.full((H, W, 3), C_BG, np.uint8)
    with feeds.lock:
        low, bms, mb = feeds.low, feeds.bms, feeds.mb
        frame, frame_t = feeds.frame, feeds.frame_t
        peak = dict(feeds.peak)
        hist = {s: list(h) for s, h in feeds.hist.items()}
        low_last = feeds.low_last
    now = time.time()

    # ---- カメラ (左上 960x540) ----
    cx, cy, cw, ch = 10, 10, 960, 540
    cv2.rectangle(img, (cx, cy), (cx + cw, cy + ch), C_PANEL, -1)
    if frame is not None:
        img[cy:cy + ch, cx:cx + cw] = cv2.resize(frame, (cw, ch), interpolation=cv2.INTER_AREA)
        age = now - frame_t
        st = f"CAM {feeds.cam_size[0]}x{feeds.cam_size[1]}  {feeds.cam_fps:4.1f} fps  age {age*1000:4.0f} ms"
        col = C_OK if age < 1.0 else C_HOT
    else:
        st = f"CAM {feeds.cam_state}: {feeds.rtsp}"
        col = C_DIM
        txt(img, "no video", (cx + cw // 2 - 60, cy + ch // 2), 0.9, C_DIM, 2)
    cv2.rectangle(img, (cx, cy), (cx + 620, cy + 24), (0, 0, 0), -1)
    txt(img, st, (cx + 6, cy + 17), 0.55, col, 1)
    txt(img, time.strftime("%H:%M:%S"), (cx + cw - 90, cy + 17), 0.55, C_TXT, 1)

    # ---- 状態パネル (左下) ----
    px, py, pw, ph = 10, 560, 960, 430
    cv2.rectangle(img, (px, py), (px + pw, py + ph), C_PANEL, -1)
    y = py + 26
    txt(img, "UNITREE R1  live monitor  (read-only: DDS subscribe + RTSP)", (px + 10, y), 0.6, C_HDR, 2)
    y += 30
    rate = feeds.low_rate()
    stale = (now - low_last) if low_last else None
    if low is None:
        txt(img, "rt/lowstate: waiting ...", (px + 10, y), 0.55, C_HOT, 1)
        y += 26
    else:
        col = C_OK if stale is not None and stale < 0.5 else C_HOT
        txt(img, f"rt/lowstate {rate:6.0f} Hz   last {stale*1000:5.0f} ms ago   mode_machine={low.mode_machine}  mode_pr={low.mode_pr}  tick={low.tick}",
            (px + 10, y), 0.55, col, 1)
        y += 26
        r, p, yw = [v * 57.2958 for v in low.imu_state.rpy]
        g = low.imu_state.gyroscope
        a = low.imu_state.accelerometer
        txt(img, f"IMU  roll {r:6.1f}  pitch {p:6.1f}  yaw {yw:7.1f} deg    gyro {g[0]:+.3f} {g[1]:+.3f} {g[2]:+.3f}    acc {a[0]:+.2f} {a[1]:+.2f} {a[2]:+.2f}    T {low.imu_state.temperature} C",
            (px + 10, y), 0.5, C_TXT, 1)
        y += 26
        on = sum(1 for s in SLOTS if low.motor_state[s].mode)
        errs = [NAME[s] for s in SLOTS if low.motor_state[s].motorstate]
        hot = max(int(max(low.motor_state[s].temperature)) for s in SLOTS)
        hot_s = max(SLOTS, key=lambda s: max(low.motor_state[s].temperature))
        maxtau = max(abs(low.motor_state[s].tau_est) for s in SLOTS)
        txt(img, f"JOINTS  enabled {on}/26   hottest {NAME[hot_s]} {hot} C   |tau| max {maxtau:5.2f} Nm   errors: {', '.join(errs) if errs else 'none'}",
            (px + 10, y), 0.5, C_OK if (on == 26 and not errs and hot < WARN_TEMP) else C_WARM, 1)
        y += 26
        ghost = [i for i in range(35) if i not in SLOTS and low.motor_state[i].mode]
        if ghost:
            txt(img, f"unexpected active slots: {ghost}", (px + 10, y), 0.5, C_WARM, 1)
            y += 26
    if bms is None:
        txt(img, "rt/lf/bmsstate: waiting ...", (px + 10, y), 0.55, C_DIM, 1)
        y += 26
    else:
        cells = [c for c in bms.cell_vol if c > 0]
        v_pack = bms.bmsvoltage[0] / 1000.0
        cur = bms.current / 1000.0
        soc_col = C_OK if bms.soc >= 30 else (C_WARM if bms.soc >= 15 else C_HOT)
        txt(img, f"BATTERY  SOC {bms.soc:3d} %   {v_pack:5.2f} V   {cur:+6.2f} A ({'discharge' if cur < 0 else 'charge'})   SOH {bms.soh} %   cycles {bms.cycle}   fn {bms.fn}",
            (px + 10, y), 0.55, soc_col, 1)
        y += 26
        if cells:
            spread = max(cells) - min(cells)
            txt(img, f"         cells {len(cells)}S  min {min(cells)} / max {max(cells)} mV  spread {spread} mV    temps {[t for t in bms.temperature if t]} C    state {list(bms.bmsstate)}",
                (px + 10, y), 0.5, C_TXT if spread < 50 else C_WARM, 1)
            y += 26
    if mb is not None:
        vals = [f"{v:.1f}" for v in mb.value if v]
        txt(img, f"MAINBOARD  temp {mb.temperature[0]} C   values {vals}   state {list(mb.state)}   fan {list(mb.fan_state)}",
            (px + 10, y), 0.5, C_TXT, 1)
        y += 26
    # 温度履歴 (全関節の最高値の推移, 直近 ~60 s) ミニグラフ
    gx, gy, gw, gh = px + 10, y + 8, pw - 20, py + ph - y - 40
    if gh > 40:
        cv2.rectangle(img, (gx, gy), (gx + gw, gy + gh), C_TILE, -1)
        txt(img, f"max joint temp, last 60 s  (yellow {WARN_TEMP} C / red {TRIP_TEMP} C)", (gx + 6, gy + 16), 0.45, C_DIM, 1)
        t_lo, t_hi = 20, 90
        for lvl, col in ((WARN_TEMP, C_WARM), (TRIP_TEMP, C_HOT)):
            yy = int(gy + gh - (lvl - t_lo) / (t_hi - t_lo) * gh)
            cv2.line(img, (gx, yy), (gx + gw, yy), col, 1)
        series = {}
        for s in SLOTS:
            for t, v in hist[s]:
                k = round(t * 2) / 2
                series[k] = max(series.get(k, 0), v)
        pts = []
        for k in sorted(series):
            if now - k > 60:
                continue
            xx = int(gx + gw - (now - k) / 60 * gw)
            yy = int(gy + gh - (series[k] - t_lo) / (t_hi - t_lo) * gh)
            pts.append((xx, max(gy, min(gy + gh, yy))))
        if len(pts) > 1:
            cv2.polylines(img, [np.array(pts, np.int32)], False, C_OK, 2)
    txt(img, "keys: q/Esc quit   s screenshot   c save camera frame", (px + 10, py + ph - 10), 0.45, C_DIM, 1)

    # ---- 関節タイル (右) ----
    tx0, ty0 = 985, 10
    tw, th, gap = 145, 158, 6
    yy = ty0
    for gname, members in GROUPS:
        txt(img, gname, (tx0, yy + 16), 0.55, C_HDR, 2)
        yy += 22
        for i, (s, n) in enumerate(members):
            x = tx0 + i * (tw + gap)
            ms = low.motor_state[s] if low is not None else None
            on = bool(ms and ms.mode)
            err = int(ms.motorstate) if ms else 0
            t0, t1 = (int(ms.temperature[0]), int(ms.temperature[1])) if ms else (0, 0)
            tmax = max(t0, t1)
            cv2.rectangle(img, (x, yy), (x + tw, yy + th), C_TILE if on else C_PANEL, -1)
            if err:
                cv2.rectangle(img, (x, yy), (x + tw, yy + th), C_ERR, 2)
            txt(img, n, (x + 6, yy + 20), 0.55, C_TXT if on else C_DIM, 2)
            txt(img, f"#{s}", (x + tw - 34, yy + 18), 0.45, C_DIM, 1)
            if ms is None:
                txt(img, "no data", (x + 6, yy + 60), 0.5, C_DIM, 1)
                continue
            txt(img, f"q {ms.q*57.2958:+7.1f} deg", (x + 6, yy + 44), 0.48, C_TXT if on else C_DIM, 1)
            txt(img, f"dq {ms.dq:+5.2f} r/s", (x + 6, yy + 64), 0.45, C_DIM, 1)
            txt(img, f"tau {ms.tau_est:+6.2f}", (x + 6, yy + 84), 0.45, C_DIM, 1)
            tc = temp_color(tmax, on)
            txt(img, f"{tmax:d}", (x + 6, yy + 118), 1.0, tc, 2)
            txt(img, "C", (x + 6 + (44 if tmax >= 100 else 30 if tmax >= 10 else 16), yy + 118), 0.5, tc, 1)
            txt(img, f"T0 {t0}  T1 {t1}", (x + 60, yy + 104), 0.42, C_DIM, 1)
            txt(img, f"peak {peak.get(s, 0)}", (x + 60, yy + 120), 0.42, C_DIM, 1)
            st = ("ON" if on else "OFF") + (f"  ERR {err}" if err else "") + f"  {ms.vol:.1f}V"
            txt(img, st, (x + 6, yy + th - 10), 0.45, C_ERR if err else (C_OK if on else C_DIM), 1)
        yy += th + 8
    txt(img, "slot map: 0-11 legs  12 W_roll 13 W_yaw  15-19 L arm  22-26 R arm  29-30 head  (others empty)",
        (tx0, H - 12), 0.42, C_DIM, 1)
    return img


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default=None, help="DDS NIC (default: auto 192.168.123.x)")
    ap.add_argument("--rtsp", default=RTSP_DEFAULT, help="camera RTSP url ('' to disable)")
    ap.add_argument("--cam-zmq", default=None, help="take camera from ZMQ instead (r1_cam_webrtc.py: tcp://127.0.0.1:5591)")
    ap.add_argument("--snapshot", default=None, help="observe N sec, save composite PNG here and exit")
    ap.add_argument("--snapshot-sec", type=float, default=5.0)
    ap.add_argument("--log", default=None, help="CSV: 1 Hz temps/soc log (for burn-in)")
    ap.add_argument("--scale", type=float, default=1.0, help="window scale (e.g. 0.8 for small screens)")
    a = ap.parse_args()
    iface = a.iface or detect_iface()
    print(f"[r1mon] DDS iface={iface}  camera={a.cam_zmq or a.rtsp or '(off)'}", flush=True)
    feeds = Feeds(iface, a.rtsp or None, a.cam_zmq)
    outdir = os.path.join(_ROOT, "logs", "r1_monitor")
    os.makedirs(outdir, exist_ok=True)

    logf = logw = None
    if a.log:
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        new = not os.path.exists(a.log)
        logf = open(a.log, "a", newline="")
        logw = csv.writer(logf)
        if new:
            logw.writerow(["time", "soc", "pack_v", "cur_a", "imu_t", "mb_t"] + [f"T_{NAME[s]}" for s in SLOTS] + [f"q_{NAME[s]}" for s in SLOTS])
    last_log = 0.0

    if a.snapshot:
        time.sleep(a.snapshot_sec)
        img = draw(feeds)
        cv2.imwrite(a.snapshot, img)
        print(f"[r1mon] snapshot → {a.snapshot}  (lowstate {feeds.low_rate():.0f} Hz, cam {feeds.cam_state} {feeds.cam_fps:.1f} fps, {feeds.cam_frames} frames)")
        return 0

    win = "R1 monitor"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, int(1900 * a.scale), int(1000 * a.scale))
    while True:
        img = draw(feeds)
        cv2.imshow(win, img)
        k = cv2.waitKey(66) & 0xFF
        if k in (27, ord("q")):
            break
        if k == ord("s"):
            fn = os.path.join(outdir, time.strftime("r1_monitor_%Y%m%d_%H%M%S.png"))
            cv2.imwrite(fn, img)
            print(f"[r1mon] screenshot → {fn}", flush=True)
        if k == ord("c") and feeds.frame is not None:
            fn = os.path.join(outdir, time.strftime("r1_cam_%Y%m%d_%H%M%S.png"))
            with feeds.lock:
                cv2.imwrite(fn, feeds.frame)
            print(f"[r1mon] camera frame → {fn}", flush=True)
        if logw and time.time() - last_log >= 1.0:
            last_log = time.time()
            with feeds.lock:
                low, bms, mb = feeds.low, feeds.bms, feeds.mb
            if low is not None:
                logw.writerow([time.strftime("%Y-%m-%d %H:%M:%S"),
                               bms.soc if bms else "", bms.bmsvoltage[0] / 1000.0 if bms else "", bms.current / 1000.0 if bms else "",
                               low.imu_state.temperature, mb.temperature[0] if mb else ""]
                              + [int(max(low.motor_state[s].temperature)) for s in SLOTS]
                              + [round(low.motor_state[s].q, 3) for s in SLOTS])
                logf.flush()
        if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
    cv2.destroyAllWindows()
    if logf:
        logf.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
