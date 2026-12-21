#!/usr/bin/env python3
"""g1_joint_monitor.py — 機体上の関節監視 (温度/使能/故障) + 自動保護。

  * rt/lowstate (DDS) を読み、29 関節の {q, temp, mode, err} を 2Hz で
    ZMQ PUB tcp://*:5596 (topic b"joints") に JSON で配信 → 橋 → status 窓。
  * 保護 (機体内で完結、PC が居なくても効く):
      - 腕/腰の関節が TRIP_TEMP ℃以上、または WINDOW 秒で RISE ℃以上の急上昇
      - 腕の関節に故障ビット (motorstate != 0) が新たに立った
    → 手勢 stop (TCP 5572) + 導航 s (UDP 5578) を打ち、立位 (官方保持) へ戻す。
    直近 COOLDOWN 秒は再発火しない。発火は配信 JSON の "trip" に載せる。
"""
import json, socket, sys, time
from collections import deque

TRIP_TEMP = 78          # ℃ これ以上で即停止 (G1 電機は ~90 で自己保護。手前で止める)
WARN_TEMP = 65
RISE, WINDOW = 8, 10.0  # 10 秒で 8℃ 以上の急上昇 = 異常動作
COOLDOWN = 20.0
NAMES = (["L_hip_p","L_hip_r","L_hip_y","L_knee","L_ank_p","L_ank_r",
          "R_hip_p","R_hip_r","R_hip_y","R_knee","R_ank_p","R_ank_r",
          "W_yaw","W_roll","W_pitch",
          "L_sh_p","L_sh_r","L_sh_y","L_elbow","L_wr_r","L_wr_p","L_wr_y",
          "R_sh_p","R_sh_r","R_sh_y","R_elbow","R_wr_r","R_wr_p","R_wr_y"])
UPPER = set(range(12, 29))        # 保護対象 = 腰+腕 (脚は官方運控が管理)

def gesture_stop():
    try:
        s = socket.create_connection(("127.0.0.1", 5572), timeout=3)
        s.sendall(b"stop\n"); s.close()
    except OSError:
        pass

def nav_stop():
    try:
        u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for _ in range(3):
            u.sendto(b"s", ("127.0.0.1", 5578))
    except OSError:
        pass

def main():
    import zmq
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    ChannelFactoryInitialize(0, sys.argv[1] if len(sys.argv) > 1 else "eth0")
    latest = {}
    def cb(m): latest["m"] = m
    sub = ChannelSubscriber("rt/lowstate", LowState_); sub.Init(cb, 10)
    pub = zmq.Context().socket(zmq.PUB); pub.bind("tcp://*:5596")
    hist = {i: deque() for i in range(29)}      # (t, temp)
    prev_err = [0] * 29
    last_trip = 0.0
    trip_msg = ""
    print("[jmon] 関節監視 開始 → tcp://*:5596 (b'joints')  trip>=%d℃ / +%d℃/%ds" % (TRIP_TEMP, RISE, WINDOW), flush=True)
    while True:
        time.sleep(0.5)
        m = latest.get("m")
        if m is None:
            continue
        now = time.time()
        js, reasons = [], []
        for i in range(29):
            s = m.motor_state[i]
            temp = int(max(s.temperature))
            js.append({"n": NAMES[i], "q": round(float(s.q), 2), "t": temp,
                       "on": int(s.mode), "err": int(s.motorstate)})
            h = hist[i]; h.append((now, temp))
            while h and now - h[0][0] > WINDOW:
                h.popleft()
            if i in UPPER:
                if temp >= TRIP_TEMP:
                    reasons.append(f"{NAMES[i]} {temp}℃")
                elif h and temp - h[0][1] >= RISE:
                    reasons.append(f"{NAMES[i]} +{temp - h[0][1]}℃/{WINDOW:.0f}s")
                if s.motorstate and not prev_err[i]:
                    reasons.append(f"{NAMES[i]} err={s.motorstate}")
            prev_err[i] = int(s.motorstate)
        if reasons and now - last_trip > COOLDOWN:
            last_trip = now
            trip_msg = "TRIP %s: %s" % (time.strftime("%H:%M:%S"), ", ".join(reasons))
            print("[jmon] ★" + trip_msg + " → 動作停止+移動停止", flush=True)
            gesture_stop(); nav_stop()
        pub.send_multipart([b"joints", json.dumps({
            "t": now, "joints": js, "trip": trip_msg,
            "trip_age": (now - last_trip) if last_trip else None,
            "warn": WARN_TEMP, "trip_temp": TRIP_TEMP}).encode()])

if __name__ == "__main__":
    main()
