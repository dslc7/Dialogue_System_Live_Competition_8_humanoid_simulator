#!/usr/bin/env python3
"""limit_guard_proxy.py — 関節可動域リミットガードを **gear-sonic deploy に束ねる実時間プロキシ**。

背景/方針: 実機で参照動作が可動域を超えると手部モータが過熱停止する。従来は対話システムの
load_motions() が読込時にクランプしていたが、これは「駆動プログラム依存」。競技では参加者が独自の
robot プログラムを書くので、**どのプログラムが駆動しても SONIC へ届く姿勢が必ず限位内に収まる**よう、
deploy と一緒に起動する実時間ガードを間に挟む。

配線(run_deploy / up_*.sh が起動):
    driver(対話/move/参加者プログラム)  --PUB bind :5556-->  [本プロキシ SUB :5556]
                                                              [本プロキシ PUB :5558]  --> SONIC deploy(SUB :5558)
  → deploy は 5556 の代わりに **5558** に接続するだけ(driver は無改変)。
  → `pose` 話題(逐フレーム 29 関節姿勢)のみ JointLimitGuard でクランプ、`command`/`planner` は素通し。

独立性: numpy + pyzmq + JointLimitGuard(同 safety パッケージ)のみ。SONIC/シミュレータに非依存。

使い方:  python3 limit_guard_proxy.py [--in tcp://127.0.0.1:5556] [--out tcp://127.0.0.1:5558]
"""
import argparse, json, os, sys, time
import numpy as np
import zmq

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from joint_limit_guard import JointLimitGuard

HEADER_SIZE = 1280      # g1_realtime_dialogue.send_pose と一致
N_JOINT = 29


def clamp_pose_msg(msg, guard, stats):
    """`pose` メッセージの joint_pos/joint_vel をクランプして再パック。他話題はそのまま返す。"""
    if not msg.startswith(b"pose"):
        return msg
    hb = msg[4:4 + HEADER_SIZE]
    try:
        hdr = json.loads(hb.rstrip(b"\x00").decode())
        N = int(hdr["count"])
    except Exception:
        return msg                                   # 解釈不能なら素通し(安全側=流す)
    data = msg[4 + HEADER_SIZE:]
    jp_sz = N * N_JOINT * 4
    q_sz = N * 4 * 4; fi_sz = N * 8
    if len(data) < 2 * jp_sz + q_sz + fi_sz + 1:
        return msg
    jp = np.frombuffer(data[0:jp_sz], np.float32).reshape(N, N_JOINT)
    jv = np.frombuffer(data[jp_sz:2 * jp_sz], np.float32).reshape(N, N_JOINT)
    rest = data[2 * jp_sz:]                           # body_quat + frame_index + catch_up(そのまま)
    jp_c, jv_c, rep = guard.clamp_motion(jp, jv)
    if rep:
        stats["frames"] += N
        for j, (nb, exc) in rep.items():
            stats["joints"][j] = max(stats["joints"].get(j, 0.0), exc)
    return b"pose" + hb + jp_c.tobytes() + jv_c.tobytes() + rest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in", dest="in_url", default="tcp://127.0.0.1:5556")   # driver の PUB
    ap.add_argument("--out", dest="out_url", default="tcp://127.0.0.1:5558")  # deploy が SUB する先
    ap.add_argument("--xml", default=None)
    args = ap.parse_args()

    guard = JointLimitGuard(args.xml) if args.xml else JointLimitGuard()
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB); sub.connect(args.in_url); sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.setsockopt(zmq.RCVHWM, 0)
    pub = ctx.socket(zmq.PUB); pub.bind(args.out_url); pub.setsockopt(zmq.SNDHWM, 0)
    time.sleep(0.3)
    print(f"[guard-proxy] driver({args.in_url}) → [clamp pose] → deploy({args.out_url}); "
          f"margin={guard.margin:.3f}rad, {len(guard.names)} joints", flush=True)
    stats = {"frames": 0, "joints": {}, "msgs": 0}
    last = time.time()
    while True:
        try:
            msg = sub.recv()
        except KeyboardInterrupt:
            break
        except Exception:
            continue
        pub.send(clamp_pose_msg(msg, guard, stats))
        stats["msgs"] += 1
        now = time.time()
        if now - last > 5.0 and stats["frames"]:
            top = sorted(stats["joints"].items(), key=lambda kv: -kv[1])[:3]
            print(f"[guard-proxy] {stats['msgs']} msgs; clamped {stats['frames']} pose-frames; "
                  f"worst: " + ", ".join(f"{j} +{np.degrees(e):.1f}°" for j, e in top), flush=True)
            last = now


if __name__ == "__main__":
    main()
