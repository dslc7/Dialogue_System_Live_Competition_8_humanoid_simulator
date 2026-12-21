#!/usr/bin/env python3
"""診断ロガー: 歩行の足が不自然な原因を切り分ける。3系統を絶対時刻付きで記録。
  - b"xq" (5560, sim真値・完全同期): full qpos[50] + 左右足ワールド位置[6] + 左右接地[2]
  - b"gt" (5560): pelvis base[7]  ← レンダの base ソース
  - g1_debug (5557, deploy): body_q[29](MuJoCo順) + base_quat[4]  ← レンダの joints ソース
真値(xq)の足と、再構成(gt base + dbg joints を FK)した足を比較して、
足スケート/浮きが「再構成アーティファクト(別ソース混在の時間ズレ)」か「実際の歩容」かを判定する。"""
import argparse, os, struct, time
import numpy as np, zmq, msgpack

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--stop-file", default="/tmp/tencho_diag_stop")
ap.add_argument("--t0-file", default="")
ap.add_argument("--max-sec", type=float, default=260.0)
ap.add_argument("--nq", type=int, default=50)
args = ap.parse_args()
NQ = args.nq

ctx = zmq.Context.instance()
g = ctx.socket(zmq.SUB); g.connect("tcp://127.0.0.1:5560")
g.setsockopt(zmq.SUBSCRIBE, b"gt"); g.setsockopt(zmq.SUBSCRIBE, b"xq")
g.setsockopt(zmq.RCVHWM, 0); g.setsockopt(zmq.RCVTIMEO, 100)
d = ctx.socket(zmq.SUB); d.connect("tcp://127.0.0.1:5557")
d.setsockopt(zmq.SUBSCRIBE, b"g1_debug"); d.setsockopt(zmq.RCVHWM, 0); d.setsockopt(zmq.RCVTIMEO, 100)
poller = zmq.Poller(); poller.register(g, zmq.POLLIN); poller.register(d, zmq.POLLIN)

xq_t, xq_qpos, xq_feet, xq_con = [], [], [], []
gt_t, gt_base = [], []
db_t, db_bq, db_bquat = [], [], []

t0 = time.time()
# 最初の xq を待って t0-file を touch
got = False
while not got and time.time() - t0 < 40:
    socks = dict(poller.poll(200))
    if g in socks:
        while True:
            try: m = g.recv(zmq.NOBLOCK)
            except zmq.Again: break
            if m.startswith(b"xq"): got = True
if args.t0_file: open(args.t0_file, "w").close()
print("[diag] xq/gt locked, logging...", flush=True)

while True:
    if os.path.exists(args.stop_file): break
    if time.time() - t0 > args.max_sec: break
    socks = dict(poller.poll(100))
    now = time.time()
    if g in socks:
        while True:
            try: m = g.recv(zmq.NOBLOCK)
            except zmq.Again: break
            if m.startswith(b"xq"):
                a = np.frombuffer(m[2:], np.float32)
                if a.shape[0] >= NQ + 8:
                    xq_t.append(now); xq_qpos.append(a[:NQ].copy())
                    xq_feet.append(a[NQ:NQ+6].copy()); xq_con.append(a[NQ+6:NQ+8].copy())
            elif m.startswith(b"gt"):
                b = struct.unpack("<7f", m[2:2+28])
                gt_t.append(now); gt_base.append(np.asarray(b, np.float32))
    if d in socks:
        while True:
            try: m = d.recv(zmq.NOBLOCK)
            except zmq.Again: break
            try:
                r = msgpack.unpackb(m.split(b"g1_debug", 1)[1])
                bq = np.asarray(r.get("body_q", []), np.float32)
                bquat = np.asarray(r.get("base_quat", [1, 0, 0, 0]), np.float32)
                if bq.shape[0] >= 29:
                    db_t.append(now); db_bq.append(bq[:29].copy()); db_bquat.append(bquat[:4].copy())
            except Exception: pass

np.savez_compressed(args.out,
    xq_t=np.asarray(xq_t, np.float64), xq_qpos=np.asarray(xq_qpos, np.float32),
    xq_feet=np.asarray(xq_feet, np.float32), xq_con=np.asarray(xq_con, np.float32),
    gt_t=np.asarray(gt_t, np.float64), gt_base=np.asarray(gt_base, np.float32),
    db_t=np.asarray(db_t, np.float64), db_bq=np.asarray(db_bq, np.float32), db_bquat=np.asarray(db_bquat, np.float32))
print(f"[diag] wrote {args.out}: xq={len(xq_t)} gt={len(gt_t)} dbg={len(db_t)} "
      f"({(xq_t[-1]-xq_t[0]) if xq_t else 0:.1f}s)", flush=True)
