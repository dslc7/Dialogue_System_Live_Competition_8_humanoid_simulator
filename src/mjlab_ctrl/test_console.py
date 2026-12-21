#!/usr/bin/env python3
"""test_console.py — **移動と動作を 1 本で試す対話コンソール** (API キー不要)。

起動 (3 端末):
    端末1: bash scripts/core/run_sim.sh
    端末2: bash scripts/core/run_deploy.sh
    端末3: .venv/bin/python src/mjlab_ctrl/test_console.py          # 対話
           .venv/bin/python src/mjlab_ctrl/test_console.py --auto   # 自動テスト

座標系: 原点=入口(玄関前)、x=+店の長手方向(突き当たりへ)、y=+奥棚側。床の青い円が 1m 格子。
移動は座標を直接指定する (waypoint 名は不要):

    go 7 2            (7, 2) = 店の最奥 (奥棚・突き当たりの角) へ移動
    go 4 2 90         (4, 2) へ移動して 90°(奥棚向き) を向く
    go 4 0            丸テーブルの展示前へ
    random 4          歩ける場所をランダムに 4 箇所巡回
    m wave            手を振る       (m だけ = ランダム 1 本)
    m point_left      左を指差す     (一覧: motions / 絞り込み: motions point)
    drive 0.4 0 3     前進 0.4m/s を 3 秒 (drive <vx> <wz> <秒>)
    drive 0 1.5 2     その場で左旋回 1.5rad/s を 2 秒
    pos               現在位置
    demo              一括スモーク (移動→動作→実時間 frames→帰還)
    help / quit
"""
from __future__ import annotations

import os
import random
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

from api import Robot  # noqa: E402


def auto_test() -> int:
    """自動テスト: 立位 → waypoint 巡回 → 転向速度 → 動作再生 を判定つきで一巡。

        .venv/bin/python src/mjlab_ctrl/test_console.py --auto

    前提: 端末1 run_sim.sh / 端末2 run_deploy.sh が起動済み。
    全項目の PASS/FAIL を表にして返す (全 PASS なら exit 0)。"""
    import json
    import math
    import random
    import struct
    import threading

    import numpy as np
    import zmq

    results = []

    def check(name, ok, detail=""):
        results.append((name, bool(ok), detail))
        print(f"  [{'ok' if ok else 'FAIL'}] {name}  {detail}", flush=True)

    # ---- 観測: gt (基座) / xq (関節) の購読 (ドレン方式で常に最新) ----
    ctx = zmq.Context.instance()

    def make_sub(topic):
        sub = ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, topic)
        sub.setsockopt(zmq.RCVTIMEO, 3000)
        sub.connect("tcp://127.0.0.1:5560")
        return sub

    gt = make_sub(b"gt")

    def base(drain=True):
        raw = gt.recv()
        if drain:
            while True:
                try:
                    raw = gt.recv(flags=zmq.NOBLOCK)
                except zmq.Again:
                    break
        v = struct.unpack("<7f", raw[2:])
        yaw = math.degrees(math.atan2(2 * (v[3] * v[6] + v[4] * v[5]),
                                      1 - 2 * (v[5] ** 2 + v[6] ** 2)))
        return v[0], v[1], v[2], yaw

    knees = []
    stop = threading.Event()

    def watch():
        sub = make_sub(b"xq")
        sub.setsockopt(zmq.RCVTIMEO, 500)
        while not stop.is_set():
            try:
                raw = sub.recv()
            except zmq.Again:
                continue
            q = np.frombuffer(raw[2:], dtype=np.float32)
            knees.append((time.time(), float(q[10]), float(q[16])))

    threading.Thread(target=watch, daemon=True).start()

    def stillness(settle=2.0, sec=5.0):
        time.sleep(settle)
        t0 = time.time()
        time.sleep(sec)
        a = np.array([(k1, k2) for t, k1, k2 in knees if t >= t0])
        if not len(a):
            return 99.0
        return math.degrees(max(a[:, 0].max() - a[:, 0].min(),
                                a[:, 1].max() - a[:, 1].min()))

    print("=== 自動テスト (移動 / 転向 / 動作) ===", flush=True)
    r = Robot.attach()

    # [1] 立位
    x, y, z, _ = base()
    check("起立 (base_z > 0.6)", z > 0.6, f"z={z:.2f}")
    s0 = stillness(settle=1.0, sec=4.0)
    check("立位静止 (膝振幅 < 2°)", s0 < 2.0, f"{s0:.2f}°")

    # [2] waypoint 巡回 (床の青い円 = 1m 格子から ランダム 4 区間)
    random.seed()
    cells = [(1.0, 0.0, 0.0), (2.0, 2.0, 90.0), (4.0, 2.0, 180.0), (7.0, 2.0, 90.0),
             (7.0, -1.0, 0.0), (4.0, -2.0, -90.0), (2.0, 0.0, 90.0), (6.0, 0.0, 180.0)]
    errs = []
    still_ok = 0
    n_legs = 4
    prev = None
    for i in range(n_legs):
        wx, wy, wf = random.choice([c for c in cells if c != prev])
        t0 = time.time()
        r.goto(wx, wy, facing=wf)
        dt = time.time() - t0
        p = r.position()
        e = math.hypot(p["x"] - wx, p["y"] - wy)
        errs.append(e)
        st = stillness()
        still_ok += (st < 2.0)
        print(f"      [{i + 1}/{n_legs}] ({wx:+.0f},{wy:+.0f}) {dt:4.0f}s 誤差 {e * 100:3.0f}cm "
              f"到着後: {'静止' if st < 2.0 else f'足踏み {st:.0f}°'}", flush=True)
        prev = (wx, wy, wf)
    # 到着後の向き直しで数十 cm 流れるのは仕様 (再調整しない方針) なので、
    # 平均 35cm 未満かつ最大 60cm 未満を合格とする (実測分布: 平均 20-25cm,
    # 最大 30-55cm)。
    check("waypoint 到達 (平均<35cm かつ 最大<60cm)",
          np.mean(errs) < 0.35 and max(errs) < 0.60,
          f"平均 {np.mean(errs) * 100:.0f}cm / 最大 {max(errs) * 100:.0f}cm")
    check(f"到着後の静止 ({still_ok}/{n_legs})", still_ok == n_legs)

    # [3] 転向速度 (wz 2.0 指令)
    # ★ 指令は**同一プロセス**から出す (2026-08-21)。以前は mjlab_joystick.py を
    #   subprocess で起動し 0.8s 待って計測していたが、sim+ビューア+カメラで
    #   負荷が高いと子プロセスの起動 (mujoco import 等) が計測窓 1.8s に食い込み、
    #   実際は 60°/s 出ているのに 3-14°/s と誤判定していた (実測)。
    _, _, _, h1 = base()
    t0 = time.time()
    while time.time() - t0 < 1.6:
        r.mv.js.velocity(0.0, 0.0, 2.0, ttl=0.5)
        time.sleep(0.05)
    _, _, _, h2 = base()
    t1 = time.time()
    r.mv.js.stop()
    rate = abs((h2 - h1 + 540) % 360 - 180) / (t1 - t0)
    # ポリシーの実効旋回は wz>=2.0 で ~50-60°/s に飽和する (A/B 実測)。
    # sim の負荷で計測値は 42-98°/s と大きく揺れる (4 連続計測は 48-51°/s)。
    # 実故障 (指令が届かない等) は 3-14°/s になるので、両者を分ける 35°/s を
    # 合格線にする (2026-08-21: 45 だと正常な 42°/s で FAIL していた)。
    check("転向速度 (> 35°/s)", rate > 35, f"{rate:.0f}°/s")
    time.sleep(1.5)

    # [4] 動作再生 (固定 2 本 + ランダム 1 本 + 実時間 frames)
    ms = r.list_motions()
    picks = ["wave", "banzai", random.choice(ms)]
    all_ok = True
    for m in picks:
        try:
            r.play_motion(m, wait=True)
            _, _, z2, _ = base()
            ok = z2 > 0.6
        except Exception as e:  # noqa: BLE001
            ok = False
            print("      !!", m, e, flush=True)
        all_ok &= ok
        print(f"      {m}: {'ok' if ok else 'FAIL'}", flush=True)
    check("動作 ID 再生 (転倒なし)", all_ok, " / ".join(picks))
    try:
        jp = np.load(os.path.join(_HERE, "..", "..",
                                  "data/motions/arms_open/sample_1.npz"))["jp"]
        r.play_frames(jp, wait=True)
        _, _, z3, _ = base()
        check("実時間 frames 再生", z3 > 0.6)
    except Exception as e:  # noqa: BLE001
        check("実時間 frames 再生", False, str(e))
    s1 = stillness()
    check("再生後の静止", s1 < 2.0, f"{s1:.2f}°")

    stop.set()
    npass = sum(1 for _, ok, _ in results if ok)
    print(f"\n=== 結果: {npass}/{len(results)} PASS ===", flush=True)
    for name, ok, detail in results:
        if not ok:
            print(f"  FAIL: {name} {detail}", flush=True)
    return 0 if npass == len(results) else 1


def _blocked() -> list[str]:
    """再生禁止の動作 ID (関節限位を超えるため api.list_motions が除外している)。"""
    import importlib.util  # noqa: PLC0415
    spec = importlib.util.spec_from_file_location(
        "ag", os.path.join(_HERE, "..", "motion", "arm_sdk_gesture.py"))
    ag = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ag)
    return sorted(ag.BLOCKED)


BANNER = """[test] 座標系: 原点=入口(玄関前) / x=+店の長手方向 / y=+奥棚側 / 床の青い円 = 1m 格子
[test] 歩ける範囲の目安: x 0〜7, y -2〜2 (玄関 0..1,-1..-2 と丸テーブル中心(5,0)は不可。棚・テーブルは自動回避)
[test] まず試す (そのまま打てる例):
    go 7 2            (7,2) = 店の最奥へ
    go 4 2 90         (4,2) へ行って奥棚(90°)を向く
    go 4 0            丸テーブルの展示前へ
    random 4          ランダム 4 箇所巡回
    m wave            手を振る (m だけ = ランダム 1 本, 一覧 = motions)
    drive 0.4 0 3     前進 0.4m/s ×3秒  /  drive 0 1.5 2 = その場左旋回
    help              全コマンド"""


def main() -> int:
    print("[test] 公式スタックへ接続中… (sim + deploy を先に起動しておくこと)", flush=True)
    r = Robot.attach()
    motions = r.list_motions()
    p = r.position()
    print(f"[test] 接続 OK: 現在位置 x={p['x']:+.2f} y={p['y']:+.2f} "
          f"向き={p['yaw_deg']:+.0f}°", flush=True)
    print(BANNER, flush=True)

    def play(name: str) -> None:
        t0 = time.time()
        r.play_motion(name, wait=True)
        print(f"  {name} 再生完了 ({time.time() - t0:.1f}s)")

    def goto_xy(x: float, y: float, facing=None) -> None:
        t0 = time.time()
        res = r.goto(x, y, facing=facing)
        p = r.position()
        print(f"  → ({x:+.1f},{y:+.1f}) 到着 ({time.time() - t0:.0f}s) "
              f"実位置=({p['x']:+.2f},{p['y']:+.2f}) 向き={p['yaw_deg']:+.0f}° ok={res.get('ok')}")

    def rand_spot():
        import mjlab_move as _mv  # noqa: PLC0415
        while True:
            x = random.uniform(0.0, 7.0)
            y = random.uniform(-2.0, 2.0)
            if _mv._clearance(x, y)[0] >= 0.55:
                return round(x, 1), round(y, 1)

    while True:
        try:
            line = input("test> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        cmd, *args = line.split()
        try:
            if cmd in ("quit", "q", "exit"):
                break
            elif cmd == "help":
                print(__doc__.split("移動は座標を")[1].split('"""')[0])
            elif cmd == "pos":
                p = r.position()
                print(f"  x={p['x']:+.2f} y={p['y']:+.2f} 向き={p['yaw_deg']:+.0f}°")
            elif cmd in ("go", "goto") and args:
                try:
                    x = float(args[0])
                    y = float(args[1]) if len(args) > 1 else 0.0
                    facing = float(args[2]) if len(args) > 2 else None
                    goto_xy(x, y, facing)
                except ValueError:
                    print("  使い方: go x y [facing]   例: go 7 2  /  go 4 2 90")
            elif cmd == "random":
                n = int(args[0]) if args else 4
                for i in range(n):
                    x, y = rand_spot()
                    print(f"  [{i + 1}/{n}] → ({x:+.1f},{y:+.1f})")
                    goto_xy(x, y)
            elif cmd == "motions":
                key = args[0] if args else ""
                hits = [m for m in motions if key in m]
                for i in range(0, len(hits), 4):
                    print("  " + "  ".join(f"{m:26s}" for m in hits[i:i + 4]))
                print(f"  ({len(hits)} 本)")
                if not hits and key:
                    blocked = [b for b in _blocked() if key in b]
                    if blocked:
                        print(f"  ※ '{key}' に一致するのは再生禁止の動作だけです: {' '.join(blocked)}")
                        print("     (関節限位を超えるため。腰 pitch を使うお辞儀系など)")
            elif cmd == "m":
                if not args:
                    play(random.choice(motions))
                elif args[0] in motions:
                    play(args[0])
                else:
                    near = [m for m in motions if args[0] in m]
                    if args[0] in _blocked():
                        print(f"  '{args[0]}' は再生禁止 (関節限位超過)。motions で一覧を。")
                    elif near:
                        print(f"  '{args[0]}' は無い。候補: {' '.join(near[:8])}")
                    else:
                        print(f"  '{args[0]}' は無い。motions で一覧を。")
            elif cmd == "drive":
                vx = float(args[0]) if args else 0.3
                wz = float(args[1]) if len(args) > 1 else 0.0
                sec = float(args[2]) if len(args) > 2 else 3.0
                t0 = time.time()
                while time.time() - t0 < sec:
                    r.mv.js.velocity(vx, 0.0, wz, ttl=0.5)
                    time.sleep(0.05)
                r.mv.js.stop()
                print(f"  drive vx={vx} wz={wz} {sec}s 完了 pos={r.position()}")
            elif cmd == "demo":
                goto_xy(7.0, 2.0)   # 店の最奥
                play("wave")
                import numpy as np  # noqa: PLC0415
                jp = np.load(os.path.join(_HERE, "..", "..", "data/motions/banzai/sample_1.npz"))["jp"]
                r.play_frames(jp, wait=True)
                print("  実時間 frames 再生完了")
                goto_xy(0.0, 0.0)   # 入口へ戻る
            else:
                print("  ? help でコマンド一覧")
        except Exception as e:  # noqa: BLE001
            print(f"  !! {e}")
    return 0


if __name__ == "__main__":
    if "--auto" in sys.argv:
        raise SystemExit(auto_test())
    raise SystemExit(main())
