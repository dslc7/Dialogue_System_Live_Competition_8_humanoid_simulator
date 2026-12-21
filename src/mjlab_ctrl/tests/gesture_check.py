#!/usr/bin/env python3
"""公式スタック上で「上半身の身振り」が成立するかを測る（歩行/自立との両立チェック）。

公式 g1_ctrl は Velocity 状態で 29 関節すべてをポリシー出力で書くため、素のままでは
上半身を身振りに使えない。`patches/mjlab` で `rt/arm_sdk`（公式運控と同じ weight 混合
プロトコル）を実装してあるので、既存の `src/motion/arm_sdk_gesture.py` がそのまま使える。

本スクリプトは (動作, 振幅, 再生速度) の組み合わせを順に再生し、
各試行で「転倒しなかったか」「腕が実際に動いたか」を判定する。
転倒したら sim を reset して立て直してから次の試行に進むので、
プロセス再起動なしでスイープできる。

前提: run_sim.sh + run_deploy.sh が起動済み。

使い方:
    python src/mjlab_ctrl/tests/gesture_check.py                       # 既定スイープ
    python src/mjlab_ctrl/tests/gesture_check.py --motions wave salute
    python src/mjlab_ctrl/tests/gesture_check.py --amps 1.0 0.6 0.3 --speeds 1.0 0.6
    python src/mjlab_ctrl/tests/gesture_check.py --walk               # 歩行中の身振り
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

import joystick_link as jl  # noqa: E402

GESTURE_TOOL = REPO / "src/motion/arm_sdk_gesture.py"
DEFAULT_VENV = REPO / "extern/GR00T-WholeBodyControl/.venv_sim/bin/python"
# 上半身関節（hw index）: 肩P/R/Y・肘・手首R/P/Y ×左右
ARM_IDX = list(range(15, 29))


class Recorder(threading.Thread):
    """GT テレメトリを裏で記録し続ける。"""

    def __init__(self) -> None:
        super().__init__(daemon=True)
        self.rows: list[tuple] = []
        self._stop = threading.Event()

    def run(self) -> None:
        tele = jl.TelemetryReader()
        try:
            while not self._stop.is_set():
                m = tele.read()
                if m:
                    self.rows.append((time.monotonic(), m["t"], m["pos"][2],
                                      m["rpy"][0], m["rpy"][1],
                                      m["pos"][0], m["pos"][1], list(m["qj"]),
                                      m["rpy"][2]))
                time.sleep(0.05)
        finally:
            tele.close()

    def stop(self) -> None:
        self._stop.set()

    def window(self, t0: float, t1: float) -> list[tuple]:
        return [r for r in self.rows if t0 <= r[0] <= t1]

    def latest(self) -> tuple | None:
        return self.rows[-1] if self.rows else None


def summarize(seg: list[tuple]) -> dict:
    if not seg:
        return {}
    zs = [r[2] for r in seg]
    tilt = [max(abs(r[3]), abs(r[4])) for r in seg]
    arm_span = 0.0
    for j in ARM_IDX:
        vals = [r[7][j] for r in seg if len(r[7]) > j]
        if vals:
            arm_span = max(arm_span, max(vals) - min(vals))
    return {
        "z_min": min(zs), "z_max": max(zs), "tilt_max": max(tilt),
        "arm_span": arm_span,
        "drift": ((seg[-1][5] - seg[0][5]) ** 2 + (seg[-1][6] - seg[0][6]) ** 2) ** 0.5,
    }


def hold_loop(js: jl.MjlabJoystick, rec: Recorder, stop: threading.Event,
              tol: float = 0.05, vmax: float = 0.25, rate_hz: float = 20.0) -> None:
    """身振り中の定点保持（`mjlab_move.MjlabMover.hold_position` と同じ制御）。

    テレメトリ UDP ポートは Recorder が握っているので、そのバッファを共有して使う。
    """
    import math

    last = rec.latest()
    if last is None:
        return
    tx, ty = last[5], last[6]
    period = 1.0 / rate_hz
    ttl = max(0.3, period * 5)
    while not stop.is_set():
        cur = rec.latest()
        if cur is None:
            time.sleep(period)
            continue
        dx, dy = tx - cur[5], ty - cur[6]
        dist = math.hypot(dx, dy)
        if dist > tol:
            # 速度指令は機体座標なので world の誤差を yaw で回して落とす
            yaw = cur[8]
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = dx * c + dy * s, -dx * s + dy * c
            k = min(vmax, 1.2 * dist) / max(dist, 1e-6)
            js.velocity(bx * k, by * k, 0.0, ttl=ttl)
        else:
            js.velocity(0.0, 0.0, 0.0, ttl=ttl)
        time.sleep(period)


def stand_up(js: jl.MjlabJoystick, rec: Recorder, settle: float = 2.5) -> bool:
    """必要なら reset してから起立させ、自立を確認する。"""
    last = rec.latest()
    if last is None or last[2] < 0.65:
        js.reset()
        time.sleep(0.8)
    if not js.startup(settle=settle, log=lambda *a, **k: None):
        return False
    time.sleep(1.5)
    last = rec.latest()
    return bool(last and last[2] > 0.65)


def play_gesture(motion: str, amp: float, speed: float, venv: str,
                 iface: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
    """arm_sdk_gesture.py を 1 本再生する。

    注意: 同ツールは stdin の Enter を「中断」として読むため、stdin が EOF だと
    起動直後に中断してしまう（= 腕が動かないのに rc=0 で終わる）。
    書き込み端を親が握ったままの pipe を渡して EOF を防ぐ。
    """
    cmd = [venv, str(GESTURE_TOOL), motion, "--iface", iface,
           "--entry", "1.0", "--exit", "1.0",
           "--amp", str(amp), "--speed", str(speed)]
    r_fd, w_fd = os.pipe()
    try:
        proc = subprocess.Popen(cmd, stdin=r_fd, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, cwd=str(REPO))
        os.close(r_fd)
        r_fd = -1
        try:
            out, err = proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            proc.kill()
            out, err = proc.communicate()
            raise
        return subprocess.CompletedProcess(cmd, proc.returncode, out, err)
    finally:
        if r_fd >= 0:
            os.close(r_fd)
        os.close(w_fd)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="公式スタック 上半身身振りの成立チェック")
    ap.add_argument("--motions", nargs="*", default=["wave"], help="data/motions の動作名")
    ap.add_argument("--amps", nargs="*", type=float, default=[1.0, 0.6, 0.4, 0.25],
                    help="振幅倍率のスイープ")
    ap.add_argument("--speeds", nargs="*", type=float, default=[1.0],
                    help="再生速度倍率のスイープ")
    ap.add_argument("--walk", action="store_true", help="身振り中に前進させる")
    ap.add_argument("--walk-vx", type=float, default=0.3)
    ap.add_argument("--hold", action="store_true",
                    help="身振り中に定点保持を回す（腕の重心移動で流れるのを抑える）")
    ap.add_argument("--iface", default="lo", help="DDS インタフェース (sim=lo)")
    ap.add_argument("--venv", default=str(DEFAULT_VENV),
                    help="arm_sdk_gesture.py を動かす Python")
    ap.add_argument("--z-min", type=float, default=0.65, help="自立判定の base 高さ下限")
    ap.add_argument("--tilt-max", type=float, default=0.35, help="自立判定の傾き上限 [rad]")
    ap.add_argument("--drift-max", type=float, default=0.30,
                    help="静止時に許容する移動量 [m]。転倒しなくても『腕の偏差に反応して"
                         "勝手に歩き出す』失敗があるので合否条件に入れる（--walk 時は無効）")
    ap.add_argument("--json", default="", help="結果 JSON の出力先")
    args = ap.parse_args(argv)

    js = jl.MjlabJoystick()
    if not js.wait_ready(timeout=60):
        print("[gesture] sim の仮想リモコンに到達できません", file=sys.stderr)
        return 1
    if not js.wait_for_ctrl(timeout=60):
        print("[gesture] 公式 g1_ctrl の lowcmd が見えません", file=sys.stderr)
        return 1

    rec = Recorder()
    rec.start()
    time.sleep(1.0)

    results = []
    print(f"{'motion':<16}{'amp':>5}{'speed':>6}{'walk':>6}  "
          f"{'z_min':>6}{'傾き':>7}{'腕可動':>8}{'移動':>7}  判定")
    print("-" * 78)

    for motion in args.motions:
        for speed in args.speeds:
            for amp in args.amps:
                if not stand_up(js, rec):
                    print(f"{motion:<16}{amp:>5.2f}{speed:>6.2f}  起立できず → 中断")
                    return 1
                # 基準: 身振り無しで 3 秒
                t = time.monotonic()
                if args.walk:
                    js.drive(vx=args.walk_vx, seconds=3.0)
                else:
                    time.sleep(3.0)
                base = summarize(rec.window(t, time.monotonic()))

                t = time.monotonic()
                walker = None
                holder = None
                hold_stop = threading.Event()
                if args.walk:
                    walker = threading.Thread(
                        target=js.drive,
                        kwargs={"vx": args.walk_vx, "seconds": 12.0}, daemon=True)
                    walker.start()
                elif args.hold:
                    holder = threading.Thread(target=hold_loop,
                                              args=(js, rec, hold_stop), daemon=True)
                    holder.start()
                try:
                    proc = play_gesture(motion, amp, speed, args.venv, args.iface)
                except subprocess.TimeoutExpired:
                    print(f"{motion:<16}{amp:>5.2f}{speed:>6.2f}  身振りツールがタイムアウト")
                    continue
                time.sleep(1.5)
                if holder is not None:
                    hold_stop.set()
                    holder.join(timeout=3.0)
                if walker is not None or holder is not None:
                    js.stop()
                seg = summarize(rec.window(t, time.monotonic()))
                if not seg:
                    print(f"{motion:<16}{amp:>5.2f}{speed:>6.2f}  テレメトリ無し")
                    continue

                upright = seg["z_min"] > args.z_min and seg["tilt_max"] < args.tilt_max
                moved = seg["arm_span"] > 0.20
                # 静止指示なのに歩き出していないか（暴走検出）
                stayed = args.walk or seg["drift"] <= args.drift_max
                ok = upright and moved and stayed
                if not upright:
                    verdict = "転倒"
                elif not moved:
                    verdict = "腕が動かない"
                elif not stayed:
                    verdict = f"暴走({seg['drift']:.1f}m)"
                else:
                    verdict = "OK"
                print(f"{motion:<16}{amp:>5.2f}{speed:>6.2f}{'yes' if args.walk else '  -':>6}  "
                      f"{seg['z_min']:>6.3f}{seg['tilt_max']:>7.3f}"
                      f"{seg['arm_span']:>8.2f}{seg['drift']:>7.2f}  {verdict}")
                results.append({
                    "motion": motion, "amp": amp, "speed": speed, "walk": args.walk,
                    "upright": upright, "arm_moved": moved, "stayed": stayed, "ok": ok,
                    "baseline": base, "during": seg,
                    "tool_rc": proc.returncode,
                    "tool_tail": (proc.stdout or "").strip().splitlines()[-2:],
                })

    rec.stop()
    js.stop()
    if args.json:
        Path(args.json).write_text(json.dumps(results, ensure_ascii=False, indent=2))
    ok_list = [r for r in results if r["ok"]]
    print()
    print(f"=== 成立 {len(ok_list)}/{len(results)} 試行 ===")
    for r in ok_list:
        print(f"  OK: {r['motion']} amp={r['amp']} speed={r['speed']}"
              f"{' (歩行中)' if r['walk'] else ''}")
    return 0 if ok_list else 2


if __name__ == "__main__":
    raise SystemExit(main())
