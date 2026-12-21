#!/usr/bin/env python3
"""稼働中の公式スタック（mjlab_sim.py + g1_ctrl）に対する通し検査。

プロセスの起動・停止は scripts/core/test_mjlab.sh が行い、
本スクリプトは「動いているスタックが仕様どおり振る舞うか」だけを判定する。

判定項目:
  1. 仮想リモコン (UDP) と GT テレメトリが応答する
  2. 公式 g1_ctrl が lowcmd を出している（DDS 接続成立）
  3. startup (Passive→FixStand→Velocity) 後に自立している
  4. 前進指令で指定距離だけ実際に進む（閉ループ）
  5. 旋回指令で指定角度だけ実際に回る（閉ループ）
  6. 停止後も転倒していない
  7. Passive へ戻せる

使い方:
    python src/mjlab_ctrl/tests/e2e_check.py [--dist 1.0] [--deg 90]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import joystick_link as jl  # noqa: E402
import mjlab_move  # noqa: E402

RESULTS: list[dict] = []


def record(name: str, ok: bool, detail) -> bool:
    RESULTS.append({"name": name, "ok": bool(ok), "detail": detail})
    print(f"  [{'ok' if ok else 'FAIL'}] {name}: {detail}")
    return bool(ok)


def upright(st: dict, min_z: float = 0.65, max_tilt: float = 0.35) -> bool:
    return (st["pos"][2] >= min_z
            and abs(st["rpy"][0]) <= max_tilt
            and abs(st["rpy"][1]) <= max_tilt)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="公式スタック通し検査")
    ap.add_argument("--dist", type=float, default=1.0, help="前進距離 [m]")
    ap.add_argument("--dist-tol", type=float, default=0.30, help="前進の許容誤差 [m]")
    ap.add_argument("--deg", type=float, default=90.0, help="旋回角 [deg]")
    ap.add_argument("--deg-tol", type=float, default=20.0, help="旋回の許容誤差 [deg]")
    ap.add_argument("--vx", type=float, default=0.35)
    ap.add_argument("--wz", type=float, default=0.6)
    ap.add_argument("--wait", type=float, default=90.0, help="スタック起動待ち [s]")
    ap.add_argument("--json", default="", help="結果を書き出す JSON パス")
    args = ap.parse_args(argv)

    mv = mjlab_move.MjlabMover(rate_hz=20.0, verbose=True)
    try:
        print("[1] チャンネル確認")
        ready = mv.js.wait_ready(timeout=args.wait)
        record("仮想リモコン応答 (udp 5570)", ready, "pong" if ready else "応答なし")
        if not ready:
            return 1
        st0 = mv.state(timeout=5.0)
        record("GT テレメトリ受信 (udp 5571)", st0 is not None,
               f"t={st0['t']:.2f}" if st0 else "受信なし")
        if st0 is None:
            return 1

        print("[2] 公式コントローラの DDS 接続")
        ctrl_ok = mv.js.wait_for_ctrl(timeout=args.wait)
        status = mv.js.status() or {}
        sim = status.get("sim") or {}
        record("g1_ctrl が rt/lowcmd を発行", ctrl_ok,
               f"cmd_count={sim.get('cmd_count')}")
        if not ctrl_ok:
            return 1

        print("[3] 起立シーケンス (Passive → FixStand → Velocity)")
        started = mv.startup(stand_settle=3.0, settle=2.5)
        record("startup 完了", started, "ok" if started else "失敗")
        st = mv.state(timeout=3.0)
        stand_ok = st is not None and upright(st)
        record("起立姿勢を維持", stand_ok,
               f"z={st['pos'][2]:.3f} roll={st['rpy'][0]:+.3f} pitch={st['rpy'][1]:+.3f}"
               if st else "状態取得不能")
        if not (started and stand_ok):
            return 1

        print(f"[4] 前進 {args.dist:.2f} m (閉ループ)")
        fwd = mv.forward(args.dist, vx=args.vx)
        err = abs(fwd.get("error", 9.9))
        record("前進距離が許容内", err <= args.dist_tol,
               f"実測 {fwd.get('achieved', 0):+.3f}m 誤差 {fwd.get('error', 0):+.3f}m "
               f"(許容 ±{args.dist_tol}m)")
        st = mv.state(timeout=3.0)
        record("前進後も自立", st is not None and upright(st),
               f"z={st['pos'][2]:.3f}" if st else "状態取得不能")

        print(f"[5] 旋回 {args.deg:.1f}° (閉ループ)")
        trn = mv.turn(args.deg, wz=args.wz)
        derr = abs(trn.get("error", 999.0))
        record("旋回角が許容内", derr <= args.deg_tol,
               f"実測 {trn.get('achieved', 0):+.1f}° 誤差 {trn.get('error', 0):+.1f}° "
               f"(許容 ±{args.deg_tol}°)")
        st = mv.state(timeout=3.0)
        record("旋回後も自立", st is not None and upright(st),
               f"z={st['pos'][2]:.3f}" if st else "状態取得不能")

        print("[6] 脱力 (→ Passive)")
        mv.passive()
        reply = mv.js.status()
        record("Passive 指令を送信", reply is not None and reply.get("ok"),
               "ok" if reply else "応答なし")
    finally:
        mv.close()

    ok = all(r["ok"] for r in RESULTS)
    summary = {"pass": ok, "checks": RESULTS}
    if args.json:
        Path(args.json).write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    print()
    failed = [r["name"] for r in RESULTS if not r["ok"]]
    if failed:
        print(f"=== E2E FAIL: {len(failed)}/{len(RESULTS)} 項目が不合格 ===")
        for f in failed:
            print(f"  - {f}")
        return 2
    print(f"=== E2E PASS: {len(RESULTS)}/{len(RESULTS)} 項目合格 ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
