#!/usr/bin/env python3
"""公式 g1_ctrl を「仮想リモコン」で操作する CLI（ゲームパッド不要）。

公式コントローラの FSM 遷移（extern/unitree_rl_mjlab/deploy/robots/g1/config/config.yaml）:

    Passive  --[L2 + up]--> FixStand  --[R2 + A]--> Velocity
    Velocity --[R1 + A]--> Mimic_Dance1_subject2
    *        --[L2 + B]--> Passive

例:
    python src/mjlab_ctrl/mjlab_joystick.py status
    python src/mjlab_ctrl/mjlab_joystick.py fixstand      # 起立
    python src/mjlab_ctrl/mjlab_joystick.py velocity      # 速度追従ポリシー ON
    python src/mjlab_ctrl/mjlab_joystick.py drive --vx 0.4 --seconds 5
    python src/mjlab_ctrl/mjlab_joystick.py turn --wz 0.6 --seconds 4
    python src/mjlab_ctrl/mjlab_joystick.py stop
    python src/mjlab_ctrl/mjlab_joystick.py passive       # 脱力
    python src/mjlab_ctrl/mjlab_joystick.py startup       # fixstand→velocity 一括
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import joystick_link as jl  # noqa: E402


def cmd_status(js: jl.MjlabJoystick, args) -> int:
    reply = js.send({"cmd": "ping"})
    if not reply:
        print(f"[joystick] 応答なし: {js.target[0]}:{js.target[1]} "
              "(mjlab_sim.py が起動しているか確認してください)", file=sys.stderr)
        return 1
    print(json.dumps(reply, ensure_ascii=False, indent=2))
    return 0


def cmd_fsm(js: jl.MjlabJoystick, args) -> int:
    target = args.target
    reply = js.fsm(target, hold_ms=args.hold_ms, tap_ms=args.tap_ms)
    if not reply or not reply.get("ok"):
        print(f"[joystick] FSM 遷移 '{target}' 失敗: {reply}", file=sys.stderr)
        return 1
    print(f"[joystick] FSM: {jl.FSM_MACROS[target]['desc']} を送信しました")
    if args.settle > 0:
        time.sleep(args.settle)
    return 0


def cmd_startup(js: jl.MjlabJoystick, args) -> int:
    """Passive → FixStand →（物理再開）→ Velocity を一括で。"""
    ok = js.startup(stand_settle=args.stand_settle, settle=args.settle)
    if not ok:
        return 1
    print("[joystick] 起立完了。速度指令を受け付けます "
          "(例: mjlab_joystick.py drive --vx 0.4 --seconds 5)")
    return 0


def cmd_pause(js: jl.MjlabJoystick, args) -> int:
    reply = js.pause() if args.sub == "pause" else js.resume()
    if not reply or not reply.get("ok"):
        print(f"[joystick] 失敗: {reply}", file=sys.stderr)
        return 1
    print(f"[joystick] sim 物理: {'一時停止' if reply.get('paused') else '実行中'}")
    return 0


def cmd_vel(js: jl.MjlabJoystick, args) -> int:
    reply = js.velocity(args.vx, args.vy, args.wz, ttl=args.ttl)
    if not reply or not reply.get("ok"):
        print(f"[joystick] 速度指令失敗: {reply}", file=sys.stderr)
        return 1
    print(f"[joystick] vel vx={args.vx} vy={args.vy} wz={args.wz} ttl={args.ttl}")
    return 0


def cmd_drive(js: jl.MjlabJoystick, args) -> int:
    print(f"[joystick] drive vx={args.vx} vy={args.vy} wz={args.wz} "
          f"for {args.seconds}s @{args.rate}Hz")
    js.drive(args.vx, args.vy, args.wz, seconds=args.seconds, rate_hz=args.rate)
    if not args.keep:
        js.stop()
        print("[joystick] stop")
    return 0


def cmd_stop(js: jl.MjlabJoystick, args) -> int:
    reply = js.stop()
    print("[joystick] stop" if reply and reply.get("ok") else f"[joystick] 失敗: {reply}")
    return 0 if reply and reply.get("ok") else 1


def cmd_system_reset(js: jl.MjlabJoystick, args) -> int:
    reply = js.send({"cmd": "system_reset"})
    if not reply or not reply.get("ok"):
        print(f"[joystick] system-reset 失敗: {reply}", file=sys.stderr)
        return 1
    print("[joystick] システムリセットを要求しました (ロボットと部長を初期配置へ → 対話開始)")
    return 0


def cmd_reset(js: jl.MjlabJoystick, args) -> int:
    reply = js.reset()
    if not reply or not reply.get("ok"):
        print(f"[joystick] reset 失敗: {reply}", file=sys.stderr)
        return 1
    print(f"[joystick] sim を初期姿勢に戻しました (base z={reply.get('base_z'):.3f}, 一時停止中)"
          "\n  → 立て直すには: mjlab_joystick.py startup")
    return 0


def cmd_band(js: jl.MjlabJoystick, args) -> int:
    enable = not args.off
    reply = js.band(enable)
    if not reply or not reply.get("ok"):
        print(f"[joystick] band 切替失敗: {reply}", file=sys.stderr)
        return 1
    print(f"[joystick] sim 吊り紐: {'ON' if enable else 'OFF (接地)'}")
    return 0


def cmd_press(js: jl.MjlabJoystick, args) -> int:
    reply = js.send({"cmd": "press", "hold": args.hold, "tap": args.tap,
                     "hold_ms": args.hold_ms, "tap_ms": args.tap_ms})
    print(json.dumps(reply, ensure_ascii=False))
    return 0 if reply and reply.get("ok") else 1


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="公式 g1_ctrl 用 仮想リモコン CLI",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--host", default=jl.DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=jl.DEFAULT_JOY_PORT)
    ap.add_argument("--hold-ms", type=int, default=300, help="修飾キー先行保持時間")
    ap.add_argument("--tap-ms", type=int, default=200, help="タップ保持時間")
    sub = ap.add_subparsers(dest="sub", required=True)

    sub.add_parser("status", help="sim の仮想リモコン状態を表示").set_defaults(func=cmd_status)

    for name in ("fixstand", "velocity", "mimic", "passive"):
        p = sub.add_parser(name, help=jl.FSM_MACROS[name]["desc"])
        p.add_argument("--settle", type=float,
                       default=3.0 if name == "fixstand" else 1.0,
                       help="送信後の待機秒")
        p.set_defaults(func=cmd_fsm, target=name)

    p = sub.add_parser("startup", help="fixstand → velocity を一括実行")
    p.add_argument("--stand-settle", type=float, default=3.0)
    p.add_argument("--settle", type=float, default=2.0)
    p.set_defaults(func=cmd_startup)

    p = sub.add_parser("vel", help="速度を 1 回だけ設定 (TTL 付き)")
    p.add_argument("--vx", type=float, default=0.0)
    p.add_argument("--vy", type=float, default=0.0)
    p.add_argument("--wz", type=float, default=0.0)
    p.add_argument("--ttl", type=float, default=1.0, help="0=無期限ラッチ")
    p.set_defaults(func=cmd_vel)

    p = sub.add_parser("drive", help="指定秒数だけ速度を送り続ける")
    p.add_argument("--vx", type=float, default=0.0)
    p.add_argument("--vy", type=float, default=0.0)
    p.add_argument("--wz", type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--rate", type=float, default=20.0)
    p.add_argument("--keep", action="store_true", help="終了時に stop しない")
    p.set_defaults(func=cmd_drive)

    p = sub.add_parser("turn", help="drive の別名 (wz だけ指定する用)")
    p.add_argument("--wz", type=float, default=0.5)
    p.add_argument("--vx", type=float, default=0.0)
    p.add_argument("--vy", type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=4.0)
    p.add_argument("--rate", type=float, default=20.0)
    p.add_argument("--keep", action="store_true")
    p.set_defaults(func=cmd_drive)

    sub.add_parser("stop", help="速度を中立へ").set_defaults(func=cmd_stop)

    sub.add_parser("pause", help="sim の物理を一時停止").set_defaults(func=cmd_pause)
    sub.add_parser("resume", help="sim の物理を再開").set_defaults(func=cmd_pause)
    sub.add_parser("reset", help="sim を初期姿勢に戻して一時停止（転倒からの復帰）"
                   ).set_defaults(func=cmd_reset)
    sub.add_parser("system-reset", help="システムリセット: 初期配置へ戻して 5 分の対話を開始 (Backspace と同じ)"
                   ).set_defaults(func=cmd_system_reset)

    p = sub.add_parser("band", help="sim の吊り紐 (--drop-band) を ON/OFF")
    p.add_argument("--off", action="store_true", help="解放して接地させる")
    p.set_defaults(func=cmd_band)

    p = sub.add_parser("press", help="任意のボタン列を押す（デバッグ用）")
    p.add_argument("--hold", nargs="*", default=[], help="先行保持するキー (例: L2)")
    p.add_argument("--tap", nargs="*", default=[], help="タップするキー (例: up)")
    p.set_defaults(func=cmd_press)

    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    js = jl.MjlabJoystick(host=args.host, port=args.port)
    try:
        return args.func(js, args)
    finally:
        js.close()


if __name__ == "__main__":
    raise SystemExit(main())
