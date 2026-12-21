#!/usr/bin/env python3
"""sim と実機で「同じ指令に対して同じ動きになるか」を同一手順で測って比べる。

sim(公式 mjlab スタック) と実機(公式運控 FSM200) は **脚のコントローラが別物**
なので、どこまで同じでどこから違うのかは実測で押さえるしかない。本ツールは
どちらに対しても同じコードで走り、同じ指標を JSON に落とす。

    実機:  --iface enp132s0     (公式運控が起動していること)
    sim :  --iface lo           (run_sim.sh + run_deploy.sh)

--- 計測モード ---
  arm   身振りを rt/arm_sdk で再生し、**指令 q と実測 q の追従**を測る。
        「pose を送ったあと同じ姿勢になるか」の答えはここ。
        指標: 関節ごとの最大/RMS 追従誤差、遅れ [ms]、終端到達誤差。
  gait  歩行中の lowstate を受動的に記録し、**歩容**を測る。
        (実機は手柄/公式ナビで、sim は mjlab_move で歩かせる)
        指標: 歩行周期、膝/股の可動範囲、遊脚の非対称性、IMU の傾き振幅。
  hold  静止指示のまま N 秒記録し、**その場で止まっていられるか**を測る。
        (実機は流れない / sim の mjlab ポリシーは腕を出すと流れる、の確認)

--- 使い方 ---
    PY=.venv/bin/python

    # sim で基準を取る
    $PY src/mjlab_ctrl/fidelity_probe.py arm --iface lo --motion wave --out /tmp/arm_sim.json
    # 実機で同じことをする（公式運控を起動し、必ず吊るか周囲を空けて）
    $PY src/mjlab_ctrl/fidelity_probe.py arm --iface enp132s0 --motion wave --out /tmp/arm_real.json
    # 差分
    $PY src/mjlab_ctrl/fidelity_probe.py compare /tmp/arm_sim.json /tmp/arm_real.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ARM_HW = list(range(15, 29))       # 肩P/R/Y 肘 手首R/P/Y ×左右
LEG_HW = list(range(0, 12))        # 股P/R/Y 膝 足首P/R ×左右
JOINT_NAMES = [
    "L_hip_p", "L_hip_r", "L_hip_y", "L_knee", "L_ank_p", "L_ank_r",
    "R_hip_p", "R_hip_r", "R_hip_y", "R_knee", "R_ank_p", "R_ank_r",
    "waist_y", "waist_r", "waist_p",
    "L_sho_p", "L_sho_r", "L_sho_y", "L_elb", "L_wri_r", "L_wri_p", "L_wri_y",
    "R_sho_p", "R_sho_r", "R_sho_y", "R_elb", "R_wri_r", "R_wri_p", "R_wri_y",
]
FPS = 50


# --------------------------------------------------------------- DDS ラッパ
class Link:
    """rt/lowstate 購読 + rt/arm_sdk 発行（実機/sim 共通）。"""

    def __init__(self, iface: str, domain: int = 0) -> None:
        from unitree_sdk2py.core.channel import (ChannelFactoryInitialize,
                                                 ChannelPublisher, ChannelSubscriber)
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        ChannelFactoryInitialize(domain, iface)
        self._state = {"m": None}
        ChannelSubscriber("rt/lowstate", LowState_).Init(
            lambda m: self._state.__setitem__("m", m), 10)
        self.pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self.pub.Init()
        self.cmd = unitree_hg_msg_dds__LowCmd_()
        self.crc = CRC()

        t0 = time.time()
        while self._state["m"] is None:
            if time.time() - t0 > 5.0:
                raise SystemExit(
                    f"rt/lowstate が来ません (iface={iface})。"
                    "実機なら公式運控が起動しているか、sim なら run_sim.sh を確認。")
            time.sleep(0.1)

    def q(self) -> np.ndarray:
        m = self._state["m"]
        return np.array([m.motor_state[j].q for j in range(29)], dtype=float)

    def dq(self) -> np.ndarray:
        m = self._state["m"]
        return np.array([m.motor_state[j].dq for j in range(29)], dtype=float)

    def imu_rpy(self) -> tuple[float, float, float]:
        m = self._state["m"]
        r = m.imu_state.rpy
        return float(r[0]), float(r[1]), float(r[2])

    def imu_gyro(self) -> np.ndarray:
        return np.array(list(self._state["m"].imu_state.gyroscope), dtype=float)

    def send_arm(self, q29: np.ndarray, weight: float, kp: float, kd: float,
                 joints=ARM_HW) -> None:
        self.cmd.motor_cmd[29].q = float(weight)
        for j in joints:
            mc = self.cmd.motor_cmd[j]
            mc.q = float(q29[j]); mc.dq = 0.0
            mc.kp = kp; mc.kd = kd; mc.tau = 0.0
        self.cmd.crc = self.crc.Crc(self.cmd)
        self.pub.Write(self.cmd)


def load_motion(name: str) -> np.ndarray:
    """arm_sdk_gesture.py と同じ前処理で hw 順の (N,29) を得る。"""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "ag", os.path.join(REPO, "src", "motion", "arm_sdk_gesture.py"))
    ag = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ag)
    hw = ag.load_motion(name)
    if hw is None:
        raise SystemExit(f"動作 '{name}' が data/motions にありません")
    return hw


def lag_ms(cmd: np.ndarray, meas: np.ndarray, max_lag: int = 25) -> float:
    """相互相関で指令→実測の遅れフレーム数を推定し ms で返す。"""
    c = cmd - cmd.mean()
    m = meas - meas.mean()
    if np.allclose(c, 0) or np.allclose(m, 0):
        return float("nan")
    best, best_k = -1e18, 0
    for k in range(max_lag + 1):
        if len(c) - k < 10:
            break
        v = float(np.dot(c[:len(c) - k], m[k:]))
        if v > best:
            best, best_k = v, k
    return best_k * 1000.0 / FPS


# ------------------------------------------------------------------ arm
def probe_arm(link: Link, args) -> dict:
    hw = load_motion(args.motion)
    if args.amp != 1.0:
        hw = hw[0] + args.amp * (hw - hw[0])
    if args.speed != 1.0:
        n2 = max(int(len(hw) / max(args.speed, 0.05)), 2)
        src = np.linspace(0, len(hw) - 1, n2)
        i0 = np.floor(src).astype(int)
        fr = (src - i0)[:, None]
        i1 = np.minimum(i0 + 1, len(hw) - 1)
        hw = hw[i0] * (1 - fr) + hw[i1] * fr

    print(f"[arm] '{args.motion}' amp={args.amp} speed={args.speed} "
          f"kp={args.kp} kd={args.kd} / {len(hw) / FPS:.1f}s")
    base = link.q()
    cmd_log, meas_log, rpy_log = [], [], []

    n_entry = int(args.entry * FPS)
    for i in range(n_entry):                      # 緩入: 現姿勢 → frame0
        a = (i + 1) / n_entry
        link.send_arm(base * (1 - a) + hw[0] * a, min(1.0, (i / FPS) / 0.4),
                      args.kp, args.kd)
        time.sleep(1.0 / FPS)

    for f in hw:                                  # 本再生
        link.send_arm(f, 1.0, args.kp, args.kd)
        cmd_log.append(f.copy())
        meas_log.append(link.q())
        rpy_log.append(link.imu_rpy())
        time.sleep(1.0 / FPS)

    settle = int(0.5 * FPS)                       # 終端で 0.5 秒保持して到達誤差
    for _ in range(settle):
        link.send_arm(hw[-1], 1.0, args.kp, args.kd)
        time.sleep(1.0 / FPS)
    final_meas = link.q()

    for i in range(int(args.exit_s * FPS)):       # weight を返す
        link.send_arm(link.q(), 1.0 - i / (args.exit_s * FPS), args.kp, args.kd)
        time.sleep(1.0 / FPS)

    cmd = np.array(cmd_log)
    meas = np.array(meas_log)
    rpy = np.array(rpy_log)
    err = meas[:, ARM_HW] - cmd[:, ARM_HW]

    per_joint = {}
    for k, j in enumerate(ARM_HW):
        per_joint[JOINT_NAMES[j]] = {
            "max_err": float(np.abs(err[:, k]).max()),
            "rms_err": float(np.sqrt((err[:, k] ** 2).mean())),
            "lag_ms": lag_ms(cmd[:, j], meas[:, j]),
            "cmd_range": float(cmd[:, j].max() - cmd[:, j].min()),
            "final_err": float(final_meas[j] - hw[-1][j]),
        }
    return {
        "mode": "arm", "motion": args.motion, "amp": args.amp, "speed": args.speed,
        "kp": args.kp, "kd": args.kd, "frames": int(len(hw)),
        "arm_max_err": float(np.abs(err).max()),
        "arm_rms_err": float(np.sqrt((err ** 2).mean())),
        "arm_final_err_max": float(max(abs(v["final_err"]) for v in per_joint.values())),
        "lag_ms_median": float(np.nanmedian([v["lag_ms"] for v in per_joint.values()])),
        "base_roll_amp": float(rpy[:, 0].max() - rpy[:, 0].min()),
        "base_pitch_amp": float(rpy[:, 1].max() - rpy[:, 1].min()),
        "base_pitch_max": float(np.abs(rpy[:, 1]).max()),
        "per_joint": per_joint,
    }


# ------------------------------------------------------------------ gait
def probe_gait(link: Link, args) -> dict:
    """歩行中の lowstate を受動記録して歩容を測る（外部で歩かせること）。"""
    print(f"[gait] {args.seconds}s 記録します。いま歩かせてください…")
    q_log, dq_log, rpy_log, gyro_log = [], [], [], []
    n = int(args.seconds * FPS)
    for _ in range(n):
        q_log.append(link.q())
        dq_log.append(link.dq())
        rpy_log.append(link.imu_rpy())
        gyro_log.append(link.imu_gyro())
        time.sleep(1.0 / FPS)
    q = np.array(q_log)
    rpy = np.array(rpy_log)
    gyro = np.array(gyro_log)

    def dominant_period(sig: np.ndarray) -> float:
        s = sig - sig.mean()
        if np.allclose(s, 0):
            return float("nan")
        spec = np.abs(np.fft.rfft(s * np.hanning(len(s))))
        freqs = np.fft.rfftfreq(len(s), d=1.0 / FPS)
        lo = (freqs > 0.3) & (freqs < 4.0)         # 歩行らしい帯域だけ見る
        if not lo.any():
            return float("nan")
        f = freqs[lo][int(np.argmax(spec[lo]))]
        return float(1.0 / f) if f > 0 else float("nan")

    lk, rk = q[:, 3], q[:, 9]                      # 左右の膝
    res = {
        "mode": "gait", "seconds": args.seconds,
        "step_period_s": dominant_period(lk),
        "step_period_s_right": dominant_period(rk),
        "knee_rom_L": float(lk.max() - lk.min()),
        "knee_rom_R": float(rk.max() - rk.min()),
        "knee_mean_L": float(lk.mean()),
        "knee_mean_R": float(rk.mean()),
        "hip_pitch_rom_L": float(q[:, 0].max() - q[:, 0].min()),
        "hip_pitch_rom_R": float(q[:, 6].max() - q[:, 6].min()),
        "ankle_pitch_rom_L": float(q[:, 4].max() - q[:, 4].min()),
        "ankle_pitch_rom_R": float(q[:, 10].max() - q[:, 10].min()),
        "base_roll_amp": float(rpy[:, 0].max() - rpy[:, 0].min()),
        "base_pitch_amp": float(rpy[:, 1].max() - rpy[:, 1].min()),
        "base_pitch_mean": float(rpy[:, 1].mean()),
        "gyro_rms": [float(np.sqrt((gyro[:, i] ** 2).mean())) for i in range(3)],
    }
    return res


# ------------------------------------------------------------------ hold
def probe_hold(link: Link, args) -> dict:
    """静止指示のまま記録。腕を出した姿勢で保持すると流れるかを見る。"""
    hw = None
    if args.motion:
        hw = load_motion(args.motion)
        if args.amp != 1.0:
            hw = hw[0] + args.amp * (hw - hw[0])
        DEF = np.array([0.35, 0.18, 0, 0.87, 0, 0, 0, 0.35, -0.18, 0, 0.87, 0, 0, 0])
        k = int(np.argmax(np.linalg.norm(hw[:, 15:29] - DEF, axis=1)))
        target = hw[k]
        print(f"[hold] '{args.motion}' の最大偏差 frame={k} を {args.seconds}s 保持")
    else:
        print(f"[hold] 腕は現姿勢のまま {args.seconds}s 保持")

    base = link.q()
    rpy_log, q_log = [], []
    n = int(args.seconds * FPS)
    for i in range(n):
        t = i / FPS
        if hw is not None:
            a = min(1.0, t / 2.0)
            link.send_arm(base * (1 - a) + target * a, min(1.0, t / 0.5),
                          args.kp, args.kd)
        rpy_log.append(link.imu_rpy())
        q_log.append(link.q())
        time.sleep(1.0 / FPS)
    if hw is not None:
        for i in range(int(args.exit_s * FPS)):
            link.send_arm(link.q(), 1.0 - i / (args.exit_s * FPS), args.kp, args.kd)
            time.sleep(1.0 / FPS)

    rpy = np.array(rpy_log)
    q = np.array(q_log)
    lk = q[:, 3]
    # 脚が周期的に動いていれば「歩き出している」= 静止できていない
    swing = float(np.sqrt(((lk - lk.mean()) ** 2).mean()))
    return {
        "mode": "hold", "motion": args.motion or "(なし)", "seconds": args.seconds,
        "base_pitch_mean": float(rpy[:, 1].mean()),
        "base_pitch_max": float(np.abs(rpy[:, 1]).max()),
        "base_roll_max": float(np.abs(rpy[:, 0]).max()),
        "yaw_drift_deg": float(math.degrees(rpy[-1, 2] - rpy[0, 2])),
        "knee_rms_motion": swing,
        "walking_detected": bool(swing > 0.05),
    }


# --------------------------------------------------------------- compare
def cmd_compare(args) -> int:
    a = json.load(open(args.a))
    b = json.load(open(args.b))
    if a.get("mode") != b.get("mode"):
        print(f"モードが違います: {a.get('mode')} vs {b.get('mode')}", file=sys.stderr)
        return 1
    print(f"=== {a['mode']} 比較:  A={args.a}   B={args.b} ===")
    keys = [k for k in a if isinstance(a[k], (int, float)) and not isinstance(a[k], bool)]
    print(f"{'指標':<24}{'A':>12}{'B':>12}{'差':>12}")
    for k in keys:
        if k in b and isinstance(b[k], (int, float)):
            d = b[k] - a[k]
            print(f"{k:<24}{a[k]:>12.4f}{b[k]:>12.4f}{d:>+12.4f}")
    if a["mode"] == "arm" and "per_joint" in a and "per_joint" in b:
        print(f"\n{'関節':<10}{'A max誤差':>11}{'B max誤差':>11}{'A 遅れms':>10}{'B 遅れms':>10}")
        for j in a["per_joint"]:
            if j in b["per_joint"]:
                pa, pb = a["per_joint"][j], b["per_joint"][j]
                print(f"{j:<10}{pa['max_err']:>11.3f}{pb['max_err']:>11.3f}"
                      f"{pa['lag_ms']:>10.1f}{pb['lag_ms']:>10.1f}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="sim と実機を同一手順で測って比べる",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    sub = ap.add_subparsers(dest="sub", required=True)

    def common(p):
        p.add_argument("--iface", default="lo", help="sim=lo / 実機=enp132s0 など")
        p.add_argument("--domain", type=int, default=0)
        p.add_argument("--kp", type=float, default=60.0)
        p.add_argument("--kd", type=float, default=1.5)
        p.add_argument("--entry", type=float, default=1.0)
        p.add_argument("--exit", dest="exit_s", type=float, default=1.0)
        p.add_argument("--out", default="", help="結果 JSON の出力先")

    p = sub.add_parser("arm", help="身振り再生時の追従を測る")
    common(p)
    p.add_argument("--motion", default="wave")
    p.add_argument("--amp", type=float, default=1.0)
    p.add_argument("--speed", type=float, default=1.0)
    p.set_defaults(func=probe_arm)

    p = sub.add_parser("gait", help="歩行中の歩容を受動記録する")
    common(p)
    p.add_argument("--seconds", type=float, default=15.0)
    p.set_defaults(func=probe_gait)

    p = sub.add_parser("hold", help="静止保持できるかを測る")
    common(p)
    p.add_argument("--seconds", type=float, default=15.0)
    p.add_argument("--motion", default="", help="指定するとその最大偏差姿勢で保持")
    p.add_argument("--amp", type=float, default=1.0)
    p.set_defaults(func=probe_hold)

    p = sub.add_parser("compare", help="2 つの JSON を並べて差分表示")
    p.add_argument("a"); p.add_argument("b")
    p.set_defaults(func=None)

    args = ap.parse_args(argv)
    if args.sub == "compare":
        return cmd_compare(args)

    link = Link(args.iface, args.domain)
    res = args.func(link, args)
    res["iface"] = args.iface
    print()
    print(json.dumps(res, ensure_ascii=False, indent=2, default=str))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f, ensure_ascii=False, indent=2, default=str)
        print(f"\n→ {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
