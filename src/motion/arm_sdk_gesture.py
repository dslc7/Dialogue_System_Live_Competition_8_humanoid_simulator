#!/usr/bin/env python3
"""arm_sdk_gesture.py — 官方運控(FSM200)のまま上半身手勢を再生 (rt/arm_sdk 直通)。

deploy 不要・モード切替不要: 官方が脚/平衡を保持したまま、腕(+腰)だけを weight 混合で
外部制御できる公式インターフェース。規約は g1_arm7_sdk_dds_example.py と同一:
  rt/arm_sdk に LowCmd_(hg) / motor_cmd[29].q = weight (1=arm_sdk有効, 0=官方に返す) / CRC 必須。

既定は **腕のみ** (hw 15-28)。--waist で腰(12,13,14)も併送 (鞠躬類に必要; 首測は腕のみ推奨)。

使い方 (機体が官方 FSM200 = auto-mjlab → start の後):
  PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
  $PY src/motion/arm_sdk_gesture.py --list
  $PY src/motion/arm_sdk_gesture.py wave                  # 1 動作
  $PY src/motion/arm_sdk_gesture.py point_forward thumbs_up   # 連続
中断: Enter か Ctrl-C → weight を滑らかに返してから終了 (腕は官方姿勢へ戻る)。
"""
import argparse
import json
import os
import sys
import threading
import time

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "src", "safety"))
from joint_limit_guard import JointLimitGuard, MUJOCO_TO_ISAACLAB  # noqa: E402

ARM_HW = list(range(15, 29))          # 肩P/R/Y 肘 腕R/P/Y ×左右
WAIST_HW = [12, 13, 14]               # yaw/roll/pitch
FPS = 50

# 腰 pitch/roll が語義の動作 = 本機(腰俯仰は硬件ロック)では成立しない → 再生拒否。
# march は腿が本体 (deploy 専用)。一覧は configs/waist_pitch_blocked.json にも保存。
BLOCKED = {
    "bow_slight": "鞠躬(腰pitch)", "bow_45": "鞠躬(腰pitch)", "bow_deep": "鞠躬(腰pitch)",
    "bow_apology": "鞠躬(腰pitch)", "lean_forward_interest": "前傾(腰pitch)",
    "lean_back_surprised": "後傾(腰pitch)", "shoulders_slump_dejected": "うなだれ(腰pitch)",
    "nod": "頷き(頸なし)", "deep_nod": "頷き(頸なし)",
    "slow_head_shake_regret": "首振り(頸なし)", "head_tilt_wonder": "首傾げ(頸なし)",
    "march": "腿が本体 (deploy 専用)",
}
try:                                   # configs の共通黒名単も併合 (品質不良の追加分など)
    import json as _j
    BLOCKED.update(_j.load(open(os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "configs", "waist_pitch_blocked.json")))["blocked"])
except Exception:
    pass


def load_motion(name):
    p = os.path.join(REPO, "data", "motions", name, "sample_1.npz")
    if not os.path.exists(p):
        return None
    jp = np.load(p)["jp"].astype(np.float64)          # (N,29) IsaacLab 順
    guard = JointLimitGuard()
    jp = np.stack([guard.clamp_frame(f)[0] for f in jp])
    hw = np.empty_like(jp)                            # IsaacLab → 硬件(MuJoCo/JointIndex)順
    hw[:, MUJOCO_TO_ISAACLAB] = jp
    return hw


SCENE_XML = os.path.join(
    REPO, "extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1.xml")


def com_waist_comp(hw, gain=1.0, limit=0.25):
    """腕姿勢による重心の水平前移を打ち消す腰pitch補正量 (N,) を返す。

    肩角度を代理量にすると「頭上へ挙げた腕」を前挙と誤判定して逆効果になる
    (実測: 両腕前挙90°で CoM +16mm に対し、両腕上挙では -19mm)。
    そこで MuJoCo の実モデルで各フレームの CoM を直接評価し、
    腰pitch感度 [m/rad] で割って必要角度を出す。sim 専用 (実機は腰pitch固定)。
    """
    import mujoco
    m = mujoco.MjModel.from_xml_path(SCENE_XML)
    d = mujoco.MjData(m)

    def com_x(q29, wp_extra=0.0):
        d.qpos[:] = 0.0
        d.qpos[3] = 1.0                     # base quat w
        d.qpos[7:7 + 29] = q29
        d.qpos[7 + 14] += wp_extra
        mujoco.mj_forward(m, d)
        return float(d.subtree_com[0][0])

    ref = com_x(hw[0])                      # 第1フレーム(立位アンカー)を基準に
    sens = (com_x(hw[0], 0.2) - ref) / 0.2  # 腰pitch 感度 [m/rad]
    if abs(sens) < 1e-4:
        return np.zeros(len(hw))
    comp = np.array([np.clip(-gain * (com_x(q) - ref) / sens, -limit, limit)
                     for q in hw])
    return comp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("motions", nargs="*", help="動作名 (data/motions/<name>)")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--iface", default="enp132s0")
    ap.add_argument("--entry", type=float, default=1.5, help="現姿勢→第1帧の緩入秒")
    ap.add_argument("--exit", dest="exit_s", type=float, default=1.5, help="weight 返却秒")
    ap.add_argument("--hold", type=float, default=0.3, help="末帧保持秒")
    ap.add_argument("--kp", type=float, default=60.0)
    ap.add_argument("--kd", type=float, default=1.5)
    ap.add_argument("--vmax", type=float, default=4.0, help="関節速度上限 rad/s (異常帧の保険)")
    ap.add_argument("--no-yaw", action="store_true",
                    help="腰yawも凍結する (既定は yaw=動作再生; roll/pitch=硬件ロックで常時凍結)")
    ap.add_argument("--speed", type=float, default=1.0, help="再生速度倍率 (<1=遅く=動量減=踏歩抑制)")
    ap.add_argument("--amp", type=float, default=1.0, help="振幅倍率 (いまの立ち姿勢基準; <1=控えめ)")
    a = ap.parse_args()

    mdir = os.path.join(REPO, "data", "motions")
    if a.list or not a.motions:
        names = sorted(d for d in os.listdir(mdir)
                       if os.path.exists(os.path.join(mdir, d, "sample_1.npz")))
        # 意味が分からないと選べないので configs/motions.json の説明を併記する
        desc = {}
        try:
            _c = json.load(open(os.path.join(REPO, "configs", "motions.json")))
            desc = {m["name"]: m.get("desc", "") for m in _c.get("motions", _c)}
        except Exception:  # noqa: BLE001
            pass
        print(f"動作 {len(names)} 個 (⛔=本機で成立しない):")
        for n in names:
            mark = "⛔" if n in BLOCKED else "  "
            print(f"  {mark} {n:30s} {desc.get(n, '')}")
        return

    # ARM_SDK_FORCE=1: BLOCKED を無視 (sim では腰 roll/pitch が動くため鞠躬類も検証可)
    force = os.environ.get("ARM_SDK_FORCE") == "1"
    try:                                       # ARM_SDK_COM_COMP=g: CoM 重心補償 (sim 専用)
        com_comp = float(os.environ.get("ARM_SDK_COM_COMP", "0") or 0)
    except ValueError:
        com_comp = 0.0
    seq = []
    for nm in a.motions:
        if nm in BLOCKED and not force:
            print(f"⛔ '{nm}' は本機で成立しない ({BLOCKED[nm]}) — スキップ")
            continue
        hw = load_motion(nm)
        if hw is None:
            print(f"❌ 動作 '{nm}' 無し (--list で一覧)"); return
        if a.speed != 1.0:                        # 時間伸縮 (遅く=動量減→官方の踏歩補正を抑制)
            n2 = max(int(len(hw) / max(a.speed, 0.05)), 2)
            src = np.linspace(0, len(hw) - 1, n2)
            i0 = np.floor(src).astype(int); fr = (src - i0)[:, None]
            i1 = np.minimum(i0 + 1, len(hw) - 1)
            hw = hw[i0] * (1 - fr) + hw[i1] * fr
        if com_comp > 0.0:                      # CoM 補償を腰pitchへ焼き込む
            hw = hw.copy()
            hw[:, 14] = hw[:, 14] + com_waist_comp(hw, gain=com_comp)
        seq.append((nm, hw))
    if not seq:
        print("(再生対象なし)"); return

    joints = ARM_HW + WAIST_HW                    # 腰は常に送る (kp=0 の腰=軟腰の危険を排除):
    print(f"[arm] 腕14=動作再生 / 腰yaw={'凍結' if a.no_yaw else '動作再生'} / 腰roll+pitch=凍結(硬件ロック) / "
          f"kp={a.kp} kd={a.kd} / entry {a.entry}s exit {a.exit_s}s")

    from unitree_sdk2py.core.channel import (ChannelFactoryInitialize, ChannelPublisher,
                                             ChannelSubscriber)
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    ChannelFactoryInitialize(0, a.iface)
    pub = ChannelPublisher("rt/arm_sdk", LowCmd_); pub.Init()
    state = {"m": None}
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda m: state.__setitem__("m", m), 10)
    t0 = time.time()
    while state["m"] is None:
        if time.time() - t0 > 5:
            print("❌ rt/lowstate 無し — 機体/網を確認"); return
        time.sleep(0.1)

    cmd = unitree_hg_msg_dds__LowCmd_()
    crc = CRC()
    dt = 1.0 / FPS

    def cur_pose():
        m = state["m"]
        return np.array([m.motor_state[j].q for j in range(29)], dtype=np.float64)

    waist_hold = cur_pose()[12:15].copy()         # 腕のみモード時: 腰は現位置で保持
    if a.amp != 1.0:
        # ★ 振幅の基準は **いまの立ち姿勢**。動作データの第1フレームではない。
        #   kimodo の動作は全本が同じ第1フレームから始まり、そこは立ち姿勢から肘 1.28 rad も
        #   離れている。第1フレーム基準だと **その最大の一振りだけ amp が掛からず素通し** に
        #   なるので、amp を絞っても足踏みが消えなかった。立ち姿勢基準なら入場ごと縮む。
        #   実測: tap 系など従来 NG だった動作が 22cm → 0.3cm。
        _base = cur_pose()
        seq = [(nm, _base + a.amp * (hw - _base)) for nm, hw in seq]
    # ARM_SDK_WAIST_FULL=1: 腰 roll/pitch も動作再生 (sim 専用; 実機は硬件ロック)
    waist_full = os.environ.get("ARM_SDK_WAIST_FULL") == "1"
    # ARM_SDK_WAIST_COMP=g: 腕の前挙量に比例して腰pitchを後傾させ重心前移を相殺
    #   (sim の velocity 政策が「倒れかけ」と誤認して前に歩き出すのを源から抑える。
    #    実機は腰pitch硬件ロック & FSM200 に此問題無しなので sim 専用)
    try:
        waist_comp = float(os.environ.get("ARM_SDK_WAIST_COMP", "0") or 0)
    except ValueError:
        waist_comp = 0.0
    comp_max = 0.30                                # rad: 後傾の上限 (見た目を壊さない範囲)

    def send(qhw, weight):
        cmd.motor_cmd[29].q = float(weight)
        comp = 0.0
        if waist_comp > 0.0:                      # 腕の前挙量 → 腰の後傾量
            fwd = max(0.0, 0.29 - qhw[15]) + max(0.0, 0.29 - qhw[22])
            comp = -min(comp_max, waist_comp * fwd)
        for j in joints:
            v = qhw[j]
            if (j in (13, 14) and not waist_full) or (j == 12 and a.no_yaw):
                v = waist_hold[j - 12]            # roll/pitch=硬件ロック→常時凍結
            if j == 14 and comp != 0.0:
                v = v + comp
            mc = cmd.motor_cmd[j]
            mc.q = float(v); mc.dq = 0.0
            mc.kp = a.kp; mc.kd = a.kd; mc.tau = 0.0
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)

    stop = {"v": False}

    def key_loop():                                   # Enter/s で中断 → 滑らか返却
        try:
            sys.stdin.readline()
            stop["v"] = True
        except Exception:
            pass
    threading.Thread(target=key_loop, daemon=True).start()

    sent = cur_pose()
    released = {"v": False}

    def release(from_q, secs, to_q=None):
        """weight を落としながら **立ち姿勢へ戻す**。

        姿勢をそのままに weight だけ落とすと、官方が腕を回収した瞬間に既定姿勢まで
        引き戻され、その反動で機体が煽られる(観測マスクも同時に外れるので二重の段差)。
        戻り先 to_q を渡せば、返却が終わったときには既に既定姿勢に居る。"""
        if released["v"]:
            return
        released["v"] = True
        n = max(int(secs * FPS), 1)
        print(f"[arm] weight 返却 ({secs:.1f}s) → 官方が腕を回収")
        q = from_q
        for i in range(n):
            r = (i + 1) / n
            q = from_q if to_q is None else from_q * (1.0 - r) + to_q * r
            send(q, 1.0 - r)
            time.sleep(dt)
        send(q, 0.0)

    stand0 = cur_pose()                           # 返却先 = 身振り開始前の立ち姿勢
    try:
        for nm, hw in seq:
            if stop["v"]:
                break
            n_entry = max(int(a.entry * FPS), 1)
            f0 = hw[0]
            base = cur_pose()
            print(f"[arm] ▶ {nm}: 緩入 {a.entry:.1f}s → 再生 {len(hw)/FPS:.1f}s (Enter=中断)")
            for i in range(n_entry):                  # 緩入: weight は先頭 0.4s で 0→1
                if stop["v"]:
                    break
                r = 0.5 - 0.5 * np.cos(np.pi * (i + 1) / n_entry)
                q = base * (1 - r) + f0 * r
                w = min((i + 1) * dt / 0.4, 1.0)
                send(q, w); sent = q
                time.sleep(dt)
            lim = a.vmax * dt
            for f in hw:                              # 本編 50Hz (帧間速度クランプ)
                if stop["v"]:
                    break
                q = sent + np.clip(f - sent, -lim, lim)
                send(q, 1.0); sent = q
                time.sleep(dt)
            t_h = time.time()
            while time.time() - t_h < a.hold and not stop["v"]:
                send(sent, 1.0); time.sleep(dt)
        release(sent, a.exit_s if not stop["v"] else 0.8, to_q=stand0)
        print("[arm] 完了")
    except KeyboardInterrupt:
        release(sent, 0.8, to_q=stand0)
        print("\n[arm] Ctrl-C — 返却済み")


if __name__ == "__main__":
    main()
