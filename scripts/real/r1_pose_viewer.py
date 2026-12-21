#!/usr/bin/env python3
"""r1_pose_viewer.py — R1 実機の関節角を **3D モデルに実時間で映す** (MuJoCo viewer)。

零力矩で手で関節を動かすと、rt/lowstate (~1000 Hz) の q をそのまま
extern/unitree_mujoco の R1 モデルに書き込み 60 fps で描く。**表示専用**
(DDS subscribe のみ、機体へは何も送らない)。

    .venv/bin/python scripts/real/r1_pose_viewer.py              # viewer 窓
    .venv/bin/python scripts/real/r1_pose_viewer.py --no-imu     # 胴体を直立固定 (IMU 姿勢を使わない)
    .venv/bin/python scripts/real/r1_pose_viewer.py --snapshot x.png   # 3 秒観測して 1 枚描いて終了

  * 24 関節 (脚 12 / 腰 2 / 腕 5x2) をモデルの同名 joint に対応付け。
    頭部 2 軸 (slot 29,30) は公開モデルに joint が無いので描けない (端末に角度だけ出す)。
  * 胴体の向きは IMU 四元数 (吊り下げ中の傾きも再現)。位置は z=0.9 に固定 (吊り状態の見た目)。
  * viewer 内: 右ドラッグ回転 / ホイール拡縮 / Esc 終了。
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, "..", ".."))
MODEL_DEFAULT = os.path.join(_ROOT, "extern", "unitree_mujoco", "unitree_robots", "r1", "scene.xml")

# MuJoCo joint 名 → rt/lowstate motor_state スロット (2026-09-25 実機で確認、r1_monitor.py と同じ表)
JOINT_SLOT = {
    "left_hip_pitch_joint": 0, "left_hip_roll_joint": 1, "left_hip_yaw_joint": 2,
    "left_knee_joint": 3, "left_ankle_pitch_joint": 4, "left_ankle_roll_joint": 5,
    "right_hip_pitch_joint": 6, "right_hip_roll_joint": 7, "right_hip_yaw_joint": 8,
    "right_knee_joint": 9, "right_ankle_pitch_joint": 10, "right_ankle_roll_joint": 11,
    "waist_roll_joint": 12, "waist_yaw_joint": 13,
    "left_shoulder_pitch_joint": 15, "left_shoulder_roll_joint": 16, "left_shoulder_yaw_joint": 17,
    "left_elbow_joint": 18, "left_wrist_roll_joint": 19,
    "right_shoulder_pitch_joint": 22, "right_shoulder_roll_joint": 23, "right_shoulder_yaw_joint": 24,
    "right_elbow_joint": 25, "right_wrist_roll_joint": 26,
}
HEAD_SLOTS = (29, 30)
BASE_Z = 0.9

# 頭部 2 軸: 公開モデルには joint が無い (head_pitch_link / head_yaw_link が torso に固定の geom)。
# 読み込み時に XML を書き換えて  torso → head_pitch (y 軸, z=0.255) → head_yaw (z 軸, z=0.3715)  の
# 鎖にする (メッシュ原点と寸法から推定: pitch link = 首の支架, yaw link = 頭本体)。
# スロット対応は暫定 (29=pitch, 30=yaw)。--head-pitch/--head-yaw/--head-zero で差し替え可。
HEAD_XML = """
          <body name="head_pitch_link" pos="-0.006 0.03155 0.255">
            <inertial pos="0 0 0" mass="0.3" diaginertia="0.001 0.001 0.001"/>
            <joint name="head_pitch_joint" pos="0 0 0" axis="0 1 0" range="-3.2 3.2"/>
            <geom type="mesh" contype="0" conaffinity="0" group="1" density="0" rgba="0.79216 0.81961 0.93333 1" mesh="head_pitch_link"/>
            <body name="head_yaw_link" pos="0.0010126 -0.03155 0.1165">
              <inertial pos="0 0 0" mass="0.8" diaginertia="0.003 0.003 0.003"/>
              <joint name="head_yaw_joint" pos="0 0 0" axis="0 0 1" range="-3.2 3.2"/>
              <geom type="mesh" contype="0" conaffinity="0" group="1" density="0" rgba="0.79216 0.81961 0.93333 1" mesh="head_yaw_link"/>
            </body>
          </body>
"""


def load_model_with_head(scene_path: str) -> mujoco.MjModel:
    """scene.xml + R1_C++.xml を文字列で結合し、頭部 geom 4 行を関節付き body に置換して読む。"""
    import re
    d = os.path.dirname(os.path.abspath(scene_path))
    robot = open(os.path.join(d, "R1_C++.xml"), encoding="utf-8").read()
    head_lines = [l for l in robot.splitlines() if 'mesh="head_' in l]
    if len(head_lines) != 4:
        raise RuntimeError(f"unexpected head geom lines: {len(head_lines)}")
    robot = robot.replace(head_lines[0], HEAD_XML, 1)
    for l in head_lines[1:]:
        robot = robot.replace(l + "\n", "", 1)
    robot = robot.replace('meshdir="meshes/"', f'meshdir="{os.path.join(d, "meshes")}/"', 1)
    inner = re.sub(r"^\s*<mujoco[^>]*>", "", robot.strip(), count=1)
    inner = re.sub(r"</mujoco>\s*$", "", inner, count=1)
    scene = open(scene_path, encoding="utf-8").read()
    scene = scene.replace('<include file="R1_C++.xml"/>', inner, 1)
    return mujoco.MjModel.from_xml_string(scene)


def detect_iface() -> str:
    try:
        out = subprocess.run(["ip", "-o", "-4", "addr"], capture_output=True, text=True, timeout=3).stdout
        for line in out.splitlines():
            if " 192.168.123." in line:
                return line.split()[1]
    except Exception:  # noqa: BLE001
        pass
    return "enp132s0"


class LowStateFeed:
    def __init__(self, iface: str):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        ChannelFactoryInitialize(0, iface)
        self.lock = threading.Lock()
        self.q = np.zeros(35)
        self.quat = np.array([1.0, 0.0, 0.0, 0.0])
        self.n = 0
        self.t_last = 0.0
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._cb, 10)

    def _cb(self, m) -> None:
        q = np.fromiter((ms.q for ms in m.motor_state), dtype=float, count=35)
        with self.lock:
            self.q = q
            self.quat = np.array(m.imu_state.quaternion, dtype=float)   # (w, x, y, z)
            self.n += 1
            self.t_last = time.time()

    def snapshot(self):
        with self.lock:
            return self.q.copy(), self.quat.copy(), self.n, self.t_last


def build_index(m: mujoco.MjModel):
    """(qpos アドレス, スロット) の配列と、モデルに無い関節名の一覧。"""
    adr, slot, missing = [], [], []
    for name, s in JOINT_SLOT.items():
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0:
            missing.append(name)
            continue
        adr.append(int(m.jnt_qposadr[j]))
        slot.append(s)
    return np.array(adr, int), np.array(slot, int), missing


def apply(d: mujoco.MjData, adr, slot, q, quat, use_imu: bool, base_adr: int | None, zero=None, sign=None) -> None:
    d.qpos[adr] = q[slot] if zero is None else (q[slot] - zero) * sign
    if base_adr is not None:
        d.qpos[base_adr:base_adr + 3] = (0.0, 0.0, BASE_Z)
        if use_imu and abs(np.linalg.norm(quat) - 1.0) < 0.05:
            d.qpos[base_adr + 3:base_adr + 7] = quat
        else:
            d.qpos[base_adr + 3:base_adr + 7] = (1.0, 0.0, 0.0, 0.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iface", default=None)
    ap.add_argument("--model", default=MODEL_DEFAULT)
    ap.add_argument("--no-imu", action="store_true", help="base orientation fixed upright")
    ap.add_argument("--hz", type=float, default=60.0)
    ap.add_argument("--snapshot", default=None, help="render one PNG offscreen after --snapshot-sec and exit")
    ap.add_argument("--snapshot-sec", type=float, default=3.0)
    ap.add_argument("--head-pitch", type=int, default=29, help="lowstate slot for head pitch (-1: none)")
    ap.add_argument("--head-yaw", type=int, default=30, help="lowstate slot for head yaw (-1: none)")
    ap.add_argument("--head-zero", type=float, nargs=2, default=(0.0, 0.0), metavar=("PITCH0", "YAW0"),
                    help="raw q (rad) that means 'straight' for pitch / yaw")
    ap.add_argument("--head-sign", type=float, nargs=2, default=(1.0, 1.0), metavar=("SP", "SY"))
    ap.add_argument("--no-head", action="store_true", help="use the stock model (head fixed)")
    a = ap.parse_args()

    if a.no_head:
        m = mujoco.MjModel.from_xml_path(a.model)
    else:
        m = load_model_with_head(a.model)
        if a.head_pitch >= 0:
            JOINT_SLOT["head_pitch_joint"] = a.head_pitch
        if a.head_yaw >= 0:
            JOINT_SLOT["head_yaw_joint"] = a.head_yaw
    d = mujoco.MjData(m)
    adr, slot, missing = build_index(m)
    zero, sign = np.zeros(len(slot)), np.ones(len(slot))
    for k, (jn, z0, sg) in enumerate((("head_pitch_joint", a.head_zero[0], a.head_sign[0]),
                                      ("head_yaw_joint", a.head_zero[1], a.head_sign[1]))):
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)
        if j >= 0 and int(m.jnt_qposadr[j]) in adr.tolist():
            i = adr.tolist().index(int(m.jnt_qposadr[j]))
            zero[i], sign[i] = z0, sg
    base_j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
    base_adr = int(m.jnt_qposadr[base_j]) if base_j >= 0 and m.jnt_type[base_j] == mujoco.mjtJoint.mjJNT_FREE else None
    iface = a.iface or detect_iface()
    print(f"[r1pose] model {os.path.relpath(a.model, _ROOT)}  joints mapped {len(adr)}/{len(JOINT_SLOT)}"
          + (f"  missing {missing}" if missing else "") + f"  head: {'stock model, fixed' if a.no_head else f'pitch=slot {a.head_pitch} yaw=slot {a.head_yaw} zero={a.head_zero}'}  DDS iface={iface}", flush=True)
    feed = LowStateFeed(iface)

    if a.snapshot:
        os.environ.setdefault("MUJOCO_GL", "glfw")
        time.sleep(a.snapshot_sec)
        q, quat, n, _ = feed.snapshot()
        apply(d, adr, slot, q, quat, not a.no_imu, base_adr, zero, sign)
        mujoco.mj_forward(m, d)
        m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
        r = mujoco.Renderer(m, 720, 1280)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = (0, 0, BASE_Z - 0.1)
        cam.distance, cam.azimuth, cam.elevation = 2.0, 135, -12
        r.update_scene(d, cam)
        import cv2
        cv2.imwrite(a.snapshot, cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
        print(f"[r1pose] snapshot → {a.snapshot}  (lowstate msgs {n}, head q = {np.degrees(q[list(HEAD_SLOTS)]).round(1)} deg)")
        return 0

    period = 1.0 / a.hz
    with mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        v.cam.lookat[:] = (0, 0, BASE_Z - 0.1)
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.0, 135, -12
        t_rep, n_prev, frames = time.time(), 0, 0
        while v.is_running():
            t0 = time.time()
            q, quat, n, t_last = feed.snapshot()
            apply(d, adr, slot, q, quat, not a.no_imu, base_adr, zero, sign)
            mujoco.mj_forward(m, d)
            v.sync()
            frames += 1
            if t0 - t_rep >= 2.0:
                rate = (n - n_prev) / (t0 - t_rep)
                age = (t0 - t_last) * 1000 if t_last else -1
                hd = np.degrees(q[list(HEAD_SLOTS)])
                print(f"[r1pose] lowstate {rate:5.0f} Hz  age {age:4.0f} ms  render {frames/(t0-t_rep):4.0f} fps  "
                      f"head raw slot29 {hd[0]:+6.1f}  slot30 {hd[1]:+6.1f} deg", flush=True)
                t_rep, n_prev, frames = t0, n, 0
            dt = period - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    return 0


if __name__ == "__main__":
    sys.exit(main())
