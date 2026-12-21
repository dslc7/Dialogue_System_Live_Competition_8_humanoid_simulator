# SPDX-License-Identifier: Apache-2.0
#
# This file is a modified version of
#   gear_sonic/utils/mujoco_sim/base_sim.py
# from NVIDIA GR00T-WholeBodyControl
#   https://github.com/NVlabs/GR00T-WholeBodyControl
# Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# Licensed under the Apache License, Version 2.0. The full text is in
# LICENSES/Apache-2.0.txt at the root of this repository; see also
# THIRD_PARTY_NOTICES.md.
#
# Changes made for mobile-robot-dialogue-system (2026):
#   - the gear_sonic imports are optional, so the file loads without the
#     GR00T-WholeBodyControl package
#   - control of the user model (the guided person): scene selection, keyboard
#     and gamepad input, movement limits, head turning, facing
#   - navigation markers (drawn in the viewer, received over ZMQ), camera
#     cycling, switching of the streamed camera and a viewer launcher
#   - ZMQ publishing of the ground-truth pelvis pose
"""MuJoCo simulation environment and loop for the G1 (and H1) humanoid robots.

DefaultEnv owns the MuJoCo model/data, computes PD torques from Unitree SDK
commands, steps physics, and publishes observations back via the SDK bridge.
BaseSimulator wraps DefaultEnv with rate-limiting and viewer/image update loops.
"""

import os
import pathlib
from pathlib import Path
import pickle
import tempfile
from threading import Lock, Thread, Event
import time
import json as _json
import math as _math
from typing import Dict
import xml.etree.ElementTree as ET

import mujoco
import mujoco.viewer
import numpy as np
import struct as _struct
import zmq as _zmq
from scipy.spatial.transform import Rotation
from unitree_sdk2py.core.channel import ChannelFactoryInitialize

# gear_sonic パッケージは gear-sonic 世代のフル機能 (WBC/接触計測/橋) にだけ必要。
# 公式スタック (mjlab_sim) が借りるのは user 操作メソッド群のみで、そこは
# mujoco/numpy/scipy だけで動く。参賽者環境に gear_sonic は無いので欠けても良い。
try:
    from gear_sonic.utils.mujoco_sim.metric_utils import check_contact, check_height
    from gear_sonic.utils.mujoco_sim.sim_utils import get_subtree_body_names
    from gear_sonic.utils.mujoco_sim.unitree_sdk2py_bridge import ElasticBand, UnitreeSdk2Bridge
    from gear_sonic.utils.mujoco_sim.robot import Robot
except ImportError:                                  # 参賽者環境 (公式スタックのみ)
    check_contact = check_height = get_subtree_body_names = None
    ElasticBand = UnitreeSdk2Bridge = Robot = None
try:
    from gear_sonic.utils.mujoco_sim.robot_visibility import check_robot_in_user_view as _check_visibility
except ImportError:
    _check_visibility = None

GEAR_SONIC_ROOT = Path(os.path.abspath(__file__)).parent.parent.parent.parent


class DefaultEnv:
    """Base environment class that handles simulation environment setup and step"""

    def __init__(
        self,
        config: Dict[str, any],
        env_name: str = "default",
        camera_configs: Dict[str, any] = {},
        onscreen: bool = False,
        offscreen: bool = False,
        enable_image_publish: bool = False,
    ):
        self.config = config
        self.env_name = env_name
        self.robot = Robot(self.config)
        self.num_body_dof = self.robot.NUM_JOINTS
        self.num_hand_dof = self.robot.NUM_HAND_JOINTS
        self.sim_dt = self.config["SIMULATE_DT"]
        self.obs = None
        self.torques = np.zeros(self.num_body_dof + self.num_hand_dof * 2)
        self.torque_limit = np.array(self.robot.MOTOR_EFFORT_LIMIT_LIST)
        self.camera_configs = camera_configs

        self.reward_lock = Lock()
        self.unitree_bridge = None
        self.onscreen = onscreen

        self.init_scene()
        self.last_reward = 0
        self._camera_index = 0
        self._init_user_ctl()   # user model 対話操作 (衝突防止/転頭/Xbox 手柄)
        self._active_stream  = "user_eye"
        self._viewer_proc    = None
        self._viewer_last_t  = 0.0

        self.offscreen = offscreen
        if self.offscreen:
            self.init_renderers()
        self.image_dt = self.config.get("IMAGE_DT", 0.033333)
        self.image_publish_process = None

    def start_image_publish_subprocess(self, start_method: str = "spawn", camera_port: int = 5555):
        from gear_sonic.utils.mujoco_sim.image_publish_utils import ImagePublishProcess

        if len(self.camera_configs) == 0:
            print(
                "Warning: No camera configs provided, image publishing subprocess will not be started"
            )
            return
        start_method = self.config.get("MP_START_METHOD", "spawn")
        self.image_publish_process = ImagePublishProcess(
            camera_configs=self.camera_configs,
            image_dt=self.image_dt,
            zmq_port=camera_port,
            start_method=start_method,
            verbose=self.config.get("verbose", False),
        )
        self.image_publish_process.start_process()

    def _get_dof_indices_by_class(self):
        with tempfile.NamedTemporaryFile(mode="w+", delete=False, suffix=".xml") as f:
            mujoco.mj_saveLastXML(f.name, self.mj_model)
            temp_xml_path = f.name

        try:
            tree = ET.parse(temp_xml_path)
            root = tree.getroot()

            joint_class_map = {}
            for joint_element in root.findall(".//joint[@class]"):
                joint_name = joint_element.get("name")
                joint_class = joint_element.get("class")
                if joint_name and joint_class:
                    joint_id = mujoco.mj_name2id(
                        self.mj_model, mujoco.mjtObj.mjOBJ_JOINT, joint_name
                    )
                    if joint_id != -1:
                        dof_adr = self.mj_model.jnt_dofadr[joint_id]
                        if joint_class not in joint_class_map:
                            joint_class_map[joint_class] = []
                        joint_class_map[joint_class].append(dof_adr)
        finally:
            os.remove(temp_xml_path)

        return joint_class_map

    def _get_default_dof_properties(self):
        with tempfile.NamedTemporaryFile(mode="w+", delete=False, suffix=".xml") as f:
            mujoco.mj_saveLastXML(f.name, self.mj_model)
            temp_xml_path = f.name

        try:
            tree = ET.parse(temp_xml_path)
            root = tree.getroot()

            default_dof_properties = {}
            for default_element in root.findall(".//default/default[@class]"):
                class_name = default_element.get("class")
                joint_element = default_element.find("joint")
                if class_name and joint_element is not None:
                    properties = {}
                    if "damping" in joint_element.attrib:
                        properties["damping"] = float(joint_element.get("damping"))
                    if "armature" in joint_element.attrib:
                        properties["armature"] = float(joint_element.get("armature"))
                    if "frictionloss" in joint_element.attrib:
                        properties["frictionloss"] = float(joint_element.get("frictionloss"))

                    if properties:
                        default_dof_properties[class_name] = properties
        finally:
            os.remove(temp_xml_path)

        return default_dof_properties

    def init_scene(self):
        """Initialize the default robot scene"""
        xml_path = str(pathlib.Path(GEAR_SONIC_ROOT) / self.config["ROBOT_SCENE"])
        # user モデル選択: 既定は実写アバター(黒スーツ・眼鏡)。
        #   USER_MODEL=simple → 従来の簡易カプセル人形
        #   USER_MODEL=avatar (既定) → scene_43dof_avatar.xml
        _um = os.environ.get("USER_MODEL", "avatar").lower()
        if _um in ("avatar", "3d", "real"):
            _av = xml_path.replace("scene_43dof.xml", "scene_43dof_avatar.xml")
            if _av != xml_path and os.path.exists(_av):
                xml_path = _av
                print(f"[user] 実写アバターを使用 (USER_MODEL=simple で簡易人形)", flush=True)
        else:
            print(f"[user] 簡易人形を使用 (USER_MODEL={_um})", flush=True)
        self.mj_model = mujoco.MjModel.from_xml_path(xml_path)
        self.mj_data = mujoco.MjData(self.mj_model)
        self.mj_model.opt.timestep = self.sim_dt
        self.torso_index = mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
        self.root_body = "pelvis"
        self.root_body_id = self.mj_model.body(self.root_body).id
        try:
            self._foot_ids = (int(self.mj_model.body("left_ankle_roll_link").id),
                              int(self.mj_model.body("right_ankle_roll_link").id))
        except Exception:
            self._foot_ids = None

        # 真値(ground-truth)パブリッシャ: pelvis のワールド姿勢を ZMQ:5560 で配信。
        # SONICデプロイには位置オドメトリが無い(base_trans_measured は死)ため、
        # ナビ精度を正確に測るための真値をシムから直接出す(topic=b"gt", struct 7f = xyz+quat[wxyz])。
        try:
            self._gt_sock = _zmq.Context.instance().socket(_zmq.PUB)
            self._gt_sock.bind("tcp://*:5560")
        except Exception:
            self._gt_sock = None

        # ナビ可視化マーカー受信(topic=b"viz" JSON: {target:[x,y],facing:deg,path:[[x,y]..],seg:[x,y]})
        # → update_viewer() でシーンに 3D マーカー(地面の目標円+向き矢印+経路線)を描く。
        try:
            self._viz_sock = _zmq.Context.instance().socket(_zmq.SUB)
            self._viz_sock.bind("tcp://*:5561")
            self._viz_sock.setsockopt(_zmq.SUBSCRIBE, b"viz")
        except Exception:
            self._viz_sock = None
        self._viz_markers = None

        self.joint_class_map = self._get_dof_indices_by_class()

        self.perform_sysid_search = self.config.get("perform_sysid_search", False)

        # Check for static root link (fixed base)
        self.use_floating_root_link = "floating_base_joint" in [
            self.mj_model.joint(i).name for i in range(self.mj_model.njnt)
        ]
        self.use_constrained_root_link = "constrained_base_joint" in [
            self.mj_model.joint(i).name for i in range(self.mj_model.njnt)
        ]

        # MuJoCo qpos/qvel arrays start with root DOFs before joint DOFs:
        # floating base has 7 qpos (pos + quat) and 6 qvel (lin + ang velocity)
        if self.use_floating_root_link:
            self.qpos_offset = 7
            self.qvel_offset = 6
        else:
            if self.use_constrained_root_link:
                self.qpos_offset = 1
                self.qvel_offset = 1
            else:
                raise ValueError(
                    "No root link found --"
                    "The absolute static root will make the simulation unstable."
                )

        # Enable the elastic band
        if self.config["ENABLE_ELASTIC_BAND"] and self.use_floating_root_link:
            self.elastic_band = ElasticBand()
            # Sync band target xy to robot's initial position; z=1 is the hang point
            self.elastic_band.point = np.array([
                self.mj_model.qpos0[0],
                self.mj_model.qpos0[1],
                1.0,
            ])
            # Patch Advance so angular correction is relative to the initial quat,
            # not identity — prevents massive torque when robot starts rotated.
            _init_q_wxyz = self.mj_model.qpos0[3:7].copy()  # [w,x,y,z]
            _init_rot = Rotation.from_quat([_init_q_wxyz[1], _init_q_wxyz[2],
                                            _init_q_wxyz[3], _init_q_wxyz[0]])
            _eb = self.elastic_band
            def _advance(pose, _eb=_eb, _init_rot=_init_rot):
                pos, lin_vel, ang_vel = pose[0:3], pose[7:10], pose[10:13]
                dx = _eb.point - pos
                f = _eb.kp_pos * (dx + np.array([0, 0, _eb.length])) + _eb.kd_pos * (0 - lin_vel)
                q = pose[3:7]
                cur_rot = Rotation.from_quat([q[1], q[2], q[3], q[0]])
                rotvec = (cur_rot * _init_rot.inv()).as_rotvec()
                torque = -_eb.kp_ang * rotvec - _eb.kd_ang * ang_vel
                return np.concatenate([f, torque])
            self.elastic_band.Advance = _advance
            if "g1" in self.config["ROBOT_TYPE"]:
                if self.config["enable_waist"]:
                    self.band_attached_link = self.mj_model.body("pelvis").id
                else:
                    self.band_attached_link = self.mj_model.body("torso_link").id
            elif "h1" in self.config["ROBOT_TYPE"]:
                self.band_attached_link = self.mj_model.body("torso_link").id
            else:
                self.band_attached_link = self.mj_model.body("base_link").id

            if self.onscreen:
                _orig_cb = self.elastic_band.MujuocoKeyCallback
                def _key_cb(key):
                    if key == ord('C') or key == ord('c'):
                        self.cycle_camera()
                    elif key in (262, 263, 264, 265, 266, 267):
                        self.move_user(key)
                    elif key in (87, 83, 65, 68):         # WASD 別名 (W前 S後 A左転 D右転)
                        self.move_user({87: 265, 83: 264, 65: 263, 68: 262}[key])
                    elif key == ord('Q'):                 # 転頭 左
                        self.turn_user_head(self.HEAD_STEP)
                    elif key == ord('E'):                 # 転頭 右
                        self.turn_user_head(-self.HEAD_STEP)
                    elif key == 32:
                        self.toggle_user_facing()
                    elif key == 92:  # ]
                        self.toggle_stream_camera()
                    elif key == ord('p') or key == ord('P'):
                        self.launch_viewer()
                    else:
                        _orig_cb(key)
                self.viewer = mujoco.viewer.launch_passive(
                    self.mj_model,
                    self.mj_data,
                    key_callback=_key_cb,
                    show_left_ui=False,
                    show_right_ui=False,
                )
            else:
                mujoco.mj_forward(self.mj_model, self.mj_data)
                self.viewer = None
        else:
            if self.onscreen:
                def _key_cb(key):
                    if key == ord('C') or key == ord('c'):
                        self.cycle_camera()
                    elif key in (262, 263, 264, 265, 266, 267):
                        self.move_user(key)
                    elif key in (87, 83, 65, 68):         # WASD 別名 (W前 S後 A左転 D右転)
                        self.move_user({87: 265, 83: 264, 65: 263, 68: 262}[key])
                    elif key == ord('Q'):                 # 転頭 左
                        self.turn_user_head(self.HEAD_STEP)
                    elif key == ord('E'):                 # 転頭 右
                        self.turn_user_head(-self.HEAD_STEP)
                    elif key == 32:
                        self.toggle_user_facing()
                    elif key == 92:  # ]
                        self.toggle_stream_camera()
                    elif key == ord('p') or key == ord('P'):
                        self.launch_viewer()
                self.viewer = mujoco.viewer.launch_passive(
                    self.mj_model, self.mj_data,
                    key_callback=_key_cb,
                    show_left_ui=False, show_right_ui=False
                )
            else:
                mujoco.mj_forward(self.mj_model, self.mj_data)
                self.viewer = None

        if self.viewer:
            # 俯瞰全屋の遠景固定カメラ: 部屋全体(x -0.5..9.5, y -2..3)が常に入り、ロボットが
            # どのwaypointに居ても画面内に収まる。位置誤差の視覚計測(格子点キャリブレーション)
            # にも最適。 room center=(4.5, 0.5)。
            self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.viewer.cam.azimuth = 90      # +y(奥棚側)が画面上, 観客側が画面下
            self.viewer.cam.elevation = -78   # ほぼ真上から(少し角度を残して立体感)
            self.viewer.cam.distance = 10.5   # 長手10mの部屋全体が収まる距離
            self.viewer.cam.lookat = np.array([4.5, 0.5, 0.3])  # 部屋中心

        self.body_joint_index = []
        self.left_hand_index = []
        self.right_hand_index = []
        for i in range(self.mj_model.njnt):
            name = self.mj_model.joint(i).name
            if any(
                [
                    part_name in name
                    for part_name in ["hip", "knee", "ankle", "waist", "shoulder", "elbow", "wrist"]
                ]
            ):
                self.body_joint_index.append(i)
            elif "left_hand" in name:
                self.left_hand_index.append(i)
            elif "right_hand" in name:
                self.right_hand_index.append(i)

        assert len(self.body_joint_index) == self.robot.NUM_JOINTS
        assert len(self.left_hand_index) == self.robot.NUM_HAND_JOINTS
        assert len(self.right_hand_index) == self.robot.NUM_HAND_JOINTS

        self.body_joint_index = np.array(self.body_joint_index)
        self.left_hand_index = np.array(self.left_hand_index)
        self.right_hand_index = np.array(self.right_hand_index)

    def init_renderers(self):
        self.renderers = {}
        for camera_name, camera_config in self.camera_configs.items():
            renderer = mujoco.Renderer(
                self.mj_model, height=camera_config["height"], width=camera_config["width"]
            )
            self.renderers[camera_name] = renderer

    def compute_body_torques(self) -> np.ndarray:
        # PD control: tau = tau_ff + kp * (q_des - q) + kd * (dq_des - dq)
        body_torques = np.zeros(self.num_body_dof)
        if self.unitree_bridge is not None and self.unitree_bridge.low_cmd:
            for i in range(self.unitree_bridge.num_body_motor):
                if self.unitree_bridge.use_sensor:
                    body_torques[i] = (
                        self.unitree_bridge.low_cmd.motor_cmd[i].tau
                        + self.unitree_bridge.low_cmd.motor_cmd[i].kp
                        * (self.unitree_bridge.low_cmd.motor_cmd[i].q - self.mj_data.sensordata[i])
                        + self.unitree_bridge.low_cmd.motor_cmd[i].kd
                        * (
                            self.unitree_bridge.low_cmd.motor_cmd[i].dq
                            - self.mj_data.sensordata[i + self.unitree_bridge.num_body_motor]
                        )
                    )
                else:
                    body_torques[i] = (
                        self.unitree_bridge.low_cmd.motor_cmd[i].tau
                        + self.unitree_bridge.low_cmd.motor_cmd[i].kp
                        * (
                            self.unitree_bridge.low_cmd.motor_cmd[i].q
                            - self.mj_data.qpos[self.body_joint_index[i] + self.qpos_offset - 1]
                        )
                        + self.unitree_bridge.low_cmd.motor_cmd[i].kd
                        * (
                            self.unitree_bridge.low_cmd.motor_cmd[i].dq
                            - self.mj_data.qvel[self.body_joint_index[i] + self.qvel_offset - 1]
                        )
                    )
        return body_torques

    def get_head_pose(self) -> np.ndarray:
        root_pos = self.mj_data.body("torso_link").xpos.copy()
        # Reorder quaternion from MuJoCo [w,x,y,z] to scipy [x,y,z,w]
        root_quat = self.mj_data.body("torso_link").xquat.copy()[[1, 2, 3, 0]]
        head_pos = root_pos + Rotation.from_quat(root_quat).apply(np.array([0.0, 0.0, -0.044]))
        return np.concatenate((head_pos, root_quat))

    def get_root_vel(self) -> np.ndarray:
        return self.mj_data.qvel[:6]

    def compute_hand_torques(self) -> np.ndarray:
        left_hand_torques = np.zeros(self.num_hand_dof)
        right_hand_torques = np.zeros(self.num_hand_dof)
        if self.unitree_bridge is not None and self.unitree_bridge.low_cmd:
            for i in range(self.unitree_bridge.num_hand_motor):
                left_hand_torques[i] = (
                    self.unitree_bridge.left_hand_cmd.motor_cmd[i].tau
                    + self.unitree_bridge.left_hand_cmd.motor_cmd[i].kp
                    * (
                        self.unitree_bridge.left_hand_cmd.motor_cmd[i].q
                        - self.mj_data.qpos[self.left_hand_index[i] + self.qpos_offset - 1]
                    )
                    + self.unitree_bridge.left_hand_cmd.motor_cmd[i].kd
                    * (
                        self.unitree_bridge.left_hand_cmd.motor_cmd[i].dq
                        - self.mj_data.qvel[self.left_hand_index[i] + self.qvel_offset - 1]
                    )
                )
                right_hand_torques[i] = (
                    self.unitree_bridge.right_hand_cmd.motor_cmd[i].tau
                    + self.unitree_bridge.right_hand_cmd.motor_cmd[i].kp
                    * (
                        self.unitree_bridge.right_hand_cmd.motor_cmd[i].q
                        - self.mj_data.qpos[self.right_hand_index[i] + self.qpos_offset - 1]
                    )
                    + self.unitree_bridge.right_hand_cmd.motor_cmd[i].kd
                    * (
                        self.unitree_bridge.right_hand_cmd.motor_cmd[i].dq
                        - self.mj_data.qvel[self.right_hand_index[i] + self.qvel_offset - 1]
                    )
                )
        return np.concatenate((left_hand_torques, right_hand_torques))

    def compute_body_qpos(self) -> np.ndarray:
        body_qpos = np.zeros(self.num_body_dof)
        if self.unitree_bridge is not None and self.unitree_bridge.low_cmd:
            for i in range(self.unitree_bridge.num_body_motor):
                body_qpos[i] = self.unitree_bridge.low_cmd.motor_cmd[i].q
        return body_qpos

    def compute_hand_qpos(self) -> np.ndarray:
        hand_qpos = np.zeros(self.num_hand_dof * 2)
        if self.unitree_bridge is not None and self.unitree_bridge.low_cmd:
            for i in range(self.unitree_bridge.num_hand_motor):
                hand_qpos[i] = self.unitree_bridge.left_hand_cmd.motor_cmd[i].q
                hand_qpos[i + self.num_hand_dof] = self.unitree_bridge.right_hand_cmd.motor_cmd[i].q
        return hand_qpos

    def prepare_obs(self) -> Dict[str, any]:
        obs = {}
        if self.use_floating_root_link:
            obs["floating_base_pose"] = self.mj_data.qpos[:7]
            obs["floating_base_vel"] = self.mj_data.qvel[:6]
            obs["floating_base_acc"] = self.mj_data.qacc[:6]
        else:
            obs["floating_base_pose"] = np.zeros(7)
            obs["floating_base_vel"] = np.zeros(6)
            obs["floating_base_acc"] = np.zeros(6)

        obs["secondary_imu_quat"] = self.mj_data.xquat[self.torso_index]

        pose = np.zeros(13)
        torso_link = self.mj_model.body("torso_link").id
        # mj_objectVelocity returns [ang_vel, lin_vel]; swap to [lin_vel, ang_vel]
        mujoco.mj_objectVelocity(
            self.mj_model, self.mj_data, mujoco.mjtObj.mjOBJ_BODY, torso_link, pose[7:13], 1
        )
        pose[7:10], pose[10:13] = (
            pose[10:13],
            pose[7:10].copy(),
        )
        obs["secondary_imu_vel"] = pose[7:13]

        obs["body_q"] = self.mj_data.qpos[self.body_joint_index + 7 - 1]
        obs["body_dq"] = self.mj_data.qvel[self.body_joint_index + 6 - 1]
        obs["body_ddq"] = self.mj_data.qacc[self.body_joint_index + 6 - 1]
        obs["body_tau_est"] = self.mj_data.actuator_force[self.body_joint_index - 1]
        if self.num_hand_dof > 0:
            obs["left_hand_q"] = self.mj_data.qpos[self.left_hand_index + self.qpos_offset - 1]
            obs["left_hand_dq"] = self.mj_data.qvel[self.left_hand_index + self.qvel_offset - 1]
            obs["left_hand_ddq"] = self.mj_data.qacc[self.left_hand_index + self.qvel_offset - 1]
            obs["left_hand_tau_est"] = self.mj_data.actuator_force[self.left_hand_index - 1]
            obs["right_hand_q"] = self.mj_data.qpos[self.right_hand_index + self.qpos_offset - 1]
            obs["right_hand_dq"] = self.mj_data.qvel[self.right_hand_index + self.qvel_offset - 1]
            obs["right_hand_ddq"] = self.mj_data.qacc[self.right_hand_index + self.qvel_offset - 1]
            obs["right_hand_tau_est"] = self.mj_data.actuator_force[self.right_hand_index - 1]
        obs["time"] = self.mj_data.time
        return obs

    def sim_step(self):
        self.obs = self.prepare_obs()
        self.unitree_bridge.PublishLowState(self.obs)
        if self.unitree_bridge.joystick:
            self.unitree_bridge.PublishWirelessController()
        if self.elastic_band:
            # ファイル信号でバンド解放/再装着(ヘッドレス制御用 = viewer の '9' 相当)。
            # /tmp/g1_drop_band が在れば解放(robot 自立=歩行可)、無ければ再装着(原点へ吊戻し=リセット)。
            _drop = os.path.exists("/tmp/g1_drop_band")
            if _drop and self.elastic_band.enable:
                self.elastic_band.enable = False
                print("[Sim] elastic band RELEASED (/tmp/g1_drop_band)", flush=True)
            elif (not _drop) and (not self.elastic_band.enable):
                # 吊戻し: base を初期姿勢へテレポートしてから吊る(離れた/転倒姿勢を kp=1e4 で
                # 暴力的に引き戻すと数値破綻[zero-norm quat]→sim crash する為、先に瞬間復位)。
                if self.use_floating_root_link:
                    self.mj_data.qpos[0:7] = self.mj_model.qpos0[0:7]
                    self.mj_data.qvel[0:6] = 0.0
                    mujoco.mj_forward(self.mj_model, self.mj_data)
                self.elastic_band.enable = True
                print("[Sim] elastic band RE-ATTACHED (base を原点初期姿勢へ瞬間復位)", flush=True)
            if self.elastic_band.enable and self.use_floating_root_link:
                pose = np.concatenate(
                    [
                        self.mj_data.xpos[self.band_attached_link],
                        self.mj_data.xquat[self.band_attached_link],
                        np.zeros(6),
                    ]
                )
                mujoco.mj_objectVelocity(
                    self.mj_model,
                    self.mj_data,
                    mujoco.mjtObj.mjOBJ_BODY,
                    self.band_attached_link,
                    pose[7:13],
                    0,
                )
                pose[7:10], pose[10:13] = pose[10:13], pose[7:10].copy()
                self.mj_data.xfrc_applied[self.band_attached_link] = self.elastic_band.Advance(pose)
            else:
                self.mj_data.xfrc_applied[self.band_attached_link] = np.zeros(6)
        body_torques = self.compute_body_torques()
        hand_torques = self.compute_hand_torques()
        # -1: actuator array is 0-based while joint indices from the model are 1-based
        self.torques[self.body_joint_index - 1] = body_torques
        if self.num_hand_dof > 0:
            self.torques[self.left_hand_index - 1] = hand_torques[: self.num_hand_dof]
            self.torques[self.right_hand_index - 1] = hand_torques[self.num_hand_dof :]

        self.torques = np.clip(self.torques, -self.torque_limit, self.torque_limit)

        if self.config["FREE_BASE"]:
            # Prepend 6 zeros for the floating-base root DOF actuators
            self.mj_data.ctrl = np.concatenate((np.zeros(6), self.torques))
        else:
            self.mj_data.ctrl = self.torques
        mujoco.mj_step(self.mj_model, self.mj_data)

        self.check_fall()

    def apply_perturbation(self, key):
        perturbation_x_body = 0.0
        perturbation_y_body = 0.0
        if key == "up":
            perturbation_x_body = 1.0
        elif key == "down":
            perturbation_x_body = -1.0
        elif key == "left":
            perturbation_y_body = 1.0
        elif key == "right":
            perturbation_y_body = -1.0

        vel_body = np.array([perturbation_x_body, perturbation_y_body, 0.0])
        vel_world = np.zeros(3)
        base_quat = self.mj_data.qpos[3:7]
        mujoco.mju_rotVecQuat(vel_world, vel_body, base_quat)

        self.mj_data.qvel[0] += vel_world[0]
        self.mj_data.qvel[1] += vel_world[1]
        mujoco.mj_forward(self.mj_model, self.mj_data)

    def update_viewer(self):
        # pelvis ワールド真値を配信(viewer有無に関係なく)
        s = getattr(self, "_gt_sock", None)
        if s is not None:
            p = self.mj_data.xpos[self.root_body_id]; q = self.mj_data.xquat[self.root_body_id]
            try:
                s.send(b"gt" + _struct.pack("<7f", float(p[0]), float(p[1]), float(p[2]),
                                            float(q[0]), float(q[1]), float(q[2]), float(q[3])))
            except Exception:
                pass
            fids = getattr(self, "_foot_ids", None)   # デモ描画用 真値フル状態(topic b"xq")
            if fids is not None:
                try:
                    lc = rc = 0.0
                    for ci in range(self.mj_data.ncon):
                        c = self.mj_data.contact[ci]
                        b1 = int(self.mj_model.geom_bodyid[c.geom1]); b2 = int(self.mj_model.geom_bodyid[c.geom2])
                        if fids[0] in (b1, b2): lc = 1.0
                        if fids[1] in (b1, b2): rc = 1.0
                    lf = self.mj_data.xpos[fids[0]]; rf = self.mj_data.xpos[fids[1]]
                    body = (np.asarray(self.mj_data.qpos, dtype=np.float32).tobytes()
                            + np.asarray([lf[0], lf[1], lf[2], rf[0], rf[1], rf[2], lc, rc],
                                         dtype=np.float32).tobytes())
                    s.send(b"xq" + body)
                except Exception:
                    pass
        if self.viewer is not None:
            self._draw_nav_markers()
            self.viewer.sync()

    def _draw_nav_markers(self):
        """ナビ目標を地面に 3D マーカーで描画(目標円=緑, 最終向き矢印=黄, 計画経路=水色,
        現区間の即時目標=橙)。topic b"viz" の最新JSONを反映。"""
        v = self.viewer
        if v is None:
            return
        s = getattr(self, "_viz_sock", None)
        if s is not None:                                   # 最新の viz メッセージまで読み捨て
            try:
                while True:
                    m = s.recv(_zmq.NOBLOCK)
                    self._viz_markers = _json.loads(m[3:].decode())
            except Exception:
                pass
        scn = v.user_scn
        scn.ngeom = 0
        mk = self._viz_markers
        if not mk:
            return
        ident = np.eye(3).flatten()

        def add_disc(x, y, r, rgba, z=0.02):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CYLINDER,
                                np.array([r, r, 0.010]), np.array([x, y, z]), ident,
                                np.array(rgba, dtype=np.float32))
            scn.ngeom += 1

        def add_line(x0, y0, x1, y1, w, rgba, z=0.03):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3),
                                np.zeros(3), ident, np.array(rgba, dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, w,
                                 np.array([x0, y0, z]), np.array([x1, y1, z]))
            scn.ngeom += 1

        path = mk.get("path") or []
        for i in range(1, len(path)):                       # 計画経路(中线) 水色
            add_line(path[i-1][0], path[i-1][1], path[i][0], path[i][1], 0.020, [0.15, 0.8, 1.0, 0.9])
        seg = mk.get("seg")                                  # 現区間の即時目標 橙(これから歩く先)
        if seg:
            add_disc(seg[0], seg[1], 0.20, [1.0, 0.55, 0.05, 0.9], z=0.025)
        tg = mk.get("target")                                # 最終目標円 緑
        if tg:
            add_disc(tg[0], tg[1], 0.30, [0.1, 1.0, 0.2, 0.45])
            add_disc(tg[0], tg[1], 0.11, [0.1, 1.0, 0.2, 0.95])
            f = mk.get("facing")                             # 最終向き矢印 黄
            if f is not None:
                fr = _math.radians(f)
                add_line(tg[0], tg[1], tg[0] + 0.7 * _math.cos(fr), tg[1] + 0.7 * _math.sin(fr),
                         0.040, [1.0, 0.9, 0.1, 0.97], z=0.05)

    def update_viewer_camera(self):
        if self.viewer is not None:
            if self.viewer.cam.type == mujoco.mjtCamera.mjCAMERA_TRACKING:
                self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            else:
                self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING

    # C キーで切り替えるカメラの順序（固定）
    _CYCLE_CAMS = ["(free)", "ego_view", "user_eye", "counter"]

    def cycle_camera(self):
        """C キーでカメラを順番に切り替える: 自由 → robot 視点 → user 視点 → カウンター"""
        if self.viewer is None:
            return
        self._camera_index = (self._camera_index + 1) % len(self._CYCLE_CAMS)
        name = self._CYCLE_CAMS[self._camera_index]
        if name == "(free)":
            self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            print("[Camera] 自由視角")
        else:
            try:
                self.viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                self.viewer.cam.fixedcamid = self.mj_model.camera(name).id
                labels = {"ego_view": "robot 第一視点", "user_eye": "user 視点", "counter": "カウンター視点"}
                print(f"[Camera] {labels.get(name, name)}")
            except Exception as e:
                print(f"[Camera] {name} 取得失敗: {e}")


    # ── user model 対話操作 (衝突防止 / 転頭 / Xbox 手柄) ─────────────────────────
    #   体の向き: 連続 yaw (rad, 0=+x東, CCW正)。矢印キーは ±90° ステップ、手柄は連続。
    #   転頭    : Q/E (±15°/押) or 手柄 LB/RB (連続)。上限 ±HEAD_MAX。user_eye カメラと
    #             瞳 geom を頭中心まわりに回す → 一人称視点が回り、三人称でも視線が分かる。
    #   衝突    : シーンの静的 box/cylinder(壁/棚/カウンタ/椅子) を model から自動抽出し、
    #             robot(動的, 円柱近似) と合わせて軸別に移動を遮断 → 壁沿いスライドは可能、
    #             貫通は不可能。
    USER_R = 0.30                      # m 体半幅(衝突判定の膨張半径)
    ROBOT_R = 0.40                     # m robot の円柱近似半径
    HEAD_MAX = _math.radians(75.0)     # 転頭の上限(左右)
    HEAD_STEP = _math.radians(15.0)    # Q/E 1押しの角度

    def _init_user_ctl(self):
        """user mocap の操作状態と衝突世界を初期化 (user が居ないシーンでは何もしない)。"""
        self._user_mid = -1
        self._user_head_yaw = 0.0
        uid = mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_BODY, "user")
        if uid < 0:
            return
        mid = self.mj_model.body_mocapid[uid]
        if mid < 0:
            return
        self._user_mid = mid
        q = self.mj_data.mocap_quat[mid]
        self._user_yaw_rad = _math.atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
                                         1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]))
        # user_eye カメラ / 瞳 geom の初期局所配置 (転頭で回す)
        self._user_cam = -1
        try:
            cam = self.mj_model.camera("user_eye")
            self._user_cam = cam.id
            self._user_cam_pos0 = self.mj_model.cam_pos[self._user_cam].copy()
            self._user_cam_quat0 = self.mj_model.cam_quat[self._user_cam].copy()
        except Exception:
            pass
        self._user_eyes = []               # [(geom_id, local_pos0)] 半径<3cm の球=瞳
        for gi in range(self.mj_model.ngeom):
            if (self.mj_model.geom_bodyid[gi] == uid
                    and self.mj_model.geom_type[gi] == mujoco.mjtGeom.mjGEOM_SPHERE
                    and self.mj_model.geom_size[gi][0] < 0.03):
                self._user_eyes.append((gi, self.mj_model.geom_pos[gi].copy()))
        # 静的障害物をシーンから自動抽出 (床/絨毯は z で除外; robot は動的なので別扱い)
        mujoco.mj_forward(self.mj_model, self.mj_data)
        self._user_obs_rects = []          # (x0,x1,y0,y1)
        self._user_obs_cyls = []           # (cx,cy,r)
        m, d = self.mj_model, self.mj_data
        for gi in range(m.ngeom):
            b = m.geom_bodyid[gi]
            if m.body_mocapid[b] >= 0:                     # user 等 mocap 自身は除外
                continue
            if m.body_weldid[b] != 0:                      # 関節を持つ(=robot)系は除外
                continue
            t = m.geom_type[gi]
            x, y, z = d.geom_xpos[gi]
            R9 = d.geom_xmat[gi].reshape(3, 3)
            s = m.geom_size[gi]
            if t == mujoco.mjtGeom.mjGEOM_BOX:
                ext = np.abs(R9) @ s                        # world 半幅
                if z + ext[2] < 0.30 or z - ext[2] > 1.35:  # 人の胴域に無い→無視(床/天井)
                    continue
                self._user_obs_rects.append((x - ext[0], x + ext[0],
                                             y - ext[1], y + ext[1]))
            elif t in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE):
                hz = abs(R9[2, 2]) * s[1] + s[0]
                if z + hz < 0.30 or z - hz > 1.35:
                    continue
                self._user_obs_cyls.append((x, y, float(s[0])))
            elif t == mujoco.mjtGeom.mjGEOM_SPHERE and s[0] > 0.10:
                if z + s[0] < 0.30 or z - s[0] > 1.35:
                    continue
                self._user_obs_cyls.append((x, y, float(s[0])))
        print(f"[User] 操作初期化: 障害物 rect={len(self._user_obs_rects)} "
              f"cyl={len(self._user_obs_cyls)} / 転頭上限 ±{_math.degrees(self.HEAD_MAX):.0f}° "
              f"/ Xbox 手柄 {'検出待ち' if not os.path.exists('/dev/input/js0') else 'OK'}")
        Thread(target=self._gamepad_loop, daemon=True).start()

    def _user_fence(self):
        """黄線 (売り場境界) の矩形 [xmin, xmax, ymin, ymax]。シーンの boundary_* geom から 1 度だけ読む。
        無ければ None (制限しない)。2026-09-27 主催者要望: 黄線は見えない壁。"""
        f = getattr(self, "_user_fence_rect", 0)
        if f != 0:
            return f
        rect = None
        try:
            import mujoco as _mj  # noqa: PLC0415
            _model = getattr(self, "mj_model", None)
            if _model is None:
                raise AttributeError("mj_model")
            xs, ys = [], []
            for i in range(_model.ngeom):
                nm = _mj.mj_id2name(_model, _mj.mjtObj.mjOBJ_GEOM, i) or ""
                if nm.startswith("boundary_"):
                    p, s_ = _model.geom_pos[i], _model.geom_size[i]
                    if s_[0] > s_[1]:            # 横長 = y 方向の境界線
                        ys.append(float(p[1]))
                    else:                        # 縦長 = x 方向の境界線
                        xs.append(float(p[0]))
            if len(xs) >= 2 and len(ys) >= 2:
                rect = [min(xs), max(xs), min(ys), max(ys)]
        except Exception:  # noqa: BLE001
            rect = None
        self._user_fence_rect = rect
        return rect

    def _user_solid(self, x, y):
        """(x,y) が障害物(膨張済)内か。robot も円柱近似で含む。黄線の外も壁扱い。"""
        R = self.USER_R
        try:
            fence = self._user_fence()
        except Exception:  # noqa: BLE001
            fence = None
        if fence is not None:
            if not (fence[0] + R < x < fence[1] - R and fence[2] + R < y < fence[3] - R):
                return True
        for x0, x1, y0, y1 in self._user_obs_rects:
            if (x0 - R) < x < (x1 + R) and (y0 - R) < y < (y1 + R):
                return True
        for cx, cy, r in self._user_obs_cyls:
            if _math.hypot(x - cx, y - cy) < r + R:
                return True
        rx, ry = float(self.mj_data.qpos[0]), float(self.mj_data.qpos[1])
        if _math.hypot(x - rx, y - ry) < self.ROBOT_R + R:
            return True
        return False

    def _user_try_move(self, dx, dy):
        """衝突を軸別に判定して移動 (壁沿いスライド可・貫通不可)。

        既に障害物の内側に居る場合(スクリプトで瞬間移動された/シーン変更等)は
        軸判定を掛けると**両軸とも塞がって永久に動けなくなる**ので、
        脱出できるよう素通しする(外に出れば通常判定へ戻る)。
        """
        mid = self._user_mid
        if mid < 0:
            return
        p = self.mj_data.mocap_pos[mid].copy()
        if self._user_solid(p[0], p[1]):                 # 埋まっている → 脱出優先
            p[0] += dx; p[1] += dy
            self.mj_data.mocap_pos[mid] = p
            return
        nx = p[0] + dx
        if not self._user_solid(nx, p[1]):
            p[0] = nx
        ny = p[1] + dy
        if not self._user_solid(p[0], ny):
            p[1] = ny
        self.mj_data.mocap_pos[mid] = p

    def _apply_user_pose(self):
        """体 yaw → mocap_quat、転頭 → user_eye カメラ+瞳 geom へ反映。"""
        mid = self._user_mid
        if mid < 0:
            return
        h = self._user_yaw_rad * 0.5
        self.mj_data.mocap_quat[mid] = [_math.cos(h), 0.0, 0.0, _math.sin(h)]
        hy = self._user_head_yaw
        c, s = _math.cos(hy), _math.sin(hy)
        if self._user_cam >= 0:
            p0 = self._user_cam_pos0
            self.mj_model.cam_pos[self._user_cam] = [c * p0[0] - s * p0[1],
                                                     s * p0[0] + c * p0[1], p0[2]]
            q0 = self._user_cam_quat0
            hh = hy * 0.5
            qz = (_math.cos(hh), 0.0, 0.0, _math.sin(hh))
            self.mj_model.cam_quat[self._user_cam] = [
                qz[0] * q0[0] - qz[3] * q0[3],
                qz[0] * q0[1] - qz[3] * q0[2],
                qz[0] * q0[2] + qz[3] * q0[1],
                qz[0] * q0[3] + qz[3] * q0[0],
            ]
        for gi, p0 in self._user_eyes:
            self.mj_model.geom_pos[gi] = [c * p0[0] - s * p0[1],
                                          s * p0[0] + c * p0[1], p0[2]]

    def turn_user_head(self, d):
        """転頭 (rad)。首関節の可動域 (±40°) を超えた分は**体ごと回す**。

        ★ 2026-08-19: 旧実装は ±75° まで「頭だけ回したことにする」が、描画の
        首関節は ±40° しか無く、超過分は胴体の見た目だけ回して移動軸
        (_user_yaw_rad) を回さなかった。結果「見えている胴体の正面」と
        「前進方向」がズレて、斜めに歩くように見えた (利用者報告)。
        人と同じく、首の限界を超えたら体が回る = 移動軸も常に見た目と一致。"""
        if self._user_mid < 0:
            return
        NECK = 0.70                     # guest_human.xml / GuestDrive の首可動域と一致
        new = self._user_head_yaw + d
        over = 0.0
        if new > NECK:
            over, new = new - NECK, NECK
        elif new < -NECK:
            over, new = new + NECK, -NECK
        self._user_head_yaw = new
        if over:
            self._user_yaw_rad += over
        self._apply_user_pose()
        msg = f"[User] 転頭 頭{_math.degrees(self._user_head_yaw):+.0f}°"
        if over:
            msg += f" / 体{_math.degrees(over):+.0f}° (首の限界を超えた分)"
        print(msg)

    def move_user(self, key):
        if self._user_mid < 0:
            return
        S = 0.15
        yaw = self._user_yaw_rad
        fx, fy = _math.cos(yaw), _math.sin(yaw)
        if key == 265:                      # ↑ 前進 (衝突判定つき)
            self._user_try_move(S * fx, S * fy)
        elif key == 264:                    # ↓ 後退
            self._user_try_move(-S * fx, -S * fy)
        elif key == 263:                    # ← 左転向 (CCW 90°)
            self._user_yaw_rad += _math.pi / 2
            self._apply_user_pose()
        elif key == 262:                    # → 右転向 (CW 90°)
            self._user_yaw_rad -= _math.pi / 2
            self._apply_user_pose()
        elif key in (266, 267):             # PgUp/PgDn 高さ (衝突対象外)
            p = self.mj_data.mocap_pos[self._user_mid].copy()
            p[2] += S * 0.5 * (1 if key == 266 else -1)
            self.mj_data.mocap_pos[self._user_mid] = p

    def toggle_user_facing(self):
        """Space: 現在の向きから 180° 反転"""
        if self._user_mid < 0:
            return
        self._user_yaw_rad += _math.pi
        self._apply_user_pose()

    # ── Xbox 手柄 (/dev/input/js0, カーネル joystick API, 依存ゼロ) ──────────────
    #   左スティック: 前後/平移   右スティックX: 転身   LB/RB: 転頭
    #   A/B/X/Y: 所作 1-4 (_gesture_cb が設定されている場合 = mjlab_sim)。
    #   Start: システムリセット (_reset_cb が設定されている場合 = mjlab_sim)。
    #   ホットプラグ対応 (未接続なら 2s おきに再試行)。
    _JS_DEV = "/dev/input/js0"

    def _gamepad_loop(self):
        import struct as _st
        import select as _sel
        axes = {}
        btn_prev = {}
        SPEED = 0.9                        # m/s 平移速度(スティック満量程)
        YAW_RATE = 1.8                     # rad/s 転身
        HEAD_RATE = _math.radians(120.0)   # rad/s 転頭
        DEAD = 0.15
        dt = 0.02
        fd = None
        last_try = 0.0
        while True:
            if fd is None:
                now = time.time()
                if now - last_try > 2.0:
                    last_try = now
                    try:
                        fd = os.open(self._JS_DEV, os.O_RDONLY | os.O_NONBLOCK)
                        print(f"[User] Xbox 手柄接続: {self._JS_DEV}")
                    except OSError:
                        fd = None
                time.sleep(0.5 if fd is None else 0.0)
                if fd is None:
                    continue
            try:
                while _sel.select([fd], [], [], 0)[0]:
                    ev = os.read(fd, 8)
                    if len(ev) < 8:
                        break
                    _, value, etype, num = _st.unpack("<ihBB", ev)
                    if etype & 0x02:                     # axis
                        prev_hat = (round(axes.get(6, 0.0)), round(axes.get(7, 0.0)))
                        axes[num] = value / 32767.0
                        # 十字キー (hat) = 軸 6/7。エッジ検出で視角切替 (2026-08-19):
                        #   上=robot 一人称 / 下=user model 一人称 / 左右=固定視角
                        if num in (6, 7):
                            hat = (round(axes.get(6, 0.0)), round(axes.get(7, 0.0)))
                            if hat != prev_hat and hat != (0, 0):
                                _icb = getattr(self, "_input_cb", None)
                                if _icb is not None:
                                    _icb("gamepad", hat=list(hat))
                                _vcb = getattr(self, "_view_cb", None)
                                if _vcb is not None:
                                    if hat[1] < 0:
                                        _vcb("overview")   # 上: 全体固定俯瞰 (斜め 45°, 売り場全部)
                                    elif hat[1] > 0:
                                        _vcb("gback")      # 下: 部長の背後 (ゲーム風三人称)
                                    elif hat[0] < 0:
                                        _vcb("user")       # 左: 部長一人称
                                    elif hat[0] > 0:
                                        _vcb("ego")        # 右: robot 一人称
                    elif etype & 0x01:                   # button
                        pressed = bool(value)
                        was = btn_prev.get(num, False)
                        btn_prev[num] = pressed
                        if pressed != was:
                            _icb = getattr(self, "_input_cb", None)
                            if _icb is not None:
                                _icb("gamepad", button=int(num), pressed=pressed)
                        if pressed and not was:
                            # A=0 B=1 X=2 Y=3 → 所作 1-4 (mjlab_sim が _gesture_cb を注入)
                            _cb = getattr(self, "_gesture_cb", None)
                            if _cb is not None and num in (0, 1, 2, 3):
                                _cb(num)
                            _rcb = getattr(self, "_reset_cb", None)
                            if _rcb is not None and num == 7:
                                _rcb()
            except OSError:
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = None
                axes.clear(); btn_prev.clear()
                self._user_cmd = (0.0, 0.0, 0.0, 0.0)
                print("[User] 手柄切断 — 再接続待ち")
                continue

            def _dz(v):
                return 0.0 if abs(v) < DEAD else (v - _math.copysign(DEAD, v)) / (1 - DEAD)

            lx = _dz(axes.get(0, 0.0)); ly = _dz(axes.get(1, 0.0))
            rx = _dz(axes.get(3, 0.0))
            _icb = getattr(self, "_input_cb", None)
            if _icb is not None:
                _now = time.time(); _mov = (lx != 0.0 or ly != 0.0 or rx != 0.0)
                if (_mov and _now - getattr(self, "_stick_log_t", 0.0) >= 0.1) or (not _mov and getattr(self, "_stick_was", False)):
                    self._stick_log_t = _now
                    _icb("gamepad", axes=[round(lx, 3), round(ly, 3), round(rx, 3)])
                self._stick_was = _mov
            # 速度指令 (体座標): 前進 / 右平移 / 転身 / 転頭 [m/s, m/s, rad/s, rad/s]
            self._user_cmd = (-ly * SPEED, lx * SPEED, -rx * YAW_RATE,
                              (HEAD_RATE if btn_prev.get(4, False) else 0.0)
                              - (HEAD_RATE if btn_prev.get(5, False) else 0.0))
            # ★ 2026-09-27: 積分は sim ループ側 (_user_tick を sim の時間刻みで呼ぶ) が既定。
            #   このスレッドの壁時計 50Hz で mocap を動かすと、sim 時間で刻む描画/配信 (40-50Hz) との
            #   うなりで 1 フレームに 0/1/2 歩分が混じり、歩行が小刻みに抖える (実測: 速度 CV 34%,
            #   0.66-1.55 m/s の揺れ)。_user_cmd_in_loop を立てない sim では従来どおりここで積分する。
            if not getattr(self, "_user_cmd_in_loop", False):
                self._user_tick(dt)
            time.sleep(dt)

    def _user_tick(self, dt):
        """手柄の速度指令 (_user_cmd) を dt だけ積分して user model を動かす。
        sim ループから sim の時間刻みで呼ぶと、描画フレームごとの移動量が一定になる。"""
        if self._user_mid < 0 or dt <= 0.0:
            return
        fwd_v, lat_v, yaw_v, head_v = getattr(self, "_user_cmd", (0.0, 0.0, 0.0, 0.0))
        if yaw_v != 0.0:                                 # 右スティックX: 転身 (連続)
            self._user_yaw_rad += yaw_v * dt
            self._apply_user_pose()
        if head_v != 0.0:                                # LB=左 RB=右 (上限クランプ)
            self._user_head_yaw = max(-self.HEAD_MAX,
                                      min(self.HEAD_MAX, self._user_head_yaw + head_v * dt))
            self._apply_user_pose()
        if fwd_v != 0.0 or lat_v != 0.0:                 # 左スティック: 前後+平移
            yaw = self._user_yaw_rad
            fx, fy = _math.cos(yaw), _math.sin(yaw)
            rxv, ryv = _math.cos(yaw - _math.pi / 2), _math.sin(yaw - _math.pi / 2)
            fwd = fwd_v * dt
            lat = lat_v * dt
            self._user_try_move(fwd * fx + lat * rxv, fwd * fy + lat * ryv)

    def toggle_stream_camera(self):
        cams = list(self.camera_configs.keys())
        if not cams: return
        idx = cams.index(self._active_stream) if self._active_stream in cams else 0
        self._active_stream = cams[(idx + 1) % len(cams)]
        print(f"[Stream] → {self._active_stream}")

    def launch_viewer(self):
        import os, subprocess, sys, time
        now = time.time()
        if now - self._viewer_last_t < 1.0: return
        self._viewer_last_t = now
        if self._viewer_proc and self._viewer_proc.poll() is None:
            self._viewer_proc.terminate()
            self._viewer_proc = None
            print("[viewer] closed")
            return
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'user_eye_viewer.py')
        env = os.environ.copy()
        self._viewer_proc = subprocess.Popen(
            [sys.executable, script], env=env
        )
        print(f"[viewer] launched pid={self._viewer_proc.pid}")

    def update_reward(self):
        with self.reward_lock:
            self.last_reward = 0

    def get_reward(self):
        with self.reward_lock:
            return self.last_reward

    def set_unitree_bridge(self, unitree_bridge):
        self.unitree_bridge = unitree_bridge

    def get_privileged_obs(self):
        return {}

    def update_render_caches(self):
        render_caches = {}
        active = getattr(self, "_active_stream", None)
        target = {active: self.camera_configs[active]} if (
            active and active in self.camera_configs
        ) else self.camera_configs
        #print(f"[render] active={active}")
        for camera_name, camera_config in target.items():
            renderer = self.renderers[camera_name]
            if "params" in camera_config:
                renderer.update_scene(self.mj_data, camera=camera_config["params"])
            else:
                renderer.update_scene(self.mj_data, camera=camera_name)
            render_caches[camera_name + "_image"] = renderer.render()
        if self.image_publish_process is not None:
            self.image_publish_process.update_shared_memory(render_caches)
        return render_caches
        return render_caches

    def handle_keyboard_button(self, key):
        if self.elastic_band:
            self.elastic_band.handle_keyboard_button(key)

        if key == "backspace":
            self.reset()
        if key == "v":
            self.update_viewer_camera()
        if key in ["up", "down", "left", "right"]:
            self.apply_perturbation(key)

    def check_fall(self):
        self.fall = False
        if self.mj_data.qpos[2] < 0.2:
            self.fall = True
            print(f"Warning: Robot has fallen, height: {self.mj_data.qpos[2]:.3f} m")

        if self.fall:
            self.reset()

    def check_self_collision(self):
        robot_bodies = get_subtree_body_names(self.mj_model, self.mj_model.body(self.root_body).id)
        self_collision, contact_bodies = check_contact(
            self.mj_model, self.mj_data, robot_bodies, robot_bodies, return_all_contact_bodies=True
        )
        if self_collision:
            print(f"Warning: Self-collision detected: {contact_bodies}")
        return self_collision

    def reset(self):
        mujoco.mj_resetData(self.mj_model, self.mj_data)


class BaseSimulator:
    """Base simulator class that handles initialization and running of simulations"""

    def __init__(
        self, config: Dict[str, any], env_name: str = "default", redis_client=None, **kwargs
    ):
        self.config = config
        self.env_name = env_name
        self.redis_client = redis_client
        if self.redis_client is not None:
            self.redis_client.set("push_left_hand", "false")
            self.redis_client.set("push_right_hand", "false")
            self.redis_client.set("push_torso", "false")

        # Create rate objects
        self.sim_dt = self.config["SIMULATE_DT"]
        self.reward_dt = self.config.get("REWARD_DT", 0.02)
        self.image_dt = self.config.get("IMAGE_DT", 0.033333)
        self.viewer_dt = self.config.get("VIEWER_DT", 0.02)
        self._running = True

        self.robot = Robot(self.config)

        # Create the environment
        if env_name == "default":
            self.sim_env = DefaultEnv(config, env_name, **kwargs)
        else:
            raise ValueError(
                f"Invalid environment name: {env_name}. "
                f"Only 'default' is supported in this minimal build."
            )

        try:
            if self.config.get("INTERFACE", None):
                ChannelFactoryInitialize(self.config["DOMAIN_ID"], self.config["INTERFACE"])
            else:
                ChannelFactoryInitialize(self.config["DOMAIN_ID"])
        except Exception as e:
            print(f"Note: Channel factory initialization attempt: {e}")

        self.init_unitree_bridge()
        self.sim_env.set_unitree_bridge(self.unitree_bridge)

        self.init_subscriber()
        self.init_publisher()

        self.sim_thread = None

    def start_as_thread(self):
        self.sim_thread = Thread(target=self.start)
        self.sim_thread.start()

    def start_image_publish_subprocess(self, start_method: str = "spawn", camera_port: int = 5555):
        self.sim_env.start_image_publish_subprocess(start_method, camera_port)

    def init_subscriber(self):
        pass

    def init_publisher(self):
        pass

    def init_unitree_bridge(self):
        self.unitree_bridge = UnitreeSdk2Bridge(self.config)
        if self.config["USE_JOYSTICK"]:
            self.unitree_bridge.SetupJoystick(
                device_id=self.config["JOYSTICK_DEVICE"], js_type=self.config["JOYSTICK_TYPE"]
            )

    def start(self):
        """Main simulation loop"""
        sim_cnt = 0
        ts = time.time()

        try:
            while self._running and (
                (self.sim_env.viewer and self.sim_env.viewer.is_running())
                or (self.sim_env.viewer is None)
            ):
                step_start = time.monotonic()

                self.sim_env.sim_step()
                now = time.time()
                if now - ts > 1 / 10.0 and self.redis_client is not None:
                    head_pose = self.sim_env.get_head_pose()
                    self.redis_client.set("head_pos", pickle.dumps(head_pose[:3]))
                    self.redis_client.set("head_quat", pickle.dumps(head_pose[3:]))
                    ts = now

                if sim_cnt % int(self.viewer_dt / self.sim_dt) == 0:
                    self.sim_env.update_viewer()

                if sim_cnt % int(self.reward_dt / self.sim_dt) == 0:
                    self.sim_env.update_reward()

                if self.sim_env.offscreen and sim_cnt % int(self.image_dt / self.sim_dt) == 0:
                    caches = self.sim_env.update_render_caches()
                    # robot_visibility は常に計算（active_stream に関係なく）
                    if _check_visibility is not None and self.sim_env.image_publish_process is not None:
                        self.sim_env.image_publish_process._robot_vis_arr[0] = 1 if _check_visibility(self.sim_env.mj_model, self.sim_env.mj_data) else 0

                # Simple rate limiter (replaces ROS rate)
                elapsed = time.monotonic() - step_start
                sleep_time = self.sim_dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

                sim_cnt += 1
        except KeyboardInterrupt:
            print("Simulator interrupted by user.")
        finally:
            self.close()

    def __del__(self):
        self.close()

    def reset(self):
        self.sim_env.reset()

    def close(self):
        self._running = False
        try:
            if self.sim_env.image_publish_process is not None:
                self.sim_env.image_publish_process.stop()
            if self.sim_env.viewer is not None:
                self.sim_env.viewer.close()
        except Exception as e:
            print(f"Warning during close: {e}")

    def get_privileged_obs(self):
        return self.sim_env.get_privileged_obs()

    def handle_keyboard_button(self, key):
        self.sim_env.handle_keyboard_button(key)
