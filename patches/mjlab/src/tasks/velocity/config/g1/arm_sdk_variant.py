"""Unitree-G1-Flat-ArmSdk — arm_sdk 上書きに頑健な velocity ポリシーの訓練変種。

配備時の実態 (State_RLBase.cpp + unitree_articulation.h) を訓練で再現する:
  - 腕+腰yaw (hw 12,15-28) はポリシーの出力を**無視**して外部 (rt/arm_sdk) の
    目標が PD 追従する。
  - ポリシーの観測では該当関節が**既定姿勢のまま**に見える (観測マスク)。
    joint_pos_rel / joint_vel_rel は既定姿勢との差分なので、マスク=0 埋めと等価。
本変種では腕を「ランダムな身振り軌道」(滑らか遷移 + 0.5〜2.5s の保持、可動域の
9割まで) で駆動しつつ観測から隠す。ポリシーは見えない腕の運動量・重心移動を
外乱として受け、脚だけで立位を保つことを学ぶ。ONNX はそのまま g1_ctrl に
差し替え可能 (obs/action の次元・意味は不変)。
"""

from __future__ import annotations

from dataclasses import dataclass

import torch

from mjlab.entity import Entity
from mjlab.envs import ManagerBasedRlEnv, ManagerBasedRlEnvCfg
from mjlab.envs.mdp.actions.actions import (
  JointPositionAction,
  JointPositionActionCfg,
)
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

# hw 12,15-28 相当 (名前で解決するので順序非依存)
ARM_JOINT_PATTERNS = (
  "waist_yaw_joint",
  ".*shoulder_pitch_joint",
  ".*shoulder_roll_joint",
  ".*shoulder_yaw_joint",
  ".*elbow_joint",
  ".*wrist_roll_joint",
  ".*wrist_pitch_joint",
  ".*wrist_yaw_joint",
)
_LIMIT_FRAC = 0.9        # 可動域の何割まで目標を出すか
_HOLD_RANGE = (0.5, 2.5)  # s 保持時間 (持続姿態の再現)
_MOVE_RANGE = (0.35, 2.0)  # s 遷移時間 (速い振りも遅い振りも)
_P_STAND = 0.3           # 次目標が「既定姿勢」になる確率 (戻り動作の再現)


class _ArmGestureRandomizer:
  """env ごとに滑らかなランダム腕軌道を生成する (全て GPU テンソル)。

  curriculum: 目標振幅を scale (0..1) で絞る。訓練初期は小さな外乱から始めて
  熱起動ポリシーを壊さない (一気に全振幅を課すと初期の价值関数が壊れる実測)。
  """

  scale: float = 1.0

  def __init__(self, num_envs: int, arm_ids: torch.Tensor, lo: torch.Tensor,
               hi: torch.Tensor, default: torch.Tensor, dt: float, device):
    self.n = num_envs
    self.na = arm_ids.numel()
    self.lo, self.hi, self.default = lo, hi, default
    self.dt = dt
    self.device = device
    self.cur = default.clone().expand(num_envs, -1).contiguous()
    self.src = self.cur.clone()
    self.dst = self.cur.clone()
    self.t = torch.zeros(num_envs, device=device)      # 現フェーズ経過
    self.dur = torch.full((num_envs,), 1.0, device=device)
    self.holding = torch.zeros(num_envs, dtype=torch.bool, device=device)

  def _draw_goal(self, ids: torch.Tensor) -> torch.Tensor:
    m = ids.numel()
    span = (self.hi - self.lo) * _LIMIT_FRAC
    lo = self.default - (self.default - self.lo) * _LIMIT_FRAC
    goal = lo.unsqueeze(0) + torch.rand(m, self.na, device=self.device) * span.unsqueeze(0)
    stand = torch.rand(m, device=self.device) < _P_STAND
    goal[stand] = self.default.unsqueeze(0).expand(m, -1)[stand]
    # curriculum: 既定姿勢からの偏差を scale 倍に縮める
    goal = self.default.unsqueeze(0) + self.scale * (goal - self.default.unsqueeze(0))
    return goal

  def reset(self, env_ids: torch.Tensor):
    self.cur[env_ids] = self.default
    self.src[env_ids] = self.default
    self.dst[env_ids] = self.default
    self.t[env_ids] = 0.0
    self.dur[env_ids] = 0.5
    self.holding[env_ids] = True

  def step(self) -> torch.Tensor:
    self.t += self.dt
    done = self.t >= self.dur
    if done.any():
      ids = done.nonzero(as_tuple=False).squeeze(-1)
      to_hold = ~self.holding[ids]
      # 遷移完了 → 保持へ / 保持完了 → 新遷移へ
      hold_ids = ids[to_hold]
      move_ids = ids[~to_hold]
      if hold_ids.numel():
        self.holding[hold_ids] = True
        self.t[hold_ids] = 0.0
        self.dur[hold_ids] = _HOLD_RANGE[0] + torch.rand(
          hold_ids.numel(), device=self.device) * (_HOLD_RANGE[1] - _HOLD_RANGE[0])
        self.src[hold_ids] = self.dst[hold_ids]
      if move_ids.numel():
        self.holding[move_ids] = False
        self.t[move_ids] = 0.0
        self.dur[move_ids] = _MOVE_RANGE[0] + torch.rand(
          move_ids.numel(), device=self.device) * (_MOVE_RANGE[1] - _MOVE_RANGE[0])
        self.src[move_ids] = self.cur[move_ids]
        self.dst[move_ids] = self._draw_goal(move_ids)
    a = (self.t / self.dur).clamp(0, 1).unsqueeze(-1)
    ease = 0.5 - 0.5 * torch.cos(torch.pi * a)
    self.cur = torch.where(self.holding.unsqueeze(-1), self.dst,
                           self.src + ease * (self.dst - self.src))
    return self.cur


class _ArmReplayRandomizer:
  """実際の kimodo 動作 (data/motions/*.npz) を腕軌道として回放する。

  実運用の分布に一致させる: 静立 1〜4s → ランダムな 1 本を振幅 amp で再生
  (速度 0.85, STAND 錨点) → 静立 …。合成乱舞 (v2) は「腕が休まない」分布で
  ポリシーの立位が毛躁になった実測を受けた置き換え。
  curriculum: amp を scale で 0.4→1.0 に漸増。
  """

  scale: float = 1.0

  def __init__(self, bank: torch.Tensor, stand: torch.Tensor, num_envs: int,
               dt: float, device):
    self.bank = bank            # (M, T, na)  hw 絶対角
    self.stand = stand          # (na,)
    self.M, self.T, self.na = bank.shape
    self.n = num_envs
    self.dt = dt
    self.device = device
    self.playing = torch.zeros(num_envs, dtype=torch.bool, device=device)
    self.mid = torch.zeros(num_envs, dtype=torch.long, device=device)
    self.frame = torch.zeros(num_envs, device=device)
    self.amp = torch.ones(num_envs, device=device)
    self.timer = torch.rand(num_envs, device=device) * 3.0 + 1.0  # 初回静立
    # 完全静止 env: 腕外乱を一切与えない (2026-08-18 fine-tune)。
    # 従来分布は「静立 1〜4s → 再生」の繰り返しで長い純粋立位が無く、
    # 配備で速度指令ゼロのとき 3.9Hz の全身代償振動 (足踏み様) が出た実測への対処。
    self.quiet = torch.rand(num_envs, device=device) < 0.4
    self.cur = stand.clone().expand(num_envs, -1).contiguous()

  def reset(self, env_ids: torch.Tensor):
    self.playing[env_ids] = False
    self.timer[env_ids] = torch.rand(env_ids.numel(), device=self.device) * 3.0 + 1.0
    self.quiet[env_ids] = torch.rand(env_ids.numel(), device=self.device) < 0.4
    self.cur[env_ids] = self.stand

  def step(self) -> torch.Tensor:
    # 静立中: タイマー減算 → 0 で再生開始
    idle = ~self.playing
    self.timer[idle] -= self.dt
    start = idle & (self.timer <= 0) & ~self.quiet
    if start.any():
      ids = start.nonzero(as_tuple=False).squeeze(-1)
      self.playing[ids] = True
      self.mid[ids] = torch.randint(0, self.M, (ids.numel(),), device=self.device)
      self.frame[ids] = 0.0
      self.amp[ids] = (0.7 + 0.3 * torch.rand(ids.numel(), device=self.device)) * self.scale
    # 再生中: 50fps データを速度 0.85 で進める
    if self.playing.any():
      self.frame[self.playing] += self.dt * 50.0 * 0.85
      done = self.playing & (self.frame >= self.T - 1)
      f = self.frame.clamp(0, self.T - 1.001)
      f0 = f.long()
      a = (f - f0.float()).unsqueeze(-1)
      q0 = self.bank[self.mid, f0]                     # (n, na)
      q1 = self.bank[self.mid, (f0 + 1).clamp(max=self.T - 1)]
      q = q0 + a * (q1 - q0)
      q = self.stand.unsqueeze(0) + self.amp.unsqueeze(-1) * (q - self.stand.unsqueeze(0))
      self.cur = torch.where(self.playing.unsqueeze(-1), q, self.cur)
      if done.any():
        ids = done.nonzero(as_tuple=False).squeeze(-1)
        self.playing[ids] = False
        self.cur[ids] = self.stand
        self.timer[ids] = torch.rand(ids.numel(), device=self.device) * 3.0 + 1.0
    return self.cur


def _load_motion_bank(arm_names: list[str], device) -> tuple[torch.Tensor, torch.Tensor] | None:
  """data/motions の全 npz を訓練の腕関節順で (M,T,na) に積む。"""
  import glob
  import os

  import numpy as np

  repo = "/home/unitree-g1/Documents/G1/mobile-robot-dialogue-system"
  M2I = [0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17,
         24, 18, 25, 19, 26, 20, 27, 21, 28]
  MUJOCO_NAMES = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
  ]
  col = [MUJOCO_NAMES.index(n) for n in arm_names]     # hw列 ← 訓練腕順
  seqs = []
  for p in sorted(glob.glob(f"{repo}/data/motions/*/sample_1.npz")):
    try:
      jp = np.load(p)["jp"]
      if jp.shape != (250, 29):
        continue
      hw = np.empty_like(jp)
      hw[:, M2I] = jp                                  # IsaacLab → MuJoCo(hw)順
      seqs.append(hw[:, col])
    except Exception:  # noqa: BLE001
      continue
  if not seqs:
    return None
  bank = torch.tensor(np.stack(seqs), dtype=torch.float32, device=device)
  stand = torch.zeros(len(col), dtype=torch.float32, device=device)
  ST = {"left_shoulder_pitch_joint": 0.2, "left_shoulder_roll_joint": 0.2,
        "left_elbow_joint": 1.28, "right_shoulder_pitch_joint": 0.2,
        "right_shoulder_roll_joint": -0.2, "right_elbow_joint": 1.28}
  for i, n in enumerate(arm_names):
    stand[i] = ST.get(n, 0.0)
  return bank, stand


@dataclass(kw_only=True)
class ArmSdkJointPositionActionCfg(JointPositionActionCfg):
  def build(self, env: ManagerBasedRlEnv) -> "ArmSdkJointPositionAction":
    return ArmSdkJointPositionAction(self, env)


class ArmSdkJointPositionAction(JointPositionAction):
  """腕+腰yaw の目標をポリシー出力ではなくランダム身振りで上書きする。"""

  def __init__(self, cfg: ArmSdkJointPositionActionCfg, env: ManagerBasedRlEnv):
    super().__init__(cfg, env)
    ids, names = self._entity.find_joints(list(ARM_JOINT_PATTERNS))
    # target_ids (このアクションが扱う関節) の中での腕の列番号
    tid = self._target_ids.tolist()
    self._arm_cols = torch.tensor(
      [tid.index(j) for j in ids if j in tid], device=self.device, dtype=torch.long)
    arm_joint_ids = torch.tensor([j for j in ids if j in tid], device=self.device)
    lim = self._entity.data.joint_pos_limits  # (envs, joints, 2) or (joints,2)
    if lim.dim() == 3:
      lo = lim[0, arm_joint_ids, 0]
      hi = lim[0, arm_joint_ids, 1]
    else:
      lo = lim[arm_joint_ids, 0]
      hi = lim[arm_joint_ids, 1]
    default = self._entity.data.default_joint_pos[0, arm_joint_ids]
    arm_names = [n for j, n in zip(ids, names) if j in tid]
    loaded = _load_motion_bank(arm_names, self.device)
    if loaded is not None:
      bank, stand = loaded
      self._rand = _ArmReplayRandomizer(bank, stand, self.num_envs,
                                        dt=env.step_dt, device=self.device)
      print(f"[armsdk] kimodo 回放バンク {bank.shape[0]} 本で訓練")
    else:
      self._rand = _ArmGestureRandomizer(
        self.num_envs, arm_joint_ids, lo, hi, default,
        dt=env.step_dt, device=self.device)
      print("[armsdk] npz 無し → 合成ランダム腕")

  def process_actions(self, actions: torch.Tensor):
    super().process_actions(actions)
    # curriculum: 振幅 0.4 → 1.0 を 36k env-step (≈1500 iter) かけて線形に
    step = getattr(self._env, "common_step_counter", 0)
    self._rand.scale = 0.4 + 0.6 * min(1.0, float(step) / 36_000.0)
    arm_q = self._rand.step()                        # (envs, na) 絶対関節角
    self._processed_actions[:, self._arm_cols] = arm_q

  def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
    super().reset(env_ids)
    if env_ids is None or isinstance(env_ids, slice):
      env_ids = torch.arange(self.num_envs, device=self.device)
    self._rand.reset(env_ids)


# ---- 観測マスク (deploy の unitree_articulation.h と同義) ----
_ARM_OBS_CACHE: dict[int, torch.Tensor] = {}


def _arm_cols_for(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
  key = id(env)
  if key not in _ARM_OBS_CACHE:
    asset: Entity = env.scene[asset_cfg.name]
    ids, _ = asset.find_joints(list(ARM_JOINT_PATTERNS))
    _ARM_OBS_CACHE[key] = torch.tensor(ids, device=env.device, dtype=torch.long)
  return _ARM_OBS_CACHE[key]


_DEFAULT_ASSET = SceneEntityCfg("robot")


def joint_pos_rel_arm_masked(env: ManagerBasedRlEnv,
                             asset_cfg: SceneEntityCfg = _DEFAULT_ASSET) -> torch.Tensor:
  from mjlab.envs.mdp.observations import joint_pos_rel
  obs = joint_pos_rel(env, asset_cfg=asset_cfg).clone()
  obs[:, _arm_cols_for(env, asset_cfg)] = 0.0
  return obs


def joint_vel_rel_arm_masked(env: ManagerBasedRlEnv,
                             asset_cfg: SceneEntityCfg = _DEFAULT_ASSET) -> torch.Tensor:
  from mjlab.envs.mdp.observations import joint_vel_rel
  obs = joint_vel_rel(env, asset_cfg=asset_cfg).clone()
  obs[:, _arm_cols_for(env, asset_cfg)] = 0.0
  return obs


def unitree_g1_armsdk_ppo_cfg():
  """微調整用 PPO 設定。v0 熱起動を壊さないための保守的な値。

  1回目の訓練 (既定値) は iter0 で報酬 -0.87 → 直後 -22.5 に崩壊し二度と
  回復しなかった (新品 critic の乱れた優位推定 + init_std 1.0 の巨大探索噪声が
  熱起動 actor を最初の百 iter で破壊)。"""
  from .rl_cfg import unitree_g1_ppo_runner_cfg
  cfg = unitree_g1_ppo_runner_cfg()
  cfg.actor.distribution_cfg["init_std"] = 0.25   # 温和な探索 (既定 1.0)
  cfg.algorithm.learning_rate = 3.0e-4            # 既定 1e-3
  cfg.algorithm.desired_kl = 0.005                # 既定 0.01
  return cfg


def unitree_g1_flat_armsdk_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  from .env_cfgs import unitree_g1_flat_env_cfg

  cfg = unitree_g1_flat_env_cfg(play=play)

  # アクション: 腕をランダム身振りで上書きする変種に差し替え
  base = cfg.actions["joint_pos"]
  assert isinstance(base, JointPositionActionCfg)
  cfg.actions["joint_pos"] = ArmSdkJointPositionActionCfg(
    entity_name=base.entity_name,
    actuator_names=base.actuator_names,
    scale=base.scale,
    offset=base.offset,
    use_default_offset=base.use_default_offset,
  )

  # 指令分布: 身振りは静止中に行う (速度指令 0)。基線は静止 env が 5% しかなく、
  # 腕外乱下の静立をほとんど経験できないため 50% へ引き上げる。
  cfg.commands["twist"].rel_standing_envs = 0.5

  # 静止品質 (2026-08-18 fine-tune): 立位で足踏み/腕振りしないことを強く要求
  cfg.rewards["stand_still"].weight = -3.0

  # 指令範囲の拡張 (2026-08-15): 案内の実測で「旋回 24°/s」が歩行 (63s) を上回る
  # 最大の時間泥棒 (80s) だった。基線範囲 (vx≤1.0, wz≤1.0) の端は訓練不足で
  # 追従が崩れる (vx指令1.0で実効0.11m/s)。範囲を広げて端まで教え込む。
  cfg.commands["twist"].ranges.lin_vel_x = (-0.5, 1.2)
  cfg.commands["twist"].ranges.ang_vel_z = (-2.0, 2.0)

  # 観測: 腕を既定姿勢のまま見せる (相対観測なので 0 埋めと等価)
  for grp in ("actor", "critic"):
    terms = cfg.observations[grp].terms
    if "joint_pos" in terms:
      terms["joint_pos"] = ObservationTermCfg(
        func=joint_pos_rel_arm_masked, params=terms["joint_pos"].params,
        noise=terms["joint_pos"].noise)
    if "joint_vel" in terms:
      terms["joint_vel"] = ObservationTermCfg(
        func=joint_vel_rel_arm_masked, params=terms["joint_vel"].params,
        noise=terms["joint_vel"].noise)

  # 報酬: 腕はポリシーの管轄外 → pose 報酬の勾配を事実上無効化。
  # std_standing は ".*" 通配のため、腕/非腕が排他になるよう明示的に書き直す
  # (mjlab の名前解決は重複マッチを拒否する)。
  _ARM_STD = {r".*shoulder_pitch.*": 100.0, r".*shoulder_roll.*": 100.0,
              r".*shoulder_yaw.*": 100.0, r".*elbow.*": 100.0,
              r".*wrist.*": 100.0, r".*waist_yaw.*": 100.0}
  cfg.rewards["pose"].params["std_standing"] = {
    r".*hip.*": 0.05, r".*knee.*": 0.05, r".*ankle.*": 0.05,
    r".*waist_roll.*": 0.05, r".*waist_pitch.*": 0.05, **_ARM_STD}
  for key in ("std_walking", "std_running"):
    std = cfg.rewards["pose"].params.get(key)
    if isinstance(std, dict):
      std.update(_ARM_STD)

  return cfg
