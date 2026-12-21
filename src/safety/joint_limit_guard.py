#!/usr/bin/env python3
"""joint_limit_guard.py — G1 関節可動域リミットガード(**独立サブシステム**)。

背景: 実機で「一部の動作では腕の可動域制限を超える姿勢が生成され、手部モータが過熱保護に
より停止する」事象が発生。原因は参照動作(Kimodo生成 jp)が公式可動域を超えるフレームを含み、
モータがリミットに押し付けられ続けること。

方針(ユーザー要求): **可動域超過を検出し、超えた分は限位でクランプして留める**。
全29関節(両脚6×2 / 腰3 / 両腕・手首7×2)を対象。速度も、限位方向へ押し込む成分をゼロ化。

- 限位ソース: 公式 MuJoCo モデル g1_29dof_with_hand.xml の range 属性(実機と同一値)。
- 関節順序: 動作ファイル jp は IsaacLab 順(SONIC ZMQ 契約)。XML は MuJoCo 順なので
  MUJOCO_TO_ISAACLAB(policy_parameters.hpp と同一)で並び替えて突き合わせる。
- 独立性: numpy + 標準ライブラリのみ。dialogue system 側は load_motions() が本モジュールを
  呼ぶ一方向依存(こちらからは何も import しない)。

API:
  g = JointLimitGuard()                    # 既定: 公式XML + 安全マージン 0.03rad
  jp2, jv2, rep = g.clamp_motion(jp, jv)   # (N,29) をクランプ、rep に違反統計
  motions2 = g.clamp_motions(motions)      # load_motions() 辞書を一括処理(レポート印字)
CLI:
  python3 joint_limit_guard.py [motions_dir]   # 全動作を監査、違反テーブルを印字(変更なし)
"""
import os, re, sys
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
# 関節限位の出典 XML。存在する物を順に使う:
#   ① mjlab 公式ロボット XML (参賽者環境は必ずこれ)
#   ② gear-sonic 世代の 43dof XML (主催者のローカル互換)
_CANDS = [
    os.path.join(REPO, "extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/g1.xml"),
    os.path.join(REPO, "extern/GR00T-WholeBodyControl/gear_sonic/data/robot_model/model_data/g1/g1_29dof_with_hand.xml"),
]
XML_DEFAULT = next((c for c in _CANDS if os.path.exists(c)), _CANDS[0])
MARGIN_RAD = 0.03      # 硬限位の内側に取る安全余裕(モータを限位に押し付けない)

# MuJoCo 順の 29 body 関節名(g1_29dof_with_hand.xml の定義順)
MUJOCO_JOINTS = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
]
# IsaacLab[i] = MuJoCo[MUJOCO_TO_ISAACLAB[i]] (policy_parameters.hpp / generate_motions.py と同一)
MUJOCO_TO_ISAACLAB = np.array([
     0,  6, 12,  1,  7, 13,  2,  8, 14,
     3,  9, 15, 22,  4, 10, 16, 23,
     5, 11, 17, 24, 18, 25, 19, 26,
    20, 27, 21, 28
], dtype=np.int32)


def _parse_xml_limits(xml_path):
    """XML から jointname→(lo,hi) を抽出(依存を増やさない正規表現パース)。"""
    txt = open(xml_path).read()
    lims = {}
    for m in re.finditer(r'<joint name="([a-z_]+)"[^/>]*?range="([-\d.eE]+)\s+([-\d.eE]+)"', txt):
        lims[m.group(1)] = (float(m.group(2)), float(m.group(3)))
    return lims


class JointLimitGuard:
    def __init__(self, xml_path: str = XML_DEFAULT, margin: float = MARGIN_RAD):
        lims = _parse_xml_limits(xml_path)
        missing = [n for n in MUJOCO_JOINTS if n not in lims]
        if missing:
            raise RuntimeError(f"XML に range が無い関節: {missing}")
        lo_mj = np.array([lims[n][0] for n in MUJOCO_JOINTS])
        hi_mj = np.array([lims[n][1] for n in MUJOCO_JOINTS])
        # IsaacLab 順へ
        self.lo = lo_mj[MUJOCO_TO_ISAACLAB] + margin
        self.hi = hi_mj[MUJOCO_TO_ISAACLAB] - margin
        self.names = [MUJOCO_JOINTS[k] for k in MUJOCO_TO_ISAACLAB]
        self.margin = margin

    def clamp_frame(self, q):
        """1フレーム (29,) をクランプ。返り値 (q_clamped, exceeded_mask)。"""
        qc = np.clip(q, self.lo, self.hi)
        return qc, (qc != q)

    def clamp_motion(self, jp, jv=None, name=""):
        """(N,29) 動作をクランプ。超過分は**限位で停留**(clip)。
        jv は「限位に向かって押し込む速度成分」をゼロ化(クランプ面で停まる)。
        返り値: (jp_c, jv_c, report)  report={joint: (frames, max_exceed_rad)}"""
        jp = np.asarray(jp, dtype=np.float32)
        over_hi = jp > self.hi
        under_lo = jp < self.lo
        report = {}
        for j in range(jp.shape[1]):
            n_bad = int(over_hi[:, j].sum() + under_lo[:, j].sum())
            if n_bad:
                exc = max(float((jp[:, j] - self.hi[j]).max(initial=0.0)),
                          float((self.lo[j] - jp[:, j]).max(initial=0.0)))
                report[self.names[j]] = (n_bad, exc)
        jp_c = np.clip(jp, self.lo, self.hi).astype(np.float32)
        jv_c = None
        if jv is not None:
            jv_c = np.asarray(jv, dtype=np.float32).copy()
            jv_c[over_hi & (jv_c > 0)] = 0.0      # 上限に居て更に上へ → 停留
            jv_c[under_lo & (jv_c < 0)] = 0.0     # 下限に居て更に下へ → 停留
        return jp_c, jv_c, report

    def clamp_motions(self, motions: dict, verbose: bool = True) -> dict:
        """load_motions() の辞書を一括クランプ(その場で jp/jv を置換)。"""
        total_bad = 0
        for name, m in motions.items():
            jp_c, jv_c, rep = self.clamp_motion(m["jp"], m.get("jv"), name)
            m["jp"] = jp_c
            if jv_c is not None:
                m["jv"] = jv_c
            if rep:
                total_bad += 1
                if verbose:
                    worst = max(rep.items(), key=lambda kv: kv[1][1])
                    print(f"[limit-guard] ⚠ {name}: {len(rep)}関節が可動域超過 → 限位でクランプ "
                          f"(最大 {worst[0]} +{np.degrees(worst[1][1]):.1f}°, {worst[1][0]}f)", flush=True)
        if verbose:
            print(f"[limit-guard] {len(motions)}動作を検査: {total_bad}動作をクランプ, "
                  f"余裕{np.degrees(self.margin):.1f}° (全29関節: 脚/腰/腕/手首)", flush=True)
        return motions


if __name__ == "__main__":
    import glob
    mdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, "data", "motions")
    g = JointLimitGuard()
    print(f"=== G1 可動域監査: {mdir}  (margin {np.degrees(g.margin):.1f}°) ===")
    nbad = 0
    for f in sorted(glob.glob(os.path.join(mdir, "*", "sample_1.npz"))):
        name = os.path.basename(os.path.dirname(f))
        z = np.load(f)
        _, _, rep = g.clamp_motion(z["jp"], z.get("jv"))
        if rep:
            nbad += 1
            worst = sorted(rep.items(), key=lambda kv: -kv[1][1])[:3]
            det = ", ".join(f"{k} +{np.degrees(v[1]):.1f}°({v[0]}f)" for k, v in worst)
            print(f"  ✗ {name:22s} {len(rep)}関節超過: {det}")
        else:
            print(f"  ✓ {name}")
    print(f"=== {nbad} 動作が可動域超過(実行時は limit-guard がクランプ) ===")
