// ============================================================================
// PATCH (mobile-robot-dialogue-system): arm_sdk 使用中は上半身をポリシー観測から隠す
// ============================================================================
// 元ファイル: extern/unitree_rl_mjlab/deploy/include/unitree_articulation.h
//
// 追加点は `arm_sdk_obs_mask` フックと update() 内の 4 行のみ。
//
// なぜ必要か:
//   公式 velocity ポリシーは「腕は既定姿勢を保つ」前提で学習されている。
//   rt/arm_sdk で上半身を奪うと joint_pos_rel / joint_vel_rel が学習分布から
//   大きく外れ、ポリシーが脚に極端な指令を出して転倒する（実測: 右肩を静的に
//   0.9rad オフセットしただけで脚のトルク指令が ctrlrange の 400% に達し飽和）。
//
//   実機の公式運控 (FSM200) は arm_sdk を前提に設計された全身制御なので、
//   腕を外部に渡しても脚の平衡は崩れない（本機で実証済み: 大半の身振りが成立）。
//   sim でも同じ状況を作るため、override 中の上半身関節だけ「既定姿勢のまま」に
//   見せてポリシーの脚制御を守る。脚・胴体の観測は一切いじらない。
//
//   MJLAB_ARM_SDK_MASK_OBS=0 で無効化すると上流そのままの挙動（=ポリシーが
//   実際の腕姿勢を見る）になり、素の mjlab ポリシーの脆さを再現できる。
// ============================================================================

#pragma once

#include "isaaclab/assets/articulation/articulation.h"

#include <algorithm>
#include <cmath>

namespace unitree
{

// State_RLBase.cpp が設定する述語。hw(DDS モータ) index を受け取り、
// 「今この関節は arm_sdk に奪われているので観測から隠す」なら true を返す。
inline bool (*arm_sdk_obs_mask)(int hw_index) = nullptr;

// >=0 なら「完全に隠す」代わりに **既定姿勢 ±clamp [rad] に丸めて見せる**。
// 完全に隠すと、腕を前に出したことによる骨盤の前傾(足首ゲインが柔らかいので
// 実際に 8°ほど傾く)をポリシーが「転びかけ」と誤認して前へ歩き続ける
// (静止指令のまま 0.2〜0.6 m/s で流れる)。方向だけ薄く伝えると誤認が減る。
// MJLAB_ARM_SDK_MASK_CLAMP で設定。負値(既定)なら従来どおり完全マスク。
inline float arm_sdk_obs_clamp = -1.0f;

// 立位ピッチトリム [rad] (2026-08-19): v1_armsdk の立位平衡は約 -7° の後傾。
// 重力観測を機体 y 軸まわりに回して「実際より後傾している」と見せると、
// ポリシーは前へ起き上がる。MJLAB_PITCH_TRIM_DEG で設定 (State_RLBase が読む)。
// ★ 既定 0 (無効)。姿勢は直るが **移動が壊れる**: 前へ起き上がる力が走行中も
//   効き続けて目標を通り過ぎ、旋回で戻ってまた通り過ぎる極限環になる。
//   実測 (entrance↔exhibit の到達誤差): trim0 → 7-13cm / trim3 → 18-70cm /
//   trim7 → 81-272cm (timeout)。姿勢実験専用のフックとして残す。
inline float pitch_trim_rad = 0.0f;

template <typename LowStatePtr>
class BaseArticulation : public isaaclab::Articulation
{
public:
    BaseArticulation(LowStatePtr lowstate_)
    : lowstate(lowstate_)
    {
        data.joystick = &lowstate->joystick;
    }

    void update() override
    {
        std::lock_guard<std::mutex> lock(lowstate->mutex_);
        // base_angular_velocity
        for(int i(0); i<3; i++) {
            data.root_ang_vel_b[i] = lowstate->msg_.imu_state().gyroscope()[i];
        }
        // project_gravity_body
        data.root_quat_w = Eigen::Quaternionf(
            lowstate->msg_.imu_state().quaternion()[0],
            lowstate->msg_.imu_state().quaternion()[1],
            lowstate->msg_.imu_state().quaternion()[2],
            lowstate->msg_.imu_state().quaternion()[3]
        );
        data.projected_gravity_b = data.root_quat_w.conjugate() * data.GRAVITY_VEC_W;
        // patch: 立位ピッチトリム — 重力ベクトルを機体 y 軸まわりに回す
        if (pitch_trim_rad != 0.0f) {
            const float c = std::cos(pitch_trim_rad), sn = std::sin(pitch_trim_rad);
            const float gx = data.projected_gravity_b[0];
            const float gz = data.projected_gravity_b[2];
            data.projected_gravity_b[0] = c * gx + sn * gz;
            data.projected_gravity_b[2] = -sn * gx + c * gz;
        }
        // joint positions and velocities
        for(int i(0); i< data.joint_ids_map.size(); i++) {
            const int hw = static_cast<int>(data.joint_ids_map[i]);
            // patch: arm_sdk が持っている関節は既定姿勢に固定 / もしくは丸めて見せる
            if (arm_sdk_obs_mask && arm_sdk_obs_mask(hw) &&
                i < static_cast<int>(data.default_joint_pos.size())) {
                const float d = data.default_joint_pos[i];
                if (arm_sdk_obs_clamp >= 0.0f) {
                    const float q = lowstate->msg_.motor_state()[hw].q();
                    data.joint_pos[i] = std::min(std::max(q, d - arm_sdk_obs_clamp),
                                                 d + arm_sdk_obs_clamp);
                } else {
                    data.joint_pos[i] = d;
                }
                data.joint_vel[i] = 0.0f;
                continue;
            }
            data.joint_pos[i] = lowstate->msg_.motor_state()[hw].q();
            data.joint_vel[i] = lowstate->msg_.motor_state()[hw].dq();
        }
    }

    LowStatePtr lowstate;
};

}
