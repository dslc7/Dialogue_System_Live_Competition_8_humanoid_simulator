// ============================================================================
// PATCH (mobile-robot-dialogue-system): rt/arm_sdk による上半身オーバライド追加
// ============================================================================
// 元ファイル: extern/unitree_rl_mjlab/deploy/robots/g1/src/State_RLBase.cpp
//   (.orig として同ディレクトリに退避される / patches/ 経由で symlink 適用)
//
// 追加点は `apply_arm_sdk_override()` と run() からの 1 行呼び出しのみ。
// 公式のポリシー実行・observation 登録は元のまま。
//
// なぜ必要か:
//   公式 g1_ctrl は Velocity 状態で **29 関節すべて** をポリシー出力で書くため、
//   本プロジェクトの「脚は運動制御に任せ、上半身だけ身振りに使う」構成が取れない。
//   本機の実機では公式運控 (FSM200) の `rt/arm_sdk` weight 混合でこれを実現している
//   (src/motion/arm_sdk_gesture.py)。同じプロトコルを g1_ctrl 側にも実装すれば、
//   **同一の身振りツールが gear-sonic / 公式運控 / 公式 mjlab の 3 つで使える**。
//
// プロトコル (公式 g1_arm7_sdk_dds_example と同一):
//   topic  rt/arm_sdk    型 unitree_hg::LowCmd_
//   motor_cmd[29].q      = weight (0=ポリシーに返す, 1=arm_sdk が上半身を持つ)
//   motor_cmd[j].{q,dq,kp,kd,tau} = 対象関節の指令 (j は下記 joint set)
//
// 既定の対象関節 = 12 (腰 yaw) + 15..28 (肩P/R/Y・肘・手首R/P/Y ×左右)。
//   本機の実機に合わせている: 腰は左右回転(yaw)のみ可動、前後(pitch)と roll は
//   硬件ロックなので外部制御の対象にしない → 13,14 はポリシーに残す。
//   環境変数で変更できる:
//     MJLAB_ARM_SDK_JOINTS="15-28"   (腕のみ / カンマ区切り・a-b レンジ可)
//     MJLAB_ARM_SDK=0                (機能を完全に無効化)
//     MJLAB_ARM_SDK_RAMP=2.0         (weight の追従速度 [1/s], 既定 2.0)
//     MJLAB_ARM_SDK_MASK_OBS=0       (観測マスクを切る = 上流そのままの脆い挙動)
//     MJLAB_ARM_SDK_LOCK_LEGS=1      (身振り中の脚固定を試す。※実測で転倒するので既定 OFF)
//     MJLAB_ARM_SDK_LEG_KP_SCALE=4.0 / _KD_SCALE=2.0  (脚固定の剛性倍率)
// ============================================================================

#include "FSM/State_RLBase.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include <unordered_map>
#include <cmath>

// --- patch: arm_sdk override 用 ---
#include <algorithm>
#include <cstdlib>
#include <mutex>
#include <string>
#include <vector>
// ----------------------------------

namespace isaaclab
{
// keyboard velocity commands example
// change "velocity_commands" observation name in policy deploy.yaml to "keyboard_velocity_commands"
REGISTER_OBSERVATION(keyboard_velocity_commands)
{
    std::string key = FSMState::keyboard->key();
    static auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    static std::unordered_map<std::string, std::vector<float>> key_commands = {
        {"w", {1.0f, 0.0f, 0.0f}},
        {"s", {-1.0f, 0.0f, 0.0f}},
        {"a", {0.0f, 1.0f, 0.0f}},
        {"d", {0.0f, -1.0f, 0.0f}},
        {"q", {0.0f, 0.0f, 1.0f}},
        {"e", {0.0f, 0.0f, -1.0f}}
    };
    std::vector<float> cmd = {0.0f, 0.0f, 0.0f};
    if (key_commands.find(key) != key_commands.end())
    {
        cmd = key_commands[key];
    }
    return cmd;
}

}

// ============================ patch: arm_sdk override ========================
namespace
{

constexpr int kWeightIndex = 29;   // motor_cmd[29].q = weight (公式規約)

std::shared_ptr<unitree::robot::g1::subscription::ArmSdk> g_arm_sdk;
std::vector<int> g_arm_joints;
float g_weight = 0.0f;             // 実際に適用中の weight (急変を避けて追従させる)
float g_ramp = 2.0f;               // weight 追従速度 [1/s]
bool  g_enabled = false;
bool  g_logged_active = false;
bool  g_mask_obs = true;           // override 中の上半身をポリシー観測から隠すか

// ---- 身振り中に脚を固定する (gear-sonic / 実機の公式運控と同じ見え方にする) ----
// 素のままだと、arm_sdk で腕を動かしている間ポリシーが足踏みを続ける
// (実測: base が平均 55cm・最大 209cm 動き、足が 44% の時間浮く)。
// gear-sonic は身振り中は足を固定して上半身だけ動かし、実機の公式運控も同様。
// そこで「weight が立っている間だけ脚を剛性を上げて固定する」を実装したが、
// **実測の結果これは使えない**: 純粋な関節 PD 保持にはバランス制御が無いので
// wave/salute/clap いずれも 1〜2 秒で転倒した (z→0.05, 傾き 3.13rad)。
// FixStand が自立できないのと同じ理由。よって既定は OFF。
// 足踏みを抑えるのは official_move.hold_position (定点保持) 側の役目。
// 実験したいときだけ MJLAB_ARM_SDK_LOCK_LEGS=1 で有効化する。
bool  g_lock_legs = false;
float g_leg_kp_scale = 4.0f;
float g_leg_kd_scale = 2.0f;
std::vector<int> g_lock_joints;    // 固定する関節 (脚 + 腰 roll/pitch)
std::vector<float> g_lock_q;       // 保持目標 (身振り開始時にラッチ)
bool  g_lock_latched = false;

// unitree_articulation.h から呼ばれる述語（詳細はそちらのコメント参照）
bool arm_sdk_obs_mask_pred(int hw)
{
    if (!g_mask_obs || g_weight <= 1e-3f) return false;
    return std::find(g_arm_joints.begin(), g_arm_joints.end(), hw) != g_arm_joints.end();
}

std::vector<int> parse_joint_spec(const std::string& spec)
{
    std::vector<int> out;
    size_t pos = 0;
    while (pos <= spec.size())
    {
        size_t comma = spec.find(',', pos);
        std::string tok = spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        if (!tok.empty())
        {
            size_t dash = tok.find('-');
            try {
                if (dash == std::string::npos) {
                    out.push_back(std::stoi(tok));
                } else {
                    int a = std::stoi(tok.substr(0, dash));
                    int b = std::stoi(tok.substr(dash + 1));
                    for (int j = std::min(a, b); j <= std::max(a, b); ++j) out.push_back(j);
                }
            } catch (const std::exception&) {
                spdlog::warn("arm_sdk: joint spec '{}' を解釈できません (無視)", tok);
            }
        }
        if (comma == std::string::npos) break;
        pos = comma + 1;
    }
    return out;
}

void arm_sdk_init()
{
    const char* off = std::getenv("MJLAB_ARM_SDK");
    if (off && std::string(off) == "0") {
        spdlog::info("arm_sdk override: 無効 (MJLAB_ARM_SDK=0)");
        g_enabled = false;
        return;
    }
    const char* spec = std::getenv("MJLAB_ARM_SDK_JOINTS");
    g_arm_joints = spec ? parse_joint_spec(spec) : parse_joint_spec("12,15-28");
    if (const char* r = std::getenv("MJLAB_ARM_SDK_RAMP")) {
        try { g_ramp = std::stof(r); } catch (const std::exception&) {}
    }
    if (const char* m = std::getenv("MJLAB_ARM_SDK_MASK_OBS")) {
        g_mask_obs = !(std::string(m) == "0");
    }
    if (const char* c = std::getenv("MJLAB_ARM_SDK_MASK_CLAMP")) {
        try { unitree::arm_sdk_obs_clamp = std::stof(c); } catch (const std::exception&) {}
    }
    if (const char* t = std::getenv("MJLAB_PITCH_TRIM_DEG")) {
        try {
            unitree::pitch_trim_rad = std::stof(t) * 3.14159265f / 180.0f;
            spdlog::info("pitch trim: {}°", t);
        } catch (const std::exception&) {}
    }
    if (const char* l = std::getenv("MJLAB_ARM_SDK_LOCK_LEGS")) {
        g_lock_legs = (std::string(l) == "1");   // 既定 OFF (転倒するため)
    }
    if (const char* s = std::getenv("MJLAB_ARM_SDK_LEG_KP_SCALE")) {
        try { g_leg_kp_scale = std::stof(s); } catch (const std::exception&) {}
    }
    if (const char* s = std::getenv("MJLAB_ARM_SDK_LEG_KD_SCALE")) {
        try { g_leg_kd_scale = std::stof(s); } catch (const std::exception&) {}
    }
    // 脚 12 関節 + 腰 roll/pitch。ただし arm_sdk が持つ関節は除く。
    g_lock_joints.clear();
    for (int j = 0; j < 15; ++j) {
        if (j == 12) continue;   // 腰 yaw は arm_sdk 側 (身振りに使う)
        if (std::find(g_arm_joints.begin(), g_arm_joints.end(), j) != g_arm_joints.end()) continue;
        g_lock_joints.push_back(j);
    }
    g_arm_sdk = std::make_shared<unitree::robot::g1::subscription::ArmSdk>();
    g_enabled = !g_arm_joints.empty();
    unitree::arm_sdk_obs_mask = g_enabled ? &arm_sdk_obs_mask_pred : nullptr;
    spdlog::info("arm_sdk override: 有効 topic=rt/arm_sdk joints=[{}..{}] n={} ramp={}/s "
                 "観測マスク={}",
                 g_arm_joints.front(), g_arm_joints.back(), g_arm_joints.size(), g_ramp,
                 g_mask_obs ? "ON(実機の公式運控相当)" : "OFF(上流そのまま)");
}

// ポリシー側のゲイン基準値 (State_RLBase::enter() が設定した値) を 1 度だけ控える。
// lowcmd の kp/kd は毎 tick 書き直されない (run() が書くのは q だけ) ので、
// その場の値を混合すると tick ごとに合成が累積してポリシー値に戻らなくなる。
std::vector<float> g_kp0, g_kd0;
bool g_gain_captured = false;

void capture_policy_gains(const std::unique_ptr<LowCmd_t>& lowcmd)
{
    const auto& mc = lowcmd->msg_.motor_cmd();
    g_kp0.assign(mc.size(), 0.f);
    g_kd0.assign(mc.size(), 0.f);
    for (size_t j = 0; j < mc.size(); ++j) {
        g_kp0[j] = mc[j].kp();
        g_kd0[j] = mc[j].kd();
    }
    g_gain_captured = true;
}

// ポリシー出力を書き終えた lowcmd に対し、上半身だけ arm_sdk 指令を weight 混合する。
void apply_arm_sdk_override(std::unique_ptr<LowCmd_t>& lowcmd,
                            const std::shared_ptr<LowState_t>& lowstate, double dt)
{
    if (!g_enabled || !g_arm_sdk) return;
    if (!g_gain_captured) capture_policy_gains(lowcmd);

    float target_w = 0.0f;
    static std::vector<float> q(35, 0.f), kp(35, 0.f), kd(35, 0.f), tau(35, 0.f);

    if (!g_arm_sdk->isTimeout())
    {
        std::lock_guard<std::mutex> lk(g_arm_sdk->mutex_);
        const auto& mc = g_arm_sdk->msg_.motor_cmd();
        target_w = std::clamp(mc[kWeightIndex].q(), 0.0f, 1.0f);
        for (int j : g_arm_joints) {
            if (j < 0 || j >= static_cast<int>(mc.size())) continue;
            q[j]   = mc[j].q();
            kp[j]  = mc[j].kp();
            kd[j]  = mc[j].kd();
            tau[j] = mc[j].tau();
        }
    }

    // weight は急に切り替えず追従させる (publisher 停止時も滑らかにポリシーへ返す)
    const float step = g_ramp * static_cast<float>(dt);
    g_weight += std::clamp(target_w - g_weight, -step, step);
    if (g_weight <= 1e-4f) {
        if (g_logged_active) {
            // ポリシーのゲインへ完全に戻す（上半身 + 固定していた脚）
            auto& out = lowcmd->msg_.motor_cmd();
            for (int j : g_arm_joints) {
                if (j < 0 || j >= static_cast<int>(out.size())) continue;
                out[j].kp() = g_kp0[j];
                out[j].kd() = g_kd0[j];
                out[j].tau() = 0.0f;
            }
            for (int j : g_lock_joints) {
                if (j < 0 || j >= static_cast<int>(out.size())) continue;
                out[j].kp() = g_kp0[j];
                out[j].kd() = g_kd0[j];
            }
            spdlog::info("arm_sdk override: 解除 (上半身と脚をポリシーへ返却)");
            g_logged_active = false;
        }
        g_lock_latched = false;
        return;
    }
    if (!g_logged_active) { spdlog::info("arm_sdk override: 適用開始 (weight→{:.2f})", target_w); g_logged_active = true; }

    const float w = g_weight;
    auto& out = lowcmd->msg_.motor_cmd();
    for (int j : g_arm_joints) {
        if (j < 0 || j >= static_cast<int>(out.size())) continue;
        // q はポリシーが毎 tick 書き直すのでその場の値と混合してよい。
        // kp/kd/tau は書き直されないので、控えておいたポリシー基準値と混合する。
        out[j].q()   = (1.0f - w) * out[j].q() + w * q[j];
        out[j].kp()  = (1.0f - w) * g_kp0[j]   + w * kp[j];
        out[j].kd()  = (1.0f - w) * g_kd0[j]   + w * kd[j];
        out[j].tau() = w * tau[j];
        out[j].dq()  = 0.0f;
    }

    // ---- 脚の固定 (身振り中は足を動かさない = gear-sonic / 実機と同じ見え方) ----
    if (g_lock_legs && !g_lock_joints.empty()) {
        if (!g_lock_latched) {
            // 身振り開始時の実姿勢を保持目標としてラッチする
            g_lock_q.assign(35, 0.0f);
            std::lock_guard<std::mutex> lk(lowstate->mutex_);
            const auto& ms = lowstate->msg_.motor_state();
            for (int j : g_lock_joints) {
                if (j >= 0 && j < static_cast<int>(ms.size())) g_lock_q[j] = ms[j].q();
            }
            g_lock_latched = true;
            spdlog::info("arm_sdk override: 脚を固定 (kp x{} kd x{})",
                         g_leg_kp_scale, g_leg_kd_scale);
        }
        for (int j : g_lock_joints) {
            if (j < 0 || j >= static_cast<int>(out.size())) continue;
            // weight で混ぜる: 立ち上がり/解除時に段差が出ないように
            out[j].q()  = (1.0f - w) * out[j].q() + w * g_lock_q[j];
            out[j].kp() = (1.0f - w) * g_kp0[j] + w * (g_kp0[j] * g_leg_kp_scale);
            out[j].kd() = (1.0f - w) * g_kd0[j] + w * (g_kd0[j] * g_leg_kd_scale);
            out[j].dq() = 0.0f;
            out[j].tau() = 0.0f;
        }
    }
}

}  // namespace
// ====================== /patch: arm_sdk override ============================


State_RLBase::State_RLBase(int state_mode, std::string state_string)
: FSMState(state_mode, state_string)
{
    auto cfg = param::config["FSM"][state_string];
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");

    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), 1.0); },
            FSMStringMap.right.at("Passive")
        )
    );

    arm_sdk_init();   // patch: 上半身オーバライドの購読を用意
}

// ============== patch: 腕は既定姿勢を基準にする (arm default hold) ==============
// v1_armsdk の訓練では腕関節はランダマイザが常時上書きし、ポリシーの腕出力は
// **一度も環境に作用しない** (勾配が流れず学習されないノイズ)。これを配備で
// そのまま腕に流すと、静止立位で 3.9Hz の全身代償振動になる (実測: 右肩roll
// p2p 27°、訓練シム内でも同様)。実機の公式運控と同じく、arm_sdk が持っていない
// 間 (weight=0) は腕+腰yaw を既定姿勢で保持する。これは訓練分布 (腕=既定 or
// 身振り軌道, 観測マスクで既定に見える) とも一致する。MJLAB_ARM_HOLD=0 で無効。
namespace {
bool g_hold_inited = false;
bool g_hold_enable = true;
std::vector<float> g_default_hw;   // hw index → 既定角

void arm_hold_init(const std::unique_ptr<isaaclab::ManagerBasedRLEnv>& env)
{
    if (g_hold_inited) return;
    g_hold_inited = true;
    if (const char* e = std::getenv("MJLAB_ARM_HOLD")) g_hold_enable = std::string(e) != "0";
    g_default_hw.assign(35, 0.0f);
    try {
        auto def = env->cfg["default_joint_pos"].as<std::vector<float>>();
        const auto& map = env->robot->data.joint_ids_map;
        for (size_t i = 0; i < map.size() && i < def.size(); ++i)
            g_default_hw[map[i]] = def[i];
    } catch (const std::exception& e) {
        spdlog::warn("arm default hold: default_joint_pos を読めません ({}) — 無効化", e.what());
        g_hold_enable = false;
    }
    if (g_hold_enable && g_enabled)
        spdlog::info("arm default hold: 有効 (weight=0 の間は腕+腰yawを既定姿勢で保持 = "
                     "未訓練の腕出力を遮断)");
}
}  // namespace
// ============= /patch: arm default hold ========================================

void State_RLBase::run()
{
    auto action = env->action_manager->processed_actions();
    for(int i(0); i < env->robot->data.joint_ids_map.size(); i++) {
        lowcmd->msg_.motor_cmd()[env->robot->data.joint_ids_map[i]].q() = action[i];
    }
    // patch: 腕既定保持 — ポリシーの腕出力を既定姿勢に置き換える。
    // arm_sdk 身振り中は apply_arm_sdk_override が (1-w)*既定 + w*身振り で混合。
    arm_hold_init(env);
    if (g_hold_enable && g_enabled) {
        auto& out = lowcmd->msg_.motor_cmd();
        for (int j : g_arm_joints) {
            if (j < 0 || j >= static_cast<int>(out.size())) continue;
            out[j].q() = g_default_hw[j];
        }
    }
    apply_arm_sdk_override(lowcmd, lowstate, 0.001);   // patch: FSM は 1kHz (CtrlFSM::dt)
}
