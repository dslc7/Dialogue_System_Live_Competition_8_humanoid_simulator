#!/bin/bash
# =============================================================================
# test_mjlab.sh — 公式 (unitree_rl_mjlab) スタックの自動テスト
# =============================================================================
# gear-sonic には一切触らない。公式スタックだけを起動して落とす。
#
# テスト内容:
#   [1] ビルド成果物の存在確認 (g1_ctrl / unitree_mujoco)
#   [2] wireless_remote 40byte レイアウトの単体テスト
#       （公式 unitree_sdk2 ヘッダを g++ でビルドしてクロスチェック）
#   [3] 排他ガード: 公式 sim 稼働中は mjlab-sim を再起動できないこと
#   [4] 通し検査: 公式 sim + 公式 g1_ctrl を起動し、仮想リモコンで
#       Passive→FixStand→Velocity → 前進 → 旋回 → 脱力（閉ループ判定つき）
#   [5] g1_ctrl のログに FSM 遷移が記録されていること
#
# 使い方:
#   bash scripts/core/test_mjlab.sh              # 全部
#   bash scripts/core/test_mjlab.sh --unit-only  # [1][2] のみ（sim 不要）
#   bash scripts/core/test_mjlab.sh --keep       # 終了後もスタックを残す
# =============================================================================
set -uo pipefail

source "$(cd "$(dirname "$0")" && pwd)/lib_mjlab.sh"

UNIT_ONLY=0
KEEP=0
SIM_SEC=180
DIST=1.0
DEG=90

while [ $# -gt 0 ]; do
    case "$1" in
        --unit-only) UNIT_ONLY=1; shift ;;
        --keep) KEEP=1; shift ;;
        --seconds) SIM_SEC="$2"; shift 2 ;;
        --dist) DIST="$2"; shift 2 ;;
        --deg) DEG="$2"; shift 2 ;;
        -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
        *) mjlab_die "不明な引数: $1" ;;
    esac
done

SIM_LOG=/tmp/mjlab_test_sim.log
CTRL_LOG=/tmp/mjlab_test_ctrl.log
E2E_JSON=/tmp/mjlab_test_e2e.json
FAILED=0
PASSED=0

pass() { echo "  [ok]   $*"; PASSED=$((PASSED + 1)); }
fail() { echo "  [FAIL] $*"; FAILED=$((FAILED + 1)); }

cleanup() {
    if [ "$KEEP" = "1" ]; then
        echo "[test] --keep: スタックは起動したままにします"
        return
    fi
    pkill -f "[o]fficial_ctrl/mjlab_sim.py" 2>/dev/null
    pkill -f "[u]nitree_rl_mjlab/deploy/robots/g1/build/g1_ctrl" 2>/dev/null
    sleep 1
}
trap cleanup EXIT

echo "================= 公式スタック テスト ================="
mjlab_require_submodules

# ---------------------------------------------------------- [1] ビルド成果物
echo ""
echo "[1] ビルド成果物"
if [ -x "$G1_CTRL_BIN" ]; then pass "g1_ctrl: $G1_CTRL_BIN"
else fail "g1_ctrl がありません (bash scripts/core/build_mjlab.sh)"; fi
if [ -x "$SIM_CPP_BIN" ]; then pass "unitree_mujoco (C++ GUI シム): $SIM_CPP_BIN"
else fail "unitree_mujoco がありません (bash scripts/core/build_mjlab.sh)"; fi
for f in "$MJLAB_DIR/deploy/robots/g1/config/policy/velocity/v0/exported/policy.onnx" \
         "$MJLAB_DIR/deploy/robots/g1/config/config.yaml" \
         "$MJLAB_DIR/src/assets/robots/unitree_g1/xmls/scene_g1.xml" \
         "$UMJ_DIR/simulate_python/unitree_sdk2py_bridge.py"; do
    if [ -f "$f" ]; then pass "$(basename "$f") 存在"; else fail "$f がありません"; fi
done

PY="$(mjlab_resolve_py)" || true
if [ -n "$PY" ]; then pass "Python 環境: $PY"; else fail "mujoco + unitree_sdk2py の Python が無い"; fi

# ------------------------------------------------- [2] wireless_remote 単体
echo ""
echo "[2] wireless_remote / FSM シーケンス 単体テスト"
if python3 "$REPO_ROOT/src/mjlab_ctrl/tests/test_wireless_remote.py" > /tmp/mjlab_test_unit.log 2>&1; then
    pass "単体テスト全項目合格 (C++ クロスチェック含む)"
    grep -E "C\+\+ 読み出し" /tmp/mjlab_test_unit.log | sed 's/^/       /'
else
    fail "単体テスト不合格 (/tmp/mjlab_test_unit.log)"
    tail -20 /tmp/mjlab_test_unit.log | sed 's/^/       /'
fi

if [ "$UNIT_ONLY" = "1" ]; then
    echo ""
    echo "================= 結果: ok=$PASSED fail=$FAILED (unit-only) ================="
    [ "$FAILED" = "0" ] || exit 1
    exit 0
fi
[ -n "$PY" ] || { echo "Python 環境が無いため通し検査を中止"; exit 1; }

# ------------------------------------------------------ [3][4] 通し検査
echo ""
echo "[3] 公式スタックの起動"
cleanup
rm -f /dev/shm/*cyclone* 2>/dev/null
mjlab_guard mjlab-sim

setsid nohup bash "$MJLAB_LIB_DIR/run_sim.sh" --headless --seconds "$SIM_SEC" \
    > "$SIM_LOG" 2>&1 < /dev/null &
for _ in $(seq 1 40); do
    grep -q "running" "$SIM_LOG" 2>/dev/null && break
    sleep 0.5
done
if grep -q "running" "$SIM_LOG"; then pass "公式 sim 起動 ($SIM_LOG)"
else fail "公式 sim が起動しません"; tail -15 "$SIM_LOG" | sed 's/^/       /'; exit 1; fi
grep -E "初期姿勢|publish|scene " "$SIM_LOG" | sed 's/^/       /'

# 排他ガードの確認（sim 稼働中なので mjlab-sim は拒否されるべき）
if python3 "$GUARD_PY" --require-free mjlab-sim >/dev/null 2>&1; then
    fail "排他ガードが公式 sim の二重起動を止めていない"
else
    pass "排他ガード: 公式 sim 稼働中は mjlab-sim を拒否"
fi

setsid nohup env NO_AUTO_STARTUP=1 bash "$MJLAB_LIB_DIR/run_deploy.sh" > "$CTRL_LOG" 2>&1 < /dev/null &
for _ in $(seq 1 60); do
    grep -q "FSM: Start Passive" "$CTRL_LOG" 2>/dev/null && break
    sleep 0.5
done
if grep -q "FSM: Start Passive" "$CTRL_LOG"; then pass "公式 g1_ctrl 起動・DDS 接続 ($CTRL_LOG)"
else fail "g1_ctrl が sim に接続できません"; tail -15 "$CTRL_LOG" | sed 's/^/       /'; exit 1; fi

echo ""
echo "[4] 通し検査 (仮想リモコン → FSM → 歩行 → 閉ループ判定)"
if python3 "$REPO_ROOT/src/mjlab_ctrl/tests/e2e_check.py" \
        --dist "$DIST" --deg "$DEG" --json "$E2E_JSON" 2>&1 | sed 's/^/     /'; then
    pass "E2E 全項目合格"
else
    fail "E2E 不合格 (詳細: $E2E_JSON)"
fi

echo ""
echo "[5] g1_ctrl ログの FSM 遷移"
for want in "Change state from Passive to FixStand" "Change state from FixStand to Velocity"; do
    if grep -q "$want" "$CTRL_LOG"; then pass "$want"; else fail "$want が記録されていない"; fi
done
if grep -qE "Change state from (Velocity|FixStand) to Passive" "$CTRL_LOG"; then
    pass "脱力 (→ Passive) が記録されている"
else
    fail "→ Passive の遷移が記録されていない"
fi

echo ""
echo "================= 結果: ok=$PASSED fail=$FAILED ================="
[ "$FAILED" = "0" ] || exit 1
echo "公式スタック (unitree_rl_mjlab + unitree_mujoco) は正常に動作しています。"
