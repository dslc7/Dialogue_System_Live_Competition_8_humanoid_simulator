#!/bin/bash
# =============================================================================
# build_mjlab.sh — 公式 (unitree_rl_mjlab) の C++ 成果物をビルドする（初回のみ）
# =============================================================================
# 生成物:
#   extern/unitree_rl_mjlab/deploy/robots/<robot>/build/<robot>_ctrl
#       … 公式運動制御 (FSM + ONNX policy)。gear-sonic deploy の代替。
#   extern/unitree_rl_mjlab/simulate/build/unitree_mujoco
#       … 公式 MuJoCo GUI シム (= unitree_mujoco の C++ 版・実ゲームパッド前提)
#
# 依存（このマシンでは既に導入済み）:
#   unitree_sdk2 (+ cyclonedds) → $UNITREE_SDK2_PREFIX (既定 /opt/unitree_robotics)
#   sudo apt install -y libyaml-cpp-dev libboost-all-dev libeigen3-dev \
#                       libspdlog-dev libfmt-dev libglfw3-dev zlib1g-dev
#
# 使い方:
#   bash scripts/core/build_mjlab.sh            # g1_ctrl + unitree_mujoco
#   bash scripts/core/build_mjlab.sh --robot g1_23dof
#   bash scripts/core/build_mjlab.sh --ctrl-only | --sim-only
#   bash scripts/core/build_mjlab.sh --clean
# =============================================================================
set -uo pipefail

source "$(cd "$(dirname "$0")" && pwd)/lib_mjlab.sh"

ROBOT="g1"
DO_CTRL=1
DO_SIM=1
CLEAN=0
JOBS="$(nproc --ignore=2 2>/dev/null || echo 4)"

while [ $# -gt 0 ]; do
    case "$1" in
        --robot) ROBOT="$2"; shift 2 ;;
        --ctrl-only) DO_SIM=0; shift ;;
        --sim-only) DO_CTRL=0; shift ;;
        --clean) CLEAN=1; shift ;;
        -j) JOBS="$2"; shift 2 ;;
        -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
        *) mjlab_die "不明な引数: $1" ;;
    esac
done

mjlab_require_submodules
[ -d "$SDK2_PREFIX/include/unitree/dds_wrapper" ] || mjlab_die \
    "unitree_sdk2 (dds_wrapper 付き) が $SDK2_PREFIX に見つかりません。
  https://github.com/unitreerobotics/unitree_sdk2 を導入し、
  別の場所なら UNITREE_SDK2_PREFIX=... を指定してください"

echo "=== 公式スタックのビルド ==="
echo "  repo        : $MJLAB_DIR"
echo "  sdk2 prefix : $SDK2_PREFIX"
echo "  robot       : $ROBOT"
echo "  jobs        : $JOBS"

echo ""
echo "--- [0/2] patches/mjlab の適用 (rt/arm_sdk 上半身オーバライド) ---"
mjlab_apply_patches

# ---------------------------------------------------------------- controller
if [ "$DO_CTRL" = "1" ]; then
    CTRL_DIR="$MJLAB_DIR/deploy/robots/$ROBOT"
    [ -f "$CTRL_DIR/CMakeLists.txt" ] || mjlab_die "$CTRL_DIR がありません"
    echo ""
    echo "--- [1/2] ${ROBOT}_ctrl (公式運動制御) ---"
    [ "$CLEAN" = "1" ] && rm -rf "$CTRL_DIR/build"
    mkdir -p "$CTRL_DIR/build"
    mjlab_set_cmake_args
    ( cd "$CTRL_DIR/build" \
      && cmake .. "${MJLAB_CMAKE_ARGS[@]}" >/tmp/mjlab_build_ctrl.log 2>&1 \
      && make -j"$JOBS" >>/tmp/mjlab_build_ctrl.log 2>&1 ) \
      || { tail -30 /tmp/mjlab_build_ctrl.log; mjlab_die "ctrl のビルドに失敗 (/tmp/mjlab_build_ctrl.log)"; }
    echo "    OK: $CTRL_DIR/build/${ROBOT}_ctrl"
fi

# ------------------------------------------------------------------ simulator
if [ "$DO_SIM" = "1" ]; then
    SIM_DIR="$MJLAB_DIR/simulate"
    echo ""
    echo "--- [2/2] unitree_mujoco (公式 GUI シム) ---"
    [ "$CLEAN" = "1" ] && rm -rf "$SIM_DIR/build"
    mkdir -p "$SIM_DIR/build"
    mjlab_set_cmake_args "$SIM_DIR/mujoco/lib"
    # ※ ターゲットを unitree_mujoco に限定する。同 CMakeLists の `jstest` は
    #    現行 unitree_sdk2 の xKeySwitchUnion 定義と不整合でコンパイルできない
    #    （上流の既知不整合。ゲームパッド確認用の補助ツールで、シムには不要）。
    ( cd "$SIM_DIR/build" \
      && cmake .. "${MJLAB_CMAKE_ARGS[@]}" >/tmp/mjlab_build_sim.log 2>&1 \
      && make unitree_mujoco -j"$JOBS" >>/tmp/mjlab_build_sim.log 2>&1 ) \
      || { tail -30 /tmp/mjlab_build_sim.log; mjlab_die "sim のビルドに失敗 (/tmp/mjlab_build_sim.log)"; }
    echo "    OK: $SIM_DIR/build/unitree_mujoco"
fi

# ------------------------------------------------------------------- Python 側
echo ""
echo "--- Python 版シムの環境確認 ---"
PY="$(mjlab_resolve_py)" || true
if [ -n "$PY" ]; then
    echo "    MJLAB_PY = $PY"
    "$PY" - <<'EOF'
import mujoco, unitree_sdk2py, sys
print(f"    mujoco {mujoco.__version__} / python {sys.version.split()[0]} OK")
EOF
else
    echo "    !! mujoco + unitree_sdk2py が入った Python が見つかりません（Python 版シムは使えません）"
    echo "       MJLAB_PY=... で指定するか、conda env を用意してください"
fi

echo ""
echo "=== 完了 ==="
echo "  Terminal 1: bash scripts/core/run_sim.sh"
echo "  Terminal 2: bash scripts/core/run_deploy.sh"
echo "  Terminal 3: python src/mjlab_ctrl/mjlab_move.py demo"
