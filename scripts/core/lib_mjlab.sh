#!/bin/bash
# =============================================================================
# lib_mjlab.sh — 公式 (unitree_rl_mjlab / unitree_mujoco) スタック共通ヘルパ
# =============================================================================
# gear-sonic 側のスクリプト (run_sim.sh / run_deploy.sh / run_sim_isaac.sh) には
# 一切手を入れていない。公式スタックはこのファイルを source する新規スクリプト群
# (build_mjlab.sh / run_sim.sh / run_deploy.sh / test_mjlab.sh)
# だけで完結する。
#
# 環境変数:
#   MJLAB_PY            公式 sim 用 Python（未指定なら自動判定）
#   UNITREE_SDK2_PREFIX    unitree_sdk2 のインストール先 (既定 /opt/unitree_robotics)
#   MJLAB_DOMAIN_ID     DDS domain id (既定 0)
#   MJLAB_IFACE         DDS インタフェース (既定 lo)
#   MJLAB_FORCE=1       gear-sonic との排他チェックを無視
# =============================================================================

MJLAB_LIB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$MJLAB_LIB_DIR/../.." && pwd)"

MJLAB_DIR="$REPO_ROOT/extern/unitree_rl_mjlab"
UMJ_DIR="$REPO_ROOT/extern/unitree_mujoco"
SDK2_PREFIX="${UNITREE_SDK2_PREFIX:-/opt/unitree_robotics}"

G1_CTRL_DIR="$MJLAB_DIR/deploy/robots/g1"
G1_CTRL_BIN="$G1_CTRL_DIR/build/g1_ctrl"
SIM_CPP_BIN="$MJLAB_DIR/simulate/build/unitree_mujoco"
SIM_PY="$REPO_ROOT/src/mjlab_ctrl/mjlab_sim.py"
GUARD_PY="$REPO_ROOT/src/mjlab_ctrl/stack_guard.py"

MJLAB_DOMAIN_ID="${MJLAB_DOMAIN_ID:-0}"
MJLAB_IFACE="${MJLAB_IFACE:-lo}"

mjlab_die() {
    echo "[mjlab] ERROR: $*" >&2
    exit 1
}

# extern の submodule が入っているか
mjlab_require_submodules() {
    [ -d "$MJLAB_DIR/deploy" ] || mjlab_die \
        "extern/unitree_rl_mjlab が空です。'git submodule update --init extern/unitree_rl_mjlab' を実行してください"
    [ -f "$UMJ_DIR/simulate_python/unitree_sdk2py_bridge.py" ] || mjlab_die \
        "extern/unitree_mujoco が空です。'git submodule update --init extern/unitree_mujoco' を実行してください"
}

# mujoco + unitree_sdk2py が使える Python を 1 つ選ぶ。
#   ツアー録画や既存 nav 連携では GT/xq を ZMQ で流すため pyzmq も要る。
#   そこで「zmq もある環境」を優先し、無ければ zmq 無しでも可の環境に落とす。
mjlab_resolve_py() {
    local candidates=()
    [ -n "${MJLAB_PY:-}" ] && candidates+=("$MJLAB_PY")
    candidates+=(
        "$REPO_ROOT/.venv/bin/python"
        "$REPO_ROOT/extern/GR00T-WholeBodyControl/.venv_sim/bin/python"
        "$HOME/anaconda3/envs/mujoco_env/bin/python"
        "$HOME/miniconda3/envs/mujoco_env/bin/python"
    )
    local py
    for py in "${candidates[@]}"; do          # 1st pass: zmq まで揃っているもの
        [ -x "$py" ] || continue
        if "$py" -c "import mujoco, unitree_sdk2py, zmq" >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    for py in "${candidates[@]}"; do          # 2nd pass: 最低限
        [ -x "$py" ] || continue
        if "$py" -c "import mujoco, unitree_sdk2py" >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    echo "" # 呼び出し側で判定
    return 1
}

# 見つかった Python を MJLAB_PY_RESOLVED に入れる。無ければその場で終了する。
# （$(...) の中で exit してもサブシェルしか抜けないので、変数に入れる形にしてある）
mjlab_require_py() {
    MJLAB_PY_RESOLVED="$(mjlab_resolve_py)" || true
    if [ -z "${MJLAB_PY_RESOLVED:-}" ]; then
        mjlab_die "mujoco + unitree_sdk2py が入った Python が見つかりません。
  MJLAB_PY=/path/to/python で明示指定してください。
  （このマシンでは conda env 'mujoco_env' が該当します）"
    fi
}

# gear-sonic / 公式スタックの排他チェック
#   $1: mjlab-sim | mjlab-ctrl
mjlab_guard() {
    local role="$1"
    if [ "${MJLAB_FORCE:-0}" = "1" ]; then
        echo "[mjlab] MJLAB_FORCE=1: 排他チェックをスキップします"
        return 0
    fi
    local py
    py="$(mjlab_resolve_py)" || true
    [ -n "$py" ] || py="$(command -v python3)"
    "$py" "$GUARD_PY" --require-free "$role" || exit 1
}

# ビルド済みバイナリの存在確認
mjlab_require_bin() {
    local bin="$1"
    [ -x "$bin" ] || mjlab_die "$bin がありません。先に 'bash scripts/core/build_mjlab.sh' を実行してください"
}

# patches/mjlab を extern/unitree_rl_mjlab に symlink 適用する。
#   既存の scripts/patches/apply_patches.sh（gr00t / kimodo 用）には手を入れず、
#   公式スタックのビルド時にここで適用する（C++ なので再ビルドが必要 = build 時が適切）。
#   元ファイルは初回のみ .orig として退避する。
mjlab_apply_patches() {
    local patch_root="$REPO_ROOT/patches/mjlab"
    [ -d "$patch_root" ] || return 0
    local n=0
    while IFS= read -r pf; do
        local rel="${pf#$patch_root/}"
        local target="$MJLAB_DIR/$rel"
        [ -e "$(dirname "$target")" ] || mkdir -p "$(dirname "$target")"
        if [ -f "$target" ] && [ ! -L "$target" ] && [ ! -f "${target}.orig" ]; then
            cp "$target" "${target}.orig"
            echo "    [backup] $rel → $rel.orig"
        fi
        # scripts/patches/apply_patches.sh と同じ規則: xml/sh はコピー、他は symlink
        if [[ "$rel" == *.xml || "$rel" == *.sh ]]; then
            cp --remove-destination "$pf" "$target"
            echo "    [copy]   $rel"
        else
            ln -sf "$pf" "$target"
            echo "    [link]   $rel"
        fi
        n=$((n + 1))
    done < <(find "$patch_root" -type f ! -name '*.orig' ! -path '*__pycache__*')
    [ "$n" -gt 0 ] && echo "    patches/mjlab: $n ファイル適用"
    return 0
}

# cmake に渡す共通フラグを配列 MJLAB_CMAKE_ARGS に設定する。
#   unitree_sdk2 が /opt/unitree_robotics に入っている環境向け。公式 CMakeLists は
#   /usr/local/include/ddscxx を前提に書かれているため、extern を書き換えずに
#   -I / -L をここから注入する（追加 rpath は $1 で渡せる）。
mjlab_set_cmake_args() {
    local extra_rpath="${1:-}"
    local link_flags="-L$SDK2_PREFIX/lib -Wl,-rpath,$SDK2_PREFIX/lib"
    [ -n "$extra_rpath" ] && link_flags="$link_flags -Wl,-rpath,$extra_rpath"
    MJLAB_CMAKE_ARGS=(
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_PREFIX_PATH="$SDK2_PREFIX/lib/cmake"
        -DCMAKE_CXX_FLAGS="-I$SDK2_PREFIX/include -I$SDK2_PREFIX/include/ddscxx"
        -DCMAKE_EXE_LINKER_FLAGS="$link_flags"
    )
}
