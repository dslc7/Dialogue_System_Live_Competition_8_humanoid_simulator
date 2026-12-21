#!/bin/bash
# =============================================================================
# run_sim.sh — シミュレータ起動 (参賽者の正準エントリ)
#              公式 (unitree_rl_mjlab / unitree_mujoco) MuJoCo シミュレータ
# =============================================================================
# 店舗シーン + 関節つき user model(部長) + 一人称カメラ + user 操作
# (キーボード/Xbox 手柄) を一括で立ち上げる。
# ※ 旧 gear-sonic 版 (run_sim_GR00T.sh, 主催者ローカル) とは【排他】。
#   どちらも rt/lowstate を発行するため同時起動は DDS 衝突 (起動前に自動チェック)。
#
# バックエンド (MJLAB_SIM_BACKEND):
#   py  (既定) … src/mjlab_ctrl/mjlab_sim.py
#                公式 unitree_mujoco の DDS ブリッジを無改造 import し、
#                ゲームパッド無しで仮想リモコン (UDP) から FSM/速度を駆動できる。
#                ヘッドレス可・自動テスト可・GT テレメトリ (UDP 5571) 付き。
#   cpp        … extern/unitree_rl_mjlab/simulate/build/unitree_mujoco
#                公式ドキュメントどおりの GUI シム。**実ゲームパッド必須**
#                (simulate/config.yaml の use_joystick=1 / /dev/input/js0)。
#
# 例:
#   bash scripts/core/run_sim.sh                   # MuJoCo ビューア付き (既定)
#   bash scripts/core/run_sim.sh --headless        # 窓なし (自動テスト/録画用)
#   bash scripts/core/run_sim.sh --seconds 60
#   MJLAB_SIM_BACKEND=cpp bash scripts/core/run_sim.sh
# =============================================================================
set -uo pipefail

source "$(cd "$(dirname "$0")" && pwd)/lib_mjlab.sh"

# ── WSL: GPU(d3d12) で描画させる ────────────────────────────────────────
# WSL では既定のままだと llvmpipe (CPU 描画) に落ちて激しく重くなる。
# /dev/dxg があれば WSL とみなして GPU パスを有効化する。
# (同僚が旧スタックで見つけた対処。新スタックにも同じ問題があるので取り込む)
if [ -e /dev/dxg ]; then
    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
    echo "[run_sim] WSL を検出 — GPU 描画 (d3d12) を有効化"
fi

BACKEND="${MJLAB_SIM_BACKEND:-py}"

# ── ビューアは**既定 ON** (2026-08-21 利用者要望: 全ての利用例が --viewer 付き
#    だったので既定化)。--headless で無効。DISPLAY が無い環境は自動で窓なし。
#    --viewer は互換のため受け続ける (冗長なだけ)。
ARGS=()
WANT_VIEWER=auto
for _a in "$@"; do
    case "$_a" in
        --viewer)   WANT_VIEWER=1 ;;
        --headless) WANT_VIEWER=0 ;;
        *) ARGS+=("$_a") ;;
    esac
done
if [ "$WANT_VIEWER" = "auto" ]; then
    if [ -n "${DISPLAY:-}" ]; then WANT_VIEWER=1; else WANT_VIEWER=0; fi
fi
set -- ${ARGS[@]+"${ARGS[@]}"}

mjlab_require_submodules
# ── 残骸掃除 (2026-08-19) ──────────────────────────────────────────────
# 前回の sim / カメラが残っていると ZMQ の bind が Address already in use で
# 死ぬ (特にカメラの 5555)。起動前に旧プロセスとポート占有者を必ず掃除する。
for _pat in "src/mjlab_ctrl/ego_camera.py" "src/mjlab_ctrl/mjlab_sim.py"; do
    _pids=$(pgrep -f "$_pat" 2>/dev/null || true)
    if [ -n "$_pids" ]; then
        echo "[run_sim] 旧プロセスを掃除: $(basename "$_pat") (pid $_pids)"
        kill $_pids 2>/dev/null || true
    fi
done
for _port in 5555 5560; do
    _pids=$(fuser -n tcp "$_port" 2>/dev/null | tr -d ' ' || true)
    if [ -n "$_pids" ]; then
        echo "[run_sim] tcp:$_port を占有するプロセスを解放: $_pids"
        fuser -k -n tcp "$_port" >/dev/null 2>&1 || true
    fi
done
sleep 1

# ── 旧版 (gear-sonic) モジュールの残骸を検出して警告 ─────────────────────
# 元の作業ツリーのまま新版へ切り替えると、.gitignore 対象の旧モジュールが
# 消えずに残る。旧 API は ZMQ 5556 へ投げっぱなしの開ループなので、新スタックでは
# **エラーも出さずロボットが動かないまま「到着」と報告し続ける** (実測)。
# 主催者環境など意図的に残す場合は MJLAB_SKIP_LEGACY_WARN=1。
if [ "${MJLAB_SKIP_LEGACY_WARN:-0}" != "1" ]; then
    for _old in "$REPO_ROOT/src/move/g1_move_test.py" \
                "$REPO_ROOT/src/dialogue_system/g1_realtime_dialogue.py"; do
        [ -f "$_old" ] || continue
        # 配布物の src/move/ は**互換層**なので警告しない (これが無いと
        # 参賽者は毎回の起動で偽の警告を見ることになる)
        grep -q "旧版 (gear-sonic) 移動 API の互換層" "$_old" 2>/dev/null && continue
        echo "[run_sim] ⚠ 旧版 (gear-sonic) のモジュールが残っています: ${_old#$REPO_ROOT/}" >&2
        echo "          新スタックでは動きませんが **エラーも出ません**" >&2
        echo "          (ロボットが動かないまま『到着』と報告し続けます)。" >&2
        echo "          移行手順と新 API の対応表: MIGRATION.md" >&2
    done
fi

mjlab_guard mjlab-sim

if [ "$BACKEND" = "cpp" ]; then
    mjlab_require_bin "$SIM_CPP_BIN"
    if [ ! -e /dev/input/js0 ]; then
        echo "[mjlab] !! /dev/input/js0 が見つかりません。" >&2
        echo "   公式 C++ シムは simulate/config.yaml の use_joystick=1 のため" >&2
        echo "   ゲームパッド無しでは起動直後に exit(1) します。" >&2
        echo "   ゲームパッドが無い場合は既定の Python バックエンドを使ってください:" >&2
        echo "     bash scripts/core/run_sim.sh" >&2
        exit 1
    fi
    echo "=== 公式 C++ シム (unitree_mujoco) ==="
    echo "  config: $MJLAB_DIR/simulate/config.yaml"
    echo "  domain=$MJLAB_DOMAIN_ID iface=$MJLAB_IFACE"
    cd "$MJLAB_DIR" || exit 1
    exec "$SIM_CPP_BIN" -i "$MJLAB_DOMAIN_ID" -n "$MJLAB_IFACE" "$@"
fi

mjlab_require_py
PY="$MJLAB_PY_RESOLVED"

# (--viewer はネイティブ MuJoCo ビューア。手動キー操作をよりクリーンに行いたい
#  場合は別窓 `user_control.py` も併用できる — ビューア内蔵ショートカットと
#  重ならない専用キー窓 + 店舗全景/一人称の 2 画面)

# ── 店舗シーンが無ければ生成する ─────────────────────────────────────────
# scene_g1_store.xml は submodule(extern/unitree_rl_mjlab) の中に作るので
# **リポジトリには入らない**。クローン直後は存在しないため、ここで自動生成する。
STORE_SCENE="$REPO_ROOT/extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1_store.xml"
LAYOUT_SRC="$REPO_ROOT/src/mjlab_ctrl/assets/store_layout.xml"
if [ ! -f "$STORE_SCENE" ] || [ "$LAYOUT_SRC" -nt "$STORE_SCENE" ]; then
    echo "[run_sim] 店舗シーンを生成します (初回 or 什器レイアウト更新時)"
    "$PY" "$REPO_ROOT/src/mjlab_ctrl/make_store_scene.py" || {
        echo "[run_sim] シーン生成に失敗しました"; exit 1; }
fi


echo "=== 公式 Python シム (mjlab_sim.py) ==="
echo "  python : $PY"
echo "  bridge : $UMJ_DIR/simulate_python/unitree_sdk2py_bridge.py (無改造)"
echo "  joystick: udp://127.0.0.1:5570   telemetry: udp://127.0.0.1:5571"
echo "  → 次に別ターミナルで: bash scripts/core/run_deploy.sh"
cd "$REPO_ROOT" || exit 1

# ── ロボット一人称カメラ (tcp://5555) ─────────────────────────────────────
# ★ **別プロセス**で回す。オフスクリーン描画は本機で 1 枚 84ms かかるので、
#   物理ループの中で 15fps 描くと実時間率が 1.00x → 0.06x まで落ち、移動 API の
#   タイムアウトが総崩れになる(実測)。描画は sim の b"xq" を購読して行うため
#   物理には一切触れない。配信形式・ポートは従来どおり。
#   MJLAB_CAM=0 で無効化 (描画が要らない検証を少しでも軽くしたいとき)。
CAM_GT_PORT=5560
for i in $(seq 1 $#); do
    eval "a=\${$i}"
    if [ "$a" = "--gt-zmq-port" ]; then j=$((i+1)); eval "CAM_GT_PORT=\${$j}"; fi
done


if [ "${MJLAB_CAM:-1}" != "0" ]; then
    # ★ オフスクリーン描画は NVIDIA GLX を強制する。既定の GLX vendor 選択では
    #   不可視コンテキストが llvmpipe (CPU) に落ち、1 枚 274ms (実測) → 3fps に
    #   なる。この 2 変数で 0.7ms/枚 (390 倍) = 512² 15fps を余裕で満たす。
    ( sleep 8
      # WSL では d3d12 パスを使うので NVIDIA GLX の強制はしない (競合する)。
      if [ -e /dev/dxg ]; then _GLENV=(MUJOCO_GL=glfw)
      else _GLENV=(MUJOCO_GL=glfw __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia)
      fi
      exec env "${_GLENV[@]}" \
           "$PY" -u "$REPO_ROOT/src/mjlab_ctrl/ego_camera.py" \
           --gt-port "$CAM_GT_PORT" ) &
    CAM_PID=$!
    trap 'kill $CAM_PID 2>/dev/null' EXIT INT TERM
fi

VIEWER_FLAG=()
[ "$WANT_VIEWER" = "1" ] && VIEWER_FLAG=(--viewer)
# ★ ビューア窓も NVIDIA GLX で描く (2026-09-26): 既定の GLX vendor 選択では窓が Intel 内蔵 GPU
#   (Arrow Lake) に落ち、店舗シーン 1706x1066 で 30fps に届かず「窓がもたつく」。ego_camera と同じ
#   2 変数で RTX 側へ。WSL (d3d12) と NVIDIA GLX が無い機では従来どおり (glxinfo 不要: 失敗しても
#   GLX は既定 vendor へ黙って戻るのではなく起動に失敗し得るので、ドライバの有無で分岐)。
if [ ! -e /dev/dxg ] && [ -e /usr/share/glvnd/egl_vendor.d/10_nvidia.json -o -e /usr/lib/x86_64-linux-gnu/libGLX_nvidia.so.0 ] \
   && [ "${MJLAB_VIEWER_GPU:-nvidia}" = "nvidia" ]; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    echo "[run_sim] ビューア描画: NVIDIA GLX (MJLAB_VIEWER_GPU=default で従来の既定 GPU)"
fi
exec "$PY" -u "$SIM_PY" \
    --domain-id "$MJLAB_DOMAIN_ID" \
    --interface "$MJLAB_IFACE" \
    ${VIEWER_FLAG[@]+"${VIEWER_FLAG[@]}"} \
    "$@"
