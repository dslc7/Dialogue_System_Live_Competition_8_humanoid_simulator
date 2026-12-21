#!/bin/bash
# =============================================================================
# run_tour_demo.sh — 公式(unitree_rl_mjlab)スタックで案内ツアーを 1 本走らせて描画
# =============================================================================
# gear-sonic 版 (run_tour.sh) と同じ成果物を出すので、描画は共通の
# user_avatar.py + multiview_render.py をそのまま使う。
#
#   移動   : 仮想リモコン + mjlab_move (GT 閉ループ / waypoint)
#   身振り : rt/arm_sdk (実機と同一プロトコル)
#   録画   : mjlab_sim.py --gt-zmq-port 5560 の b"gt"/b"xq"
#
# 事前に公式スタックを上げておくこと（--gt-zmq-port 5560 が必須）:
#   bash scripts/core/run_sim.sh --gt-zmq-port 5560              # 端末1
#   bash scripts/core/run_deploy.sh                              # 端末2
#
# 使い方:
#   bash scripts/tour/run_tour_demo.sh <out_dir> [content_dir] [out.mp4]
#   TOUR_NAV_ONLY=1 bash scripts/tour/run_tour_demo.sh /tmp/p   # 移動だけ(~60s)
#   TOUR_LIVE=1     bash scripts/tour/run_tour_demo.sh /tmp/p   # 店長返答を実時間LLM生成
# =============================================================================
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${1:-/tmp/tour_demo_perf}"
CONTENT="${2:-$REPO/data/tour_content}"
MP4="${3:-$REPO/results/tour_demo_mv.mp4}"
SIM_PY="${MJLAB_PY:-}"
[ -x "$SIM_PY" ] || SIM_PY="$REPO/extern/GR00T-WholeBodyControl/.venv_sim/bin/python"
[ -x "$SIM_PY" ] || SIM_PY="$REPO/.venv/bin/python"
REN_PY="$REPO/extern/GR00T-WholeBodyControl/.venv_teleop/bin/python"
[ -x "$REN_PY" ] || REN_PY="$SIM_PY"

echo "=== [1/3] ツアー実行 (公式スタック) → $OUT ==="
"$SIM_PY" -u "$REPO/src/tour/tour_demo.py" "$CONTENT" "$OUT" || exit 1

if [ "${TOUR_NO_RENDER:-0}" = "1" ]; then
    echo "[tour] TOUR_NO_RENDER=1 — ライブ実行のみ (MP4 描画なし)"
    exit 0
fi

echo ""
echo "=== [2/3] 部長(user model)の随伴軌跡を焼く ==="
"$REN_PY" "$REPO/src/user_avatar/user_avatar.py" "$OUT" || exit 1

echo ""
echo "=== [3/3] 2x2 多視点 MP4 を描画 → $MP4 ==="
MUJOCO_GL=glfw __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia DISPLAY="${DISPLAY:-:1}" "$REN_PY" "$REPO/src/tour/multiview_render.py" \
    "$OUT" "$MP4" 0 "unitree_rl_mjlab | store tour (waypoint nav + arm_sdk gestures)" || exit 1

ls -la "$MP4"
