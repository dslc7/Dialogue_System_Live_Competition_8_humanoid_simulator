#!/bin/bash
# =============================================================================
# 全自動ツアー — robot も user model も自律、MuJoCo 窓で観るだけ
# =============================================================================
# 前提: 端末1 run_sim.sh / 端末2 run_deploy.sh
#
#   bash scripts/test/test_tour.sh          # ツアー全編 (台詞つき, MP4 なし)
#   bash scripts/test/test_tour.sh quick    # 移動のみ短縮版 (~2 分)
#   bash scripts/test/test_tour.sh render   # 全編 + 終了後に多視点 MP4 も描画
# =============================================================================
set -uo pipefail
source "$(cd "$(dirname "$0")" && pwd)/lib_test.sh"
require_stack || exit 1
OUT="${OUT:-/tmp/tour_test}"
case "${1:-}" in
    quick)  exec env TOUR_NAV_ONLY=1 TOUR_NO_RENDER=1 bash "$REPO_ROOT/scripts/tour/run_tour_demo.sh" "$OUT" ;;
    render) exec bash "$REPO_ROOT/scripts/tour/run_tour_demo.sh" "$OUT" ;;
    *)      exec env TOUR_NO_RENDER=1 bash "$REPO_ROOT/scripts/tour/run_tour_demo.sh" "$OUT" ;;
esac
