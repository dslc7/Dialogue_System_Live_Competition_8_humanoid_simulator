#!/bin/bash
# =============================================================================
# 基礎テスト — 移動 / waypoint / 転向 / 動作
# =============================================================================
# 前提: 端末1 run_sim.sh / 端末2 run_deploy.sh
#
#   bash scripts/test/test_basic.sh          # 対話コンソール (go 0 6 / m wave / ...)
#   bash scripts/test/test_basic.sh auto     # 全自動 (PASS/FAIL 判定, exit 0=全PASS)
# =============================================================================
set -uo pipefail
source "$(cd "$(dirname "$0")" && pwd)/lib_test.sh"
require_stack || exit 1
if [ "${1:-}" = "auto" ]; then
    exec "$PY" "$REPO_ROOT/src/mjlab_ctrl/test_console.py" --auto
fi
exec "$PY" "$REPO_ROOT/src/mjlab_ctrl/test_console.py"
