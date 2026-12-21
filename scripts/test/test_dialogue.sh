#!/bin/bash
# =============================================================================
# 対話テスト — 対話システムが robot を制御、user model は自分で操作
# =============================================================================
# 前提: 端末1 run_sim.sh / 端末2 run_deploy.sh
#       configs/config.local.yaml (config.yaml を複製して OpenAI API キーを記入)
#
#   bash scripts/test/test_dialogue.sh          # 音声対話 (半二重: 店長は言い切る)
#   bash scripts/test/test_dialogue.sh full     # 音声対話 (全二重: いつでも割込み可)
#   bash scripts/test/test_dialogue.sh text     # テキスト対話 (部長役を打鍵)
#
# user model は MuJoCo 窓のキー (WASD/矢印/QE) や Xbox 手柄で自分で動かす。
# =============================================================================
set -uo pipefail
source "$(cd "$(dirname "$0")" && pwd)/lib_test.sh"
require_stack || exit 1
if [ ! -f "$REPO_ROOT/configs/config.local.yaml" ]; then
    echo "[test] ✗ configs/config.local.yaml がありません。"
    echo "        cp configs/config.yaml configs/config.local.yaml して API キーを記入してください。"
    exit 1
fi
if [ "${1:-}" = "text" ]; then
    exec "$PY" "$REPO_ROOT/src/mjlab_ctrl/dialogue_demo.py"
fi
if [ "${1:-}" = "full" ]; then
    export DIALOGUE_MODE=full
fi
exec "$PY" "$REPO_ROOT/src/mjlab_ctrl/dialogue_voice.py"
