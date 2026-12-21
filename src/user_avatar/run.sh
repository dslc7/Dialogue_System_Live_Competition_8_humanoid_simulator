#!/usr/bin/env bash
# user_avatar — 被案内者(guest / user model)の追従ドライバ。
# **完全に独立したサブシステム**。robot 側の dialogue system とはコードを一切共有せず、
# 別プロセスとして単独で起動する。robot 側との接点はデータのみ:
#   - file モード: robot の traj.npz を読み、guest.npz を書く(離線)
#   - live モード: robot の GT(ZMQ 5560)を購読し、追従 pose を b"usr"(5563)で publish(実時間)
#
# 使い方:
#   ./run.sh <perf_dir>            # 例: ./run.sh /tmp/tour_isaac_closed_perf  → <perf_dir>/guest.npz
#   ./run.sh --live                # GT 5560 を購読し b"usr" を配信(dialogue system とは無関係に単独起動)
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$DIR/../.." && pwd)"      # src/user_avatar → repo root
PY="$REPO/extern/GR00T-WholeBodyControl/.venv_teleop/bin/python"
exec "$PY" "$DIR/user_avatar.py" "$@"
