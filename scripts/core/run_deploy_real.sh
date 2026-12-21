#!/usr/bin/env bash
# run_deploy_real.sh — **実機 G1** へ運動制御を接続する (公式スタック)。
#   bash scripts/core/run_deploy_real.sh              # 既定 iface=enp132s0
#   G1_IFACE=enpXXX bash scripts/core/run_deploy_real.sh
# 旧 gear-sonic 版は run_deploy_GR00T_real.sh に退避 (主催者互換)。
exec "$(dirname "$0")/run_deploy.sh" --network "${G1_IFACE:-enp132s0}" --real "$@"
