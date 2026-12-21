#!/usr/bin/env bash
# run_sim_remote.sh — 別 PC から sim を操るための**一鍵**起動 (既存スクリプト無改変)。
#   毎回まっさらに: sim(内部6570) → deploy(RL) → sim_bridge(対外5570) の順で
#   全部この 1 コマンドが立てる。途中状態の再利用はしない (転倒/旧RL状態の毒を排除)。
#   ローカル開発は従来どおり run_sim.sh + run_deploy.sh を使うこと。
#   会場では DSLC8_VOICE_RESET=1 を付けて起動すると「システムリセット」の発話で対話を開始できる
#   (橋のマイクを OpenAI transcription へ送り続けるので既定 OFF)。計時とアナウンスは sim が行い、
#   Backspace / RESET ボタン / mjlab_joystick.py system-reset / 手柄 Start は常に有効。
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
echo "== 旧プロセス掃除 =="
pkill -f "[s]im_bridge" 2>/dev/null
pkill -f "[m]jlab_sim" 2>/dev/null
pkill -f "unitree_rl_mjlab/[d]eploy" 2>/dev/null
pkill -f "[e]go_camera" 2>/dev/null
sleep 2
echo "== sim (内部 127.0.0.1:6570 / テレメトリ内部 6571, カメラ内部 6555, 俯瞰 960px) =="
export DSLC8_ORGANIZER=1 MJLAB_CAM_SIZE=960 MJLAB_CAM_PORT=6555
# ★ sim 生のテレメトリも内部ポートへ。sim は指令元 (= この PC の橋) の 5571 へ送るので、既定のままだと
#   この PC 上で Robot.attach() する接続プログラム (運営の検証スクリプト / ローカルで試す参賽者の対話
#   プログラム) が sim 生 (real/session 無し, 50Hz) と橋の中継 (20Hz) を同じポートで混ぜて受け、
#   橋を sim と誤認する
setsid nohup bash "$HERE/run_sim.sh" --joy-host 127.0.0.1 --joy-port 6570 --telemetry-port 6571 \
  > /tmp/sim_remote.log 2>&1 < /dev/null &
# sim のプロセスが見えるまで待つ (固定 10 秒だとシーン生成が長い時に取りこぼした 2026-09-27)
for _i in $(seq 1 30); do pgrep -f "[m]jlab_sim" >/dev/null && break; sleep 3; done
pgrep -f "[m]jlab_sim" >/dev/null || { echo "★ sim が起動しません (/tmp/sim_remote.log)"; exit 1; }
echo "== deploy (RL 控制器) =="
setsid nohup bash "$HERE/run_deploy.sh" > /tmp/deploy_remote.log 2>&1 < /dev/null &
sleep 3
echo "== sim_bridge (対外 5570; deploy を待って reset→起立まで自動) =="
exec "$REPO/.venv/bin/python" "$REPO/src/bridge/sim_bridge.py" --sim-port 6570 --sim-tele-port 6571 --port 5570
