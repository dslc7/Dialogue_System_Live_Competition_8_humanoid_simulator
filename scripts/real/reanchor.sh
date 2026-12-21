#!/usr/bin/env bash
# 再アンカー (RE-ANCHOR ボタン → 橋が起動): 機体は会場(0,0) 朝(6,0) に置かれている前提。
# SLAM を建て直して現在姿勢を原点にする。橋/窓は触らない (位姿は自然に復帰)。
set -u
G1="${G1:-10.78.67.234}"
SSHO="-o BatchMode=yes -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2"
rssh(){ local t="$1"; shift; timeout "$t" ssh $SSHO "unitree@$G1" "$@"; }

echo "[reanchor] 全停止"
rssh 70 'cd ~/g1_onboard && timeout 40 bash run_official_slam.sh stop >/dev/null 2>&1; pkill -9 -f "[g]1_official_nav" 2>/dev/null; pkill -9 -f "[l]io_sam" 2>/dev/null; pkill -9 -f "[s]lam_web" 2>/dev/null; true' >/dev/null 2>&1
LEFT=$(rssh 15 'pgrep -fc "[l]io_sam|[s]lam_web|[g]1_official_nav" || true' 2>/dev/null | tr -dc 0-9)
[ "${LEFT:-0}" = "0" ] || { echo "[reanchor] FAILED: 残存プロセス"; exit 1; }

echo "[reanchor] 建図アンカー"
rssh 140 'cd ~/g1_onboard && timeout 120 bash run_official_slam.sh map stage_live >/tmp/oslam_up.log 2>&1 < /dev/null; true' >/dev/null 2>&1
for i in $(seq 1 30); do
  A=$(curl -s --max-time 4 "http://$G1:8092/state.json" | python3 -c '
import json,sys,math
try:
    p=json.load(sys.stdin).get("pose")
    if p and abs(p[0])<0.15 and abs(p[1])<0.15 and abs(math.degrees(p[2]))<8:
        print("ok")
except Exception: pass' 2>/dev/null)
  [ "$A" = "ok" ] && break
  sleep 2
done
[ "$A" = "ok" ] || { echo "[reanchor] FAILED: アンカーが (0,0,0°) になりません — 置き直して再実行"; exit 1; }

echo "[reanchor] 導航ほか再起動"
rssh 60 'bash ~/g1_onboard/venue_boot_robot.sh' >/dev/null 2>&1
sleep 5
NAV=$(rssh 20 'grep -c "定位OK" /tmp/onav.log 2>/dev/null || echo 0' | tr -dc 0-9)
[ "${NAV:-0}" -ge 1 ] || { echo "[reanchor] FAILED: 導航が定位しません"; exit 1; }
echo "[reanchor] OK — アンカー完了"
