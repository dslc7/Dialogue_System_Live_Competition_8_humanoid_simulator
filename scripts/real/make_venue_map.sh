#!/usr/bin/env bash
# 会場での毎回の立ち上げ (電池交換後も同じ)。 ★2026-08-28 確立の方式★
#
#   前提: 機体を 会場ラベル (0,0) に置き、(6,0) [+x] を向かせる。
#   方式: 「建図モード常駐 = 定位」。resume/再定位は本会場では回転が
#         不安定 (+96〜109°) のため使わない。毎回この start で建図を
#         新規に張り直す。現在姿勢が地図原点 (0,0,0°) になる。
#
#   bash scripts/real/make_venue_map.sh start [地図名]   # 全部やる (既定 stage_live)
#   bash scripts/real/make_venue_map.sh status           # 位姿と稼働確認
#   bash scripts/real/make_venue_map.sh stop             # 機体側を全停止
#
#   start 後 (操作PCで):
#     REAL_ORIGIN="0,0,0" REAL_CAL="0.9492,0.0175,0.0025,0.5075" \
#       .venv/bin/python src/bridge/real_bridge.py --g1 $G1
#   → status 窓の矢印が (6,0) を向いているのを目視してから動かすこと。
set -e
G1="${G1:-10.78.67.234}"
MAP="${2:-stage_live}"
SSH="ssh -o BatchMode=yes unitree@$G1"
HERE="$(cd "$(dirname "$0")" && pwd)"

case "${1:-}" in
  start)
    echo "== 0) 機体プロセス全停止 (開機直後は ros2 起動で数十秒かかることがある) =="
    $SSH 'cd ~/g1_onboard && timeout 40 bash run_official_slam.sh stop >/dev/null 2>&1; pkill -9 -f "[g]1_official_nav" 2>/dev/null; pkill -9 -f "[l]io_sam" 2>/dev/null; pkill -9 -f "[s]lam_web" 2>/dev/null; true'
    sleep 2
    $SSH 'pgrep -f "[l]io_sam" || pgrep -f "[s]lam_web" || pgrep -f "[g]1_official_nav"' >/dev/null && {
      echo "★残存プロセスあり — もう一度 stop してから再実行"; exit 1; }
    echo "== 1) 建図セッション開始 (アンカー = 現在姿勢 = 会場(0,0) 朝(6,0)) =="
    $SSH "cd ~/g1_onboard && bash run_official_slam.sh map $MAP" | tail -1
    sleep 6
    echo "== 2) アンカー検証 (≈0,0,0° でなければ中止) =="
    curl -s --max-time 5 "http://$G1:8092/state.json" | python3 -c '
import json,sys,math
p=json.load(sys.stdin).get("pose")
assert p, "位姿なし"
x,y,w=p[0],p[1],math.degrees(p[2])
print(f"   位姿 ({x:+.3f},{y:+.3f}) yaw={w:+.1f}°")
assert abs(x)<0.15 and abs(y)<0.15 and abs(w)<8, "★アンカー不良 — stop して置き直し"'
    echo "== 3) 航点生成+push =="
    G1=$G1 python3 "$HERE/gen_wps.py" --map "$MAP" --push
    echo "== 4) 導航起動 (定位源 = 建図 5561) =="
    $SSH 'cd ~/g1_onboard && rm -f /tmp/onav.log && setsid nohup python3 g1_official_nav.py --gt-url tcp://127.0.0.1:5561 > /tmp/onav.log 2>&1 < /dev/null & true'
    sleep 4
    $SSH 'grep -m1 "定位OK" /tmp/onav.log && pgrep -f "[g]1_official_nav" >/dev/null && echo "   nav 稼働 ✓"'
    echo "== 完了。次: 操作PCで橋を起動 (ヘッダのコマンド) → 窓の矢印を目視確認 =="
    ;;
  status)
    $SSH 'pgrep -f "[l]io_sam" >/dev/null && echo "lio ✓" || echo "lio ✗"; pgrep -f "[s]lam_web" >/dev/null && echo "web ✓" || echo "web ✗"; pgrep -f "[g]1_official_nav" >/dev/null && echo "nav ✓" || echo "nav ✗"'
    curl -s --max-time 5 "http://$G1:8092/state.json" | python3 -c '
import json,sys,math
d=json.load(sys.stdin); p=d.get("pose")
print(f'"'"'位姿 ({p[0]:+.3f},{p[1]:+.3f}) yaw={math.degrees(p[2]):+.1f}°'"'"' if p else "位姿なし")'
    ;;
  stop)
    $SSH 'cd ~/g1_onboard && bash run_official_slam.sh stop; pkill -9 -f "[g]1_official_nav" 2>/dev/null; true'
    echo "停止しました"
    ;;
  *)
    sed -n '2,16p' "$0"; exit 1
    ;;
esac
