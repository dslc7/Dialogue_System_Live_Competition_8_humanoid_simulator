#!/usr/bin/env bash
# ★換電池後の一鍵立ち上げ (DSLC8 実機会場) — 全自動・ハング不能版★
#
#   前提: 機体が起動済みで **会場(0,0) に立ち (6,0)=+x を向いている** こと。
#   使い方:  bash scripts/real/venue_up.sh            # 全部
#            G1=<ip> bash scripts/real/venue_up.sh    # 機体 IP が違うとき
#
#   方針: すべての ssh に timeout / 各段は「観測できる状態」で合否判定 /
#         何度でも再実行可 (稼働中のものは触らない)。
#   終わったら人間は 1 つだけ: status 窓の矢印が右 (6,0) を向いているか目視。
set -u
G1="${G1:-10.78.67.234}"
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
PY="$REPO/.venv/bin/python"
SSHO="-o BatchMode=yes -o ConnectTimeout=6 -o ServerAliveInterval=5 -o ServerAliveCountMax=2"
rssh(){ local t="$1"; shift; timeout "$t" ssh $SSHO "unitree@$G1" "$@"; }
ok(){ echo "  ✓ $*"; }
ng(){ echo "  ✗ $*"; FAIL=1; }
FAIL=0

echo "== [0] 機体へ疎通 =="
rssh 15 true 2>/dev/null && ok "ssh $G1" || { ng "ssh 不可 — 機体 IP を確認して G1=<ip> で再実行"; exit 1; }

echo "== [1] 機体: 旧プロセス全停止 (開機直後は ros2 で数十秒かかる) =="
rssh 70 'cd ~/g1_onboard && timeout 40 bash run_official_slam.sh stop >/dev/null 2>&1; pkill -9 -f "[g]1_official_nav" 2>/dev/null; pkill -9 -f "[l]io_sam" 2>/dev/null; pkill -9 -f "[s]lam_web" 2>/dev/null; true' >/dev/null 2>&1
LEFT=$(rssh 15 'pgrep -fc "[l]io_sam|[s]lam_web|[g]1_official_nav" || true' 2>/dev/null | tr -dc 0-9)
[ "${LEFT:-0}" = "0" ] && ok "全停止" || { ng "残存 $LEFT 個 — もう一度実行してください"; exit 1; }

echo "== [2] 機体: 建図セッション開始 (現在姿勢 = 会場(0,0) 朝(6,0) が原点) =="
rssh 140 'cd ~/g1_onboard && timeout 120 bash run_official_slam.sh map stage_live >/tmp/oslam_up.log 2>&1 < /dev/null; true' >/dev/null 2>&1
ANCHOR=""
for i in $(seq 1 30); do
  ANCHOR=$(curl -s --max-time 4 "http://$G1:8092/state.json" | "$PY" -c '
import json,sys,math
try:
    p=json.load(sys.stdin).get("pose")
    if p and abs(p[0])<0.15 and abs(p[1])<0.15 and abs(math.degrees(p[2]))<8:
        print(f"({p[0]:+.3f},{p[1]:+.3f}) yaw={math.degrees(p[2]):+.1f}")
except Exception: pass' 2>/dev/null)
  [ -n "$ANCHOR" ] && break
  sleep 2
done
[ -n "$ANCHOR" ] && ok "アンカー $ANCHOR°" || { ng "位姿が ≈(0,0,0°) になりません — 立ち位置を直して再実行 (機体 /tmp/oslam_up.log)"; exit 1; }

echo "== [3] 航点 34 点を生成+push =="
timeout 60 env G1="$G1" python3 "$HERE/gen_wps.py" --map stage_live --push >/dev/null 2>&1 \
  && ok "航点 push" || { ng "gen_wps 失敗"; exit 1; }

echo "== [4] 機体: 導航 + 手勢 + 喇叭 + カメラ =="
timeout 30 scp $SSHO -q "$HERE/venue_boot_robot.sh" "$HERE/g1_cam_stream.py" "$HERE/g1_joint_monitor.py" "unitree@$G1:/home/unitree/g1_onboard/"
rssh 60 'bash ~/g1_onboard/venue_boot_robot.sh' >/dev/null 2>&1
for i in $(seq 1 10); do
  ST=$(rssh 20 'grep -c "定位OK" /tmp/onav.log 2>/dev/null; ss -tln | grep -c ":5572 "; ss -tln | grep -c ":5570 "; pgrep -fc "[g]1_cam_stream" || true' 2>/dev/null | tr "\n" " ")
  case "$ST" in "1 1 1 1 "*) break;; esac
  sleep 3
done
set -- $ST
[ "${1:-0}" -ge 1 ] && ok "導航 定位OK" || ng "導航 (機体 /tmp/onav.log)"
[ "${2:-0}" -ge 1 ] && ok "手勢 5572"   || ng "手勢 (機体 /tmp/gest_run.log)"
[ "${3:-0}" -ge 1 ] && ok "喇叭 5570"   || ng "喇叭 (機体 /tmp/spk_run.log)"
if [ "${4:-0}" -ge 1 ]; then ok "カメラ配信"; CAMWARN=0
else
  echo "  ⚠ カメラ未検出 — **USB を一度抜き挿ししてください** (自動復帰します。他の段は先へ進みます)"
  CAMWARN=1
fi

echo "== [5] PC: 橋 + status 窓 =="
pkill -9 -f "real_bridge.py" 2>/dev/null; pkill -9 -f "status_view" 2>/dev/null; sleep 1
REAL_ORIGIN="0,0,0" REAL_CAL="0.9492,0.0175,0.0025,0.5075" REAL_MIC="${REAL_MIC:-pulse}" \
  DISPLAY="${DISPLAY:-:1}" XAUTHORITY="${XAUTHORITY:-/run/user/1001/gdm/Xauthority}" \
  setsid nohup "$PY" "$REPO/src/bridge/real_bridge.py" --g1 "$G1" >/tmp/bridge.log 2>&1 < /dev/null &
for i in $(seq 1 12); do
  grep -q "航点 40 個" /tmp/bridge.log 2>/dev/null && grep -q "表示開始" /tmp/bridge.log 2>/dev/null && break
  sleep 2
done
grep -q "航点 40 個" /tmp/bridge.log && ok "橋 (航点 40)" || ng "橋 (/tmp/bridge.log)"
grep -q "表示開始"   /tmp/bridge.log && ok "status 窓"   || ng "status 窓 (/tmp/bridge.log)"
grep -q "マイク中継:" /tmp/bridge.log && ok "マイク中継" || ng "マイク中継 (/tmp/bridge.log)"
for i in $(seq 1 8); do grep -q "カメラ中継: 1 枚目" /tmp/bridge.log && break; sleep 2; done
grep -q "カメラ中継: 1 枚目" /tmp/bridge.log && { ok "カメラ中継"; CAMWARN=0; }   || echo "  ⚠ カメラ中継まだ — 挿し直せば自動でつながります (橋の再起動は不要)"

echo "== [6] 総合検証 (API 経由) =="
timeout 60 "$PY" - <<PYEOF
import sys, math
sys.path.insert(0, "$REPO/src")
from mjlab_ctrl.api import Robot
r = Robot.attach("127.0.0.1", startup=False)
p = r.position()
good = abs(p["x"]) < 0.2 and abs(p["y"]) < 0.2 and abs(p["yaw_deg"]) < 8
print(f'  {"✓" if good else "✗"} API 位姿 ({p["x"]:+.2f},{p["y"]:+.2f}) yaw={p["yaw_deg"]:+.1f}°')
n = len(r.list_motions())
print(f'  ✓ 動作庫 (配布物側 {n} 個)')
# --- 音声自検: 喇叭に短い「ピッ」+ マイクの受信確認 ---
try:
    import numpy as np
    t = np.arange(16000) / 16000.0         # 1.0s
    r.say((np.sin(2 * np.pi * 880 * t) * 9000 * np.exp(-t * 1.5)).astype(np.int16).tobytes())
    print('  ✓ 喇叭テスト音を送信 (G1 の胸で「ピッ」と鳴れば OK)')
except Exception as e:
    print(f'  ✗ 喇叭 ({e})'); good = False
try:
    got = b""
    for chunk in r.mic_chunks():
        got += chunk
        if len(got) >= 16000 * 2 * 3 // 2:  # 1.5s
            break
    x = np.frombuffer(got, dtype=np.int16).astype(np.float32)
    rms = float(np.sqrt((x ** 2).mean())) if len(x) else 0.0
    print(f'  ✓ マイク受信 {len(x)/16000:.1f}s (RMS={rms:.0f})' if len(x)
          else '  ✗ マイク無受信')
    good = good and len(x) > 0
except Exception as e:
    print(f'  ✗ マイク ({e})'); good = False
sys.exit(0 if good else 1)
PYEOF
[ $? -eq 0 ] || FAIL=1

if [ "${CAMWARN:-0}" = 1 ]; then
  echo "== [7] カメラ復帰待ち (挿し直しに 40 秒だけ付き合う; 復帰は全自動) =="
  for i in $(seq 1 20); do
    grep -q "カメラ中継: 1 枚目" /tmp/bridge.log && { ok "カメラ復帰"; CAMWARN=0; break; }
    sleep 2
  done
  [ "${CAMWARN:-0}" = 1 ] && echo "  ⚠ カメラ未復帰のまま続行 — 挿し直せばいつでも自動復帰します (再実行不要)"
fi
echo
if [ "$FAIL" = 0 ]; then
  if [ "${CAMWARN:-0}" = 1 ]; then
    echo "★ カメラ以外 全部 ✓ — カメラは USB 挿し直しだけで自動復帰します。矢印の目視を忘れずに ★"
  else
    echo "★ 全部 ✓ — あとは status 窓の矢印が右 (6,0) を向いているか目視するだけ ★"
  fi
else
  echo "✗ あり — 上の該当ログを確認。直せなければもう一度そのまま再実行 (安全に冪等)"
fi
exit $FAIL
