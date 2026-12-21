#!/bin/bash
# lib_test.sh — テスト共通: 公式スタック (sim + deploy) の起動確認
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# MJLAB_PY があればそれを使う (README どおり別環境を指定できるように)
PY="${MJLAB_PY:-$REPO_ROOT/.venv/bin/python}"

require_stack() {
    "$PY" - <<'PYEOF'
import json, socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(2)
try:
    s.sendto(json.dumps({"cmd": "ping"}).encode(), ("127.0.0.1", 5570))
    rep = json.loads(s.recv(8192).decode())
except Exception:
    print("[test] ✗ sim に接続できません。先に:")
    print("        端末1: bash scripts/core/run_sim.sh")
    print("        端末2: bash scripts/core/run_deploy.sh")
    sys.exit(1)
sim = rep.get("sim") or {}
if not sim.get("cmd_seen"):
    print("[test] ✗ 運動制御 (g1_ctrl) が未接続です。端末2 で:")
    print("        bash scripts/core/run_deploy.sh")
    sys.exit(1)
if sim.get("paused"):
    print("[test] ✗ 物理が一時停止中です。端末2 の run_deploy.sh (自動起立) を先に。")
    sys.exit(1)
if float(sim.get("base_z", 0)) < 0.55:
    print("[test] ✗ robot が転倒しています。端末2 で run_deploy.sh を再実行 (自動復旧)。")
    sys.exit(1)
print("[test] スタック確認 OK (sim + ctrl + 立位)")
PYEOF
}
