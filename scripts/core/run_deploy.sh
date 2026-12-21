#!/usr/bin/env bash
# =============================================================================
# run_deploy.sh — 運動制御 g1_ctrl の起動 + **自動起立** (参賽者の正準エントリ)
# =============================================================================
# これ一本で: g1_ctrl 起動 → sim/機体との接続待ち → FSM (Passive→FixStand→
# Velocity) → 物理再開、まで自動で行う。参賽者は
#     端末1: bash scripts/core/run_sim.sh
#     端末2: bash scripts/core/run_deploy.sh
# の 2 本だけでロボットが立って指令待ちになる。
#
# 引数:
#   --network <iface>   DDS インタフェース (既定 $MJLAB_IFACE=lo / 実機は enp...)
#   --real              実機モード: 確認プロンプト + **自動起立はしない**
#                       (起立は手柄 L2+up。実機は run_deploy_real.sh 経由が簡単)
#   その他は g1_ctrl にそのまま渡す (--log など)
#
#   NO_AUTO_STARTUP=1   … 自動起立を止める (手動で mjlab_joystick.py startup)
#
# FSM（extern/unitree_rl_mjlab/deploy/robots/g1/config/config.yaml）:
#   Passive --[L2+up]--> FixStand --[R2+A]--> Velocity --[R1+A]--> Mimic_Dance1
#   * --[L2+B]--> Passive
#
# 旧 gear-sonic 版は run_deploy_GR00T.sh に退避 (主催者互換)。両者は rt/lowcmd を
# 発行するため【排他】(起動前に自動チェック)。
# =============================================================================
# ★sim_bridge (run_sim_remote.sh) が動いている間は deploy もそちらの管理下。
#   ここで殺すと立っているロボットが即転倒する (実発 2026-09-02) → 何もせず終了。
if pgrep -f "[s]im_bridge" >/dev/null 2>&1; then
  echo "[run_deploy] run_sim_remote.sh が sim+deploy+橋を管理中です — このコマンドは不要 (何もしません)"
  echo "             やり直したい場合は bash scripts/core/run_sim_remote.sh を再実行してください (全部入れ替わります)"
  exit 0
fi
# ★旧実例の掃除 (2026-08-31 主催者要望): 転倒を経験した旧 deploy の RL 内部状態は
#   毒で、再 startup しても再倒する。起動前に必ず前の g1_ctrl/deploy を落とす。
if pgrep -f "unitree_rl_mjlab/[d]eploy" >/dev/null 2>&1; then
  echo "[run_deploy] 既存の deploy を停止して入れ替えます"
  pkill -f "unitree_rl_mjlab/[d]eploy" 2>/dev/null
  sleep 2
fi

set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/lib_mjlab.sh"

# ★ 立位ピッチトリム (MJLAB_PITCH_TRIM_DEG) は **既定 OFF**。
#   重力観測を傾けると立位は直立に見える (7° で -6.8°→-0.5°) が、ポリシーが
#   常時「前へ起き上がろう」として前進バイアスが乗り、waypoint 移動が壊れる:
#     実測 (entrance↔exhibit): trim0 → 7-13cm / trim3 → 18-70cm / trim7 → 81-272cm。
#   後傾は v1_armsdk の自然な平衡姿勢 (実機の公式運控も同様) なので素のまま使う。
#   姿勢だけを見たい実験時のみ MJLAB_PITCH_TRIM_DEG=7 を明示すること。

IFACE="$MJLAB_IFACE"
REAL=0
ROBOT="g1"
PASSTHROUGH=()
while [ $# -gt 0 ]; do
    case "$1" in
        --network|-n) IFACE="$2"; shift 2 ;;
        --robot) ROBOT="$2"; shift 2 ;;
        --real) REAL=1; shift ;;
        -h|--help) sed -n '3,25p' "$0"; exit 0 ;;
        *) PASSTHROUGH+=("$1"); shift ;;
    esac
done

CTRL_BIN="$MJLAB_DIR/deploy/robots/$ROBOT/build/${ROBOT}_ctrl"

mjlab_require_submodules
mjlab_require_bin "$CTRL_BIN"
# ★ 排他チェックは自動起立ジョブを spawn する**前**に行う (2026-08-19)。
#   後だと、ガードで拒否された後に取り残された起立ジョブが既存 ctrl 相手に
#   勝手に FSM を叩き、プロンプトの後へログを吐く (実測で発生した混乱)。
mjlab_guard mjlab-ctrl

if [ "$REAL" = "1" ]; then
    cat >&2 <<EOF
=========================== 実機モード ===========================
 iface=$IFACE で **実機 G1** に lowcmd を送ります。
 事前確認:
   1) ロボットを吊るか、周囲に人がいないこと
   2) 電源投入後 zero-torque 状態で L2+R2 を押し debug mode に入っていること
   3) gear-sonic deploy / 官方運控が動いていないこと
   4) 起立は L2+up (FixStand)、脱力は L2+B (Passive)
==================================================================
EOF
    read -r -p "続行しますか? [yes/N] " ans
    [ "$ans" = "yes" ] || { echo "中止しました"; exit 1; }
fi

# ── 自動起立 (sim 専用。実機 --real と NO_AUTO_STARTUP=1 では行わない) ──────
if [ "${NO_AUTO_STARTUP:-0}" != "1" ] && [ "$REAL" != "1" ]; then
    mjlab_require_py
    export MJLAB_REPO_ROOT="$REPO_ROOT"
    # ── 再実行ガード (sim のみ): 物理が既に動いている sim へ g1_ctrl を繋ぐと、
    #    接続直後の Passive(脱力)でロボットが崩れ、そこから FixStand が引くので
    #    激しく揺れる/転倒する (実測)。先に物理を止めてから ctrl を起動する:
    #    立っていれば pause (姿勢凍結)、転倒していれば reset (初期姿勢へ)。
    #    実機や停止済み sim には何もしない。
    "$MJLAB_PY_RESOLVED" - <<'PY'
import os, sys
sys.path.insert(0, os.path.join(os.environ["MJLAB_REPO_ROOT"], "src", "mjlab_ctrl"))
import joystick_link as jl
js = jl.MjlabJoystick()
st = js.status()
sim = (st or {}).get("sim")
if sim and not sim.get("paused", True):
    if sim.get("base_z", 1.0) < 0.5:
        js.reset()
        print("[run_deploy] sim が転倒状態だったため初期姿勢へ reset しました", flush=True)
    else:
        js.pause()
        print("[run_deploy] 稼働中の sim を一時停止しました (起立シーケンスのため)", flush=True)
PY
    (
        # ctrl の lowcmd が流れ始めるまで待ってから一括起立 (最大 60s)。
        "$MJLAB_PY_RESOLVED" - <<'PY'
import os, sys, time
sys.path.insert(0, os.path.join(os.environ["MJLAB_REPO_ROOT"], "src", "mjlab_ctrl"))
import joystick_link as jl
js = jl.MjlabJoystick()
if not js.wait_ready(timeout=60) or not js.wait_for_ctrl(timeout=60):
    print("[run_deploy] ⚠ 自動起立: sim/ctrl への接続待ちがタイムアウト — 手動で "
          "mjlab_joystick.py startup を実行してください", flush=True)
    sys.exit(1)
def stood():
    """起立の実否をテレメトリで確認する (sim のみ。実機等は常に True)。"""
    st = js.status() or {}
    sim = st.get("sim")
    if sim is None:
        return True
    return float(sim.get("base_z", 1.0)) > 0.55

ok = js.startup(stand_settle=3.0, settle=2.5)
if ok and not stood():
    # 起立失敗 (FSM にキーが届かなかった / 途中で転倒)。reset して 1 回だけ再試行。
    print("[run_deploy] ⚠ 起立を確認できず (転倒検出) — reset して再試行します", flush=True)
    js.reset(); time.sleep(1.0)
    ok = js.startup(stand_settle=3.0, settle=2.5)
if ok and not stood():
    print("[run_deploy] ✗ 再試行でも起立できません。run_sim.sh を再起動してから "
          "やり直してください (古い sim/カメラの残骸が残っている可能性)", flush=True)
elif ok:
    # 起立直後の整定 (数 cm〜十数 cm 前へ流れる) を吸収して初期位置へ戻す。
    # rehome は基座 x/y/yaw のテレポートのみで、ポリシーの観測 (全て機体系)
    # には影響しない。MJLAB_NO_REHOME=1 で無効化。
    if os.environ.get("MJLAB_NO_REHOME", "0") != "1":
        time.sleep(2.0)
        try:
            js.rehome()
            print("[run_deploy] 初期位置へ復帰 (rehome)", flush=True)
        except Exception:  # noqa: BLE001
            pass
    print("[run_deploy] 自動起立: 完了 — 速度指令を受け付けます", flush=True)
else:
    print("[run_deploy] 自動起立: 失敗", flush=True)
PY
    ) &
fi

echo "=== 公式運動制御 ${ROBOT}_ctrl ==="
echo "  bin    : $CTRL_BIN"
echo "  network: $IFACE"
echo "  policy : $MJLAB_DIR/deploy/robots/$ROBOT/config/policy/"
echo "  操作   : L2+up=起立 / R2+A=Velocity / R1+A=Mimic / L2+B=脱力"
echo "           （ゲームパッド無しなら python src/mjlab_ctrl/mjlab_joystick.py startup）"
echo ""

cd "$(dirname "$CTRL_BIN")" || exit 1
# ★ stdin が端末でない (nohup / CI / バックグラウンド起動) と、g1_ctrl 内蔵の
#   Keyboard スレッドが「即 EOF が返る stdin」を全速で read し続け、CPU を
#   約 2 コア食い潰してファンが回りっぱなしになる (2026-08-19 実測 190%)。
#   端末以外では「開いたまま何も届かないパイプ」を stdin にして read を
#   ブロックさせる。tail --pid=$$ は exec 後の g1_ctrl (同一 PID) の終了と
#   同時に自動退出するので残骸は残らない。
if [ -t 0 ]; then
    exec "$CTRL_BIN" --network="$IFACE" ${PASSTHROUGH[@]+"${PASSTHROUGH[@]}"}
else
    exec "$CTRL_BIN" --network="$IFACE" ${PASSTHROUGH[@]+"${PASSTHROUGH[@]}"} \
        < <(exec tail -f /dev/null --pid=$$)
fi
