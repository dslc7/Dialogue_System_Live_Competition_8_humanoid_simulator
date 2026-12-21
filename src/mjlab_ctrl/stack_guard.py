"""gear-sonic スタックと公式 (unitree_rl_mjlab) スタックの排他チェック。

両者は同じ DDS チャンネル (`rt/lowcmd` / `rt/lowstate`) を占有するため、
同時に走らせると必ず壊れる:

  * `rt/lowcmd` … gear-sonic deploy と公式 g1_ctrl が両方 publish → 指令が混線
  * `rt/lowstate` … gear-sonic sim と公式 sim が両方 publish → 観測が混線

そのため公式側の起動スクリプトは起動前に本チェックを通す。
gear-sonic 側のスクリプトには一切手を入れていないので、逆方向の保護は
「公式を止めてから gear-sonic を起動する」運用（と `--status`）で担保する。

使い方:
    python src/mjlab_ctrl/stack_guard.py --status
    python src/mjlab_ctrl/stack_guard.py --require-free mjlab-sim
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys

# (ラベル, pgrep -f 用パターン, 属するスタック, 占有するチャンネル)
#
# ※ docker コンテナ内のプロセスもホストの /proc に見えるので pgrep で検出できる。
#   「コンテナが起きている」だけでは衝突扱いにしない（run_deploy.sh は
#   `sleep infinity` でコンテナを常駐させるため）。実際に deploy が走っている
#   ときだけ rt/lowcmd の占有として扱う。
PROCESS_SIGNATURES = [
    ("gear-sonic sim (run_sim_loop.py)", r"gear_sonic/scripts/run_sim_loop\.py", "gear-sonic", "rt/lowstate"),
    ("gear-sonic Isaac bridge", r"dds_isaac_bridge\.py", "gear-sonic", "rt/lowstate"),
    ("gear-sonic deploy (g1_deploy_onnx_ref)", r"g1_deploy_onnx_ref", "gear-sonic", "rt/lowcmd"),
    ("gear-sonic deploy 起動中 (deploy.sh)", r"bash deploy\.sh", "gear-sonic", "rt/lowcmd"),
    ("mjlab sim (mjlab_sim.py)", r"mjlab_ctrl[/.]mjlab_sim", "mjlab", "rt/lowstate"),
    ("mjlab sim (unitree_mujoco)", r"unitree_rl_mjlab/simulate/build/unitree_mujoco", "mjlab", "rt/lowstate"),
    ("mjlab ctrl (g1_ctrl)", r"unitree_rl_mjlab/deploy/robots/\w+/build/\w+_ctrl", "mjlab", "rt/lowcmd"),
]

# 情報表示のみ（channel=None は衝突判定に使わない）
DOCKER_SIGNATURES = [
    ("gear-sonic deploy コンテナ常駐 (g1-deploy-dev)", "g1-deploy-dev", "gear-sonic", None),
]

# 起動しようとしている役割 -> それと衝突する (スタック, チャンネル) の組
ROLE_CONFLICTS = {
    # 公式 sim は lowstate を publish する。他の lowstate publisher すべてと衝突。
    "mjlab-sim": [("gear-sonic", "rt/lowstate"), ("mjlab", "rt/lowstate")],
    # 公式 ctrl は lowcmd を publish する。他の lowcmd publisher すべてと衝突。
    "mjlab-ctrl": [("gear-sonic", "rt/lowcmd"), ("mjlab", "rt/lowcmd")],
}


def _pgrep(pattern: str) -> list[int]:
    """パターンに一致するプロセス（自分自身とその親は除外）。"""
    try:
        out = subprocess.run(
            ["pgrep", "-f", pattern],
            capture_output=True, text=True, check=False,
        ).stdout
    except FileNotFoundError:
        return []
    mine = {os.getpid(), os.getppid()}
    pids = []
    for line in out.split():
        try:
            pid = int(line)
        except ValueError:
            continue
        if pid in mine:
            continue
        pids.append(pid)
    return pids


def _docker_running(name: str) -> bool:
    try:
        out = subprocess.run(
            ["docker", "ps", "--format", "{{.Names}}"],
            capture_output=True, text=True, check=False, timeout=10,
        ).stdout
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    return any(re.fullmatch(re.escape(name), n.strip()) for n in out.splitlines())


def scan() -> list[dict]:
    """稼働中の関連プロセス／コンテナを列挙する。"""
    found = []
    for label, pattern, stack, channel in PROCESS_SIGNATURES:
        pids = _pgrep(pattern)
        if pids:
            found.append({"label": label, "stack": stack, "channel": channel,
                          "pids": pids, "kind": "process"})
    for label, container, stack, channel in DOCKER_SIGNATURES:
        if _docker_running(container):
            found.append({"label": label, "stack": stack, "channel": channel,
                          "pids": [], "kind": "docker"})
    return found


def conflicts_for(role: str) -> list[dict]:
    """`role` を起動する際に衝突する稼働中プロセスを返す。"""
    if role not in ROLE_CONFLICTS:
        raise KeyError(f"unknown role {role!r} (known: {sorted(ROLE_CONFLICTS)})")
    wanted = set(ROLE_CONFLICTS[role])
    return [e for e in scan() if (e["stack"], e["channel"]) in wanted]


def format_report(entries: list[dict]) -> str:
    if not entries:
        return "  (なし)"
    lines = []
    for e in entries:
        who = f"pid={','.join(map(str, e['pids']))}" if e["pids"] else "container"
        chan = e["channel"] or "アイドル/非占有"
        lines.append(f"  [{e['stack']:10s}] {e['label']}  ({who}, {chan})")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="gear-sonic / 公式スタックの排他チェック")
    ap.add_argument("--status", action="store_true", help="稼働中のスタックを表示するだけ")
    ap.add_argument("--require-free", metavar="ROLE",
                    choices=sorted(ROLE_CONFLICTS),
                    help="ROLE を起動可能か判定する（衝突があれば exit 1）")
    args = ap.parse_args(argv)

    if args.status or not args.require_free:
        print("=== 稼働中の motion-control スタック ===")
        print(format_report(scan()))
        return 0

    bad = conflicts_for(args.require_free)
    if not bad:
        print(f"[stack_guard] OK: '{args.require_free}' を起動できます")
        return 0
    print(f"[stack_guard] 衝突: '{args.require_free}' は起動できません", file=sys.stderr)
    print(format_report(bad), file=sys.stderr)
    print("\n公式スタックと gear-sonic は同じ DDS チャンネルを使うため排他です。"
          "\n上記を停止してから再実行してください（意図的に無視する場合は MJLAB_FORCE=1）。",
          file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
