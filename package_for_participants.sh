#!/usr/bin/env bash
# =============================================================================
# package_for_participants.sh — 参加者へ配る一式を作る
# =============================================================================
# これを 1 回走らせるだけで、dist/dslc8_bundle/ に**そのまま渡せる状態**の
# ディレクトリができる。リポジトリ本体は一切変更しない (何度でも再生成可)。
#
#   bash package_for_participants.sh                 # → dist/dslc8_bundle
#   bash package_for_participants.sh /path/to/out    # 出力先を指定
#
# ── 方針 ─────────────────────────────────────────────────────────────────
#  * **白名单制**: 下に列挙した物だけが入る。書き忘れたものは入らない。
#  * **ベースライン (答え) は入れない**: ツアー一式 (src/tour, scripts/tour,
#    test_tour.sh, data/tour_content)、音声対話エンジン (dialogue_voice.py)、
#    本番プロンプト (configs/prompt_dslc8.txt)。混入したら梱包を失敗させる。
#  * **参加者に不要な内部物は入れない**: 訓練 / VR遥操 / LiDAR実機 / 旧gear-sonic /
#    旧アバター / 利用ログ / 主催者用の診断ツール。
#  * バンドル側だけの後始末は scripts/core/sanitize_bundle.py に集約
#    (README の節削除、死んだ依存の除去、内部向け記述の削除など)。
#
# 何を配って何を配らないかを変えるときは、このファイルだけ直せばよい。
# =============================================================================
set -euo pipefail
REPO="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$REPO/dist/dslc8_bundle}"
rm -rf "$OUT"; mkdir -p "$OUT"

copy() {  # copy <repo相対path...>
    for p in "$@"; do
        [ -e "$REPO/$p" ] || { echo "!! 見つからない: $p" >&2; exit 1; }
        mkdir -p "$OUT/$(dirname "$p")"
        cp -r "$REPO/$p" "$OUT/$(dirname "$p")/"
    done
}

# ── 参賽者 API と開発リファレンス ──────────────────────────────
copy src/mjlab_ctrl              # Robot API / 対話デモ / 導航 / sim / 身振り再生
copy src/user_avatar                # user model (部長) + 操作/テスト API + アバター資産
copy src/motion/arm_sdk_gesture.py  # 身振り再生の参照実装 (gesture_player が使用)
copy src/safety                     # 関節限位ガード (実機保護, arm_sdk_gesture が使用)
copy src/__init__.py

# ── 起動スクリプト ────────────────────────────────────────────
# scripts/patches は gr00t/kimodo 用。公式スタックの補丁は build_mjlab.sh が
# 自前で当てる (lib_mjlab.sh の mjlab_apply_patches) ので参加者には不要。
copy scripts/core scripts/test
copy MIGRATION.md CHANGES_FOR_DEVELOPERS.md
copy src/examples

# ── 設定 (実行時に読まれる物だけ) ─────────────────────────────
copy configs/config.yaml            # OpenAI 設定の雛形 (キーは環境変数)
copy configs/motions.json           # 動作カタログ
copy configs/motions_selectable.json  # LLM が選べる動作 enum
copy configs/motion_foot_stability.json  # 足部安定の実測表 (tests が参照)
copy configs/waist_pitch_blocked.json    # 実機不成立動作の除外リスト
# ★ configs/prompt_dslc8.txt は **配らない** — 店長の人格・状況設定・部長との
#   応対方針・案内の筋書きが書かれた 106 行で、競技課題そのもの (答え)。
#   書式と使える道具だけを示す見本を代わりに入れる。
copy configs/prompt_sample.txt      # 対話プロンプトの見本 (中身は参加者が設計)

# ── 動作データ・公式スタック補丁 ──────────────────────────────
# src/bridge (実機ブリッジ) は**配らない**。実機に触れるのは運営 PC だけで、
# 参加者の PC から機体へつなぐことはない。参加者は MJLAB_HOST を運営 PC に
# 向けるだけで、sim でも実機でも同じプログラムが動く。
copy data/motions
copy data/session_audio             # システムリセット/終了のアナウンス音声 (sim が再生)
copy patches/mjlab                  # v1_armsdk ポリシー + ArmSdk 訓練タスク
# patches/kimodo は動作生成 (extern/kimodo) 用。配布 README から動作生成の節を
# 落としてあるので同梱しない (実行時依存も無い — 参照は全てコメント)。

# ── 配布専用 README / 環境 ────────────────────────────────────
PY_STRIP="${MJLAB_PY:-$REPO/.venv/bin/python}"
cp "$REPO/README.md"                        "$OUT/README.md"
# ライセンス一式。README の「ライセンス」節がこれらを指す
copy LICENSE THIRD_PARTY_NOTICES.md LICENSES

# ── 旧版 API の互換層を src/move/ へ設置 ───────────────────────────────
# 旧版のプログラムは sys.path に src/move を足して g1_move_test を import する。
# 同じ場所に互換層を置くことで、参賽者のコードを 1 文字も変えずに動かせる。
mkdir -p "$OUT/src/move"
cp "$REPO/src/compat/g1_move_test.py"       "$OUT/src/move/g1_move_test.py"
# ★ repo の requirements.txt を正とする。以前は docs/competitor/ 側を配って
#   いたが、そちらは gitignore で追跡外のため pyaudio 行が抜け落ちても
#   git diff に出ず、音声対話 (test_dialogue.sh の既定) が
#   ModuleNotFoundError で動かなかった。
cp "$REPO/requirements.txt"                 "$OUT/requirements.txt"

# ── 白名单内に紛れる内部専用物を除去 ──────────────────────────
rm -rf "$OUT"/src/*/__pycache__ "$OUT"/src/*/*/__pycache__ \
       "$OUT"/scripts/*/__pycache__ 2>/dev/null || true
# ── 参加者が使わないもの (依存解析で確認) ──────────────────────────────
#   limit_guard_proxy.py … 参照は scripts/tour/ (ベースライン) だけ
#   preview_guest_walk.py / test_user_ctl_video.py … repo 内 参照ゼロの開発用
#   dialogue_voice.py … 648 行の音声対話エンジン。VAD/エコー消去/割込み/
#     無言時の自律進行/ツール調停まで完成しており、「対話しながら案内する
#     ロボット」そのもの = 競技課題 (主催者判断 2026-08-25)。
#   sanitize_bundle.py … 梱包側の道具。何を削ったかの一覧そのものなので
#     配ると「答えの地図」になる。
#   run_deploy_real.sh … 実機接続用。実機に触れるのは運営 PC だけ。
#   run_sim_remote.sh … 運営 PC が別 PC から sim+deploy+sim_bridge を一括で立てる道具。
#     src/bridge/sim_bridge.py (配らない) に依存し DSLC8_ORGANIZER=1 を立てる主催者専用。
rm -rf "$OUT"/scripts/core/sanitize_bundle.py \
       "$OUT"/scripts/core/run_sim_remote.sh \
       "$OUT"/scripts/core/run_deploy_real.sh \
       "$OUT"/src/mjlab_ctrl/dialogue_voice.py \
       "$OUT"/src/safety/limit_guard_proxy.py \
       "$OUT"/src/user_avatar/preview_guest_walk.py \
       "$OUT"/src/user_avatar/test_user_ctl_video.py \
       "$OUT"/package_for_participants.sh \
       "$OUT"/scripts/test/test_tour.sh \
       "$OUT"/scripts/core/run_sim_GR00T.sh \
       "$OUT"/scripts/core/run_deploy_GR00T.sh \
       "$OUT"/scripts/core/run_deploy_GR00T_real.sh \
       "$OUT"/scripts/core/run_sim_isaac.sh \
       "$OUT"/scripts/core/run_dialogue.sh \
       "$OUT"/scripts/core/run_tencho.sh \
       "$OUT"/scripts/core/run_viewer.sh \
       "$OUT"/scripts/core/run_sim_onscreen.sh \
       "$OUT"/src/mjlab_ctrl/make_waypoints.py 2>/dev/null || true
# user_avatar: 現行 avatar は guest_human.xml (基本形状のみ) だけ。メッシュ版の
# アバター資産は出所を確認できないため配布しない。手元に残っていても落とす
rm -rf "$OUT"/src/user_avatar/assets \
       "$OUT"/src/user_avatar/guest_human_v1.xml \
       "$OUT"/src/user_avatar/guest_human_v2.xml \
       "$OUT"/src/user_avatar/guest_human_mesh.xml \
       "$OUT"/src/user_avatar/guest_human_buzzcut.xml \
       "$OUT"/src/user_avatar/guest_human_realistic.xml \
       "$OUT"/src/user_avatar/guest_human_tie.xml \
       "$OUT"/src/user_avatar/user_avatar_mocap.xml \
       "$OUT"/src/user_avatar/make_mocap_avatar.py \
       "$OUT"/src/user_avatar/extract_avatar.py \
       "$OUT"/src/user_avatar/guest_track_clean.py 2>/dev/null || true
# 取りこぼしの検査: user_avatar にメッシュやテクスチャが 1 つでも残っていたら中止
#   (パイプで grep に渡すと pipefail と SIGPIPE で見逃し得るので、変数で受ける)
_meshes=$(find "$OUT/src/user_avatar" -type f \( -iname '*.obj' -o -iname '*.stl' -o -iname '*.glb' \
        -o -iname '*.gltf' -o -iname '*.fbx' -o -iname '*.dae' -o -iname '*.mtl' \
        -o -iname '*.png' -o -iname '*.jpg' -o -iname '*.jpeg' \))
if [ -n "$_meshes" ]; then
    echo "!! user_avatar にメッシュ/テクスチャが残っている — 配布中止" >&2
    printf '%s\n' "$_meshes" >&2
    exit 1
fi
# tests/ は test_mjlab.sh が使う 3 本だけ残す (README が疎通確認に案内する。他は主催者用)
find "$OUT/src/mjlab_ctrl/tests" -type f ! -name test_wireless_remote.py \
     ! -name verify_wireless_remote.cpp ! -name e2e_check.py -delete
find "$OUT" -name "*.pyc" -delete

# ── MANIFEST + 秘密スキャン ──────────────────────────────────
( cd "$OUT" && find . -type f | sort > MANIFEST.txt )
if grep -rn "sk-[A-Za-z0-9]\{20\}" "$OUT" 2>/dev/null | head -1; then
    echo "!! API キーらしき文字列を検出 — 配布中止" >&2; exit 1
fi
N=$(wc -l < "$OUT/MANIFEST.txt")
DU=$(du -sh "$OUT" | cut -f1)
# ── 配布前の検証 (静かに壊れた配布を出さない) ─────────────────────────
test -f "$OUT/src/mjlab_ctrl/api.py" || {
    echo "!! src/mjlab_ctrl/api.py が無い — 配布中止" >&2; exit 1; }
# ── 部長の真位置が GT ポートへ相乗りしていないか (競技ルールの要) ─────────
# b"gq" は描画専用の別ポートへ出すこと。参加者が自機位置のために購読する
# 5560 へ戻すと「感知はカメラだけ」が数行で破れる (2026-08-25 に分離)。
if grep -q 'gt_pub.send(b"gq"' "$OUT/src/mjlab_ctrl/mjlab_sim.py" 2>/dev/null; then
    echo "[package] !! 部長の状態 b\"gq\" が GT ポート (5560) へ送られています。" >&2
    echo "           参加者が自機位置の購読ついでに部長の真位置を読めます。" >&2
    exit 1
fi
if ! grep -q 'guest_pub.send(b"gq"' "$OUT/src/mjlab_ctrl/mjlab_sim.py" 2>/dev/null; then
    echo "[package] !! b\"gq\" の専用ポート送出が見つかりません。" >&2
    exit 1
fi

# ── バンドル側の後始末 (repo は触らない) ────────────────────────────────
#   ベースラインの節・配らないファイルへの参照・孤児依存を落とす。
#   何を落とすかは scripts/core/sanitize_bundle.py に集約。
"$PY_STRIP" "$REPO/scripts/core/sanitize_bundle.py" "$OUT"

# ── 配布 test_dialogue.sh を **テキスト対話専用** にする ─────────────────
# 音声対話の実装 (dialogue_voice.py) はベースラインなので配らない。
"$PY_STRIP" - "$OUT/scripts/test/test_dialogue.sh" <<'PYEOF_TD'
import sys
p = sys.argv[1]
open(p, "w").write("""#!/bin/bash
# =============================================================================
# 対話テスト — 対話システムが robot を制御、user model は自分で操作
# =============================================================================
# 前提: 端末1 run_sim.sh / 端末2 run_deploy.sh
#       configs/config.local.yaml (config.yaml を複製して OpenAI API キーを記入)
#
#   bash scripts/test/test_dialogue.sh          # テキスト対話 (部長役を打鍵)
#
# プロンプトは configs/prompt_sample.txt (書式の見本)。中身は自分で設計し、
# DIALOGUE_PROMPT=/path/to/your_prompt.txt で差し替えてください。
#
# user model は MuJoCo 窓のキー (WASD/矢印/QE) や Xbox 手柄で自分で動かす。
# =============================================================================
set -uo pipefail
source "$(cd "$(dirname "$0")" && pwd)/lib_test.sh"
require_stack || exit 1
if [ ! -f "$REPO_ROOT/configs/config.local.yaml" ]; then
    echo "[test] X configs/config.local.yaml がありません。"
    echo "        cp configs/config.yaml configs/config.local.yaml して API キーを記入してください。"
    exit 1
fi
exec "$PY" "$REPO_ROOT/src/mjlab_ctrl/dialogue_demo.py"
""")
print("[package] 配布 test_dialogue.sh をテキスト対話専用に")
PYEOF_TD

# ── MANIFEST を実体に合わせて作り直す ───────────────────────────────────
# 上の MANIFEST は秘密スキャン用の暫定 (sanitize 前)。sanitize が動作 NPZ や
# 除外リストを消し、get_submodules.sh 等を足すので、最終形でもう一度書く
# (2026-09-05: 26 本消えた動作が MANIFEST に残ったまま配布されていた)。
( cd "$OUT" && find . -type f ! -name MANIFEST.txt | sort > MANIFEST.txt )
N=$(wc -l < "$OUT/MANIFEST.txt")
DU=$(du -sh "$OUT" | cut -f1)

# ── 「答え」が紛れ込んでいないか ─────────────────────────────────────────
for _ans in configs/prompt_dslc8.txt src/mjlab_ctrl/dialogue_voice.py \
            scripts/core/sanitize_bundle.py src/tour scripts/tour \
            scripts/test/test_tour.sh data/tour_content; do
    if [ -e "$OUT/$_ans" ]; then
        echo "[package] !! ベースライン (答え) が配布物に入っています: $_ans" >&2
        exit 1
    fi
done

# ── 配布 README/文書が指すファイルが実在するか ───────────────────────────
# 「README に載っているのに配布物に無い」が繰り返し起きたので機械で止める。
_missing=0
# $OUT 配下の **すべての .md** を見る (モジュール README にも残骸が出るため)
for _f in $(find "$OUT" -name '*.md' -print0 2>/dev/null | xargs -0 grep -ohE \
              '(src|scripts|data|configs)/[A-Za-z0-9_./-]+\.(py|sh|json|txt|md)' 2>/dev/null \
            | sort -u); do
    # 旧版の説明で出てくるだけのものは配布対象外で正しい
    case "$_f" in
        # 旧版/clone 側の説明で出てくるだけのものは配布対象外で正しい
        # 主催者の作業として説明されているもの / 旧版の説明で出るだけのもの。
        # 配布対象外で正しい。
        configs/waypoints.json|src/dialogue_system/*|src/compat/*|src/bridge/*) continue ;;
    esac
    [ -e "$OUT/$_f" ] || { echo "[package] !! 配布文書が指すのに存在しない: $_f" >&2; _missing=1; }
done
if [ "$_missing" = "1" ]; then
    echo "[package]    → 白名单に足すか、配布 README から該当節を落としてください。" >&2
    exit 1
fi

for _doc in MIGRATION.md CHANGES_FOR_DEVELOPERS.md src/examples/01_hello_robot.py; do
    test -f "$OUT/$_doc" || { echo "!! $_doc が無い — 配布中止" >&2; exit 1; }
done
if find "$OUT" -xtype l | grep -q .; then
    echo "!! 壊れた symlink が含まれる — 配布中止" >&2
    find "$OUT" -xtype l >&2; exit 1
fi
for _leak in src/dialogue_system scripts/core/run_dialogue.sh; do
    [ -e "$OUT/$_leak" ] && { echo "!! 旧スタックの $_leak が混入 — 配布中止" >&2; exit 1; }
done
# scripts/live は**主催者の現場運用ツール** (機体IP・地図名・較正手順)。参賽者には不要かつ
# 会場固有の値が入るので配布してはいけない。白名単には元々入っていないが、
# 誰かが scripts/* を丸ごと copy に足した時に気付けるよう明示的に見張る。
for _leak in scripts/live g1_onboard configs/pose_correction_*.json \
             configs/official_nav_wps_slam_*.yaml; do
    # shellcheck disable=SC2086
    ls -d $OUT/$_leak >/dev/null 2>&1 && {
        echo "!! 主催者用の $_leak が混入 — 配布中止" >&2; exit 1; }
done
# src/move は「互換層」だけが入っていること (本物の旧モジュールは混入禁止)
grep -q "旧版 (gear-sonic) 移動 API の互換層" "$OUT/src/move/g1_move_test.py" || {
    echo "!! src/move/g1_move_test.py が互換層ではない — 配布中止" >&2; exit 1; }

echo "=== 配布バンドル生成: $OUT ($N files, $DU) ==="
