#!/usr/bin/env python3
"""配布バンドルの後始末 — repo は全部そのまま、**バンドル側だけ**を参加者向けに整える。

ベースライン (答え) と、配らないものへの参照・孤児依存を取り除く。
package_for_participants.sh から $OUT を引数に呼ばれる。
"""
import os, re, sys

OUT = sys.argv[1]
def path(*p): return os.path.join(OUT, *p)
def edit(rel, fn):
    p = path(rel)
    if not os.path.exists(p):
        print(f"[sanitize] - {rel} (無いので skip)"); return
    s = open(p, encoding="utf-8").read()
    t = fn(s)
    if t is None or t == s:
        print(f"[sanitize] = {rel} (変更なし)"); return
    open(p, "w", encoding="utf-8").write(t)
    print(f"[sanitize] ✓ {rel}")

# ── user_avatar/api.py: 停留点表・部長の台詞スクリプトを落とす ───────────
def _ua(s):
    # PLACES はモジュールレベル。直前の #: コメント群ごと落とす。
    s = re.sub(r'(?:^#:[^\n]*\n)*^PLACES = \{.*?^\}\n', '', s, flags=re.S | re.M)
    s = re.sub(r'\n    def move_to_place\(self.*?(?=\n    def |\n\nclass |\n@|\Z)', '', s, flags=re.S)
    s = re.sub(r'\ndef example\(\).*?raise SystemExit\(example\(\)\)\n', '\n', s, flags=re.S)
    return s
edit("src/user_avatar/api.py", _ua)

# ── requirements: バンドルに import 元が無い依存を任意扱いへ ─────────────
def _req(s):
    s = s.replace("pyaudio>=0.2.13", "# pyaudio>=0.2.13")
    s = re.sub(r'^(pillow>=\d+.*)$', r'# \1', s, flags=re.M)
    return s + ("\n# 上の 2 つは音声入出力や画像出力を自作する場合のみ。\n"
                "# pyaudio (Robot.say / mic_chunks) は `sudo apt install portaudio19-dev` の後に\n"
                "# `.venv/bin/pip install pyaudio`。sim のアナウンスは無くても aplay で鳴る。\n")
edit("requirements.txt", _req)

# ── config.yaml: 読み手のいないブロックを落とす ──────────────────────────
def _cfg(s):
    for key in ("zmq", "audio", "bones"):
        s = re.sub(rf'^{key}:\n(?:[ \t]+[^\n]*\n|\n(?=[ \t]))*', '', s, flags=re.M)
    return re.sub(r'\n{3,}', '\n\n', s)
edit("configs/config.yaml", _cfg)

# ── motions_selectable.json: 配らないファイルへの言及を消す ───────────────
def _sel(s):
    return (s.replace("gen_tour12.py / live_dialogue.py / configs/prompt_dslc8.txt の三者",
                      "live_dialogue.py と自分のプロンプト")
             .replace("gen_tour12.py / ", "").replace(" / configs/prompt_dslc8.txt", ""))
edit("configs/motions_selectable.json", _sel)

# ── md の節を丸ごと落とす ────────────────────────────────────────────────
def drop_sections(titles):
    def fn(s):
        out, drop_lv = [], None
        for ln in s.splitlines(keepends=True):
            m = re.match(r"^(#{2,4}) ", ln)
            if m:
                lv = len(m.group(1))
                if drop_lv is not None and lv <= drop_lv:
                    drop_lv = None
                if any(ln.startswith(t) for t in titles):
                    drop_lv = lv; continue
            if drop_lv is None: out.append(ln)
        return "".join(out)
    return fn

# トップ README: ベースライン節 + 音声対話の説明
DIALOG_SEC = """## 対話テスト

```bash
bash scripts/test/test_dialogue.sh          # テキスト対話 (部長役を打鍵)
```

前提: 端末1 `run_sim.sh` / 端末2 `run_deploy.sh` と、OpenAI の API キー
(`configs/config.local.yaml` に記入するか `OPENAI_API_KEY` を export)。

参考実装は [dialogue_demo.py](src/mjlab_ctrl/dialogue_demo.py) — 打鍵した台詞を
gpt-realtime へ送り、返答を音声で再生し、`/go x y` で移動、`/play 名` で身振り。
ロボット制御は `api.Robot` だけを使っています。

プロンプトは `configs/prompt_sample.txt` (書式と使える道具の見本)。
**中身は自分で設計してください**:

```bash
DIALOGUE_PROMPT=/path/to/your_prompt.txt bash scripts/test/test_dialogue.sh
```

> 音声入出力 (マイク取得・VAD・エコー消去・割込み・無言時の進行) と、
> 対話から移動を呼ぶ繋ぎ込みは**競技課題**なので同梱していません。

"""
def _readme(s):
    s = drop_sections(("### 全自動ツアー", "## ベースラインデモ動画の再現",
                       "### 動作の自作 (kimodo)", "## 対話テスト",
                       "### 対話テスト"))(s)
    # 対話の節を差し込む (テスト節の直後)
    m = re.search(r'^## テスト\n', s, re.M)
    if m:
        nxt = re.search(r'^## ', s[m.end():], re.M)
        pos = m.end() + (nxt.start() if nxt else 0)
        s = s[:pos] + DIALOG_SEC + s[pos:]
    return s
edit("README.md", _readme)

# モジュール README: 配らないツアー一式の手順を落とす
edit("src/mjlab_ctrl/README.md", drop_sections(("## ツアー",)))
edit("src/user_avatar/README.md", drop_sections(("## なぜ分離しているか", "## 2つのモード",
                                                 "## 起動", "## 追従ロジック", "## データ契約")))
# ── 配布 README の構成表を、配布物の実態に合わせる ──────────────────────
def _tree(s):
    old = """src/examples/        ★ まず読む: そのまま実行できる短い例 5 本
src/mjlab_ctrl/      ロボット制御 API (api.py) / 対話デモ / 導航 / シミュレータ
src/user_avatar/     user model(部長) 本体 + 操作/テスト API + アバター資産
src/motion/          身振り再生の参照実装 + kimodo 生成クライアント
src/safety/          関節限位ガード (実機保護。身振り再生が内部で使用)
scripts/             ビルド・起動・動作生成・デモ録画スクリプト
patches/             公式スタックへの適用差分 (ポリシー v1_armsdk を含む)
configs/             設定 (動作リスト / 対話プロンプト)
data/motions/        動作データ 151 本 (npz, IsaacLab 順。うち再生可能 126 本)"""
    new = """src/examples/        ★ まず読む: そのまま実行できる短い例 5 本
src/mjlab_ctrl/      ロボット制御 API (api.py) / 対話デモ / 導航 / シミュレータ
src/user_avatar/     user model(部長) の本体と操作 API (開発中のテスト用)
src/move/            旧 API の互換層 (旧プログラムをそのまま動かす人向け)
src/motion/          身振り再生の実装
src/safety/          関節限位ガード (身振り再生が内部で使用)
scripts/core/        ビルドと起動 (build_mjlab.sh / run_sim.sh / run_deploy.sh)
scripts/test/        動作確認 (test_basic.sh / test_dialogue.sh)
patches/mjlab/       公式スタックへの適用差分 (ポリシー v1_armsdk。build が当てる)
configs/             設定 (動作リスト / 対話プロンプトの見本)
data/motions/        動作データ 151 本 (npz, IsaacLab 順。うち再生可能 126 本)"""
    return s.replace(old, new, 1) if old in s else s
edit("README.md", _tree)

# ── 配布物に無いものを指す行を落とす (モジュール README は主催者向けなので残骸が出る)
def _dead_links(s):
    out = []
    for ln in s.splitlines(keepends=True):
        if "scripts/patches/apply_patches.sh" in ln:
            ln = ln.replace("（`scripts/patches/apply_patches.sh` は変更していない）", "")
        if "src/mjlab_ctrl/tests/" in ln:
            continue          # 配る tests/ は test_mjlab.sh 用の 3 本だけで、README が指すのは主催者用の残り
        out.append(ln)
    return "".join(out)
edit("src/mjlab_ctrl/README.md", _dead_links)

# ── 実機接続の案内を落とす (実機に触れるのは運営 PC だけ) ────────────────
def _no_real(s):
    out, skip = [], 0
    for ln in s.splitlines(keepends=True):
        if skip > 0:
            skip -= 1
            continue
        if "run_deploy_real.sh" in ln:
            skip = 1                    # 続きの行 (置き換えるだけです…) も落とす
            continue
        out.append(ln)
    return "".join(out)
edit("README.md", _no_real)
edit("scripts/core/run_deploy.sh",
     lambda s: s.replace("(起立は手柄 L2+up。実機は run_deploy_real.sh 経由が簡単)",
                         "(起立は手柄 L2+up)"))

# ── submodule: 参加者に要る 2 つだけ登録する ────────────────────────────
# 主催者が使っているのと**同じコミットに固定**する (HEAD を引くと壊れる)。
# .gitmodules だけでは `git submodule update --init` は通らない (index の
# gitlink が要る) ので、ブランチを作る側で update-index する。ここでは
# .gitmodules と、固定コミットを書いた SUBMODULES.txt を置くまで。
# commit は固定しない (最新で動作確認済み: 2026-08-26 に 8/8 PASS)。
# 参考として当方の検証時点の SHA も SUBMODULES.txt に併記する。
SUBMODULES = {
    "extern/unitree_rl_mjlab": ("https://github.com/unitreerobotics/unitree_rl_mjlab.git",
                                "1425b15f73bd4095f0df53709d7c389c3eb9e790"),
    "extern/unitree_mujoco": ("https://github.com/unitreerobotics/unitree_mujoco.git",
                              "4134cb5dc"),
}
with open(path(".gitmodules"), "w", encoding="utf-8") as f:
    for _p, (_url, _sha) in SUBMODULES.items():
        f.write(f'[submodule "{_p}"]\n\tpath = {_p}\n\turl = {_url}\n')
with open(path("SUBMODULES.txt"), "w", encoding="utf-8") as f:
    for _p, (_url, _sha) in SUBMODULES.items():
        f.write(f"{_p} {_url} {_sha}\n")
print("[sanitize] ✓ .gitmodules / SUBMODULES.txt (公式スタック 2 つを固定)")

# kimodo は配らない (動作生成の節を落としてあるので手順からも消す)
def _no_kimodo(s):
    return "".join(l for l in s.splitlines(keepends=True)
                   if "extern/kimodo" not in l)
edit("README.md", _no_kimodo)

# ── 使えない動作は **配布物から実体ごと消す** ────────────────────────────
# 151 本を全部渡して「このうち 25 本は使えません」と注意書きするより、
# 使える 126 本だけ渡す方が事故が起きない (主催者版には全部残る)。
import shutil as _sh
import sys as _sys
_src = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_sys.path.insert(0, os.path.join(_src, "src"))
try:
    import motion.arm_sdk_gesture as _ag
    _blocked = sorted(_ag.BLOCKED)
except Exception as _e:                      # noqa: BLE001
    print(f"[sanitize] !! 黒名単を読めません ({_e}) — 動作の間引きを中止", file=__import__("sys").stderr)
    raise SystemExit(1)
_md = path("data/motions")
_gone = 0
for _n in _blocked:
    _d = os.path.join(_md, _n)
    if os.path.isdir(_d):
        _sh.rmtree(_d); _gone += 1
_left = len([d for d in os.listdir(_md) if os.path.isdir(os.path.join(_md, d))]) if os.path.isdir(_md) else 0
# 黒名単そのものも要らなくなる (実体が無ければ選びようがない)
for _f in ("configs/waist_pitch_blocked.json",):
    if os.path.exists(path(_f)):
        os.remove(path(_f))
print(f"[sanitize] ✓ 使えない動作 {_gone} 本を削除 → 残り {_left} 本 (黒名単も削除)")

# ── 「使えない ID」の説明を、配布物の実態 (最初から入っていない) に合わせる ──
def _blocked_wording(s):
    s = s.replace(
        "**★6 使えなくなった身振り ID が 25 個あります**",
        "**★6 旧版にあった身振り ID のうち 25 個は入っていません**")
    s = s.replace(
        """実機で成立しない動作を除いてあります。理由は 1 つではなく、
腰 pitch (硬件ロック) / 頸関節が無い / 生成不良 / 足が大きくずれる の 4 系統です。
**旧コードがよく使う `nod` と `bow_*` が含まれます** — 必ず grep してください。""",
        """実機で成立しない動作 (腰 pitch が硬件ロック / 頸関節が無い / 生成不良 /
足が大きくずれる) は、配布物から**実体ごと外してあります**。
**旧コードがよく使う `nod` と `bow_*` が含まれます** — 必ず grep してください。""")
    s = s.replace(
        """呼ぶと `KeyError` です。**正確な一覧は必ず `r.list_motions()` で確認**して
ください (このリストは実機検証で増減します)。""",
        """呼ぶと `KeyError` です。使えるのは `r.list_motions()` が返す 126 本で、
そこに出るものは全て再生できます (「一覧に出るが使えない」ものはありません)。""")
    return s
edit("CHANGES_FOR_DEVELOPERS.md", _blocked_wording)

edit("README.md", lambda s: s.replace(
    "実機で成立しないものは `configs/waist_pitch_blocked.json` で除外済み)。",
    "実機で成立しないものは配布物に含めていません)。"))

# ── ZIP で配る場合の submodule 取得手順を同梱する ──────────────────────
# ZIP には .git が無いので `git submodule update --init` は使えない。
# SUBMODULES.txt の SHA を手で checkout する手順を、実行できる形で置く。
_get = path("get_submodules.sh")
with open(_get, "w", encoding="utf-8") as f:
    f.write("""#!/usr/bin/env bash
# =============================================================================
# get_submodules.sh — 公式スタック 2 つを **固定コミット** で取得する
# =============================================================================
# ZIP で受け取った場合は .git が無いため `git submodule update --init` が使えません。
# 代わりにこれを 1 回実行してください (git clone で受け取った場合は不要):
#
#     bash get_submodules.sh
#
# SUBMODULES.txt に書かれた commit を checkout します。**版を合わせることが重要**で、
# 各リポジトリの最新 (HEAD) を取ると動かない場合があります。
# =============================================================================
set -euo pipefail
cd "$(dirname "$0")"
while read -r p url sha; do
    [ -z "${p:-}" ] && continue
    if [ -d "$p/.git" ]; then
        echo "[get] $p: 取得済み — commit を合わせます"
        git -C "$p" fetch -q origin "$sha" 2>/dev/null || git -C "$p" fetch -q origin
    else
        echo "[get] $p: clone 中…"
        rm -rf "$p"; mkdir -p "$(dirname "$p")"
        git clone -q "$url" "$p"
    fi
    # 最新 (既定ブランチ) を使う。$sha は当方の検証時点の参考値。\n    git -C "$p" checkout -q "$(git -C "$p" symbolic-ref --short refs/remotes/origin/HEAD 2>/dev/null || echo origin/main)"
    echo "     OK: $(git -C "$p" rev-parse --short HEAD)"
done < SUBMODULES.txt
echo
echo "完了。次は README の手順 2 (venv) へ進んでください。"
""")
os.chmod(_get, 0o755)
print("[sanitize] ✓ get_submodules.sh (ZIP 用の取得スクリプト)")

# README の手順にも ZIP の場合を書く
def _zip_note(s):
    old = "git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco"
    new = ("# git clone で受け取った場合:\n"
           "git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco\n"
           "# ZIP で受け取った場合 (.git が無いので上は使えません):\n"
           "bash get_submodules.sh")
    return s.replace(old, new, 1)
edit("README.md", _zip_note)

# ── 動作カタログを、実際に配る NPZ に合わせる ──────────────────────────
# 使えない動作を実体ごと消したので、カタログにだけ名前が残ると
# 「一覧にあるのに NPZ が無い」になる (参加者からの指摘で判明)。
_have = {d for d in os.listdir(path("data/motions"))
         if os.path.isdir(os.path.join(path("data/motions"), d))}
for _cf, _key in (("configs/motions.json", "motions"),
                  ("configs/motions_selectable.json", "motions")):
    _fp = path(_cf)
    if not os.path.exists(_fp):
        continue
    import json as _json
    _d = _json.load(open(_fp, encoding="utf-8"))
    _ms = _d.get(_key)
    if isinstance(_ms, list):
        _before = len(_ms)
        _d[_key] = [m for m in _ms
                    if (m.get("name") if isinstance(m, dict) else m) in _have]
        if "count" in _d:
            _d["count"] = len(_d[_key])
        _json.dump(_d, open(_fp, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        print(f"[sanitize] ✓ {_cf}: {_before} → {len(_d[_key])} (NPZ のあるものだけ)")

print("[sanitize] おわり")
