# DSLC8 ベースライン — G1 店舗案内ロボット (参賽者向け)

競技では **主催者が店舗シーン・user model(部長)・ロボットの運動制御基盤を用意**し、
参賽者は **ロボット側の対話・案内プログラム** を書きます。
シミュレーションは **MuJoCo** 上で、運動制御は Unitree 公式スタック
([unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab)) を使います。
実機と同じ `rt/lowcmd`/`rt/lowstate`/`rt/arm_sdk` プロトコルなので実機移行が素直です。

## ディレクトリ構成

```
src/examples/        ★ まず読む: そのまま実行できる短い例 5 本
src/mjlab_ctrl/      ロボット制御 API (api.py) / 対話デモ / 導航 / シミュレータ
src/user_avatar/     user model(部長) 本体 + 操作/テスト API + アバター資産
src/motion/          身振り再生の参照実装 + kimodo 生成クライアント
src/safety/          関節限位ガード (実機保護。身振り再生が内部で使用)
scripts/             ビルド・起動・動作生成・デモ録画スクリプト
patches/             公式スタックへの適用差分 (ポリシー v1_armsdk を含む)
configs/             設定 (動作リスト / 対話プロンプト)
data/motions/        動作データ 151 本 (npz, IsaacLab 順。うち再生可能 126 本)
```

> **旧版 (gear-sonic / GR00T) から移行する方へ**: 運動制御が Unitree 公式スタックに
> 変わり、**移動 API が変更されています**。旧 API のプログラムは新版では
> **エラーにならず動かない** (開ループのため「到着」と表示され続ける) ので、
> 必ず [MIGRATION.md](MIGRATION.md) の対応表を確認してください。
> 変更点と開発中の注意は [CHANGES_FOR_DEVELOPERS.md](CHANGES_FOR_DEVELOPERS.md) にまとめてあります。
> そのまま実行できる短い例は [`src/examples/`](src/examples/) にあります (`.venv/bin/python src/examples/01_hello_robot.py`)。

## セットアップ

### 前提 (システム要件)

- Ubuntu 22.04+ / Python 3.10 / cmake + g++ (C++ ビルド用)
- 音声対話を使う場合: `sudo apt install portaudio19-dev alsa-utils`
  (pyaudio のビルドと wav 再生に必要)
- **unitree_sdk2 (C++)** を `/opt/unitree_robotics` に導入しておく
  (https://github.com/unitreerobotics/unitree_sdk2 の手順どおり。
   別の場所に入れた場合は `UNITREE_SDK2_PREFIX` で指定)
  **最新で問題ありません** (2026-08-26 に最新で全テスト PASS を確認)。
  Python 側 (`unitree_sdk2py`) は `requirements.txt` が自動で入れます。
- GPU は不要 (MuJoCo は CPU で動く)。動作を自作する場合のみ kimodo 用に GPU 推奨

### 手順

```bash
# 1. 外部依存 (submodule): 公式スタック 2 つ + 動作生成 kimodo
git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco
git submodule update --init extern/kimodo          # 動作を自作する人だけ

# 2. Python 環境 (3.10)
python3.10 -m venv .venv
.venv/bin/pip install -r requirements.txt

# 3. 補丁適用 + C++ ビルド (g1_ctrl と DDS ブリッジ)
bash scripts/core/build_mjlab.sh
```

- 起動スクリプトは `.venv/bin/python` を自動検出します。別環境を使う場合は
  `MJLAB_PY=/path/to/python` を設定してください。
- 対話 (gpt-realtime) を使う場合は `export OPENAI_API_KEY=...` が必要です。

## 起動 (2 コマンド)

```bash
# 端末1: シミュレータ (店舗シーン + 関節つき部長 + カメラ + user model API。
#         キーボード/Xbox 手柄の user 操作も既定で有効)
bash scripts/core/run_sim.sh

# 端末2: 運動制御 (g1_ctrl 起動 → 接続待ち → **自動で起立** まで一括)
bash scripts/core/run_deploy.sh
#   ※ 自動起立を止めたい時は NO_AUTO_STARTUP=1 (手動: mjlab_joystick.py startup)

# あとは自分のプログラムを走らせるだけ
.venv/bin/python your_robot_program.py
```

疎通確認は `bash scripts/core/test_mjlab.sh`。
**実機 G1** に接続する場合は端末2 を `bash scripts/core/run_deploy_real.sh` に
置き換えるだけです (既定 iface=enp132s0, `G1_IFACE=...` で変更)。端末1 (sim) は不要。

> キーボード/Xbox 手柄での user model 操作は `run_sim.sh` 起動時から常に有効です。
> 手柄は後から挿しても 2 秒以内に自動検出され、未接続でもキーボード操作に影響しません。

## ビューアの操作 (キー一覧)

`run_sim.sh` の MuJoCo ビューア窓で:

### user model (部長) を手で動かす

`run_sim.sh` のビューア窓でそのまま操作できる (キーは **X グラブ**で部長操作に
割り当てられ、内蔵ショートカット (W=線框切替など) とは衝突しない):

| キー | 動作 |
|---|---|
| `↑` / `↓` (または `W`/`S`) | 前進 / 後退 (0.15m 刻み、壁・什器との衝突判定つき。**床の黄線は見えない壁** = 外へは出られない) |
| `←` / `→` (または `A`/`D`) | 転向 (10°/回。押しっぱなしで連続旋回。`MJLAB_TURN_STEP` で変更) |
| `Q` / `E` | **首**を左 / 右へ回す (15° 刻み、±40°) |
| `Space` | 向きを 180° 反転 |
| `0` | 視角切替: 自由 ⇔ ロボット追跡 (既定) |
| `P` | ロボット一人称のライブ小窓を開閉 |
| `M` | API status 窓 (俯瞰マップ+実行状態) を開閉 |
| `1`〜`4` | 所作の単発再生 (手振り / 双手を開く / 思案 / うなずき。数秒で自動終了) |
| `PgUp` / `PgDn` | 高さ調整 (デバッグ用) |

- WASD/QE/Space/0-6 はビューア窓で **X グラブ**され、MuJoCo 内蔵ショートカット
  (線框/影/グループ表示等) には一切届きません — 二重発火なし。
- **黄線 (売り場境界) は見えない壁 (空気壁)**: 部長も robot も外へ出られない (2026-09-27)。シーンに透明な
  物理壁 (`airwall_*`) があり、robot は境界の 0.4m 手前で外向きの速度指令も止まる (沿って歩くのは可)。
  部長は壁沿いスライド。
- 体の向き・首は**手動が既定** (自動で robot の方を向かない)。自動追従は
  スクリプト操作 (API の `look_at` 等) の時だけ。歩行時は脚が接地歩容で動きます。

Xbox 手柄 (`/dev/input/js0`) でも同じ操作ができます (左スティック=移動,
右スティック=転向, LB/RB=転頭, **A/B/X/Y=所作 1〜4**, **十字キー=視角: 上=全体固定俯瞰 / 下=部長の背後 (ゲーム風) / 左=部長一人称 / 右=robot 一人称**)。手柄は sim 常駐なので
操控窓もビューアも不要。
`0` / `P` / `M` / `[` `]` はビューア窓専用のキーです (操控窓からは送れない)。

### 視点 (カメラ)

- マウス左ドラッグ=回転 / 右ドラッグ=平行移動 / ホイール=ズーム
- **`[` / `]` = 視角循環**: 追跡 (既定=ロボット) → **user model 追跡** → **user model 背後 (ゲーム風の三人称)** → counter →
  ego_view (ロボット一人称) → user_eye (部長一人称) → **自由視角** → 追跡…。
  `0` は追跡⇔自由の即時トグル。追跡はどちらも平滑追従 (マウスで回転/ズーム可)。
- **⚠ `Backspace` はシステムリセット** (robot も user model も初期配置へ戻り、
  5 分の対話が始まる。下の「予選の進行」参照)。`Esc` は誤爆防止のため**無効化済み** (押してもビューアは閉じない。
  sim の終了は起動した端末で Ctrl-C)。
- 補足: ヘッドレス運用 (`run_sim.sh --headless`) では
  `.venv/bin/python src/user_avatar/user_control.py` (店舗全景+一人称の 2 画面
  操控窓) で同じキー操作ができます。
- プログラムから一人称映像を取る方法は下の「Robot API ⑤」参照
  (`run_sim.sh` が tcp://5555 へ常時配信しています)。

## Robot API (`src/mjlab_ctrl/api.py`) — 開発者向け詳細

**前提**: 先に「起動 (2 コマンド)」の sim + 運動制御が動いていること
(`run_deploy.sh` が起立まで自動で行う。`Robot.attach()` も未起立なら自分で起立させる)。

### ① 移動 (座標指定)

**床の青い円 (1m 格子) はすべて移動先にできる waypoint** です。特別な地点は無く、
座標をそのまま指定します (原点=入口(玄関前), x=+店の長手方向, y=+奥棚側)。棚・丸テーブルは自動で迂回します。

```python
import sys; sys.path.insert(0, "src/mjlab_ctrl")
from api import Robot
r = Robot.attach()                  # 接続 + 起立 (数秒かかる)

r.goto(7.0, 2.0)                    # (7,2) = 店の最奥 (奥棚・突き当たりの角) へ (blocking)
r.goto(4.0, 2.0, facing=90)         # world 座標 + 到着後の向き [度]
```

### ② 動作 ID による再生

```python
r.list_motions()                    # 実行可能な動作 ID 一覧 (126 本)
r.play_motion("wave")               # non-blocking (呼び出しは即戻る)
#   ★ **歩行と身振りを同時に走らせないこと**。仮想リモコンを奪い合い、
#      機体が明後日の方向へ走る/転倒します。移動の前後に分けてください。
r.play_motion("banzai", wait=True)  # 終了まで待つ
```

### ③ kimodo 実時間生成の動作をそのまま再生

```python
import numpy as np
jp = ...                            # kimodo が生成した float32[T,29] IsaacLab順 50fps
r.play_frames(jp, wait=True)        # 登録不要・限位クランプ内蔵
# 形式は data/motions/*.npz の "jp" と同一。まず同梱 npz で試すのが早い:
jp = np.load("data/motions/wave/sample_1.npz")["jp"]
```

### ④ 状態の取得 (移動 / 動作)

```python
r.position()        # {'x','y','yaw_deg'}  world 座標 [m] と向き [度]
r.motion_status()   # {'state':'idle'|'playing','motion','elapsed','duration'}
r.wait_motion()     # 再生完了まで待つ
```

### ⑤ ロボット一人称カメラ

sim (`run_sim.sh`) が **tcp://5555** へ一人称映像 (512x512) を常時配信しています:

```python
import sys; sys.path.insert(0, "src/user_avatar")
from api import UserModel
for img in UserModel.camera():      # BGR ndarray 512x512 のイテレータ
    ...                             # ここで視覚処理
```

> **Robot API と同時に使う場合**: `api.py` は `src/mjlab_ctrl` と `src/user_avatar`
> の両方にあるため、`sys.path` に両方を入れると衝突します。こう書いてください:
>
> ```python
> import sys; sys.path.insert(0, "src")
> from mjlab_ctrl.api import Robot
> from user_avatar.api import UserModel
> ```

## テスト

どの方式でも先に **端末1** `bash scripts/core/run_sim.sh` と
**端末2** `bash scripts/core/run_deploy.sh` を起動しておく。以下は **端末3** で実行する。
併せて **端末4** で API 情報のライブ表示窓 (俯瞰マップ+座標ラベル+実行状態+一人称) を
開いておくと状況が一目で分かる:

```bash
.venv/bin/python src/mjlab_ctrl/status_view.py     # 端末から起動する場合
```

MuJoCo ビューアで **`M` キー**を押しても開閉できる (窓側でも M/q/Esc で閉じる)。

### 基礎テスト: 移動 / waypoint / 転向 / 動作

```bash
bash scripts/test/test_basic.sh          # 対話コンソール (go 7 2 / go 4 2 90 / random 4 / m wave)
bash scripts/test/test_basic.sh auto     # 全自動 (PASS/FAIL 判定, exit 0=全PASS)
```

### 対話テスト: 対話システムが robot を制御、user model は自分で操作

```bash
bash scripts/test/test_dialogue.sh          # 音声対話・半二重 (店長は言い切る / 既定)
bash scripts/test/test_dialogue.sh full     # 音声対話・全二重 (いつでも割込み可)
bash scripts/test/test_dialogue.sh text     # テキスト対話 (部長役を打鍵)
```

- 要 `configs/config.local.yaml` (config.yaml を複製して OpenAI API キーを記入)。
- user model は MuJoCo 窓のキー (WASD/矢印/QE) や Xbox 手柄で自分で動かす。
  robot は user model の位置を認識して応対する。
- **音声** (既定): マイクに話すと robot が音声で応答し、会話に応じて移動・身振りを実行。
  「奥の展示物まで案内して」「右の棚に行って」「止まって」「手を振って」など。
  参考実装 = [dialogue_demo.py](src/mjlab_ctrl/dialogue_demo.py) (robot 制御は api.Robot のみ使用)。
  店長は自分から挨拶・案内し、店長の発話が終わると `🎤 >>> あなたの番です` と
  表示して待つ。10 秒無言なら店長が続きを話す (`DIALOGUE_IDLE_SEC` で調整)。
  会話モードは 2 つ:
  - **半二重 (既定)**: 店長は必ず言い切り、`🎤 >>>` の合図の後に話す。
    発話中はマイク遮断なので自声誤認が起きず確実。
  - **全二重 (`full`)**: いつでも割り込んで話せる。PipeWire のエコー消去を
    自動有効化し、発話中は VAD 閾値を上げて残余エコーの誤検知を抑える
    (エコー消去が使えない環境では自動で半二重へ)。
- **店長は自分から案内する (既定)**: 08-28 版と同じく、挨拶したらすぐ案内を申し出て go_to で順路を
  一巡し、無言でも場を進め (10 秒で続きを話す)、返答ごとに身振りを添える (LLM が選ばなければ自動で 1 つ)。
  会場で「部長に求められてから動く」にしたいときだけ `DIALOGUE_PROACTIVE=0`。
- **記録**: 音声対話は毎回 `logs/dialogue_<日時>.txt` (書き起こし) と `.jsonl` (1 行 1 イベント:
  部長/店長の発話・tool 呼び出しと結果・到着/失敗・システム通知・セッション開始/終了・エラー) を
  残す。振り返りや協力者との確認、不具合報告に添える。`DIALOGUE_LOG=0` で無効、
  `DIALOGUE_LOG_DIR=<dir>` で保存先変更 (実装: [dialogue_log.py](src/mjlab_ctrl/dialogue_log.py))。
- **テキスト** (`text`): 部長役を打鍵。`/go 7 2` `/play banzai` `/pos` のスラッシュ
  コマンドで robot を直接指揮も可。参考実装 = [dialogue_demo.py](src/mjlab_ctrl/dialogue_demo.py)。

### 全自動ツアー: robot も user model も自律、観るだけ

```bash
bash scripts/test/test_tour.sh           # ツアー全編 (台詞つき, MP4 なし)
bash scripts/test/test_tour.sh quick     # 移動のみ短縮版 (~2 分)
bash scripts/test/test_tour.sh render    # 全編 + 終了後に多視点 MP4 も描画
```

- robot が案内ツアー全編 (waypoint 巡回+身振り+台詞) を自動実行し、
  **user model も自動で随伴して robot を注視**する。MuJoCo 窓でそのまま観られる。
- **台詞の仕組み**: user model (部長) は**固定台本** ([data/tour_content/](data/tour_content/)
  の台詞+事前 TTS 音声。競技のテスト台なので毎回同じ)。**robot (店長) の返答だけが
  gpt-realtime で実時間生成** (`TOUR_LIVE=0` で店長も事前生成の台本に固定できる)。
  台本の再生成: `.venv/bin/python src/tour/gen_tour12.py data/tour_content`

### その他の単体確認

| 確認したいこと | コマンド |
|---|---|
| ①〜④ 一括スモーク (状態→移動→動作 ID→実時間 frames) | `.venv/bin/python src/mjlab_ctrl/api.py` |
| 動作 1 本だけ単体再生 | `.venv/bin/python src/motion/arm_sdk_gesture.py --iface lo wave` (sim は `--iface lo` 必須。実機は既定の enp132s0) |
| 一人称カメラの受信 | `.venv/bin/python -c "import sys; sys.path.insert(0,'src/user_avatar'); from api import UserModel; import cv2; cv2.imwrite('/tmp/ego.jpg', next(UserModel.camera()))"` → /tmp/ego.jpg |

- 速度段は L1〜L7 (`MJLAB_SPEED` 環境変数、ツアー案内の既定は L4)。
- 動作の契約: 「上半身の動作は生成データのまま無修正で再生される (同梱・自作・
  実時間生成を問わず登録も調整も不要)。機体が連れて行かれたら**脚だけで**元の
  位置へ戻る」。
- `Robot.attach(reset=True)` は sim 専用の原点テレポート (実機不可。競技コードでは使わない)。

## 対話プログラムの開発

対話つきロボットの最小リファレンスが `src/mjlab_ctrl/dialogue_demo.py` です
(テキスト入力 → gpt-realtime 音声返答 + 自動身振り。`/go` `/play` `/pos` コマンド付き):

```bash
export OPENAI_API_KEY=...
.venv/bin/python src/mjlab_ctrl/dialogue_demo.py
```

gpt-realtime との WebSocket 結線は `src/mjlab_ctrl/live_dialogue.py`
(LiveDialogue クラス) をそのまま流用できます。

対話プロンプトの**書式と使える道具**の見本が `configs/prompt_sample.txt` です。
**中身は自分で設計してください** — ロボットの人格・状況設定・部長との応対方針・
案内の筋書きは競技課題そのものなので、見本には入っていません。
自分のファイルを使うには:

```bash
DIALOGUE_PROMPT=/path/to/your_prompt.txt bash scripts/test/test_dialogue.sh
```

### 予選の進行: 「システムリセット」→ 5 分で強制終了

sim が対話セッションを管理します (ローカル開発でも会場でも同じ)。参賽者のプログラムは
`r.session()` でその状態を読めます。

| 出来事 | システムの動き | 参賽者から見えること |
|---|---|---|
| **システムリセット**: ビューア窓で **Backspace** / status 窓 (`M`) の **RESET** クリック / `.venv/bin/python src/mjlab_ctrl/mjlab_joystick.py system-reset` / Xbox 手柄 **Start** / 会場では対話者の発話「システムリセット」 | ロボットと部長を初期配置へ戻し (sim は 2 秒後の再整列で確定)、ロボットの音声が止まってから (上限 `DSLC8_RESET_QUIET_SEC`=3 秒)「システムをリセットしました。対話を開始してください。」を再生。**鳴り終わった瞬間が対話開始** = 5 分の計時・記録・視点動画・参賽者への合図はすべてここから | **押した瞬間に `reset_seq` が +1** (進行中の対話はここで打ち切る)、`state` が `'resetting'` (say は捨てられる。まだ計時しない) → アナウンス後に `'active'` (= 対話開始の合図) |
| 対話開始 (`active`) から **5 分** (`DSLC8_DIALOGUE_SEC`) | 新しい発話の受け付けを締め切り (`closing`)、ロボットが話し終えてから (上限 `DSLC8_CLOSE_GRACE_SEC`=30 秒)「対話が終了しました。評価をお願いします。」を再生 | `state` が `'closing'` → `'idle'`。closing 中は話し途中の `speaker()` だけ流れ、新しい `say()` は捨てられる。`'idle'` 以後は `say()` も `mic_chunks()` も無音。終了判定は `r.session()['state']` で |
| 時間外に誰かが話す (会場の音声トリガ有効時) | 「システムリセットと発話、またはコントローラーを操作し、対話を開始してください。」を再生 (対話は始まらない) | 変化なし |

- **RESET ロック**: 受理からアナウンス終了 (active) まで、および active 後 `DSLC8_RESET_LOCK_SEC` (既定 3) 秒は
  次の RESET を受け付けない (ビューア右上に `RESET ignored`、CLI は `locked` 応答)。参賽者プログラムは
  `reset_seq` の変化を ~1 秒周期で見て対話を打ち切るので、立て続けの RESET でも各回が確実に届くようにするため。
- **残り時間は MuJoCo ビューア窓の右上**に `Session #n  04:32` (分:秒) で常時表示。復位受理中は
  `resetting`、締切後は `00:00  finishing`、終了後は `finished`。status 窓 (`M`) にも秒数が出る。
- アナウンスは sim を動かしている PC のスピーカーで鳴ります (実機では機体の胸スピーカー)。
- 対話プログラムは `r.session()` を 1 秒おきに見て、`'active'` になったら (= リセット受理)
  対話を始め、`'idle'` に戻ったら止めて次のリセットを待つ作りにしてください。
- 音声トリガは会場の橋の **opt-in** (`DSLC8_VOICE_RESET=1`): 橋のマイクを OpenAI transcription
  (`gpt-4o-mini-transcribe`) で常時聴取するため課金があり、橋の PC に `configs/config.local.yaml`
  の API キーが必要です。ローカル開発では使わず、上のキーボード / マウス / CLI で発火します。
- アナウンス音声は `data/session_audio/` 同梱 (作り直しは主催者側の `src/bridge/gen_session_audio.py`)。

### セッションの全記録 (主催者側・自動)

橋 (会場の `real_bridge.py` / 遠隔 sim の `sim_bridge.py`) は、システムリセット受理から
自動終了までの 1 回を **1 フォルダ**に全部残します (フォルダ名 = 開始日時、`logs/` は git 管理外):

```
logs/sessions/20260924_184724_s1/
  manifest.json        開始/終了時刻・理由・同期情報・ファイル一覧
  api_io.jsonl         参賽者 API の全 I/O (要求 / 応答 / 送信元 / 処理時間)
  telemetry.jsonl      参賽者へ配った位置情報 (≈10Hz)
  joints.jsonl         関節温度・使能・故障 (実機のみ)
  events.jsonl         セッション相の遷移
  inputs.jsonl         操作者の入力 (status 窓のクリック/キー、ビューアのキー、操控窓・user model API、手柄)
  bridge.log           橋のログ
  mic.wav              会場マイク (16k mono)
  robot_voice.wav      say で機体へ送った音声 (無音で埋めて開始時刻に整列)
  video_robot.mp4      ロボット一人称 (MuJoCo 直接描画 640x640 30fps; 音声は **L=会場マイク(部長) / R=robot 声** で混ぜない)   ← sim のみ
  video_user.mp4       部長一人称   (同上)
  video_third.mp4      第三人称全景 (固定: 観客側から斜め 45° 俯瞰で売り場全体, 1280x720 30fps; SESSION_THIRD_FOLLOW=1 で追う構図)
  video_sync.json      上 3 本の t_first_wall / fps / frames
  state.jsonl          ★再現用の全状態 (30Hz): robot qpos (位置・向き・29 関節) + 部長 (位置・向き・10 関節)
  rec_full.mp4 / rec_participant.mp4 / rec_video_sync.json   status 窓の録画 (操作画面の合成 / 参賽者に配った 512 映像)
```

- 同期: 全行に `t` (壁時計) と `t_rel` (開始からの秒)。音声はサンプル位置で、映像は
  `video_sync.json` / `rec_video_sync.json` の `t_first_wall` で同じ時間軸に乗る。
- **途中保存**: 視点動画 (`video_*.video.mp4`) と status 窓の録画 (`rec_*.video.mp4`, `rec_audio.partial.wav`)
  は録画中も 2 秒/10 秒ごとに伸びる再生可能なファイルとしてフォルダに置かれる。5 分満了でも途中の
  リセットでも、窓や橋が落ちても、その時点までの分は残る。正常終了時に音声を合成して `.video` 無しの
  名前に置き換わる。視点動画は `DSLC8_SESSION_VIDEO=0` で無効、`DSLC8_SESSION_VIDEO_FPS` で fps 変更
  (実装: [session_video.py](src/mjlab_ctrl/session_video.py)、sim_bridge がセッションに合わせて起動/停止)。
- 録画は status 窓がセッションに連動して自動で開始/停止する (手動 REC/STOP もそのまま使える。
  自動録画中に STOP すればその回は再開しない)。
- 音声の時刻: `mic.wav` は取り込み時刻、`robot_voice.wav` は**橋がスピーカーへ渡した瞬間 + 再生装置の
  出力遅延** (= 耳に届く時刻) の位置に置く (API 到着時刻ではない)。sim は pyaudio の実測遅延、実機は
  `DSLC8_VOICE_LATENCY` (既定 0.15s; 機体で一度計測して合わせる)。値は manifest の `robot_voice_latency_s`。
- `DSLC8_SESSION_LOG=0` で無効、`DSLC8_SESSION_LOG_DIR=<dir>` で保存先変更。
  実装: [session_recorder.py](src/bridge/session_recorder.py)。

### 窓付き再現ツール (GUI player: `session_player_gui.py`)

記録フォルダを**窓にドラッグ&ドロップ**するだけで再現が始まる Qt 製のプレーヤー。動画プレーヤーと同じ
シークバーで任意の時刻へ移動でき、ログにある情報 (robot / 部長の状態・実行中の API 指令・手柄入力・音声) を
右側のパネルとタイムラインに全部出す。実装: [session_player_gui.py](src/mjlab_ctrl/session_player_gui.py)
(+ 判定 [session_quality.py](src/mjlab_ctrl/session_quality.py), 音声修復 [session_audio_repair.py](src/mjlab_ctrl/session_audio_repair.py))。

#### インストール (初回のみ)

```bash
# 1) GUI ライブラリ (Qt)。requirements.txt にも入っているので `pip install -r requirements.txt` でも可
.venv/bin/pip install "PySide6-Essentials>=6.7"
#    uv で作った venv に pip が無い場合:  uv pip install --python .venv/bin/python "PySide6-Essentials>=6.7"
# 2) WSL / Ubuntu の系統パッケージ (Qt の xcb プラグイン・音声・動画デコード)
sudo apt install -y libxcb-cursor0 libxkbcommon-x11-0 portaudio19-dev ffmpeg
```

- 必要なもの: **PySide6-Essentials** (窓・ドロップ・描画)、**pyaudio** (既存依存; 音声の同期再生)、**ffmpeg**
  (「動画の音声トラック」を選ぶときだけ)、MuJoCo と既存の `session_replay.py` (3D 描画)。
- 起動時に `qt.qpa.plugin: Could not load the Qt platform plugin "xcb"` と出たら上の apt (libxcb-cursor0) が無い。
- `LD_LIBRARY_PATH` に `/usr/lib/x86_64-linux-gnu` が入っている環境では系統の古い Qt6 が先に読まれて
  `libQt6DBus ... undefined symbol` で落ちるが、ツールは起動時に同梱 Qt を先頭にして自分を再起動するので設定不要。
- 音が出ないときは PortAudio の既定出力装置 (OS の既定スピーカー) を確認。装置が無くても時計だけで再生は続く。

#### 起動

```bash
.venv/bin/python src/mjlab_ctrl/session_player_gui.py                      # 窓だけ開く → フォルダをドロップ
.venv/bin/python src/mjlab_ctrl/session_player_gui.py logs/sessions/<dir>  # 起動時に読み込む
```

#### 使い方

- ドロップするのは session フォルダでも、その親 (`logs/sessions`, `logs-A` 等) でもよい。親なら中の session を
  自動判定し、**本当に完全な対話 session だけ**を左のリストに並べて先頭を再現する (クリックで切替)。
  判定 = 予定時間を完走 (`time_over`, 予定の 95% 以上) + state.jsonl が最後まで記録 + 来場者の発話 10 s 以上 +
  robot の発話 15 s 以上。途中終了・無応答・テストは既定では出ない (「不完全な session も表示」にチェックすると
  理由つきで灰色表示)。session フォルダを直接ドロップしたときは判定に関わらず再現し、パネルに判定結果を出す。
  **ログ (manifest.json + state.jsonl) が無いフォルダは何もしない** (下の状態行に理由だけ出る)。
  再現中に別のフォルダをドロップすると、即座にそちらの再現に切り替わる。
- 左欄は 1 行目に時間帯と所要時間 (例 `09:45:49 – 09:50:49   5:00`)、2 行目にフォルダ名。複数のフォルダ (logs-A/B/…) を
  まとめてドロップしたときだけ、フォルダ名の見出し行で区切る。
- 主視点 (既定 = 部長の視界): `1` 部長の視界 (来場者の画面) / `2` 俯瞰固定 (録画の video_third と同じ 45° 全景) /
  `3` 追跡 / `4` robot 一人称 / `5` 自由 (ドラッグで回転、ホイールで距離)。主視点の下に、部長の視界・俯瞰固定・robot 一人称の
  うち主視点でない 2 つの小窓 (クリックで主視点に) と音量・手柄スティック。左の session 一覧は縦いっぱいに並ぶ。
- **部長の視界** = 現場で来場者 (user model を手柄で操作した人) がノート PC の画面で見ていたもの。実時間 sim の
  live viewer「部長の背後」カメラ (user model の後ろ上から向いている方を見る: 注視点 = 前方 1.8 m・高さ 1.0 m,
  方位 = user model の向き, 俯角 24°, 距離 4.2 m, 1 フレーム 15% のローパスで実時間追従) を同じパラメータで再現する。
  user model の頭に付けた一人称カメラではない (来場者が見ていた画面ではないので廃止)。
  小窓と主視点の縦横比は現場の画面 (GALLERIA ノート = 16:9) に合わせてあり、別の画面なら
  環境変数 `DSLC8_USER_SCREEN_ASPECT=16:10` のように指定する。
- **⛶ 大画面** ボタン (右上、キー `F`): 右側のパネルと小窓を隠し、主視点を窓の空きいっぱいに拡大する
  (縦横比は保つ)。もう一度押すと元に戻る。主視点は窓のサイズに合わせて常に拡大縮小する。
- 操作: シークバーまたはタイムラインをドラッグ、`Space` 再生/一時停止、`←`/`→` ±5 s、速度 0.5/1/2×。
  音声は L=来場者 (マイク) / R=robot を映像と同期で再生 (音声のコールバックが再生時計を進め、画面は出力遅延を
  差し引いた「いま鳴っている音」の時刻を表示)。
- パネル (右): セッション状態・残り時間・判定 / robot の位置・向き・姿勢・速度・発話・実行中の goto / 動作 / vel・
  関節 29 本 / 部長の位置・向き・頭・速度・発話・手柄スティック / 操作ログ (API 指令・イベント・手柄ボタン、
  行クリックでその時刻へ)。タイムラインには音声包絡と goto▲ 動作■ stop| vel▬ 音声送出▬ 入力| イベント┆ の印。

#### robot 音声の自動修復 (読み込み時)

読み込み時に `robot_voice.wav` を検査し、記録器が発話の途中へ挿入した 1〜16 サンプルの零 (再生装置の時計が
壁時計より 0.03〜0.07% 遅いと 20 ms パケットごとに入る; 聞くと「ブツブツ」。実際のスピーカー出力は連続していた)
が見つかれば、その場でメモリ上で線形補間して再生する。**ファイルは書き換えず、長さ・時刻も変えない**ので同期は
そのまま。零挿入が無い (または既に修復済みの) ログでは何もしない。本物の無音 (データ切れ 20 ms 以上) は触らない。
下段の「音声:」で切り替え可能 — 記録 (零挿入のみ修復; 既定) / 記録 + 切れ目のクリック除去 (データ切れの穴は残し両端に
5 ms フェード) / 記録 + 穴埋め (穴を直前の波形で補間した人工音; 聞きやすさ優先) / 記録そのまま / 修復前の元記録 (あれば) /
動画の音声トラック。「切れ目」= 参賽プログラムの音声が間に合わず再生が途切れた 20 ms〜0.5 s の無音で、現場でも聞こえていたもの。
隣の選択で 両方 / 来場者のみ / robot のみ を聞き分けられる。右端に検出件数と修復の有無を表示する。
ファイル自体を修復して保存したいときは `.venv/bin/python src/mjlab_ctrl/session_audio_repair.py <session_dir>` (元は `robot_voice.orig_recorded.wav` に残る)。


### セッションの再生 (player: `session_replay.py`)

記録フォルダの `state.jsonl` (30Hz の robot / 部長の全状態) を **録画時と同じ MuJoCo シーン**に流し込み、
二人の動きを音声つきで完全再現する。物理は回さず記録値をそのまま姿勢に反映するので、録画時と寸分違わない。
視点は再生中いつでも切り替えられる (録画済みの 3 本の MP4 と違い、見たい角度を後から自由に選べる)。

```bash
.venv/bin/python src/mjlab_ctrl/session_replay.py logs/sessions/20260926_142433_s1          # viewer で再生 (音声つき)
.venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --speed 2 --start 60                 # 2 倍速、60 秒地点から
.venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --loop                               # 末尾で先頭へ戻る
.venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --no-audio                           # 音声なし
```

| viewer 内キー | 動作 |
|---|---|
| `1` | 第三人称 (robot と部長の中点を注視し、両者の間隔に応じて引く自動追従) — 既定 |
| `2` | ロボット一人称 (`ego_view` = 参賽者プログラムが見ていたカメラ) |
| `3` | 部長一人称 (`user_eye`) |
| `0` | 自由視点 (MuJoCo 標準のマウス操作: 左ドラッグ回転 / 右ドラッグ平行移動 / ホイール拡縮) |
| `Space` | 一時停止 / 再開 |
| `←` / `→` | 5 秒戻る / 進む |
| `[` / `]` | 再生速度 ÷1.5 / ×1.5 (0.5〜2 倍の範囲では音声もピッチを保って追従、それ以外は無音) |
| `Esc` | 終了 |

右上に `REPLAY <フォルダ名> [視点]  経過 / 全長  x速度` を常時表示。

- **音声**: 会場マイク (部長の声) と robot の声を、それぞれ `manifest.json` の `mic_t_first_wall` /
  `t0_wall` を基準に `state.jsonl` の時間軸へ揃え、**L=部長 / R=robot** の立体声 `replay_audio.wav` を
  フォルダ内に生成して `ffplay` で同期再生する (seek / 一時停止 / 速度変更のたびに張り直す)。
- **任意視点の書き出し** (viewer を出さずに MP4 化。音声つき):
  ```bash
  .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render out.mp4                             # 第三人称 1280x720 30fps
  .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render pov.mp4 --camera ego_view --size 960x960
  .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render user.mp4 --camera user_eye --fps 60
  .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render fixed.mp4 --camera counter          # シーン内の任意の固定カメラ名
  ```
- **1 枚だけ**: `--snapshot t=12.5 out.png` (`--camera` / `--size` 併用可)。
- 前提: 記録した sim と同じ checkout (シーン `scene_g1_store.xml` と `src/user_avatar/guest_human.xml`)。
  途中で落ちた記録 (`*.video.mp4` しか無い等) でも `state.jsonl` があれば再生できる (末尾の欠け行は無視)。
- 実機の記録には `state.jsonl` が無い (MuJoCo ではないため)。実機の映像は status 窓の `rec_*.mp4` を見る。

### 記録の検証: 逐帧比較と再演

```bash
# (1) 録画 3 本 vs state.jsonl からの再描画 (同じシーン/カメラ/解像度) を帧ごとに比較
.venv/bin/python src/mjlab_ctrl/session_compare.py logs/sessions/<日時>_s<seq> --every 5
#     → compare_report.json (MAE / PSNR / 差分画素率, 帧ごとの worst, baseline の実績: 発話/移動/身振り)
#       compare_<view>_worst.jpg (録画 | 再描画 | 差分×4)
# (2) 記録した操作 (参賽者 API + 部長操作) を同じタイミングで sim に流し直し、新しい記録を原本と比較
#     run_sim_remote.sh を起動しておく (参賽者プログラムは不要 = このスクリプトが API 呼び出しを代行)
.venv/bin/python src/mjlab_ctrl/session_reenact.py logs/sessions/<原本> --every 5
#     → 新フォルダに reenact_report.json (動画: MAE/PSNR/差分率, 状態: robot 位置差 [m]・向き差 [deg]・部長位置差)
#       reenact_<view>_worst.jpg (原本 | 再演 | 差分×4)
```

- (3) 見比べ用の 3 面動画 `[原本 | state 再描画 | 再演]` (第三人称, 音声は原本):
  `.venv/bin/python src/mjlab_ctrl/session_triptych.py logs/sessions/<原本> --reenact logs/sessions/<再演>` → `compare_triptych.mp4`
- (1) は「記録した状態から映像が完全に復元できるか」の確認 (h264 の圧縮だけなら MAE 1〜2 / PSNR 38〜41 dB / 差分画素 <1%)。
- (2) は「同じ入力で同じ結果になるか」(sim の物理・RL は実時間なので完全一致はせず、差の大きさが再現性の実測)。
  say は音声本体を記録していないので同じ長さの無音で代替する。部長は既定で state.jsonl の記録位姿を 30Hz で
  流し込む (user model API の `set_pose`, 主催者環境のみ; 手柄スティックなど連続操作も正確に再現)。身振り (1-4 キー /
  gesture / 手柄 A-Y) は inputs.jsonl から再送。`--user-from-inputs` で部長も記録した操作だけで再現する。

## user model (部長) を使ったテスト

user model は主催者側が操作しますが、開発中は自分で動かしてテストできます:

```python
import sys; sys.path.insert(0, "src")
from user_avatar.api import UserModel
u = UserModel.attach()          # 動作中の sim へ接続
u.move_to(1.0, 2.0)             # 歩かせる
u.look_at(4.0, 2.9)             # 視線を向かせる (face(yaw_deg)=体の向き)
u.gesture("wave")               # 所作: wave / open / think / agree
```

> **部長の位置は API では取れません** (`UserModel.pose()` は競技では使えません)。
> ロボットが部長を感知する手段は一人称カメラ `UserModel.camera()` だけです —
> 動く例は [`src/examples/03_camera.py`](src/examples/03_camera.py)。

詳細は `src/user_avatar/README.md`。
なお user model の動作は「実機で人間のオペレータが再現できる操作」
(移動・旋回・頭の向き) に限定しています。

## ベースラインデモ動画の再現

ベースラインのデモ動画 (店舗案内ツアー全編・多視点・音声つき) を
自分の環境で生成できます:

```bash
export OPENAI_API_KEY=...     # 店長の実時間返答に使用 (~$0.3)

# sim + ctrl を起動した状態で、ツアー実行 → 部長軌跡 → 多視点 MP4
# (部長の台本+TTS 音声は data/tour_content に同梱済み。作り直す場合のみ
#  .venv/bin/python src/tour/gen_tour12.py data/tour_content)
bash scripts/tour/run_tour_demo.sh /tmp/tour_perf data/tour_content results/tour_demo.mp4
```

- 所要 ~20 分 (ツアー実走 ~4 分 + 描画 ~15 分)。ヘッドレス可。
- ffmpeg と Noto CJK フォント (`fonts-noto-cjk`) が必要です (字幕/音声合成)。
- ツアーの構成 (経路・台詞・身振り選択) は `src/tour/tour_demo.py` が参考実装。
  自分の対話プログラムに差し替える起点として使えます。

## 動作データ

- `data/motions/<name>/sample_1.npz` — `jp` は **(T,29) IsaacLab 順・50Hz**。
  短い動作は 3 秒、長い動作は 5 秒。
- 同梱の動作は NVIDIA の動作生成モデル Kimodo-G1-RP の出力です
  (プロンプトは `configs/motions.json`)。モデル本体は同梱していません。
  ライセンスは [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) を参照。
- 再生の参照実装: `.venv/bin/python src/motion/arm_sdk_gesture.py --iface lo wave`
- 実行可能な動作 ID は `r.list_motions()` (waist-pitch を使う動作など、
  実機で成立しないものは `configs/waist_pitch_blocked.json` で除外済み)。
- 再生振幅/速度の既定は amp=1.0 (原データ無修正) / speed=0.85。
  足部安定の実測表は `configs/motion_foot_stability.json` (amp=0.35/speed=0.85 で
  122 本計測、5cm 超は fist_pump のみ = ブラックリストで除外済み)。

### 動作の自作 (kimodo)

同梱の 151 本 (`data/motions/`) 以外に、テキストから上半身動作を生成できます:

```bash
bash scripts/patches/apply_patches.sh        # kimodo への補丁 (関節順/境界姿勢の修正)
cd extern/kimodo && docker compose up -d     # 生成サーバ (GPU 推奨)
.venv/bin/python src/motion/generate_motions.py --list   # カタログ確認
# 生成本体は torch + extern/kimodo の依存が必要 (baseline の .venv には無い):
TEXT_ENCODER_MODE=api TEXT_ENCODER_URL=http://127.0.0.1:9550/ \
    PYTHONPATH=$PWD/extern/kimodo python scripts/motion/generate_batch.py <json>
```

生成物は `jp: (T,29) IsaacLab 順 50Hz` の npz。`r.play_motion()` にそのまま乗ります。
実時間生成→即再生は `r.play_frames(jp)` (登録不要)。

> **「IsaacLab 順」とは**: Isaac Sim を使うという意味では**ありません** (本環境は
> MuJoCo のみ)。公式 unitree_rl_mjlab ポリシーが採用する **29 関節の並び順の規約名**
> です (MuJoCo XML の関節順とは異なる交互配列)。同梱 npz・`play_frames()` の入力は
> すべてこの順。並びの定義と MuJoCo 順との変換は
> `src/safety/joint_limit_guard.py` の `MUJOCO_JOINTS` / `MUJOCO_TO_ISAACLAB`、
> 読み込みの参照実装は `src/motion/arm_sdk_gesture.py` の `load_motion()`。

## MuJoCo とシーン構成

シミュレータ本体は pip の `mujoco` (3.7) です。別途のインストールは不要です。

| 何 | どこ | 備考 |
|---|---|---|
| ロボットモデル (G1 29dof) | `extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/` | 公式のまま無改変 |
| **店舗シーン** `scene_g1_store.xml` | 同上 assets/xmls/ に**自動生成** | 生成器は `src/mjlab_ctrl/make_store_scene.py` |
| user model (部長) の身体 | `src/user_avatar/guest_human.xml` | 基本形状 (カプセル・球) のみ。メッシュやテクスチャは使いません |
| 平地シーン (デバッグ用) | `MJLAB_SCENE=plain bash scripts/core/run_sim.sh` | 公式 `scene_g1.xml` |

- **什器 (壁・棚・カウンタ・机・椅子) の定義元は
  `src/mjlab_ctrl/assets/store_layout.xml`** です。
  1 つの什器 = 1 つの `<geom>` (box/cylinder)。ここを編集して
  `run_sim.sh` を再起動すると `scene_g1_store.xml` が自動で再生成されます
  (レイアウト xml がシーンより新しい時に再生成)。
- レイアウトを変えたら次の 2 か所の**回避用フットプリント表**も合わせて更新:
  ロボット導航 `src/mjlab_ctrl/mjlab_move.py` の `obstacles()`、
  user model 随伴 `src/user_avatar/user_avatar.py` の `_RECTS`/`_CYLS`。
- ビューア窓は既定で表示される。窓なしで回したい時は `run_sim.sh --headless`。

## 注意・制約

- 本スタックは DDS の `rt/lowcmd`/`rt/lowstate` を占有します。他の G1 制御
  プロセスと同時起動できません。
- 起立 (FSM Passive→FixStand→Velocity) は `run_deploy.sh` が自動で行います。
  手動で制御したい時は `NO_AUTO_STARTUP=1` + `mjlab_joystick.py startup`。
- ロボットの実測性能 (v1_armsdk ポリシー): 歩行 ~0.6m/s、原地旋回 実効 ~50-60°/s
  (瞬間 ~90-100°/s。角度到達後に起点へ帰位するため一連では下がる)。
  waypoint 到達誤差は **`Robot.goto()` で平均 20-25cm** (足踏みを出さないため
  到着容錯を 0.25m に緩めてあります。低レベルの `mjlab_move.goto` を
  `pos_tol=0.1` で直接呼べば ~10cm)。

## ライセンス

- 本リポジトリのコードとデータは MIT License です ([LICENSE](LICENSE))。
- 第三者に由来するファイルとデータは元のライセンスのままです。対象と条件は
  [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) にまとめてあります。
  ライセンス本文は `LICENSES/` にあります。
  - NVIDIA GR00T-WholeBodyControl、NVIDIA Kimodo、Unitree unitree_rl_mjlab に
    由来するソースコード: Apache License 2.0
  - `data/motions/` の動作: NVIDIA Kimodo-G1-RP モデル
    (NVIDIA Open Model License) の出力
- `extern/` 以下の取得物、pip / npm のパッケージ、モデルの重みは同梱していません。
  それぞれのライセンスに従ってください。
