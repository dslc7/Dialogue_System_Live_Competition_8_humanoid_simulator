# 開発者向け 変更点

> **あなたが書くプログラムに関係する 3 点だけ**をまとめています ——
> ① 間取り (座標)、② ロボットを動かすコード、③ user model (新しく操作できます)。
> 環境構築・起動・ビューアの操作は [README.md](README.md)、
> 旧版からの移行手順と実機での運用は [MIGRATION.md](MIGRATION.md) を見てください。

---

## 0. 一行で

**間取りが新しくなったので座標が変わりました。** 運動制御も裏側で
GR00T (SONIC WBC) から Unitree 公式スタックに載せ替えましたが、
**旧 API で書いたプログラムは互換層でそのまま動きます** (座標も自動で写像)。
新しく書くなら `api.Robot` の方が短く済みます。

---

## 1. 動かすまでのコマンド

### シミュレータ (開発中はこれ)

```bash
# --- 準備 (最初の 1 回だけ) --------------------------------------------
git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco
python3.10 -m venv .venv
.venv/bin/pip install -r requirements.txt
bash scripts/core/build_mjlab.sh          # 補丁適用 + C++ ビルド

# --- 毎回の起動 (端末を 2 つ) ------------------------------------------
bash scripts/core/run_sim.sh              # 端末1: シミュレータ (ビューア付き)
bash scripts/core/run_deploy.sh           # 端末2: 運動制御 (自動で起立まで)

# --- 自分のプログラム ---------------------------------------------------
.venv/bin/python src/examples/01_hello_robot.py
```

止めるときは各端末で Ctrl-C。動作確認だけなら
`bash scripts/test/test_basic.sh` (対話コンソール) が手軽です。

> **`python` ではなく `.venv/bin/python` と打ってください。** conda や他の venv が
> activate されていると、ただの `python` はそちらを使ってしまいます
> (間違えた場合は `Robot.attach()` が理由を表示して止まります)。

### シミュレータ窓で使えるキー

`run_sim.sh` のビューア窓は、デバッグに使える表示をキーで開けます
(**`M` が特に便利**です)。

| キー | 何が出るか |
|---|---|
| **`M`** | **API status 窓** — 俯瞰マップ + 今の実行状態 (移動先・身振り・到達誤差) |
| `P` | ロボットの一人称カメラのライブ小窓 |
| `0` | 視点切替: 自由 ⇔ ロボット追跡 (既定は追跡) |

`M` の窓には、自分のプログラムが今どこへ行こうとしていて、どれだけ誤差が出て
いるかが出るので、`goto` が思ったところへ行かないときは最初にこれを見てください。
**部長の位置は出ません** (感知はカメラだけ、という競技ルールに合わせてあります)。

開発中に部長を手で動かしたいときのキー (矢印/`WASD` で移動、`Q`/`E` で首、
`1`〜`4` で所作) は [README.md](README.md) のキー一覧にまとめてあります。

### ★ プログラムを**別の PC**で走らせる場合

シミュレータが動いている PC の IP を渡すだけです。

```python
r = Robot.attach("192.168.10.125")           # sim が動いている PC の IP
u = UserModel.attach(host="192.168.10.125")
for img in UserModel.camera(host="192.168.10.125"):
    ...
```

毎回書くのが面倒なら環境変数でも指定できます (引数を省略するとこれを見ます):

```bash
export MJLAB_HOST=192.168.10.125
.venv/bin/python your_program.py
```

sim 側は既定で LAN からの指令を受け付けます (`MJLAB_BIND=127.0.0.1` で
同一機のみに制限)。

### 実機 (競技当日)

**あなたのプログラムは 1 文字も変えません。** 実機は主催者の運営 PC につながって
いて、そこが sim と**同じ口 (同じ協議)** を開けます。あなたがすることは、
接続先を運営 PC に向けるだけです。

```bash
# 開発中: 運営 PC の sim につなぐ
export MJLAB_HOST=<運営 PC の IP>
.venv/bin/python your_program.py

# 競技当日: 同じコマンド。つなぎ先も同じ。中身が実機に変わるだけ
```

実機に触れるのは運営 PC だけです。**参加者の PC から機体へ直接つなぐことは
ありません**し、そのための道具も配布物には入っていません。
機体側 (SLAM / 導航 / 手勢 / 喇叭) の起動も主催者が済ませます。

#### 対話はいつ始まるか: 「システムリセット」

sim が予選の進行 (システムリセット → 5 分 → 終了) を管理します。ローカル開発でも同じで、
**接続しただけでは対話は始まりません**:

```python
s = r.session()
# {'state': 'idle'|'active', 'reset_seq': 3, 'remaining_s': 287.5, 'duration_s': 300}
```

- システムリセットの発火: ビューア窓で **Backspace**、status 窓 (`M`) の **RESET** ボタン、
  `.venv/bin/python src/mjlab_ctrl/mjlab_joystick.py system-reset`、Xbox 手柄の Start。
  会場では対話者 (部長役) の発話「システムリセット」でも発火します。
  → ロボットと部長が初期配置へ戻り、`reset_seq` が +1、`state` が `'resetting'` になります
  (進行中の発話は捨てられます)。「システムをリセットしました。対話を開始してください。」が
  鳴り終わると `'active'` になります。**これが対話開始の合図**です (ロボットから挨拶するなら
  このタイミング。`'resetting'` の間に話すとアナウンスと重なります)。
- 受理から **5 分**で `'closing'` になります: 新しい発話 (新しい `say()` / `speaker()`) は
  **黙って捨てられ** (戻り値も例外もありません)、話し途中の `speaker()` だけ最後まで流れます。
  ロボットが話し終えると (上限 30 秒)「対話が終了しました。評価をお願いします。」が鳴って
  `'idle'` に戻り、以後は `mic_chunks()` も無音です (対話の強制終了)。終了に気付くには
  `r.session()['state']` を見てください。
- 同じセッション内に再度リセットが来ると `reset_seq` が進みます (仕切り直し)。
  `dialogue_voice.py` の `run()` が待ち方の参考実装です。
- 対話時間は `DSLC8_DIALOGUE_SEC` (秒) で変えられます (既定 300)。

#### sim と実機で違うところ

**呼べるメソッドは同じ**ですが、中身が変わるものと使えないものがあります。

| API | sim | 実機 |
|---|---|---|
| `Robot.attach(host)` | ✓ | ✓ |
| `r.session()` | ✓ | ✓ |
| `r.position()` | MuJoCo の真値 | 官方SLAM の位姿 |
| `r.goto(x, y)` | 連続座標へ閉ループ | **最寄りの航点へ丸め**。誤差は実測 30cm 未満 |
| `r.goto(..., facing=)` | 到着後にその方位を向く | **facing は無視される** (官方導航は方位指定を持たない) |
| `r.play_motion(名)` | rt/arm_sdk | 機体の手勢サーバ |
| `r.list_motions()` | 126 個 | **同じ 126 個** |
| `r.motion_status()` / `wait_motion()` | 再生状況を返す | **すぐ idle を返す** (実機側は投げっぱなし。待ちたいなら自分で sleep) |
| `r.stop_move()` | 移動を止める | 実機は航点導航なので効きません |
| `r.mv.forward()` / `turn()` | 動く | **破棄される** (速度指令は実機に無い) |
| `r.play_frames(jp)` | 生フレーム再生 | **`NotImplementedError`**。`data/motions` に保存して `play_motion` で |
| `UserModel.*` | 部長を操作できる | **`RuntimeError`** — 部長のモデルは sim にしか居ません |
| `UserModel.camera()` | 一人称映像 | **配信なし** (ループが 1 回も回りません) |

実機では部長は**人間**なので、`UserModel` は開発中のテスト専用です。
本番のロボットが部長を感知する手段はカメラ (sim) / 実機では主催者の運用に従います。

---

## 2. 間取りが変わりました → 座標も変わりました

店舗レイアウトが**間口 4m × 奥行 10m (壁あり)** から
**長手 10m × 奥行 5.5m (壁なし・床のラインが境界)** に変わりました。
これに合わせて座標の取り方も変えています。

|  | 旧 | 新 |
|---|---|---|
| 単位 | **格子の番号** `(xi, yi)` | **メートル** `(x, y)` |
| 原点 | ロボット起動位置 | 同じ (入口 = ロボット起動位置) |
| `+x` | ロボット前方 | 店の**長手方向** (突き当たりへ) |
| `+y` | ロボット左方 | 奥棚側 |
| 歩ける範囲 | `x ∈ {-1,0,1}`, `y ∈ {0..6}` | `x ∈ {0..7}`, `y ∈ {-2..2}` |
| 進入不可 | カウンターエリア | 玄関 `(0,-1)` `(1,-1)` `(0,-2)` `(1,-2)` / 丸テーブル中心 `(5,0)` |

**床に描かれた青い円 35 個が、そのまま移動先**です。円のある所は必ず歩けます。
逆に**床の赤い円 (丸テーブルの周り 半径 0.70m) は立入禁止**で、そこを目標にした
`goto` は待たされずに `{"ok": False, "reason": "keepout"}` で即座に返ります。
名前付きの地点 (`entrance` / `shelf_a` など) と `configs/waypoints.json` は廃止しました
— 座標を直接書いてください。

```python
r.goto(3.0, 0.0)     # 中央通路
r.goto(7.0, 1.0)     # 突き当たりの棚
r.goto(0.0, 0.0)     # 入口へ戻る
```

旧コードを互換層で動かす場合、旧の格子番号は自動で写像されます
(旧 `(xi, yi)` → 新 `(yi, xi)`。旧 20 セル中 17 セルがそのまま歩ける位置に載ります)。

---

## 3. ロボットを動かすコード

> **書き方は [`src/examples/`](src/examples/) の 5 本をそのまま真似てください。**
> 全部そのまま実行できて、実機シミュレータで動作確認済みです。
> 以下は要点だけの早見表です。
>
> | やりたいこと | 見る例 |
> |---|---|
> | まず動かす | [`01_hello_robot.py`](src/examples/01_hello_robot.py) |
> | 複数地点を回る・身振りを混ぜる | [`02_tour.py`](src/examples/02_tour.py) |
> | カメラで部長を探す | [`03_camera.py`](src/examples/03_camera.py) |
> | 部長を置いて自分のコードを試す | [`04_user_model.py`](src/examples/04_user_model.py) |
> | 会話から行き先を決める | [`05_dialogue_min.py`](src/examples/05_dialogue_min.py) |

```python
import sys; sys.path.insert(0, "src")
from mjlab_ctrl.api import Robot

r = Robot.attach()                 # 動いているロボットに**接続**する (最初に 1 回)
r.goto(3.0, 0.0)                   # world 座標 [m] へ。到着まで待つ
r.goto(4.0, 2.0, facing=90)        # 到着後に向く方位も指定できる
r.play_motion("wave")              # 身振り (既定は待たない)
r.play_motion("arms_open", wait=True)   # 終わるまで待つ
r.wait_motion()                    # 再生中の身振りを待つ
r.position()                       # {'x','y','yaw_deg'}
r.list_motions()                   # 使える身振りの一覧 (126 個)
r.stop_move()                      # 別スレッドから移動を止める
```

> `Robot.attach()` は**接続し、必要なら起立まで済ませて**から返ります
> (FSM を通すので数秒ブロックします)。`run_deploy.sh` が既に立たせていても
> 無条件に通るので、あなたのプログラムが FSM を直接触る必要はありません。
> **プログラムの最初に 1 回だけ**呼んでください — 移動中に呼び直すと
> 進行中の移動が止まり、数秒固まります。再接続だけしたいときは
> `Robot.attach(startup=False)`。

### 旧 → 新 の対応

| 旧 (gear-sonic) | 新 |
|---|---|
| ZMQ ソケット自作 + `WalkerController(sock)` + `build_grid()` + `GridNavigator(...)` | `Robot.attach()` の 1 行 |
| `nav.goto(xi, yi)` — 格子番号 | `r.goto(x, y)` — メートル (§2) |
| 戻り値 **bool** | 戻り値 **dict** (下記 ★1) |
| `nav.world_pos` / `nav.cell` | `r.position()` |
| `walker.walk_forward(n)` / `turn_left(n)` | `r.goto()` に寄せる (どうしても要るなら `r.mv.forward(m)` / `r.mv.turn(deg)`) |
| `player.play_once(dict)` | `r.play_motion("名前")` / `r.play_frames(jp)` |
| `player.is_playing()` — bool | `r.motion_status()["state"] == "playing"` (下記 ★2) |

**旧コードをそのまま動かしたい場合**は書き換え不要です —
配布物の `src/move/g1_move_test.py` が互換層になっていて、旧の書き方のまま
新スタックへ転送されます。手順と注意点は [MIGRATION.md](MIGRATION.md)。

### ★ 引っかかりやすい点

**★1 `goto()` の戻り値は dict — `if` で判定すると必ず真になります**

```python
if r.goto(4, 2):        # ✗ 失敗しても真 (空でない dict は常に真)
res = r.goto(4, 2)
if res["ok"]:           # ○
```

`ok` は**精度の指標ではありません** — 判定式が `pos_err <= max(pos_tol*2.5, 0.20)`
で既定 `pos_tol=0.25` のため、誤差 62cm でも真になります。精度を見るなら
`res["pos_err_max"]` (実測の到達誤差は平均 20〜25cm)。

**★2 `motion_status()` も dict です**

旧 `player.is_playing()` は bool でした。`while r.motion_status():` は
**無限ループ**になります。`while r.motion_status()["state"] == "playing":`
または `r.wait_motion()` を使ってください。

**★3 `goto()` は座標を検証しません**

旧 `nav.goto()` は格子外を即 `False` で拒否しましたが、新 `goto()` は拒否も
クランプもせず、什器の手前で押し続けたまま timeout します。**待ち時間は距離に
比例**します (おおよそ「12 秒」と「距離 × 約 6.4 秒 + 旋回分 + 10 秒」の大きい方)
——店内なら 1 分弱ですが、桁を間違えて店外を指すと数分待たされます。
座標をコードに埋める前に対話コンソールで確かめてください:

```bash
bash scripts/test/test_basic.sh      # → go 4 2  のように打って確認
```

**★4 同時に動かせるプログラムは 1 つだけ**

位置情報 (UDP 5571) は**取り合い**になります。自分のプログラムと
`test_basic.sh` を同時に走らせると、後から起動した側が受け取り、負けた側は
`attach()` の時点なら `RuntimeError: テレメトリ未受信`、**既に走行中なら
古い自己位置を返し続けたまま歩き続けます** (例外は出ません)。
「動かない」より「見当違いの方向へ走る」ほうが起きます。

**★5 身振りの作法**

* 再生中にもう一度呼ぶと `RuntimeError`。`r.wait_motion()` で待ってください。
* **歩行と身振りを別スレッドで同時に走らせない**でください (指令を奪い合います)。
* **再生中の身振りを中断する手段はありません**。始めたら終わるまで待ちます。
* 身振り中に機体が数十 cm 流れることがあります。位置が大事なら身振りの後に
  `goto()` で取り直してください。

**★6 使えなくなった身振り ID が 25 個あります**

実機で成立しない動作を除いてあります。理由は 1 つではなく、
腰 pitch (硬件ロック) / 頸関節が無い / 生成不良 / 足が大きくずれる の 4 系統です。
**旧コードがよく使う `nod` と `bow_*` が含まれます** — 必ず grep してください。

```
_live_bow / bow_45 / bow_apology / bow_deep
bow_slight / cross_arms_x / cross_body_shoulder_stretch / dance_body_wave_arms
deep_nod / elbow_bump_offer / fist_pump / head_tilt_wonder
hesitant_half_reach / imaginary_camera_shutter / lean_back_surprised / lean_forward_interest
march / nod / selfie_phone_pose / shoulders_slump_dejected
slow_head_shake_regret / stand_ref / stand_ref2 / stand_ref3
step_levels_hand
```

呼ぶと `KeyError` です。**正確な一覧は必ず `r.list_motions()` で確認**してください
(このリストは実機検証で増減します)。

**★7 `api.py` が 2 つあります**

`mjlab_ctrl.api` (`Robot`) と `user_avatar.api` (`UserModel`)。
`sys.path` に両方のディレクトリを入れると先勝ちで、**無関係なファイル名を指す
ImportError** になります。`sys.path.insert(0, "src")` にして
`from mjlab_ctrl.api import Robot` / `from user_avatar.api import UserModel`
と書けば衝突しません。

---

## 4. user model (部長) — **API が新しく付きました**

旧版には部長を動かす手段がビューアのキーしかありませんでした。
新版では**自分のプログラムをテストするために**スクリプトから動かせます。

```python
from user_avatar.api import UserModel
u = UserModel.attach()
u.move_to(4.0, 1.0)        # 歩かせる (什器と robot は貫通しない)
u.look_at(rx, ry)          # その方向を見る (首→体の順に回る)
u.face(90)                 # 体の向きを直接指定
u.gesture("wave")          # wave / open / think / agree の 4 種
```

### ★ 部長の位置は取れません

競技では、ロボットが部長を感知してよい手段は**一人称カメラの映像だけ**です。
位置を直接返す口は塞いであります:

| 経路 | 結果 |
|---|---|
| `UserModel.pose()` | `RuntimeError` |
| ZMQ 5560 の `b"gq"` | 流れません (5560 は自機の `b"gt"` `b"xq"` のみ) |
| UDP 5572 `{"cmd":"pose"}` | `{"error": ...}` |
| UDP 5571 テレメトリ | 部長のフィールドはありません |

部長を見つける手段:

```python
for img in UserModel.camera():      # BGR ndarray 512x512 が流れてくる
    ...                             # ここで視覚処理
```

カメラについて実測で分かっていること (`src/examples/03_camera.py` に動く例):

* **画角は 75°** (fovy=75 の正方形画像)。**視線から ±37° の外にいる部長は
  写りません** — 見つからないときは回頭して探す作りにしてください。
* 部長の胴と脚は**明るい青** (HSV の V≈220)。背景の空も青いですが**暗い**
  (V≈139) ので、V の下限を 170 にすると空だけ落とせます。
  床の青い円も明るい青ですが**平たい** (縦横比 0.5) ので、縦横比 1.5 以上で
  絞れば部長 (縦横比 5 前後) だけが残ります。
* `camera()` は**最新の 1 枚だけ**を返します (ZMQ CONFLATE)。重い画像処理を
  書いても古いフレームは溜まりません。
* **画像をそのまま LLM に見せることもできます。** `src/mjlab_ctrl/live_dialogue.py`
  の `CameraVision` が、最新フレームを gpt-realtime の会話へ入れられる形
  (`{"type": "input_image", ...}`) にして返します。古すぎる絵は弾きます。
  自前で画像処理を書く代わりに、LLM に「今なにが見えているか」を聞く手も
  あるということです (何を見て何を判断するかは競技課題)。

### 知っておくこと

* `move_to` / `look_at` / `face` / `gesture` は**開発中のテスト用**です。
  本番の部長は主催者が操作します。
* 描画のために部長の姿勢は loopback の別ポート (5564) を流れています。**これは
  シミュレータが一人称カメラの絵を描くための内部配線**であって、API ではありません。
  ここを読んで位置を得るのは**競技違反**です。実機にはこの配線は存在しないので、
  これに依存したプログラムは実機で動きません (実機に部長の座標を配る仕組みは
  ありません — カメラだけです)。
* 部長は robot と什器を**貫通しません**。自分から robot へ寄るのは 0.70m まで。
  **robot の方から詰めていくと、部長が下がって 0.80m を空けます** (0.9m/s で退くので
  歩いて追いかけても捕まりません)。部長が robot を押し倒すことはありません
  — 避けるのは常に部長側です。
* ただし `move_to` に**経路計画はありません** — 目標へ直線で寄り、塞がれた軸を
  捨てて壁沿いに滑るだけです。什器の真裏を指定すると手前で止まったままになり、
  **到着の通知もありません**。テストでは什器を挟まない位置を指定してください。
* `look_at(x, y)` は**固定の world 点**を見ます。動く robot を追い続けたいなら
  定期的に呼び直してください。
* 部長の 4 つの所作は robot の身振り ID (126 個) とは**別物**です。

---

## 5. 動く例

`src/examples/` にそのまま実行できる短い例を置きました。

```bash
bash scripts/core/run_sim.sh                   # 端末1
bash scripts/core/run_deploy.sh                # 端末2
.venv/bin/python src/examples/01_hello_robot.py    # 端末3
```

| ファイル | 内容 |
|---|---|
| `src/examples/01_hello_robot.py` | 接続 → 歩く → 手を振る (19 行) |
| `src/examples/02_tour.py` | 店内を巡回して各地点で身振り |
| `src/examples/03_camera.py` | 一人称カメラで部長を探し、見つけたら向き直る |
| `src/examples/04_user_model.py` | 部長を配置して自分のプログラムを試す |
| `src/examples/05_dialogue_min.py` | 「言われたこと → 行き先と身振り」の骨組み |

対話の作り込みは `src/mjlab_ctrl/dialogue_demo.py` (テキスト対話の最小結線) が
参考実装です。音声入出力・割込み・進行の設計は競技課題なので、自分で作ってください。

---

## 6. エラー早見表

| 症状 | 原因 | 対処 |
|---|---|---|
| 「到着」と出るのに **1cm も動かない** | 旧 API (ZMQ 5556) のまま | 互換層か `api.Robot` へ ([MIGRATION.md](MIGRATION.md)) |
| `zmq.error.ZMQError: Address already in use` | 旧コードが 5556 を `bind` している | その行を `connect` に直す (socket は互換層が無視します) |
| `ModuleNotFoundError: g1_move_test` | 新版に旧モジュールは無い | 配布物の互換層を使うか `api.Robot` へ |
| `RuntimeError: テレメトリ未受信` | sim/deploy 未起動、または他プログラムが占有 (★4) | 起動順を確認。同時に走らせるのは 1 つに |
| `KeyError: 動作 '...' が無い` | 使えなくなった身振り (★6) | `r.list_motions()` から選び直す |
| `RuntimeError: 別の動作を再生中` | 再生中に再度 `play_motion` (★5) | `r.wait_motion()` で待つ |
| `ImportError: cannot import name 'Robot' from 'api'` | `api.py` が 2 つ (★7) | `sys.path.insert(0,"src")` + パッケージ名つき import |
| `RuntimeError: UserModel.pose() は…` | 部長の位置は API では取れない (§4) | 一人称カメラで感知する |
| 身振りを待つループが終わらない | `motion_status()` は dict (★2) | `["state"] == "playing"` で見る |
| `goto` が長時間かかって失敗 | 目標が什器の中・店外 (★3) | 対話コンソールで届く座標か確認 |
| 途中で急に転倒 | 歩行中に `attach()` を 2 回呼んだ (§3) | attach は起動時 1 回だけ |
