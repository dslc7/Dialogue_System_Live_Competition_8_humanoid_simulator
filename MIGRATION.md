# 新版ベースライン — 移行と開発の手引き

> **この文書は `README.md` とは別建てです。**
> 旧版 (gear-sonic / GR00T) で開発してきた方が **何を直せばよいか**、
> そして新版で開発するときに **旧版と何が違うか** をまとめています。
> セットアップ手順・API リファレンスは `README.md` を見てください。

---

## 0. 3 行まとめ

1. 運動制御が **GR00T (SONIC WBC)** から **Unitree 公式スタック (unitree_rl_mjlab)** に変わりました。実機と同じ `rt/lowcmd` / `rt/lowstate` / `rt/arm_sdk` を使います。
2. **既存プログラムは書き換えなくても動きます** — 旧 API の互換層を同梱しました (§2)。ただし本格的に開発を続けるなら新 API (`api.Robot`) に移るほうが短く書けます。
3. 見た目で一番変わるのは **歩き方と店舗の間取り**。コード側で一番効いてくるのは **座標系・戻り値の型・動作の一部が使えないこと** です (§3)。

---

## 1. 新版の入手 — `git pull` では取れません

新版は既定ブランチ (`master`) ではなく **`dslc8-baseline`** にあります。
今のクローンで `git pull` しても `Already up to date.` と出るだけで旧版のままです。

```bash
# 推奨: 新しいディレクトリへ clone (自分のプログラムは後から移す)
git clone -b dslc8-baseline <this-repo> mobile-robot-dialogue-system-new
cd mobile-robot-dialogue-system-new
git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco
# 以降は README のセットアップ (venv + build_mjlab.sh) を最初から
```

**同じディレクトリで切り替えないでください。** 旧版では
`src/dialogue_system/g1_realtime_dialogue.py` を改造する前提だったため、
切り替え時に衝突するか、最悪の場合 §4 の「静かに動かない」状態になります。
どうしても同じ場所で作業する場合は、**先に自分のプログラムをツリーの外へ
コピー** (`cp src/dialogue_system/g1_realtime_dialogue.py ~/my_program.py`) してください。

> セットアップは旧版とは別物です。TensorRT も Docker (deploy) も要りません。
> 代わりに `python3.10 -m venv` と `bash scripts/core/build_mjlab.sh` (cmake ビルド) を行います。
> 音声対話を使う場合は `sudo apt install portaudio19-dev alsa-utils` も必要です。

---

## 2. 既存プログラムをそのまま動かす (互換層)

**配布物 (zip/tar)** の `src/move/g1_move_test.py` は、旧 API と
**同名・同引数** の互換層に
差し替えてあります。旧コードの `import` も `sys.path` もそのままで動きます。

```python
# 旧版のコードのまま。1 文字も変えていません
sys.path.insert(0, os.path.join(REPO, "src", "move"))
import g1_move_test as navmod
sock = zmq.Context().socket(zmq.PUB); sock.connect("tcp://127.0.0.1:5556")  # 無視されます
walker = navmod.WalkerController(sock)
walker.start_planner()
nav = navmod.GridNavigator(walker, navmod.build_grid(), 0, 0)
nav.goto(0, 3)          # → 実際にロボットが歩きます
```

実行するとこう出ます (実測):

```
[compat] 旧版 (gear-sonic) の移動 API 互換層で動作しています。
[compat] 旧goto(0,3) → 新goto(+3,+0) 到達=True 実位置=(+3.16,-0.01)
[compat] 旧goto(1,4) → 新goto(+4,+1) 到達=True 実位置=(+4.01,+1.20)
```

**座標の写像**: 旧格子は `xi = 左右` / `yi = 奥行き`、新座標は `x = 奥行き` /
`y = 左右` [m] なので、軸を入れ替えて対応させます — 旧 `(xi, yi)` → 新 `(yi, xi)`。
旧 20 セルのうち **17 セルはそのまま**歩ける場所に落ちます。残り 3 セル
(旧 `(-1,0)` `(-1,1)` `(0,5)`) は新間取りでは玄関・丸テーブルの中なので、
最寄りの歩ける点へ自動で寄せます (寄せたときは必ずログに出ます)。

**互換層で使えないもの**: `send_planner()` など SONIC 固有の低レベル API
(呼ぶと `NotImplementedError`)。`facing_deg` は軸交換に伴う近似写像です。

> **互換層が助けられないケース**: 旧 `g1_realtime_dialogue.py` を改造して
> いた場合、あのファイルは `WalkerController` を**自前で持っている**ため
> 互換層を通りません。その場合は移動部分を `api.Robot` に置き換えてください
> (新版の対話参考実装は `src/mjlab_ctrl/dialogue_demo.py`)。
> なお旧プロトコルの指令が飛ぶとシミュレータ側が警告を出すので、気づかず
> 進んでしまうことはありません (§4)。

---

## 3. 開発中に効いてくる違い

### 3.1 移動 API

> **⚠️ `api.py` は 2 つあります** — `src/mjlab_ctrl/api.py` (`Robot` = ロボット制御) と
> `src/user_avatar/api.py` (`UserModel` = 部長操作・一人称カメラ)。`sys.path` に
> 両方のディレクトリを入れると先に入れたほうが勝ち、
> `ImportError: cannot import name 'Robot' from 'api' (.../user_avatar/api.py)` のように
> **無関係なファイル名を指すエラー**になります。両方使うときはこう書いてください:
>
> ```python
> import sys; sys.path.insert(0, "src")
> from mjlab_ctrl.api import Robot
> from user_avatar.api import UserModel
> ```

```python
import sys; sys.path.insert(0, "src/mjlab_ctrl")   # Robot だけなら従来どおりで可
from api import Robot
r = Robot.attach()                 # 接続 + 起立まで自動 (数秒〜十数秒かかります)
res = r.goto(3.0, 0.0)             # world 座標 [m]。到着まで blocking
r.goto(4.0, 2.0, facing=90)        # 到着後に 90° を向く
r.stop_move()                      # 別スレッドから進行中の goto を止める
```

| 旧 (master) | 新 (dslc8-baseline) |
|---|---|
> **`git clone` で入手した場合**は `src/move/` がありません (互換層の実体は
> `src/compat/g1_move_test.py` で、配布物を作るときに `src/move/` へ複製されます)。
> clone 側で旧コードを動かすなら挿入先を 1 行だけ変えてください:
> `sys.path.insert(0, os.path.join(REPO, "src", "compat"))`

| `import g1_move_test as navmod` (`src/move`) | `from api import Robot` (`src/mjlab_ctrl`) |
| `WalkerController(sock)` + `build_grid()` + `GridNavigator(...)` | `Robot.attach()` の 1 行 |
| `nav.goto(xi, yi)` — **格子添字** | `r.goto(x, y)` — **メートル** |
| 戻り値 **bool** | 戻り値 **dict** (下記の注意) |
| `nav.world_pos` / `nav.cell` | `r.position()` → `{'x','y','yaw_deg'}` |
| `walker.walk_forward(n)` / `turn_left(n)` | `r.goto()` に寄せる (低レベルは `r.mv.forward(m)` / `r.mv.turn(deg)`) |
| `walker.stop()` | `r.stop_move()` |

**⚠️ 戻り値が bool から dict になりました。** 空でない dict は常に真なので、
旧来の書き方をそのまま新 API に移すと **失敗を成功と誤判定します**。

```python
if r.goto(4, 2):          # ✗ 失敗しても必ず真
    ...
res = r.goto(4, 2)
if res["ok"]:             # ○ こう書く
    ...
```

**⚠️ `goto()` は座標を検証しません。** 旧 `nav.goto()` は格子外・障害物内を
即座に `False` で拒否しましたが、新 `goto()` は拒否もクランプもせず、
什器の手前で押し続けたまま timeout します (待ち時間は距離に比例)。進入不可点は
玄関 `(0,-1)` `(1,-1)` `(0,-2)` `(1,-2)` と丸テーブル中心 `(5,0)` の 5 点。
座標をコードに埋める前に
`bash scripts/test/test_basic.sh` の対話コンソールで `go x y` を打って
**実際に届くか確かめてください**。

**到達精度**: `Robot.goto()` は到着容錯を 0.25m に緩めてあり (足踏みを出さない
ため)、実測の到達誤差は **平均 20〜25cm** です。さらに `facing` を指定すると
最後に一度だけ向き直しを行い、その旋回で 10cm 前後流れます (再調整はしません)。
**cm 単位の位置決めを前提にした設計は避けてください。**

**⚠️ `res["ok"]` は精度の指標ではありません。** 判定式が
`pos_err <= max(pos_tol*2.5, 0.20)` なので、`Robot.goto()` (pos_tol=0.25) では
**誤差 62cm でも `ok` は真**になります。精度を見たいときは
`res["pos_err_max"]` を読んでください (什器の自動迂回で 1 回の `goto` が
2 区間に分かれることがあるため、区間ごとの値は `res["legs"][i]` にあります)。

**⚠️ `Robot.attach()` はプログラムの起動時に 1 回だけ。** 毎回 FSM を
FixStand→Velocity で通す (数秒ブロックする) ため、歩行中に 2 回目を呼ぶと
動いている物理に FixStand が挟まって**転倒します**。再接続が必要なら
`Robot.attach(startup=False)` を使ってください。

**⚠️ `stop_move()` は「次の移動指令」でフラグが消えます。** `goto()` の直前や、
別スレッドで `goto()` を起動した直後に呼ぶと黙って無視されます。確実に止めるには
移動スレッドが終わるまで 50ms 間隔で呼び続けてください
(止めた後は `goto()` を挟んでから次の移動指令を出すこと)。

### 3.2 座標系と間取り

|  | 旧版 | 新版 |
|---|---|---|
| 原点 | ロボット起動位置 | 入口 (玄関前) = ロボット起動位置 |
| `+x` | ロボット前方 (入口側) | 店の長手方向 (突き当たりへ) |
| `+y` | ロボット左方 (店内奥) | 奥棚側 |
| 歩ける範囲 | `x ∈ {-1,0,1}`, `y ∈ {0..6}` = 20 セル | `x ∈ {0..7}`, `y ∈ {-2..2}` = 35 セル |
| 店の形 | 間口 4m × 奥行 10m (**壁あり**) | 長手 10m × 奥行 5.5m (**物理壁なし**・床のラインが境界) |
| 進入不可 | カウンターエリア (y=7,8) | 玄関 `(0..1, -1..-2)` / 丸テーブル中心 `(5,0)` |

床の**青い円がそのまま移動先**です。名前付きの地点 (`entrance` 等) は
**廃止**しました。座標を直接指定してください。

### 3.3 動作 (モーション)

```python
r.list_motions()                   # 再生できる ID 一覧 (126 種類)
r.play_motion("wave")              # 既定は non-blocking
r.play_motion("banzai", wait=True) # 終了まで待つ
r.play_frames(jp)                  # 生成した jp をそのまま (登録不要)
r.motion_status()                  # {'state': 'idle'|'playing', ...}
```

* **npz の形式は旧版と同じ** (`jp/jv: float32[T,29]` IsaacLab 順 50fps)。
  旧版で自作した npz は `r.play_frames(jp)` にそのまま乗ります。
  ただし `jv` と `bq` は使われません (上半身のみ再生するため)。
* 同梱 **151 種類**のうち、実機で成立しない 25 種類を除いた **126 種類**が使えます。
* **⚠️ 旧版で使えた ID の 10 個が `KeyError` になります**:
  `nod` / `deep_nod` / `bow_45` / `bow_slight` / `bow_deep` / `bow_apology` /
  `cross_arms_x` / `fist_pump` / `lean_back_surprised` / `lean_forward_interest`
  (腰 pitch を使うため。G1 実機では硬件ロックで成立しません)。
  よく使う `nod` と `bow_*` が含まれるので、**移行時に必ず grep してください。**
* **⚠️ 再生中にもう一度呼ぶと `RuntimeError`** です (旧 `MotionPlayer.play_once` は
  黙って無視していました)。`r.wait_motion()` で待つか `r.motion_status()` を見てください。
* **⚠️ 歩行と身振りを別スレッドで同時に走らせないでください。** 身振り再生は
  開始時に接地を待ち、再生中も機体が流れると脚で引き戻すため、`goto()` と
  仮想リモコンを奪い合います。順番に実行してください。
* 身振り中に機体が数十 cm 流れることがあります (脚は平衡ポリシーが担当するため)。
  位置が重要な場面では、身振りの後に `goto()` で座標を取り直してください。

### 3.4 起動と観察

```bash
# 端末1
bash scripts/core/run_sim.sh          # MuJoCo ビューアつきで起動 (--headless で窓なし)
# 端末2
bash scripts/core/run_deploy.sh       # g1_ctrl 起動 → 接続待ち → **自動で起立**
# 端末3 — 自分のプログラム
```

* **`Init Done` は出ません。** 旧版はこれを待ってから次に進む手順でしたが、
  新版は端末2 が `[run_deploy] 自動起立: 完了 — 速度指令を受け付けます` を
  出したら準備完了です。`9` キーでロボットを降ろす操作も不要になりました
  (`run_deploy.sh` が Passive→FixStand→Velocity を自動で通します)。
* **端末1 だけでは物理が止まっています。** 窓は動いて見えますが (user model は
  矢印キーで動きます)、ロボットは端末2 を起動するまで固まったままです。
* 停止は **各端末で `Ctrl+C`** です (旧版の `o` キーによる EMERGENCY STOP はありません)。
* ビューアのキーが変わりました。旧版の `9` / `C` / `Home` は**ありません**
  (`C` を押すと MuJoCo 内蔵の接触点表示が出ます — 故障ではありません)。

  | キー | 動作 |
  |---|---|
  | `↑`/`↓` (`W`/`S`) | user model を前後 |
  | `←`/`→` (`A`/`D`) | user model を転向 |
  | `Q` / `E` | user model の首を左右 |
  | `1`〜`4` | user model の所作 |
  | `0` / `[` `]` | 視点切替 |
  | `P` | ロボット一人称の小窓 |
  | `M` | **API status 窓** (俯瞰マップ + 実行状態 + 一人称) |
  | `Backspace` | リセット (robot と user model が初期位置へ) |
  | `Esc` | **無効化済み** (終了は端末で `Ctrl+C`) |

* 一人称カメラ (ZMQ 5555) は **起動から 8〜10 秒は配信されません**。
  すぐに `P` を押しても映らないのは正常です。
* デバッグには `M` キーの API status 窓が便利です。ロボットの実位置・
  速度指令・`goto`/`play_motion` の実行状態・一人称が 1 画面で見られます。

### 3.5 同時に動かせるプログラムは 1 つだけ

**⚠️ テレメトリ (UDP 5571) は取り合いになります。** 自分のプログラムと
`test_basic.sh` を同時に走らせると、片方がデータをまったく受け取れず
(実測: 3 秒間で 150 件 vs **0 件**)、**エラーも出ずに固まります**。
`Robot` を使うプログラムは **同時に 1 つ**にしてください。

### 3.6 ロボットの見た目・挙動

* 歩容が変わります (旧 SONIC は深く膝を曲げた歩き方)。
* **立位が約 7° 後傾します。これは v1_armsdk ポリシーの自然な平衡姿勢で、
  実機の公式運控も同じです。異常ではありません。**
* **身振りをしていないときは腕が体側に固定されます。** 腕が全く振れないのは
  仕様です (未学習の腕出力を抑えて立位の揺れを消すため)。
* 原地旋回は実効 **~50-60°/s**、`turn(90)` は指令 1.5〜2 秒 + 起点への帰位 最大 2 秒。
  旧版のように 15° 刻みで自分で回数を刻む必要はありません。
* 速度は `MJLAB_SPEED`(L1〜L7、既定 L3)で直進速度・旋回速度・停止待ちが
  まとめて変わります。旧版の `mps` (歩幅の較正値) は不要になりました。

---

## 3.7 実機で動かす (協議も API も sim と同じ)

参賽者のプログラムは **1 文字も変えずに実機で動きます**。PC でブリッジを 1 本
立ち上げるだけです。

```bash
# ① 機体側 (主催者が実施。機体は先に官方運控で起立させておく)
ssh unitree@<機体IP> 'bash ~/g1_onboard/run_official_slam.sh resume <地図名> <x> <y> <yaw度>'
ssh unitree@<機体IP> 'bash ~/g1_onboard/run_official_slam.sh nav'      # 導航
ssh unitree@<機体IP> 'bash ~/g1_onboard/run_gesture.sh'                # 手勢サーバ (TCP 5572)
ssh unitree@<機体IP> 'bash ~/g1_onboard/run_official_slam.sh status'   # 6 指標の確認

# ② 運営 PC: ブリッジ (これが sim と同じ口を開ける)。**主催者が実施**
python3 src/bridge/real_bridge.py --g1 <機体IP>

# ③ 参賽者のプログラム — sim のときと完全に同じ。接続先を運営 PC に向けるだけ
MJLAB_HOST=<運営 PC の IP> python3 your_robot_program.py
```

> ①② は**主催者の作業**です。実機に触れるのは運営 PC だけで、参賽者の PC から
> 機体へ直接つなぐことはありません (ブリッジも配布物には入っていません)。
> 参賽者側は ③ だけ — sim のときと同じコマンドです。

ブリッジは sim と同じ口 (`UDP 5571` テレメトリ / `ZMQ 5560` b"gt" /
`UDP 5570` 指令) をそのまま開け、中身を実機へ橋渡しします:

| 参賽者が呼ぶもの | sim | 実機 (ブリッジ経由) |
|---|---|---|
| `r.position()` | MuJoCo の GT | 官方SLAM の位姿 |
| `r.goto(x, y)` | GT 閉ループ | 最寄り航点へ官方導航 (丸めた距離はログに出ます) |
| `r.play_motion(名)` | rt/arm_sdk | 機体の手勢サーバ |
| `r.list_motions()` | 同じ一覧 | 同じ一覧 |

**実機での違い** (プログラムは変えなくてよいが、挙動として知っておくこと):

* `goto` の座標は**最寄りの航点へ丸められます** (実機の官方導航は航点単位のため)。
  到達精度は官方導航の実力に従い、実測 30cm 未満です。
* `facing` は実機側の航点が持つ向きが使われます。
* 一人称カメラ (`UserModel.camera()`) は **sim 専用**です。実機側に配信元がありません。
* `Robot.attach()` は実機では起立シーケンスを走らせません (官方運控が常駐しているため)。

## 4. ハマりどころ早見表

| 症状 | 原因 | 対処 |
|---|---|---|
| プログラムは「到着」と出るのに **ロボットが 1cm も動かない** | 旧 API (ZMQ 5556) のまま。新スタックは受け取らず、旧 API は応答を待たない開ループ | シミュレータ側が `⚠ 旧版 (gear-sonic) の移動指令を tcp://5556 で検出` と警告します。互換層 (§2) を使うか `api.Robot` へ移行 |
| `ModuleNotFoundError: No module named 'g1_move_test'` | 新版に旧モジュールは無い (配布物には互換層が入っています) | 配布バンドルを使うか `api.Robot` へ移行 |
| `RuntimeError: テレメトリ未受信` | 端末1/端末2 が起動していない、または他のプログラムがテレメトリを占有 (§3.5) | 先に sim と deploy を起動。同時に走る自分のプログラムを 1 つに |
| `KeyError: 動作 '...' が無い/ブラックリスト` | 実機で成立しない動作 (§3.3 の 10 個など) | `r.list_motions()` から選び直す |
| `RuntimeError: 別の動作を再生中` | `play_motion` を再生中に再度呼んだ | `r.wait_motion()` で待つ |
| `NotImplementedError: send_planner() は ... 使えません` | SONIC 固有の低レベル API | `goto` / `walk_*` / `turn_*` に置き換える |
| `goto` が 12〜60 秒かかって失敗する | 目標が什器の中・店外 (§3.1) | `test_basic.sh` のコンソールで届く座標か確認 |
| 失敗しているのにプログラムが成功として進む | `goto` の戻り値 dict をそのまま真偽判定した | `res["ok"]` を見る (§3.1) |
| 起動時に ALSA / JACK の警告が大量に出る | PyAudio が音声後端を探るときの正常な出力 | 無視して構いません |
| `ImportError: cannot import name 'Robot' from 'api' (.../user_avatar/api.py)` | `api.py` が 2 つあり `sys.path` が衝突 (§3.1) | `sys.path.insert(0, "src")` + `from mjlab_ctrl.api import Robot` |
| 途中で急に転倒する | `Robot.attach()` を歩行中に 2 回呼んだ (FSM が再起立を挟む) | attach は起動時 1 回だけ。再接続は `attach(startup=False)` |
| `stop_move()` が効かない | 次の移動指令がフラグをクリアした (§3.1) | 移動スレッドが終わるまで繰り返し呼ぶ |
| sim だけ起動して deploy を忘れた | `attach()` は例外を出さず、60 秒待って「動かない Robot」を返す | 端末1 のログに `公式 g1_ctrl からの lowcmd を検出できません` が出ます。端末2 を起動 |

---

## 5. 移行チェックリスト

1. **新しいディレクトリに clone** し、README のセットアップを最初から実行する
2. 自分のプログラムを持ち込み、まず **そのまま**動かす (互換層 §2)
3. `nod` / `bow_*` など §3.3 の 10 個の動作 ID を使っていないか grep する
4. 座標をコードに埋めている場合、`test_basic.sh` のコンソールで **届く座標か確認**する
5. `if nav.goto(...)` のような真偽判定を、新 API へ移す際に `res["ok"]` へ直す
6. 歩行と身振りを同時に走らせていないか確認する
7. 動くことを確認したら、`api.Robot` への移行を進める (互換層は一時的なものです)

参考実装: [dialogue_demo.py](src/mjlab_ctrl/dialogue_demo.py) (テキスト対話) —
ロボット制御は `api.Robot` だけを使っています。
