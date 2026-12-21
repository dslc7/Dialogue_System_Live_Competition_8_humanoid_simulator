# src/mjlab_ctrl — 公式 (Unitree) 運動制御スタック

Unitree 公式の [unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) /
[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) をこのリポジトリから
そのまま動かすための **追加** レイヤ。gear-sonic (GR00T WBC) 側のコード・スクリプトには
一切手を入れていない。

> **重要: gear-sonic とは排他**
> 公式スタックと gear-sonic はどちらも DDS の `rt/lowcmd` / `rt/lowstate` を占有するため、
> 同時に起動できない。公式側の起動スクリプトは起動前に自動チェックし、
> 衝突していれば中止する（`stack_guard.py`）。

---

## 全体像

| レイヤ | gear-sonic (既存) | 公式 (新規) |
|---|---|---|
| シミュレータ | `run_sim.sh` (gear_sonic `run_sim_loop.py`) | `run_sim.sh` (`mjlab_sim.py` / 公式 `unitree_mujoco`) |
| 運動制御 | `run_deploy.sh` (Docker / SONIC WBC) | `run_deploy.sh` (`g1_ctrl` / FSM + ONNX) |
| 指令入力 | ZMQ 5556 (pose stream) | 仮想リモコン UDP 5570 (FSM + 速度) |
| 位置フィードバック | ZMQ 5560 (`b"gt"`) | UDP 5571 (JSON) / 任意で ZMQ `b"gt"` |
| ロボットモデル | `scene_43dof.xml` (店舗シーン) | `scene_g1.xml` (29dof / 平地) |

```
公式スタックのデータフロー

  mjlab_joystick.py / mjlab_move.py           ← あなたのコード (対話・ナビ)
        │ UDP 5570 (JSON: fsm / vel / pause)
        ▼
  mjlab_sim.py  ──[rt/lowstate: 関節+IMU+wireless_remote 40B]──▶  g1_ctrl
   (MuJoCo 物理)   ◀─────────────[rt/lowcmd: q/kp/kd/tau]──────────  (FSM + ONNX policy)
        │ UDP 5571 (GT テレメトリ)
        ▼
  mjlab_move.py (閉ループ位置決め)
```

## ファイル

| ファイル | 役割 |
|---|---|
| `wireless_remote.py` | Unitree リモコン 40 byte (`REMOTE_DATA_RX`) の生成/解析。標準ライブラリのみ |
| `joystick_link.py` | 仮想リモコンの UDP プロトコル。`MjlabJoystick` (クライアント) / `JoystickServer` (sim 側) / `TelemetryReader` |
| `mjlab_sim.py` | 公式 MuJoCo シム。公式 `unitree_sdk2py_bridge` を無改造 import + 仮想リモコン注入 |
| `mjlab_move.py` | `Velocity` ポリシーを GT 閉ループで位置決めする移動 API / CLI（`forward` / `turn` / `goto` / `route`） |
| `mjlab_joystick.py` | FSM 遷移・速度指令の CLI（ゲームパッド代替） |
| `stack_guard.py` | gear-sonic / 公式スタックの排他チェック |
| `tests/test_wireless_remote.py` | 40byte レイアウトの単体テスト（公式 C++ ヘッダとクロスチェック） |
| `tests/e2e_check.py` | 起立→前進→旋回→脱力の通し検査 |
| `tests/gesture_check.py` | 上半身身振りが自立/歩行と両立するかのスイープ |

`patches/mjlab/` … 公式 `g1_ctrl` に `rt/arm_sdk`（上半身オーバライド）を足すパッチ。
`build_mjlab.sh` が symlink で適用する（`scripts/patches/apply_patches.sh` は変更していない）。

---

## 使い方

### 0. 初回ビルド

```bash
git submodule update --init extern/unitree_rl_mjlab extern/unitree_mujoco
bash scripts/core/build_mjlab.sh
```

必要な apt パッケージ（本機は導入済み）:
`libyaml-cpp-dev libboost-all-dev libeigen3-dev libspdlog-dev libfmt-dev libglfw3-dev zlib1g-dev`
と `unitree_sdk2`（`/opt/unitree_robotics`。別の場所なら `UNITREE_SDK2_PREFIX=...`）。

### 1. 起動（3 ターミナル）

```bash
# Terminal 1: 公式 MuJoCo シム（ヘッドレス。--viewer でウィンドウ表示）
bash scripts/core/run_sim.sh

# Terminal 2: 公式運動制御
bash scripts/core/run_deploy.sh

# Terminal 3: 起立 → 歩行
python src/mjlab_ctrl/mjlab_joystick.py startup
python src/mjlab_ctrl/mjlab_joystick.py drive --vx 0.4 --seconds 5
python src/mjlab_ctrl/mjlab_move.py forward --dist 1.0   # 閉ループ
python src/mjlab_ctrl/mjlab_move.py turn --deg 90
python src/mjlab_ctrl/mjlab_joystick.py passive           # 脱力
```

### 1.5 waypoint 移動（閉ループ）

```bash
# 単一目標 (world 座標 [m] / facing は絶対方位 [度])
python src/mjlab_ctrl/mjlab_move.py goto --x 1.5 --y 0.5 --facing 90

# waypoint 列（既定は 1m 四方の正方形 + 各点で朝向合わせ）
python src/mjlab_ctrl/mjlab_move.py route --startup --json /tmp/route.json
# 負座標を含む場合は --wp を使う（argparse がオプションと誤認するため）
python src/mjlab_ctrl/mjlab_move.py route --wp 2,0,0 --wp 2,-1.5,-90 --wp -0.5,-1.5,180 --wp 0,0,90
```

### 1.6 上半身の身振り（`rt/arm_sdk`）

`patches/mjlab` により、公式運控と同じ `rt/arm_sdk` プロトコルが g1_ctrl でも使える。
つまり **既存の `src/motion/arm_sdk_gesture.py` がそのまま動く**（脚は公式ポリシーが保持）。

```bash
PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
$PY src/motion/arm_sdk_gesture.py point_left --iface lo          # sim は lo
$PY src/motion/arm_sdk_gesture.py this_way_right --iface lo --amp 0.5
# 成立するかのスイープ
python src/mjlab_ctrl/tests/gesture_check.py --motions point_left --amps 1.0
```

> 動く範囲には制限がある（後述「上半身身振りの成立範囲」）。転倒したら
> `python src/mjlab_ctrl/mjlab_joystick.py reset` → `startup` で立て直せる。

### 2. FSM

`extern/unitree_rl_mjlab/deploy/robots/g1/config/config.yaml` の定義そのまま。

```
Passive ──[L2+up]──▶ FixStand ──[R2+A]──▶ Velocity ──[R1+A]──▶ Mimic_Dance1
   ▲                                                              │
   └────────────────────── [L2+B] ────────────────────────────────┘
```

CLI: `mjlab_joystick.py fixstand | velocity | mimic | passive`

### 3. Python から使う

```python
import sys; sys.path.insert(0, "src/mjlab_ctrl")
from joystick_link import MjlabJoystick
from mjlab_move import MjlabMover

mv = MjlabMover()
mv.wait_ready()
mv.startup()                    # Passive → FixStand → Velocity
mv.forward(1.5)                 # 閉ループ前進
mv.turn(-90)                    # 閉ループ旋回
mv.passive()                    # 脱力
```

---

## 仕組みのポイント

### ゲームパッド無しで公式 FSM を駆動する

公式 `g1_ctrl` は FSM 遷移も速度指令も **すべて `LowState.wireless_remote` (40 byte)** から
読む（`unitree_sdk2/dds_wrapper/common/unitree_joystick.hpp`）。実機のリモコンの代わりに
このバイト列を作って lowstate に載せれば、プログラムから完全に操作できる。

```
REMOTE_DATA_RX (40B): head[2] | btn(uint16) | lx(f32) | rx(f32) | ry(f32) | L2(f32) | ly(f32)
速度写像 (observations.h velocity_commands):  vx = ly,  vy = -lx,  wz = -rx
```

このレイアウトは思い込みで壊れやすいので、**公式ヘッダを g++ でビルドして
Python の生成結果を読み直すクロスチェック**をテストに入れてある
(`tests/verify_wireless_remote.cpp`)。

### 起立シーケンス（`--start-paused` + FixStand→Velocity→resume）

- 公式 `FixStand` は単純な関節 PD 保持でバランス制御を持たない。`scene_g1.xml` では
  公式 gains のまま **1 秒強で前に転ぶ**（本リポジトリで実測。物理単体でも再現する）。
  自立を担うのは `Velocity` 状態の RL ポリシー。
- `g1_ctrl` は接続＋ONNX ロードに数秒かかるので、その間物理を回すと
  起立指令が届く前に崩れてしまう。
- そこで `mjlab_sim.py` は既定で **物理を止めて待機**し、`startup()` が
  「FixStand → Velocity を入れてから resume」する。再開の瞬間から RL ポリシーが
  バランスを取るので、転倒する窓が無い。
- 併せて既定で `--init-stance`（公式 `deploy.yaml` の `default_joint_pos` で接地）
  で開始する。実機で「立たせた状態から始める」のと同じ条件。

### 実時間ペーシング

公式コントローラは **壁時計** で動く（FSM 1kHz / policy 50Hz）。sim が実時間より
速くても遅くてもロボットは壊れるため、`mjlab_sim.py` は

- 物理ループ 1 本に集約（公式ブリッジが立てる publisher スレッドは停止させ、
  publish は物理ループから間引いて呼ぶ。Python スレッドのままだと GIL 競合で
  0.3 倍速まで落ちる）
- `lowcmd` は DDS コールバックで参照を掴むだけにして、`ctrl` 反映は物理ループ側
- 一時停止から復帰したら実時間基準を張り直す（取り戻し暴走の防止）

としている。実測 1.0 倍速（余裕は約 14 倍）。

---

## テスト

```bash
bash scripts/core/test_mjlab.sh              # 全部（sim + ctrl を起動して通し検査）
bash scripts/core/test_mjlab.sh --unit-only  # 40byte レイアウト等の単体のみ
```

検査内容: ビルド成果物 / `wireless_remote` 単体＋C++ クロスチェック / 排他ガード /
DDS 接続 / 起立 / 前進（閉ループ誤差）/ 旋回（閉ループ誤差）/ FSM ログ。

実測（2026-07-26, scene_g1.xml, dt=0.005, lowstate 200Hz）:

| 項目 | 結果 |
|---|---|
| 起立後の base 高さ | 0.784 m (roll/pitch < 0.01 rad) |
| 前進 1.0 m 指令 | 実測 1.044 m（誤差 +4.4 cm） |
| 旋回 90° 指令 | 実測 88.0°（誤差 −2.0°） |
| 連続歩行 | vx=0.4 で 4.06 m / 12 s、姿勢維持 |
| 実時間倍率 | 1.00x |

### waypoint 移動の精度（gear-sonic との比較）

`mjlab_move.py route` で各 waypoint 到達時の GT 誤差を計測。

| 経路 | 位置誤差 平均/最大 | 朝向誤差 平均/最大 |
|---|---|---|
| 1m 四方の正方形 + 各点で朝向合わせ（4 点・4 旋回） | **4.7 cm / 5.1 cm** | **1.7° / 2.9°** |
| 2m 直進を含む 7m 経路（4 点・180° 転回込み） | **5.7 cm / 6.2 cm** | **2.7° / 2.8°** |

参考: gear-sonic の同種テストは **閉ループ 9.7〜9.8 cm / 3.1°**（開ループは 50 cm）。
公式スタックは **位置精度で約 2 倍良い**。理由は歩幅推算に頼らず、
歩容が安定していて GT 追尾がそのまま収束するため（gear-sonic は歩幅較正と
旋回時の横滑り補正が必要だった）。

速度は遅い: 1m 区間あたり 3.5〜4.9 s（区間頭の原地旋回込み）＝実効 0.20〜0.29 m/s、
直進のみなら vx=0.4 指令で実測 0.34 m/s。歩容は膝屈曲 0.3 rad 程度の
浅い姿勢で、gear-sonic (SONIC) の深い膝曲げ歩容とは見た目が明確に違う。

### 上半身身振り

プロトコルは **実機と同一**: `rt/arm_sdk` に `unitree_hg::LowCmd_` を流し、
`motor_cmd[29].q` が weight、CRC 必須。実機の公式運控 (FSM200) 相手に使っている
`src/motion/arm_sdk_gesture.py` が、そのまま `--iface lo` で sim にも通る。
対象関節も実機に合わせてある: **腰 yaw (12) + 腕 (15-28)**。
腰 roll/pitch (13,14) は本機では硬件ロックなので外部制御せずポリシーに残す。

素の上流構成だと **公式 velocity ポリシーは腕が既定姿勢から離れると壊れる**。
「腕は既定姿勢を保つ」前提で学習されているため、上半身を奪われた状態は
学習分布外になり、脚に極端な指令を出す（右肩を静的に 0.9 rad オフセットした
だけで脚のトルク指令が ctrlrange の **400%** に達して飽和 → 転倒）。
実機の公式運控は arm_sdk を前提にした全身制御なのでこの問題が起きない。

そこで `patches/mjlab/deploy/include/unitree_articulation.h` で
**override 中の上半身関節をポリシーの観測から隠す**（既定姿勢のまま見せる）。
脚・胴体・IMU の観測はそのまま。これで実機と同じ「腕を渡しても脚の平衡は崩れない」
状況になる。`MJLAB_ARM_SDK_MASK_OBS=0` で切れば上流そのままの脆い挙動を再現できる。

観測マスク **OFF**（＝上流そのまま）での耐性。右肩ピッチを静的にオフセットし、
脚 12 関節のトルク指令が ctrlrange の何 % に達するかを計測:

| 静的オフセット | 脚トルク指令の最大使用率 | 飽和した関節 | 結果 |
|---|---|---|---|
| 0.30 rad | 21% | なし | OK |
| 0.60 rad | 129% | 両足首 pitch | OK（ぎりぎり） |
| 0.90 rad | 400% | 股・膝・足首ほぼ全部 | **転倒** |
| 1.20 rad 以上 | 283〜467% | 同上 | **転倒** |

つまり「腕が重くて倒れる」のではなく、**ポリシーが分布外の観測に反応して
脚へ極端な位置指令を出し、モータのトルク上限を突き破っている**。
観測マスク ON ならこれが起きない。

実際の身振り（`data/motions`）での結果:

実際の身振り（`data/motions` から偏差の小さいものから大きいものまで 17 動作）を
**全振幅 (amp=1.0)** で再生した結果。判定は「転ばない」だけでなく
**「静止指示のまま勝手に歩き出さない」**（移動 ≤0.30 m）も条件に入れている:

| 条件 | 成立 | 転倒 | 流れる(暴走) |
|---|---|---|---|
| 観測マスク ON（既定） | **12/17** | 0 | 5（1.0〜3.3 m） |
| 観測マスク ON + 定点保持 | **16/17** | 1 (`banzai`) | 0 |

- **転倒はゼロになった**。マスク ON なら 17 動作すべてが姿勢を保つ。
- 残る失敗＝**流れる(暴走)**。原因は切り分け済みで、運動量ではなく
  「腕を前に出した姿勢そのもの」による定常的な誤認である:

  | 検証 | 結果 |
  |---|---|
  | 身振り無しで 8 秒静止 | ドリフト 2 cm（＝素の歩行制御は流れない） |
  | 右肩だけ 1.0 rad 前へ出して 15 秒保持 | ドリフト **0.7 cm**、足は一度も浮かない |
  | `point_forward` の最終姿勢を 15 秒保持 | 骨盤が **0.14 rad(8°) 前傾** → 3 秒後に歩き出し **0.24〜0.60 m/s** で前進 |
  | 再生速度 1.0 / 0.5 / 0.25 | ドリフト 1.09 / 2.70 / 4.84 m ＝ **時間に比例**（速度には依存しない） |
  | その間の速度指令 (`joy`) | 終始 **0.00**（＝指令系のバグではない） |
  | 腕の追従誤差 | 最大 0.29 rad の過渡のみ、定常では <0.1 rad（＝腕は指令どおり動いている） |

  機序: 腕を前に出す → 重心が 1〜2 cm 前へ → 足首ゲインが柔らかい（公式 deploy.yaml の
  `kp=28.5`、必要トルク 4.5 Nm ÷ 28.5 ≒ 0.16 rad）ので骨盤が 8° 前傾 →
  ポリシーは腕が見えない（マスク）ので前傾の理由を説明できず「転びかけ」と解釈して
  前へ歩き続ける。しかもこのポリシーの観測は
  `base_ang_vel / projected_gravity / velocity_commands / gait_phase / joint_pos_rel /
  joint_vel_rel / last_action` だけで **base の速度も位置も入っていない**ため、
  一度ずれても戻ってこない（速度追従であって位置保持ではない）。
  実機の公式運控は arm_sdk を織り込んだ全身制御＋状態推定を持つので、
  そもそも前傾せず、ずれても戻る。

  > 中間案として「腕を隠す代わりに既定姿勢±clamp に丸めて薄く見せる」も実装して
  > 試したが（`MJLAB_ARM_SDK_MASK_CLAMP`）、clamp=0.6/0.3 とも **転倒して悪化**した。
  > 中途半端に分布外の値を見せる方が完全に隠すより悪い。既定は完全マスクのまま。
  `mjlab_move.MjlabMover.hold_position()` を身振りと並行して回すと
  `at_ease` 2.0m→0.28m, `point_forward` 1.4m→0.06m, `halt` 1.1m→0.12m,
  `wave` 1.0m→0.03m まで抑えられる（`gesture_check.py --hold`）。
  唯一 `banzai`（両腕を頭上へ = 重心移動が最大）は保持の補正と競合して転ぶ。
- 歩行中の身振りも成立する（`point_left` / `this_way_right` は歩きながら OK）。

```bash
# 定点保持つきで確認
python src/mjlab_ctrl/tests/gesture_check.py --motions wave halt --amps 1.0 --hold
```

**結論**:
- 実機（公式運控 FSM200 + arm_sdk）で大半の上半身動作が成立するのと同様に、
  sim でも **観測マスク ON なら全振幅で 12/17、定点保持を足すと 16/17 が成立**する。
  マスク OFF（上流そのまま）だと大半が転倒するので、素の mjlab ポリシーを
  実機に載せる場合は上半身を渡さないか、再学習が必要。
- 公式 mjlab のポリシー自体を上半身外乱に強くしたいなら、`unitree_rl_mjlab` の
  train で腕姿勢をランダム化する / 上半身を action から外すのが筋。
- 実機の身振りは従来どおり公式運控 (FSM200) + `rt/arm_sdk`
  （[[project_official_resident_arch]] の構成）が本命で、本 sim はその**事前検証用**。
  プロトコルもツールも同一なので、sim で通った動作はそのまま実機で再生できる。

---

## ツアー（対話デモ）を公式スタックで走らせる

gear-sonic 版 (`src/tour/tour_perform.py`) と**同じ成果物**（`traj.npz` + `timeline.json`）を
出す公式版 `src/tour/tour_demo.py` があるので、そのあとの
`user_avatar.py`（部長=user model の随伴軌跡）と `multiview_render.py`（店舗シーン 2x2 多視点）は
**共通のものがそのまま使える**。

```bash
# 端末1/2: 公式スタック（--gt-zmq-port 5560 が必須。録画は b"gt"/b"xq" を購読する）
bash scripts/core/run_sim.sh --gt-zmq-port 5560
bash scripts/core/run_deploy.sh

# 端末3: ツアー実行 → user model 焼込 → 描画 まで一括
bash scripts/tour/run_tour_demo.sh /tmp/tour_demo_full
TOUR_NAV_ONLY=1 bash scripts/tour/run_tour_demo.sh /tmp/p   # 移動だけ(~60s)
TOUR_LIVE=1     bash scripts/tour/run_tour_demo.sh /tmp/p   # 店長返答を gpt-realtime で実時間生成
```

| 層 | gear-sonic 版 | 公式版 |
|---|---|---|
| 移動 | ZMQ 5556 pose stream + GridNavigator | 仮想リモコン + `mjlab_move`（GT 閉ループ waypoint） |
| 身振り | ZMQ 5556 に姿勢列 | `rt/arm_sdk`（実機と同一プロトコル） |
| 録画入力 | sim の `b"gt"`/`b"xq"` (5560) | 同一（`mjlab_sim.py --gt-zmq-port 5560`） |
| 描画 | `user_avatar.py` + `multiview_render.py` | **同じものを共用** |

実測（2026-07-27, 12 ターン・4 停止点）: waypoint 到達誤差 **平均 4.8cm / 最大 6.2cm**、
222 秒・9611 フレーム記録 → 1920x1080 の 2x2 多視点 MP4。

> 身振り再生中は `hold_position()` を並走させている（`TOUR_HOLD=0` で無効化）。
> 公式 velocity ポリシーは腕を外部に渡すと流れるため（前述）。実機の公式運控では不要。

---

## sim と実機はどこまで同じか（実測での突き合わせ）

「pose を送ったあと同じ動きになるのか / 歩き方は同じなのか」は主張ではなく計測で押さえる。
`fidelity_probe.py` は **実機と sim に同じコードで接続**し、同じ指標を JSON に落とす。

```bash
PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python

# sim (run_sim.sh + run_deploy.sh + startup 済み)
$PY src/mjlab_ctrl/fidelity_probe.py arm  --iface lo --motion wave --out /tmp/arm_sim.json
$PY src/mjlab_ctrl/fidelity_probe.py gait --iface lo --seconds 15  --out /tmp/gait_sim.json
$PY src/mjlab_ctrl/fidelity_probe.py hold --iface lo --motion point_forward --out /tmp/hold_sim.json

# 実機 (公式運控 FSM200 を起動し、吊るか周囲を空けてから)
$PY src/mjlab_ctrl/fidelity_probe.py arm  --iface enp132s0 --motion wave --out /tmp/arm_real.json
$PY src/mjlab_ctrl/fidelity_probe.py gait --iface enp132s0 --seconds 15 --out /tmp/gait_real.json   # 手柄で歩かせながら

# 差分
$PY src/mjlab_ctrl/fidelity_probe.py compare /tmp/arm_sim.json /tmp/arm_real.json
```

### sim 側の基準値（2026-07-27 実測）

**上半身 — `wave` を全振幅で再生（kp=60/kd=1.5）**

| 指標 | sim |
|---|---|
| 指令→実測 の**整定後**誤差（最大関節） | **0.021 rad = 1.2°** |
| 追従誤差 RMS（再生中ずっと） | 0.042 rad |
| 追従誤差 最大（最速部の過渡） | 0.241 rad（指令幅 2.15 rad の R肩P） |
| 指令に対する遅れ | 20 ms |

→ **「pose を送れば、その pose になる」ところは忠実**。プロトコル・ゲイン・
関節トルク上限が実機と同一なので、静定姿勢は一致するはず。実機との差が出るとすれば
**過渡（速い振りの最中）**で、減速機の摩擦・反射慣性が sim より大きい実機の方が
遅れが増える方向。上の `arm` プローブを実機で回して `max_err` と `lag_ms` を比べれば定量化できる。

**歩容 — vx=0.4 で 15 秒**

| 指標 | sim (mjlab velocity ポリシー) |
|---|---|
| 歩行周期 | 0.60 s（左右とも。deploy.yaml の `gait_phase period=0.6` そのまま） |
| 膝 平均 / 可動幅 | 0.50 rad / 0.64〜0.82 rad |
| 股 pitch 可動幅 | 0.33〜0.37 rad |
| 足首 pitch 可動幅 | 0.22〜0.29 rad |
| 骨盤 roll / pitch 振幅 | 0.057 / 0.051 rad |

→ **歩き方は実機と同じにはならない**。sim の脚は unitree_rl_mjlab の velocity ポリシー、
実機の脚は Unitree の公式運控（FSM200・ロボット内蔵のクローズドなファームウェア）で、
**別のコントローラだから**。公式運控は sim では動かせない（後述）。
上表を実機の `gait` プローブと突き合わせれば、歩幅・周期・膝の深さの差が数字で出る。

### 公式の他の選択肢を調べた結果

| リポジトリ | 中身 | 実機の公式運控の代わりになるか |
|---|---|---|
| `unitree_rl_mjlab` | MuJoCo ベース RL（本スタック） | ✗ RL ポリシー。学習済み velocity/mimic 同梱 |
| `unitree_rl_lab` | IsaacLab ベース RL（Go2/H1/G1-29dof） | ✗ 同じ種類。学習済みチェックポイントの配布も無い |
| `unitree_sim_isaaclab` | IsaacLab のデータ収集/検証環境（把持中心） | ✗ 歩行制御が主目的ではない |
| `unitree_mujoco` | MuJoCo↔DDS ブリッジ（本スタックで使用） | ― シムであってコントローラではない |

**結論: 実機の公式運控をシムで動かせる公式手段は存在しない**（ロボット内のファームウェア）。
どのシムを選んでも脚は「RL ポリシーによる代役」になる。したがって本 sim の使い分けは:

- **そのまま信じてよい**: 上半身の pose 再生、身振りの中身、ナビの幾何（waypoint 精度）、
  対話・ツアーのシナリオ結線、DDS プロトコル一式
- **実機で確認が要る**: 歩容そのもの（歩幅・周期・見た目）、
  身振り中の重心補償と定位置保持（実機の公式運控は補償するが mjlab ポリシーはしない）

---

## 既知の制限

- **Mimic (dance) ポリシーは自立しない**: FSM 遷移 (`R1+A`) は
  `Change state from Velocity to Mimic_Dance1_subject2` まで正しく入るが、
  投入 0.4 秒で関節指令が発散し、最終的に MuJoCo が
  `NaN, Inf or huge value in CTRL` を報告する（= ポリシー出力自体が非有限になる）。
  歩行 (`Velocity`) は問題なし。参照モーション先頭の姿勢
  （肩ロール +1.71 rad など）が既定姿勢と大きく違うことが疑わしいが、
  上流ポリシー／参照データ側の挙動なので本レイヤでは追っていない。
  自動テストの合否条件には含めていない。
- **C++ GUI シム (`MJLAB_SIM_BACKEND=cpp`) は実ゲームパッド必須**:
  `simulate/config.yaml` が `use_joystick: 1` で、`/dev/input/js0` が無いと
  公式実装が `exit(1)` する（extern は無改造のまま維持）。
  ゲームパッド無しの操作は Python バックエンド（既定）を使う。
- **`jstest` はビルドしない**: `simulate/CMakeLists.txt` の `jstest` は現行
  `unitree_sdk2` の `xKeySwitchUnion` 定義と不整合でコンパイルできない（上流の
  既知不整合）。シムには不要なので `make unitree_mujoco` のみ実行している。
- **実機での外部速度指令**: 実機では `lowstate` はロボット本体が発行するため、
  仮想リモコンを載せられない（`run_deploy.sh --network <iface> --real` で
  実機の物理リモコンで操作する形になる）。実機をプログラムから動かすには
  `deploy/include/isaaclab/.../observations.h` の `keyboard_velocity_commands` の
  ような外部入力 observation を足す必要がある（`patches/` 経由で追加する想定）。

---

## 参考

- 公式 README: `extern/unitree_rl_mjlab/README.md` / `README_zh.md`
- FSM / gains: `extern/unitree_rl_mjlab/deploy/robots/g1/config/config.yaml`
- ポリシー I/O: `extern/unitree_rl_mjlab/deploy/robots/g1/config/policy/*/params/deploy.yaml`
- DDS ブリッジ: `extern/unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py`
