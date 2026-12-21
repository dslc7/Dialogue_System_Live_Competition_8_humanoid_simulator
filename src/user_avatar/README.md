# user_avatar — 被案内者(user model)追従サブシステム

案内ツアーで robot に付いて歩く **被案内者(guest / user model)** を駆動する、
**完全に独立したサブシステム**。robot 本体・deploy・**dialogue system とはコードを一切共有しない**
別プロセスであり、単独で起動する。

## なぜ分離しているか
- `user_avatar.py` の import は 標準ライブラリ + numpy(live 時のみ zmq)だけ。
  `src/dialogue_system` など robot 側モジュールを **import しない**。
- renderer / tour 側も `user_avatar` を import しない。
- robot 側との接点は **データのみ**(下記)。よって別マシン・別 venv でも動く。

## 2つのモード
| モード | 入力 | 出力 | 用途 |
|---|---|---|---|
| file(既定) | robot の `traj.npz`(base 軌跡) | `<perf_dir>/guest.npz` | demo 動画の描画用(離線) |
| live | robot GT を ZMQ 購読(`tcp://…:5560`, `b"gt"` 7f) | 追従 pose を publish(`tcp://…:5563`, `b"usr"` 4f: x,y,yaw,phase) | 実時間で sim の user 人形を動かす用 |

## 起動(dialogue system とは無関係に単独で)
```bash
# file モード: robot 軌跡から追従軌跡を生成
./run.sh /tmp/tour_isaac_closed_perf          #  → /tmp/tour_isaac_closed_perf/guest.npz

# live モード: robot の GT を購読して追従 pose を配信
./run.sh --live --gt tcp://127.0.0.1:5560 --pub tcp://127.0.0.1:5563
```

## 追従ロジック(単純・差し替え可能)
- robot が歩いた経路を **弧長 1.2m 遅れ**でたどる(= 常に robot の 1.2m 後方。robot が停まれば
  その 1.2m 手前で停止)。
- robot に **0.95m 以内へは寄らない**(その場ジェスチャで詰めない)。
- 歩相は自分の移動距離から算出(STRIDE 0.62m)。renderer が脚を振るので **足の打滑なし**、
  停止時は脚が伸びて立ち姿。
- 「ただ robot に追従」が既定。LLM 制御を足す場合は `compute_follow()` の前後に一段挟むだけ。

## データ契約
- `guest.npz`: `t, x, y, yaw, phase, amp`(各 N 要素)+ `lag, stride`。
- 描画モデル: `guest_human.xml` **v2 = 写実寄りの人型**(身長~1.75m のスーツ姿ビジネスマン。
  エリプソイド体型+髪/顔/耳/シャツ/ネクタイ、肩+肘・股+膝の 8 hinge)。renderer(src/tour/
  multiview_render.py)が歩相で駆動: 脚振り+膝曲げ+腕振り+肘曲げ+上下動+前傾。
  旧 v1(カプセル簡易体)は `guest_human_v1.xml` に保存。
  renderer は scene に `MjSpec.attach` で挂け、元の静的 user は隠す。


## 参加者向け操作 API (`api.py`)

robot 側プログラムのテストで、**部長をスクリプトから動かす**ための API。

```python
import sys; sys.path.insert(0, "src")
from user_avatar.api import UserModel

u = UserModel.attach()          # 動作中の sim (run_sim.sh) へ接続
u.move_to(3.0, 1.0)             # 指定 world 座標へ歩かせる (什器・robot は貫通しない)
u.look_at(rx, ry)               # その方向を見る (robot の位置を渡すのが通例)
u.gesture("open")               # 所作: wave/open/think/agree (キー 1-4 と同じ)
```

`move_to` に**経路計画は無い** (目標へ直線に寄り、塞がれた軸を捨てて滑るだけ)。
什器の真裏を指定すると手前で止まる。到着通知も無い。

`pose()` は**競技では使えない** (`RuntimeError`)。主催者環境でのみ
`DSLC8_ORGANIZER=1` を立てると使える。

手動操作 (viewer のキー/手柄) と併用可能。回帰テストでは
「部長を所定の位置へ move_to → robot プログラムの応答を検証」の形で使う。
