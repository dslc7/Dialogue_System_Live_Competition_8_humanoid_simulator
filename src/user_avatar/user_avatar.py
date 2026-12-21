#!/usr/bin/env python3
"""user_avatar.py — 案内される「user」モデル(被案内者)を robot に追従させる **独立プロセス**。

robot の軌跡から user の追従軌跡を生成する。方式:robot が歩いた経路を**弧長 LAG(=1.2m)遅れ**で
たどる(=常に robot の 1.2m 後方)。robot が停止すれば user もその 1.2m 手前で停止。歩相(phase)は
user 自身の移動距離から算出するので、renderer 側で脚を STRIDE ごとに振れば足が接地して打滑しない。

2モード:
  file (既定):  user_avatar.py <perf_dir>              → <perf_dir>/guest.npz を書く(demo動画用)
  live       :  user_avatar.py --live [--gt tcp://127.0.0.1:5560]
                robot の GT(5560, b"gt" 7f xyz+quat) を購読し、追従pose(x,y,yaw,phase,moving)を
                b"usr" で publish。将来 sim の user(mocap)body を実時間で動かす用。

いずれのモードも共通の follow ロジック(compute_follow / FollowState)を使う。LLM 制御を足す場合も
この pose 生成の前段/後段に差し込むだけでよい(既定は「ただ robot に追従」)。
"""
import os, sys, argparse, math
import numpy as np

LAG_DEFAULT    = 1.2     # robot の後方 何m を保つか(弧長)
MIN_GAP        = 0.95    # robot との最小ユークリッド距離(寄りすぎ防止)
STRIDE_DEFAULT = 0.62    # 1歩あたり前進距離(歩相の基準)
MOVE_EPS       = 0.06    # これ以上の速度で「歩行中」
KEY_STEP       = 0.16    # m robot 経路のキーポイント間隔 = **ジッタゲート**(0.12→0.16: 深いお辞儀の
                         # 骨盤並進~0.13-0.15m も弾く。歩行は1歩0.33mなので追従性は不変)。
                         # ジェスチャ中の骨盤の揺れ(±5cm)は弧長に一切加算されない →
                         # robot が停まれば user も完全に静止(旧: 生cumsumが揺れを積算し
                         # user が robot まで這い寄り→MIN_GAP径向押しの方向が雑音で回転
                         # →「robot の周りを回る/ふらふら」の根因)。
# 店内可動域(境界線の内側)にクランプ (部屋 x∈[-0.5,9.5], y∈[-2,3], 壁なし)
X_MIN, X_MAX = -0.32, 9.32
Y_MIN, Y_MAX = -1.82, 2.82
# 訪問者の初期位置 = 原シーンの静的 user モデル(world 1.5,0)。robot の +x 前方
# DOOR_AHEAD に立ち正対 → 案内が進むと後方随伴へ移行。
DOOR_AHEAD = 1.5     # m robot spawn からドア(原モデル)までの前方距離
MOVE_R     = 0.70    # m robot が spawn からこの距離を超えたら「案内開始」= 以後は進行方向の後方に随伴
                     # (挨拶中の微動/その場旋回 ~0.25m では発火しない → ドアで確実に静止)
# ★ 進行方向の更新は「速度」ではなく「正味変位」で駆動する。
#   旧実装は robot 速度が HEAD_EPS(0.20 m/s) を超えた瞬間だけ EMA(a=0.04) で更新していたが、
#   公式 mjlab スタックの歩行は中央値 0.128 m/s しかなく、ゲートが真になるのは全体の 12% だけ。
#   EMA が収束せず **初期値のまま**残る → 初期値 (-1,0)=西 なので目標「robot の後方 D」が
#   robot の **東 1.2m** に置かれ、東の壁/仕切りの中を指し続けていた(実測 168s 停滞の主因)。
#   正味変位基準なら歩速に依存しないので live(20Hz) と offline(50Hz+) で同一結果になる。
HEAD_STEP  = 0.30    # m robot がこの正味変位を進むごとに進行方向を更新

# ── 店内の固定障害物(什器)の world 平面フットプリント ──────────────────────────────
# store_layout.xml の geom 実測値。壁は実在しないため載せない(可動域は X/Y_MIN/MAX)。
GUEST_R = 0.30       # m guest 体半幅(肩幅)= めり込み防止の膨張半径
_RECTS = [  # (x0, x1, y0, y1)  box フットプリント
    ( 0.00, 7.50, 2.50, 3.40),   # shelf_back (後方0.4mは境界線外)
    ( 7.50, 8.40, -0.50, 2.50),  # shelf_far
    (-0.50, 1.50, -2.00, -0.50), # genkan (robot 立入不可)
    ( 4.80, 5.20, -0.20, 0.20),  # round_table 外接矩形 (mjlab_move は _RECTS のみ参照)
]
_CYLS: list[tuple[float, float, float]] = [   # (cx, cy, r) 円形の立入禁止域
    # 丸テーブル。**床に赤い円で描いてある半径 0.70m がそのまま禁止域**。
    # 天板 (半径 0.20) の外接矩形だけだと robot が赤い円の内側 0.65m まで
    # 入れてしまい、見た目と挙動が食い違っていた (2026-08-25 実測)。
    (5.00, 0.00, 0.70),
]


def _in_rect(gx, gy, x0, x1, y0, y1, R):
    return (x0 - R) < gx < (x1 + R) and (y0 - R) < gy < (y1 + R)


def _is_solid(gx, gy, R):
    for x0, x1, y0, y1 in _RECTS:
        if _in_rect(gx, gy, x0, x1, y0, y1, R):
            return True
    for cx, cy, r in _CYLS:
        if math.hypot(gx - cx, gy - cy) < r + R:
            return True
    return False


def _gaze_clear(gx, gy, ang, dist=0.55, R=0.10):
    """(gx,gy) から向き ang の視線 dist 先までが壁/什器/店境界に刺さらないか。

    guest が「壁に顔を向けて立つ」絵を避けるための判定 (Follower.step 参照)。"""
    for f in (0.35, 0.7, 1.0):
        px = gx + math.cos(ang) * dist * f
        py = gy + math.sin(ang) * dist * f
        if not (X_MIN - 0.05 <= px <= X_MAX + 0.05 and Y_MIN - 0.05 <= py <= Y_MAX + 0.05):
            return False
        if _is_solid(px, py, R):
            return False
    return True


def avoid_obstacles(gx, gy, R=GUEST_R):
    """(gx,gy) を店内障害物(壁+棚+カウンタ+椅子, R 膨張)の**外へ押し出す**。各矩形について
    4辺への脱出候補のうち「店内(境界内)かつ他障害物に入らない」最小移動を選ぶ(=壁側でなく
    通路側へ正しく逃がす)。数回反復で近接する障害物間も収束。→ めり込みを根絶。"""
    for _ in range(5):
        moved = False
        for x0, x1, y0, y1 in _RECTS:
            if not _in_rect(gx, gy, x0, x1, y0, y1, R):
                continue
            cands = [(x0 - R - 1e-3, gy), (x1 + R + 1e-3, gy), (gx, y0 - R - 1e-3), (gx, y1 + R + 1e-3)]
            best = None; bestcost = 1e18
            for nx, ny in cands:
                if not (X_MIN <= nx <= X_MAX and Y_MIN <= ny <= Y_MAX):
                    continue
                cost = math.hypot(nx - gx, ny - gy) + (100.0 if _is_solid(nx, ny, R) else 0.0) \
                    + 1e-3 * math.hypot(nx - 0.0, ny - 4.0)         # 同点は店中心寄りを優先
                if cost < bestcost:
                    bestcost, best = cost, (nx, ny)
            if best is None:                                        # 全候補が枠外 → 最近辺へ(backstop)
                best = min([(x0 - R - 1e-3, gy), (x1 + R + 1e-3, gy), (gx, y0 - R - 1e-3), (gx, y1 + R + 1e-3)],
                           key=lambda c: math.hypot(c[0] - gx, c[1] - gy))
            gx, gy = best; moved = True
        for cx, cy, r in _CYLS:
            dd = math.hypot(gx - cx, gy - cy)
            if dd < r + R:
                if dd < 1e-6:
                    gx, gy = cx + (r + R), cy
                else:
                    gx = cx + (gx - cx) / dd * (r + R + 1e-3); gy = cy + (gy - cy) / dd * (r + R + 1e-3)
                moved = True
        if not moved:
            break
    return min(max(gx, X_MIN), X_MAX), min(max(gy, Y_MIN), Y_MAX)


def wrap_pi_f(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _quat_yaw(q):
    """wxyz → yaw(rad)。"""
    w, x, y, z = q
    return math.atan2(2.0*(w*z + x*y), 1.0 - 2.0*(y*y + z*z))


def _smooth(a, k=9):
    """移動平均(端は保持)。"""
    if k <= 1 or len(a) < k:
        return a.copy()
    ker = np.ones(k)/k
    pad = k//2
    ap = np.concatenate([np.full(pad, a[0]), a, np.full(pad, a[-1])])
    return np.convolve(ap, ker, mode="same")[pad:pad+len(a)]


class Follower:
    """**堅牢な随伴フォロワ** — 競技のテスト台として、被案内者(部長)が robot に確実に
    ①一定距離で付いて行き ②常に robot の方を向く ように振る舞う制御器。
    旧方式(robot 経路の弧長遅れ)は経路が曲がると Euclidean 距離が離れ(実測 Isaac で最大3.2m)、
    歩行中は進行方向を向いて robot を向かない → 「離れて/向いてない、robot の性能を測りにくい」。
    本器: 目標 = robot から距離 D、guest の現在側(=後方)。guest を速度上限 vmax で目標へ寄せる
    → robot がどこへ動いても常に **距離 D 後方に追従(gap 有界)**。yaw は**常に robot を向く**。
    online(step 毎)/offline(経路一括)両方で同一挙動。"""
    # ── 自律 agent 化 (2026-08-17) ────────────────────────────────────────
    # 旧: 毎帧「robot 後方 D 点」へサーボ = guest 速度が robot 位置の直接関数。
    #     robot が少し動くと guest も同時に滑り、旋回すると横に流れる(利用者指摘:
    #     「robot の位置基準でリアルタイムに動いて不自然。独立・解耦にせよ」)。
    # 新: robot 位置は**知覚**するだけ。行動は状態機で自己決定する:
    #     wait(立って robot を見る) → 離れが GO_TRIG を REACT_S 続けたら
    #     turn(歩く方向へ体を回す) → walk(自分の速度計画で歩く。目標は出発時に確定、
    #     robot がさらに REPLAN_R 動いた時だけ更新) → face(到着後 robot へ向き直る) → wait。
    GO_TRIG   = 0.9      # m  D+これ以上離れたら出発を検討
    REACT_S   = 0.35     # s  人間の反応遅れ(即座に出発しない)
    REPLAN_R  = 1.2      # m  歩行中、robot が目標の基準からこれ以上動いたら目標を引き直す
    ACC       = 1.6      # m/s^2 歩き出し加速
    DEC       = 1.2      # m/s^2 到着減速(√2·DEC·d の速度上限)
    ALIGN_GO  = math.radians(25.0)   # turn→walk へ移る向き整合
    ALIGN_OK  = math.radians(10.0)   # face→wait へ移る向き整合

    def __init__(self, D=LAG_DEFAULT, vmax=1.05, min_gap=0.85, stride=STRIDE_DEFAULT):
        # vmax 1.05: 人間の屋内歩行速度。robot(実効~0.6)より速いので離されても追いつける。
        self.D = D; self.vmax = vmax; self.min_gap = min_gap; self.stride = stride
        self.gx = None; self.gy = None; self.gdist = 0.0; self.sp = 0.0
        self.rx0 = None; self.ry0 = None; self.moving = False
        self.prx = None; self.pry = None; self.hx = 0.0; self.hy = 1.0    # robot 進行方向(既定=北)
        self.ax = None; self.ay = None                                    # 進行方向を測る基準点
        self.gyaw = None                                                  # 現在の向き(slew 状態)
        self.state = "wait"; self.gvel = 0.0; self.trig = 0.0
        self.goal = None; self.goal_base = None                           # 目標と、その計画時の robot 位置
        self._rv = 0.0; self._still = 0.0                                 # robot 速度推定 / 静止継続時間

    def start(self, rx, ry, ryaw=0.0):
        # 訪問者は**原シーンの静的 user モデルと同じ位置 = 入口(東の開口, world≈(1.5,0))**で始まる。
        # robot(spawn≈原点)の +x 前方 DOOR_AHEAD に立ち、robot に正対して挨拶を受ける。robot が北へ
        # 案内を始める(spawn から MOVE_R 超)と、以後は robot の**進行方向の後方**に随伴する。
        # ※ spawn 直後の未整定 quat には依存しない(ryaw は使わない=前は南へ誤配置していた)。
        self.rx0 = rx; self.ry0 = ry
        self.gx = rx + DOOR_AHEAD; self.gy = ry             # world 東=ドア(原モデルと同一)
        self.prx = rx; self.pry = ry; self.moving = False
        self.hx = 0.0; self.hy = 1.0
        self.ax = rx; self.ay = ry

    def _plan_goal(self, rx, ry):
        """robot の現在位置から自分の行き先(robot 後方 D)を**一度だけ**決める。"""
        tx = rx - self.D * self.hx; ty = ry - self.D * self.hy
        tx, ty = avoid_obstacles(min(max(tx, X_MIN), X_MAX),
                                 min(max(ty, Y_MIN), Y_MAX))
        # robot に近すぎる目標は引き離す(到着時に min_gap で押される絵を避ける)
        dxr = tx - rx; dyr = ty - ry; dr = math.hypot(dxr, dyr)
        if dr < self.min_gap:
            if dr < 1e-6:
                dxr, dyr, dr = -self.hx, -self.hy, 1.0
            tx = rx + dxr / dr * self.min_gap; ty = ry + dyr / dr * self.min_gap
        self.goal = (tx, ty); self.goal_base = (rx, ry)

    def _agent_step(self, rx, ry, dt):
        """状態機: 知覚(robot 位置)→自己決定。歩行速度は自分の加減速計画で決まり、
        robot の毎帧の位置には**直結しない**(解耦)。"""
        if self.state == "wait":
            self.gvel = 0.0
            d = math.hypot(rx - self.gx, ry - self.gy)
            # 出発条件: ①大きく離された ②robot が立ち止まって一息(0.8s)、かつ自分が
            #   まだ定位置(D+0.55)より遠い → 歩み寄る(人間の「追いついて横に立つ」)。
            if d > self.D + self.GO_TRIG or (self._still > 0.8 and d > self.D + 0.55):
                self.trig += dt                      # 反応遅れ: しばらく見てから動く
            else:
                self.trig = 0.0
            if self.trig >= self.REACT_S:
                self.trig = 0.0
                self._plan_goal(rx, ry)
                self.state = "turn"
        elif self.state == "turn":
            want = math.atan2(self.goal[1] - self.gy, self.goal[0] - self.gx)
            if self.gyaw is None or abs(wrap_pi_f(want - self.gyaw)) <= self.ALIGN_GO:
                self.state = "walk"                  # 体が向いてから歩き出す
        elif self.state == "walk":
            # robot がさらに大きく動いた時だけ目標を引き直す(人間の軌道修正)
            if self.goal_base is not None and \
               math.hypot(rx - self.goal_base[0], ry - self.goal_base[1]) > self.REPLAN_R:
                self._plan_goal(rx, ry)
            ex = self.goal[0] - self.gx; ey = self.goal[1] - self.gy
            ed = math.hypot(ex, ey)
            if ed < 0.10:
                self.gvel = 0.0; self.state = "face"
            else:
                # 自分の速度計画: 加速上限 + 到着減速 (√(2·DEC·残距離))
                self.gvel = min(self.vmax, self.gvel + self.ACC * dt,
                                math.sqrt(2.0 * self.DEC * ed))
                stepd = min(ed, self.gvel * dt)
                self.gx += ex / ed * stepd; self.gy += ey / ed * stepd
        elif self.state == "face":
            want = math.atan2(ry - self.gy, rx - self.gx)
            if self.gyaw is None or abs(wrap_pi_f(want - self.gyaw)) <= self.ALIGN_OK:
                self.state = "wait"; self.trig = 0.0

    def step(self, rx, ry, dt):
        """robot 位置(rx,ry)と dt から guest pose を更新。→ (gx,gy,gyaw,amp,phase)。
        挨拶中(robot が spawn 付近): ドアで静止。案内開始後: robot の進行方向の**後方 D** に随伴。"""
        dt = max(float(dt), 1e-3)
        if self.gx is None:
            self.start(rx, ry)
        # robot 速度の知覚(平滑)。静止継続時間は「案内が一区切りついた」の判断に使う。
        self._rv = 0.7 * self._rv + 0.3 * (math.hypot(rx - self.prx, ry - self.pry) / dt
                                           if self.prx is not None else 0.0)
        self._still = self._still + dt if self._rv < 0.08 else 0.0
        # 進行方向: アンカーから HEAD_STEP 以上離れたら、その変位の向きへ更新してアンカーを打ち直す。
        # 「その場旋回では動かない」という旧実装の狙いはそのまま(旋回では変位が出ないため)。
        if self.ax is None:
            self.ax, self.ay = rx, ry
        adx = rx - self.ax; ady = ry - self.ay
        ad = math.hypot(adx, ady)
        if ad >= HEAD_STEP:
            a = 0.5                                   # 2回で概ね追従(歩速に依らない)
            self.hx = (1 - a) * self.hx + a * (adx / ad)
            self.hy = (1 - a) * self.hy + a * (ady / ad)
            hn = math.hypot(self.hx, self.hy)
            if hn > 1e-6:
                self.hx /= hn; self.hy /= hn
            self.ax, self.ay = rx, ry
        self.prx, self.pry = rx, ry
        # 案内開始検知(robot が spawn から MOVE_R 以上離れた)→ 以後は後方随伴(ドア静止を解除)。
        # 発火時の heading は既に確定した歩行方向(北)なので target=後方が一意に決まり移行が乱れない。
        if not self.moving and self.rx0 is not None and math.hypot(rx - self.rx0, ry - self.ry0) > MOVE_R:
            self.moving = True
        _px0, _py0 = self.gx, self.gy                       # 実際の移動量を測る基準
        if not self.moving:
            pass                                            # 挨拶中: ドアで静止(脚直立=amp0)
        else:
            self._agent_step(rx, ry, dt)                    # ★ 自律 agent: 知覚→自己決定
        # 最小間合(robot が自分へ歩いて来た時だけ人間らしく半歩引く)
        ndx = self.gx - rx; ndy = self.gy - ry; nd = math.hypot(ndx, ndy)
        if 1e-6 < nd < self.min_gap:
            self.gx = rx + ndx / nd * self.min_gap; self.gy = ry + ndy / nd * self.min_gap
        self.gx = min(max(self.gx, X_MIN), X_MAX); self.gy = min(max(self.gy, Y_MIN), Y_MAX)
        self.gx, self.gy = avoid_obstacles(self.gx, self.gy)   # 壁/棚/カウンタ/椅子にめり込まない
        # ★ 歩調・歩幅は「動こうとした量」ではなく **実際に動いた量** で決める。
        #   前者だと壁に阻まれている間も脚が全歩幅で動き、その場で歩き続ける絵になる。
        mv = math.hypot(self.gx - _px0, self.gy - _py0)
        self.gdist += mv
        self.sp = 0.7 * self.sp + 0.3 * (mv / dt)
        amp = min(max((self.sp - 0.05) / 0.30, 0.0), 1.0)
        # ── 向き: robot 方向を基本にしつつ、人間らしく回す ─────────────
        #  歩行系状態(turn/walk)では **進行方向** を向く(人間は歩く方へ体を向ける)。
        #  1) 壁に顔を向けない: 視線 0.55m 先が壁/什器なら、robot 方向から左右に
        #     振って最初に開けた向きを採る (玄関の壁を見つめて立つ絵の根絶)。
        #  2) 旋回は slew: 最大 140°/s + 死区 6° (毎帧スナップすると旋回が瞬間移動に
        #     見える、の対策)。歩行中は進行方向へ、停止中は robot 方向へ。
        if self.state in ("turn", "walk") and self.goal is not None:
            want = math.atan2(self.goal[1] - self.gy, self.goal[0] - self.gx)  # 進行方向
        else:
            want = math.atan2(ry - self.gy, rx - self.gx)  # 停止中は robot を向く
        if self.state not in ("turn", "walk") and not _gaze_clear(self.gx, self.gy, want):
            for off in (0.4, -0.4, 0.8, -0.8, 1.2, -1.2, 1.6, -1.6):
                if _gaze_clear(self.gx, self.gy, want + off):
                    want = want + off
                    break
        if self.gyaw is None:
            self.gyaw = want
        err = (want - self.gyaw + math.pi) % (2 * math.pi) - math.pi
        if abs(err) > math.radians(6.0):
            self.gyaw += math.copysign(min(abs(err), math.radians(140.0) * dt), err)
            self.gyaw = (self.gyaw + math.pi) % (2 * math.pi) - math.pi
        gyaw = self.gyaw
        phase = 2.0 * math.pi * self.gdist / max(self.stride, 1e-3)
        return self.gx, self.gy, gyaw, amp, phase


def compute_follow(t, rx, ry, ryaw, lag=LAG_DEFAULT, stride=STRIDE_DEFAULT):
    """robot 軌跡(t, x, y, yaw)→ user 追従軌跡。**堅牢な随伴フォロワ**(Follower)を robot 経路上で
    シミュレートして生成(距離 D 後方に常時追従・常に robot を向く・gap 有界)。旧弧長遅れ方式は
    経路が曲がると離れ、歩行中 robot を向かなかったため置換。"""
    t = np.asarray(t, float); rx = np.asarray(rx, float); ry = np.asarray(ry, float)
    ryaw = np.asarray(ryaw, float); n = len(t)
    if n == 0:
        return dict(t=t, x=t, y=t, yaw=t, phase=t, amp=t, lag=float(lag), stride=float(stride))
    dtm = float(np.median(np.diff(t))) if n > 1 else 0.02
    f = Follower(D=lag, stride=stride)
    f.start(float(rx[0]), float(ry[0]), float(ryaw[0]))
    gx = np.zeros(n); gy = np.zeros(n); gyaw = np.zeros(n)
    for i in range(n):
        dt = (t[i] - t[i-1]) if i > 0 else dtm
        gx[i], gy[i], gyaw[i], _, _ = f.step(float(rx[i]), float(ry[i]), dt)
    # ── 一様 50Hz 格子へリサンプル + 平滑(不規則 dt/時刻ギャップに強く、描画25fps が滑らか)──
    HZ = 50.0
    ts = np.arange(float(t[0]), float(t[-1]), 1.0 / HZ) if t[-1] > t[0] else t
    gx = np.interp(ts, t, gx); gy = np.interp(ts, t, gy)
    def W(sec): return max(3, int(round(sec * HZ))) | 1
    gx = _smooth(gx, W(0.35)); gy = _smooth(gy, W(0.35))
    # ── 最終保証: 平滑で障害物へ僅かに戻り得るので、全フレームを障害物(壁+棚+カウンタ+椅子)の外へ
    #    押し出す(めり込み根絶)。押し出し後の位置から robot を向き直す。──
    rxs = np.interp(ts, t, rx); rys = np.interp(ts, t, ry)
    for i in range(len(ts)):
        gx[i], gy[i] = avoid_obstacles(float(gx[i]), float(gy[i]))
    gyaw = _smooth(np.unwrap(np.arctan2(rys - gy, rxs - gx)), W(0.35))   # 常に robot を向く(押出後)
    # ── 脚の駆動(phase/amp)は**強く平滑した速度**から算出。歩調 = 平滑速度で進めるので位置ジッタ/
    #    時刻ギャップに一切依存せず脚が跳ねない。立位(死帯以下)は amp0 かつ phase 凍結=脚が直立で閃かない。
    sp = _smooth(np.hypot(np.gradient(gx) * HZ, np.gradient(gy) * HZ), W(0.55))
    amp = _smooth(np.clip((sp - 0.12) / 0.28, 0.0, 1.0), W(0.45))   # 死帯 0.12m/s: 立位=amp0(脚直立)
    gate = (amp > 0.08).astype(float)
    dphase = (2.0 * math.pi / max(stride, 1e-3)) * sp * (1.0 / HZ) * gate
    phase = np.cumsum(dphase)                                       # 平滑速度で歩調前進 → 連続・跳ねない
    return dict(t=ts, x=gx, y=gy, yaw=gyaw, phase=phase, amp=amp, lag=float(lag), stride=float(stride))


def _compute_follow_OLD(t, rx, ry, ryaw, lag=LAG_DEFAULT, stride=STRIDE_DEFAULT):
    """(旧・弧長遅れ方式; 参考保存)robot 軌跡(t, x, y, yaw)→ user 追従軌跡。
    返り値 dict: t, x, y, yaw, phase, amp(0..1 歩行度合い)。
    2026-07-13 v2: (1) 経路を KEY_STEP キーポイント化(ジッタゲート)= ジェスチャ揺れを弧長に
    積算しない → robot 停止中は user 完全静止。(2) 平滑窓を**秒指定**(30Hz MuJoCo と 200Hz Isaac
    で同じ挙動)。(3) MIN_GAP は「前位置保持」(旧: 径向押し=方向が雑音で回転し周回の原因)。
    (4) 方位はしっかり歩いている時のみ更新、停止中は完全ホールド。"""
    t = np.asarray(t, float); rx = np.asarray(rx, float); ry = np.asarray(ry, float)
    n = len(t)
    dtm = float(np.median(np.diff(t))) if n > 1 else 0.02
    def W(sec):                          # 秒 → 奇数サンプル窓
        k = max(3, int(round(sec / max(dtm, 1e-4))))
        return k | 1

    def _keypoints(i0, mode="net4"):
        """frame i0 以降の robot 経路をキーポイント化(ジッタゲート)。
        返り: kx,ky,ks(キーポイント), s_f(各frameの確定弧長), wlk(歩行中判定)。
        wlk は用途別に2種:
          mode="arc2":  直近2sの確定弧長>0.35m — pass1 の**歩き出し検出**用(低遅延。
                        浄位移確認は呼び出し側で行うので誤検出は弾かれる)
          mode="net4":  直近4sの浄位移>0.85m — **弧長推進の門**用。実測: ジェスチャ
                        (bow_45等)は2s浄位移0.64mまで達し2s窓では歩行(中央値0.79)と分離不能、
                        4s尺度なら お辞儀=出て戻る≤0.6m / 歩行≥1.2m で分離できる。"""
        kx = [float(rx[i0])]; ky = [float(ry[i0])]; ks = [0.0]
        s_f = np.zeros(n)
        for i in range(i0, n):
            d = math.hypot(rx[i] - kx[-1], ry[i] - ky[-1])
            if d > KEY_STEP:
                ks.append(ks[-1] + d); kx.append(float(rx[i])); ky.append(float(ry[i]))
            s_f[i] = ks[-1]
        wlk = np.zeros(n, bool)
        j = 0
        for i in range(n):
            if mode == "arc2":
                while t[i] - t[j] > 2.0:
                    j += 1
                wlk[i] = (s_f[i] - s_f[j]) > 0.35
            else:
                while t[i] - t[j] > 4.0:
                    j += 1
                wlk[i] = math.hypot(rx[i] - rx[j], ry[i] - ry[j]) > 0.85
        return np.asarray(kx), np.asarray(ky), np.asarray(ks), s_f, wlk

    # ── pass1: 全区間でキーポイント化 → **本物の歩行開始 frame iw** を特定 ──
    # 条件: 1.5s 以上持続する wlk(arc2=低遅延) **かつ** その後 3s の浄位移 >0.6m。
    # (吊帯解放の着地よろめきは持続が長い run もあるが、原地で出戻るので浄位移が小さい → 弾く。
    #  実 leg は 2m 直進するので必ず通る。)
    _, _, _, _, wlk1 = _keypoints(0, mode="arc2")
    K = max(1, int(round(1.5 / max(dtm, 1e-4))))
    K3 = max(1, int(round(3.0 / max(dtm, 1e-4))))
    iw = 0
    hd = np.array([0.0, 1.0])
    run = 0
    for i in range(n):
        run = run + 1 if wlk1[i] else 0
        if run >= K:
            cand = i - K + 1
            j3 = min(n - 1, cand + K3)
            dx, dy = rx[j3] - rx[cand], ry[j3] - ry[cand]
            if math.hypot(dx, dy) > 0.6:
                iw = cand
                # 初期方向 = 浄位移が 1.8m(路格スケール)に達するまでの方向。
                # 3s窓だと閉ループの初期斜め補正(落地オフセット戻し)に引っ張られる。
                j18 = j3
                while j18 < n - 1 and math.hypot(rx[j18] - rx[cand], ry[j18] - ry[cand]) < 1.8:
                    j18 += 1
                dx, dy = rx[j18] - rx[cand], ry[j18] - ry[cand]
                hd = np.array([dx, dy]) / max(math.hypot(dx, dy), 1e-9)
                break
            run = 0                      # 浄位移不足(よろめき)→ 次の持続 run を探す
    # ── pass2: iw から経路を再構築 → 着地よろめき/暖機漂移が**経路形状に一切入らない** ──
    kx, ky, ks, s_f, wlk = _keypoints(iw)
    # user の目標弧長: robot 歩行中のみ前進、非歩行中は**完全ホールド**
    # (ジェスチャで弧長が微増しても user は 1mm も動かない=ふらつき根絶)
    a = np.empty(n); a_prev = -lag
    for i in range(n):
        if wlk[i]:
            a_prev = s_f[i] - lag
        a[i] = a_prev
    gx = np.interp(a, ks, kx)
    gy = np.interp(a, ks, ky)
    # 開始前(a<0)は robot の**起歩前静止位置**の後方 lag に立たせる(pass2 の kp0 は既に
    # 歩き出し後の位置なので、kp0 基準だと開場の身位が 0.6m まで詰まる)
    rx0 = float(np.median(rx[:max(iw, 1)])); ry0 = float(np.median(ry[:max(iw, 1)]))
    back = a < 0.0
    gx[back] = rx0 + hd[0]*a[back]
    gy[back] = ry0 + hd[1]*a[back]
    # 平滑(~0.5s)+店内クランプ
    gx = np.clip(_smooth(gx, W(0.5)), X_MIN, X_MAX)
    gy = np.clip(_smooth(gy, W(0.5)), Y_MIN, Y_MAX)
    # 寄りすぎ防止(逐次パス):
    #  1) 目標点が近すぎ → 前位置保持(押し戻さない→周回しない)
    #  2) **先読み譲路**: 離線処理なので robot の将来軌跡は既知。今後 1.5s 以内に robot が
    #     0.60m 以内へ来る(折返しルートで robot が user の立ち位置を通過する等)なら、
    #     予めその最接近点から 1.05m へ退がる — 人が「来たので一歩よける」自然な挙動。
    #     閾値 0.60m: お辞儀の骨盤接近は最小 ~0.67m(実測)なので誤発動しない。
    LOOK = max(1, int(round(1.5 / max(dtm, 1e-4))))
    STEPF = max(1, int(round(0.1 / max(dtm, 1e-4))))
    for i in range(1, n):
        if math.hypot(gx[i] - rx[i], gy[i] - ry[i]) < MIN_GAP:
            gx[i] = gx[i-1]; gy[i] = gy[i-1]
        j2 = min(n, i + LOOK)
        seg = slice(i, j2, STEPF)
        dfut = np.hypot(gx[i] - rx[seg], gy[i] - ry[seg])
        k = int(np.argmin(dfut))
        if float(dfut[k]) < 0.60:
            kk = min(n - 1, i + k * STEPF)
            dxr = gx[i] - rx[kk]; dyr = gy[i] - ry[kk]
            d = math.hypot(dxr, dyr)
            if d > 1e-6:
                gx[i] = rx[kk] + dxr / d * 1.05
                gy[i] = ry[kk] + dyr / d * 1.05
            else:
                gx[i] = gx[i-1]; gy[i] = gy[i-1]
            gx[i] = min(max(gx[i], X_MIN), X_MAX)
            gy[i] = min(max(gy[i], Y_MIN), Y_MAX)
    # ── 終盤フリーズ: robot の最後の歩行が終わったら user は完全に立ち止まって見守る ──
    # (終盤の連続ジェスチャは骨盤が大きく動き、どんな閾値でも微妙に漏れて user が漂う。
    #  「最後の歩行終了 +1.5s 以降は位置・向きとも凍結」という構造的制約で根治。)
    wi = np.where(wlk)[0]
    if len(wi):
        fz = min(n - 1, int(wi[-1] + round(1.5 / max(dtm, 1e-4))))
        gx[fz:] = gx[fz]
        gy[fz:] = gy[fz]
    # user 自身の移動距離 → 歩相
    gdist = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))])
    phase = 2.0*math.pi * gdist / max(stride, 1e-3)
    # 速度 → 歩行度合い amp(0..1) と進行方位
    dt = np.gradient(t); dt[dt <= 0] = 1e-3
    vx = np.gradient(gx)/dt; vy = np.gradient(gy)/dt
    sp = _smooth(np.hypot(vx, vy), W(0.5))
    amp = np.clip((sp - 0.04) / 0.15, 0.0, 1.0)
    amp = _smooth(amp, W(0.4))
    # 方位:しっかり歩いている時のみ更新 + **距離ヒステリシス**(前回更新から 0.25m 以上
    # 移動した時だけ再照準)→ 停止中の微小シャッフルでは向きが一切変わらない(ふらつき根絶)
    yaw = np.full(n, math.pi/2.0)
    last = math.pi/2.0; lx, ly = float(gx[0]), float(gy[0])
    for i in range(n):
        if sp[i] > 0.12 and math.hypot(gx[i] - lx, gy[i] - ly) > 0.25:
            last = math.atan2(gy[i] - ly, gx[i] - lx)   # 0.25m 区間の実移動方向(瞬時速度より安定)
            lx, ly = float(gx[i]), float(gy[i])
        yaw[i] = last
    yaw = _smooth(np.unwrap(yaw), W(0.6))
    return dict(t=t, x=gx, y=gy, yaw=yaw, phase=phase, amp=amp,
                lag=float(lag), stride=float(stride))


def from_perf(perf_dir, lag, stride):
    out_p = os.path.join(perf_dir, "guest.npz")
    if os.path.exists(out_p) and not os.environ.get("GUEST_REDERIVE"):
        # coupled 実況の live guest.npz(視線誘導 rlook の向き・実追従を含む)は**上書きしない**。
        # 幾何再導出が要る時だけ GUEST_REDERIVE=1 で従来動作。
        try:
            z = np.load(out_p)
            if "live" in z.files and bool(z["live"]):
                print(f"[user_avatar] {out_p} は live 実況軌跡 — 保持(再導出は GUEST_REDERIVE=1)")
                return out_p
        except Exception:
            pass
    d = np.load(os.path.join(perf_dir, "traj.npz"))
    ta = (d["xq_t"] if "xq_t" in d.files else d["gt_t"]).astype(np.float64)
    if "xq_qpos" in d.files:
        base = d["xq_qpos"][:, 0:7]
    else:
        base = d["gt_base"]
    rx, ry = base[:, 0], base[:, 1]
    ryaw = np.array([_quat_yaw(q) for q in base[:, 3:7]])
    fol = compute_follow(ta, rx, ry, ryaw, lag, stride)
    out = os.path.join(perf_dir, "guest.npz")
    np.savez(out, **fol)
    moved = fol["amp"] > 0.5
    print(f"[user_avatar] wrote {out}  N={len(ta)}  "
          f"歩行frame={int(moved.sum())}/{len(ta)}  "
          f"x∈[{fol['x'].min():.2f},{fol['x'].max():.2f}] y∈[{fol['y'].min():.2f},{fol['y'].max():.2f}]  "
          f"lag={lag} stride={stride}")
    return out


def live(gt_addr, pub_addr, lag, stride):
    import zmq, time, collections
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB); sub.connect(gt_addr); sub.setsockopt(zmq.SUBSCRIBE, b"gt")
    pub = ctx.socket(zmq.PUB); pub.bind(pub_addr)
    print(f"[user_avatar] LIVE  GT<-{gt_addr}  usr->{pub_addr}  (Ctrl-C)")
    hist = collections.deque(maxlen=4000)   # キーポイント (arclen, x, y)
    s_acc = 0.0; last = None
    while True:
        msg = sub.recv()                    # b"gt" + 7f (xyz + quat wxyz)
        if not msg.startswith(b"gt"):
            continue
        v = np.frombuffer(msg[2:2+28], np.float32)
        x, y = float(v[0]), float(v[1])
        # ジッタゲート: KEY_STEP 以上動いた時だけ弧長を進める(ジェスチャ揺れ非積算=file モードと同じ)
        if last is None or math.hypot(x-last[0], y-last[1]) > KEY_STEP:
            if last is not None:
                s_acc += math.hypot(x-last[0], y-last[1])
            last = (x, y); hist.append((s_acc, x, y))
        # 追従点 = 現在弧長 - lag
        tgt = s_acc - lag
        arr = np.array(hist)
        gx = float(np.interp(tgt, arr[:, 0], arr[:, 1]))
        gy = float(np.interp(tgt, arr[:, 0], arr[:, 2]))
        gx = min(max(gx, X_MIN), X_MAX); gy = min(max(gy, Y_MIN), Y_MAX)
        phase = 2.0*math.pi * max(0.0, tgt) / stride
        pub.send(b"usr" + np.array([gx, gy, math.pi/2, phase], np.float32).tobytes())
        time.sleep(0.005)


def agent(gt_addr, pub_addr, rc_addr, content_dir, lag, stride):
    """**双方向リアルタイム協調**モード(録画時に robot と real-time で対話する自律プロセス)。
    file/live との違い = 単なる追従ではなく、会話の**主導権を部長側が持つ**:
      - robot GT(5560)を購読して real-time 追従(live と同じ幾何) + 自分の pose を b"usr" で publish。
      - robot 制御(rc, 5565)を購読。robot が停止点で `converse i` を送ると、部長は**自分の判断で**
        (ランダムな「考える」間 THINK の後)`gspk i` を出して bucho_i を話し(=部長が口火を切る)、
        話し終えたら `gend i`。robot は `gend` を聞いてから初めて返答する(=robot が部長を待つ)。
      - robot の返答終了 `tend i` を聞いてから `gack i`(次ターンへ)。
    音声は録画時に鳴らさない(renderer が timeline から mux)ので、部長は自分の発話イベントだけ送り、
    timeline への記帳は録画側(tour_perform)が受信 t_abs で行う。**コード結合ゼロ**(dialogue system も
    tour も import しない; robot 側とは ZMQ メッセージのみ)。"""
    import zmq, time, json, wave, collections, random, glob
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB); sub.connect(gt_addr)
    sub.setsockopt(zmq.SUBSCRIBE, b"gt"); sub.setsockopt(zmq.RCVTIMEO, 100); sub.setsockopt(zmq.CONFLATE, 1)
    rc = ctx.socket(zmq.SUB); rc.connect(rc_addr); rc.setsockopt(zmq.SUBSCRIBE, b"rc "); rc.setsockopt(zmq.RCVTIMEO, 0)
    pub = ctx.socket(zmq.PUB); pub.bind(pub_addr)
    time.sleep(0.3)
    turns = {t["i"]: t for t in json.load(open(os.path.join(content_dir, "dialogue.json")))}
    def wdur(p):
        try: w = wave.open(p, "rb"); d = w.getnframes()/w.getframerate(); w.close(); return d
        except Exception: return 2.0
    bdur = {i: wdur(os.path.join(content_dir, f"bucho_{i}.wav")) for i in turns}
    n_bc = len(glob.glob(os.path.join(content_dir, "bc_*.wav")))   # 相槌 WAV(prep_backchannel.py)
    def send_gc(ev, i=None, **kw):
        pub.send(b"gc " + json.dumps(dict({"ev": ev, "i": i, "t": time.time()}, **kw)).encode())
    def _angnorm(a):
        return (a + math.pi) % (2.0 * math.pi) - math.pi
    print(f"[user_avatar] AGENT  GT<-{gt_addr}  usr/gc->{pub_addr}  rc<-{rc_addr}  turns={len(turns)}  相槌={n_bc}本", flush=True)

    fol = Follower(D=lag, stride=stride)       # 堅牢な随伴フォロワ(距離 D 後方追従・常に robot を向く)
    rob = (0.0, 0.0); started = False
    state = "IDLE"; cur = None; t_state = 0.0; prev_t = time.time()
    # 相槌(店長の発話中に「ええ」「なるほど」を実時間で打つ) / 視線誘導(robot が指した方を見る)
    bc_at = None; bc_fired = 0; bc_seq = 0
    look_yaw = None; look_until = 0.0; pub_yaw = None
    YAW_RATE = 3.0                             # rad/s 体の向き変更の上限(視線移動を滑らかに)
    while True:
        now = time.time()
        # 1) robot GT 追従(ジッタゲート弧長)
        try:
            msg = sub.recv()
            if msg.startswith(b"gt") and not msg.startswith(b"xq"):
                v = np.frombuffer(msg[2:2+28], np.float32); rx, ry = float(v[0]), float(v[1]); rob = (rx, ry)
                if not started:                 # robot の正面後方 D に初期配置(quat wxyz → yaw)
                    fol.start(rx, ry, _quat_yaw((float(v[3]), float(v[4]), float(v[5]), float(v[6]))))
                    started = True
        except zmq.Again:
            pass
        except Exception:
            pass
        # 2) robot 制御(非ブロッキング)
        try:
            m = rc.recv()
            ev = json.loads(m[3:].decode())
            e = ev.get("ev")
            if e == "converse" and state == "IDLE":
                cur = ev.get("i"); state = "THINK"
                t_state = now + 0.5 + 0.7 * ((cur*37) % 11) / 11.0   # 0.5-1.2s の自律「考える」間
            elif e == "tspk" and state == "WAITREPLY" and n_bc > 0:
                # 店長が話し始めた → 少し聞いてから相槌(**1回だけ**; tend で打ち切り。
                # 2回目は返答末尾に被って「抢话」に聞こえたため廃止)
                bc_at = now + 2.4 + ((cur or 0) * 29 % 17) / 10.0; bc_fired = 0
            elif e == "tend" and state == "WAITREPLY" and ev.get("i") == cur:
                bc_at = None
                send_gc("gack", cur); state = "IDLE"; cur = None
            elif e == "rlook":
                # robot の指差しに合わせてそちらを見る(体の向きで表現; 期限付き)
                look_yaw = float(ev.get("yaw", 0.0)); look_until = now + float(ev.get("dur", 3.0))
            elif e == "bye":
                break
        except zmq.Again:
            pass
        except Exception:
            pass
        # 3) 会話 state 遷移(時間駆動)
        if state == "THINK" and now >= t_state:
            send_gc("gspk", cur); state = "SPEAK"; t_state = now + max(bdur.get(cur, 2.0), 2.0) + 0.3
        elif state == "SPEAK" and now >= t_state:
            send_gc("gend", cur); state = "WAITREPLY"
        # 3.5) 相槌発火(店長の発話中のみ)
        if bc_at is not None and now >= bc_at and state == "WAITREPLY":
            bc_seq += 1; k = 1 + (((cur or 0) * 13 + bc_seq * 7) % n_bc)
            send_gc("gbc", cur, k=k)
            bc_fired += 1
            bc_at = None                                        # 1ターン1回のみ
        conversing = state in ("THINK", "SPEAK", "WAITREPLY")
        # 4) 追従 pose = 堅牢な随伴フォロワ(距離 D 後方に常時追従・**常に robot を向く**・gap 有界)
        dtl = now - prev_t; prev_t = now
        gx, gy, gyaw, amp, gphase = fol.step(rob[0], rob[1], dtl)
        if conversing and amp < 0.35:
            amp = 0.0                          # 会話中の立ち话は微動を殺して直立(実際に歩いている時は歩容を維持)
        # 視線誘導が有効なら体をそちらへ(期限切れで robot 正対へ戻る)。yaw はレート制限で滑らかに。
        tgt_yaw = look_yaw if (look_yaw is not None and now < look_until) else gyaw
        if pub_yaw is None:
            pub_yaw = tgt_yaw
        else:
            d = _angnorm(tgt_yaw - pub_yaw)
            pub_yaw = _angnorm(pub_yaw + max(-YAW_RATE * dtl, min(YAW_RATE * dtl, d)))
        pub.send(b"usr" + np.asarray([gx, gy, pub_yaw, gphase, amp], np.float32).tobytes())
        time.sleep(0.008)
    print("[user_avatar] AGENT bye", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("perf_dir", nargs="?", help="traj.npz のあるディレクトリ(file モード)")
    ap.add_argument("--lag", type=float, default=LAG_DEFAULT)
    ap.add_argument("--stride", type=float, default=STRIDE_DEFAULT)
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--agent", action="store_true", help="双方向リアルタイム協調(録画時に robot と対話)")
    ap.add_argument("--content", help="agent モード: dialogue.json + bucho_N.wav のあるディレクトリ")
    ap.add_argument("--gt", default="tcp://127.0.0.1:5560")
    ap.add_argument("--pub", default="tcp://127.0.0.1:5563")
    ap.add_argument("--rc", default="tcp://127.0.0.1:5565")
    a = ap.parse_args()
    if a.agent:
        if not a.content:
            ap.error("agent モードには --content が必要")
        agent(a.gt, a.pub, a.rc, a.content, a.lag, a.stride)
    elif a.live:
        live(a.gt, a.pub, a.lag, a.stride)
    else:
        if not a.perf_dir:
            ap.error("file モードには perf_dir が必要")
        from_perf(a.perf_dir, a.lag, a.stride)
