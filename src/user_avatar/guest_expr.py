#!/usr/bin/env python3
"""guest_expr.py — 部長(user model)の**表情動作**を作る。

従来は「相槌の点頭」と「右前腕を上げる説明ジェスチャ」の 2 種だけで、
立ち止まると単調だった。ここでは対話の状態から

  * 視線(首の yaw/pitch)     … 話し相手(ロボット)を見る / 指された方を見る / 考えて目を逸らす
  * 上半身のジェスチャ       … 腕組み・提示・指差し・顎に手・肩すくめ
  * 相槌の点頭 / 首かしげ

を連続値として組み立てて返す。返り値は multiview_render.py の `J(name, value)`
にそのまま渡せる関節角 dict。**歩行中(amp>0)は歩容を優先**して上書きしない。

設計方針:
  - 決定論的(録画の再現性のため乱数を使わず、時刻 t のハッシュ的な三角関数で個体差を出す)
  - すべて連続・平滑。フレーム間で飛ばない(状態を持ち越す)
  - 関節が無いモデル(v1/v2)でも J() 側が存在チェックするので安全
"""
from __future__ import annotations

import math

# 首の可動域 (実写アバターの neck は hinge 1 軸だが、body yaw 側で左右を作る)
NECK_MAX = 0.45          # rad 上下(pitch 相当)
# 実写系アバターは部位ごとに別メッシュなので、関節を回しすぎると隣の部位と隙間が開く
# =「体が裂ける」。実測(elb_sweep)で -2.0 までは自然、-2.4 で袖口が割れ、-2.8 で前腕が消える。
SHO_MIN, SHO_MAX = -1.30, 0.20
ELB_MIN, ELB_MAX = -2.00, -0.10
GAZE_YAW_MAX = 1.00      # rad 体幹に対する視線の左右(首 0.70 + 体幹で吸収)(体ごと向き直る前の範囲)


class GuestExpr:
    """対話状態 → 部長の関節角。フレームごとに update() を呼ぶ。"""

    def __init__(self, smooth=0.10):
        self.k = smooth
        self.s = {"nod": 0.0, "talk": 0.0, "listen": 0.0, "think": 0.0,
                  "arms": 0.0, "point": 0.0, "gaze": 0.0}
        self.gaze_yaw = 0.0          # 平滑済みの視線 yaw (体幹相対)
        self.phase_off = 0.0

    # ------------------------------------------------------------------
    def update(self, t, amp, spk, gaze_target=None, mode="talk"):
        """
        t           : 経過秒
        amp         : 歩行度合い 0..1 (1 に近いほど歩容優先)
        spk         : "bucho" | "tencho" | "idle"  今 話しているのは誰か
        gaze_target : 体幹相対の視線 yaw [rad] (None なら正面=相手)
        mode        : 部長の所作モード
                      "talk"(説明) / "listen"(傾聴) / "think"(考える) /
                      "arms"(疑問の手開き) / "point"(指差し) / "agree"(納得)
        戻り値: {joint_name: angle} と補助情報 {"gaze_yaw":..}
        """
        stand = 1.0 - min(1.0, amp * 2.0)            # 立ち止まり度
        k = self.k

        def ease(key, target):
            self.s[key] += k * (target * stand - self.s[key])
            return self.s[key]

        talking = 1.0 if spk == "bucho" else 0.0
        listening = 1.0 if spk == "tencho" else 0.0

        talk = ease("talk", talking)
        listen = ease("listen", listening)
        think = ease("think", 1.0 if mode == "think" else 0.0)
        arms = ease("arms", 1.0 if mode == "arms" else 0.0)
        point = ease("point", 1.0 if mode == "point" else 0.0)

        # ── 視線: 目標へ滑らかに(体幹相対 yaw)。考え中は少し外す ──
        tgt = 0.0 if gaze_target is None else max(-GAZE_YAW_MAX, min(GAZE_YAW_MAX, gaze_target))
        if think > 0.3:
            tgt += 0.35                               # 斜め上を見る
        # ★ 相手を正確に見続けるだけだと、二人とも立ち止まっている場面では視線目標が
        #   ほぼ 0 のままで **頭がまったく動かない**(実測: 首yaw 平均 1.4°)。人は話しながら
        #   売り場を見回し、考える時は目を外す。周期の異なる正弦で決定論的に揺らす。
        #   重み: 説明中は外を見がち / 傾聴中は相手を見る / 思案中はよく外す。
        wander = (0.30 * math.sin(2 * math.pi * t / 10.7)
                  + 0.15 * math.sin(2 * math.pi * t / 4.1 + 1.1)
                  + 0.07 * math.sin(2 * math.pi * t / 2.3 + 2.7))
        w = 0.60 + 0.35 * talking + 0.55 * (1.0 if mode == "think" else 0.0) \
            - 0.30 * listening
        tgt += wander * max(0.0, w)
        tgt = max(-GAZE_YAW_MAX, min(GAZE_YAW_MAX, tgt))
        self.gaze_yaw += 0.06 * (tgt - self.gaze_yaw)

        # ── 相槌: 店長の発話中に周期的なダブルうなずき ──
        nod_burst = 1.0 if (t % 6.5) < 2.0 else 0.0
        nod = 0.13 * listen * nod_burst * max(0.0, math.sin(2 * math.pi * 0.95 * t))
        # 納得したときの深い一回うなずき
        if mode == "agree":
            nod += 0.18 * stand * max(0.0, math.sin(2 * math.pi * 0.5 * t))

        # ── 首(pitch): うなずき + 考え中は上向き + 視線が横のとき少し下げる ──
        neck = nod + 0.04 * talk - 0.12 * think + 0.05 * abs(self.gaze_yaw)
        neck = max(-NECK_MAX, min(NECK_MAX, neck))

        # ── 腕 ──
        wig = math.sin(2 * math.pi * 1.1 * t)         # 説明時の微揺れ
        wig2 = math.sin(2 * math.pi * 0.7 * t + 1.3)
        out = {}
        # このアバターは肩・肘とも **1軸(pitch 相当)のみ**。肩を大きく負にすると
        # 「万歳」に見えてしまうので、腕組み/顎に手は **肩は下げたまま肘を深く畳む**
        # で表現する。肩を上げてよいのは指差しだけ。
        #   sho: 0=腕を下ろす / 負=上腕を前上へ    elb: -0.25=自然、負に深いほど前腕が上外へ
        # ※ 肘も 1軸なので「胸の前で腕組み」は物理的に作れない。KEY_ARMS(しかし/心配)は
        #   **両手を軽く開いて疑問を示す**所作に割り当てる(大きくすると万歳に見える)。
        # ★ 所作は talk の上に**加算**されるため、think の肘は
        #   -0.25 -0.95(talk) -2.20(think) = -3.40 rad まで行き、前腕が上腕を貫通して
        #   袖だけが残る「体が裂けた」見た目になっていた(実測)。肘の実写メッシュが
        #   破綻しない上限は **-2.0 rad**(-2.4 で袖口が割れ、-2.8 で前腕が消える)。
        #   → 所作が立っている間は talk の寄与を抑え(gate)、最後に必ずクランプする。
        gate = 1.0 - min(1.0, arms + point + think)   # 他の所作が強いほど talk を退かせる
        tk = talk * gate
        sho_r = (-0.30 * tk                       # 説明で上腕をやや前
                 - 0.22 * arms                    # 疑問の手開き
                 - 0.95 * point                   # 指差しだけ上腕を上げる
                 - 0.32 * think)                  # 顎に手: 上腕は軽く前へ
        elb_r = (-0.25
                 - tk * (0.85 + 0.10 * wig)
                 - arms * 1.05                    # 前腕を軽く開く
                 + point * 0.10                   # 指差しは肘を伸ばす
                 - think * 1.55)                  # 顎の高さまで(これ以上畳むと破綻)
        sho_l = (-0.10 * tk
                 - 0.22 * arms
                 - 0.10 * point)
        elb_l = (-0.25
                 - tk * (0.25 + 0.08 * wig2)
                 - arms * 1.05)
        # メッシュが破綻しない範囲へクランプ(どんな重ね方をしても越えない保険)
        sho_r = max(SHO_MIN, min(SHO_MAX, sho_r)); sho_l = max(SHO_MIN, min(SHO_MAX, sho_l))
        elb_r = max(ELB_MIN, min(ELB_MAX, elb_r)); elb_l = max(ELB_MIN, min(ELB_MAX, elb_l))
        out["neck"] = neck
        out["sho_r"] = sho_r
        out["elb_r"] = elb_r
        out["sho_l"] = sho_l
        out["elb_l"] = elb_l
        return out, {"gaze_yaw": self.gaze_yaw, "stand": stand}


# 対話ターンから所作モードを決める簡易ルール ------------------------------
KEY_POINT = ("あちら", "こちら", "そこ", "あの", "この台", "棚", "入口", "カウンター", "奥")
KEY_THINK = ("ふむ", "そうだな", "どうか", "かな", "考え", "うーん")
KEY_AGREE = ("なるほど", "分かった", "わかった", "よし", "そうか", "確かに")
KEY_ARMS = ("しかし", "だが", "ただ", "心配", "本当に")
_KEYS = (("point", KEY_POINT), ("think", KEY_THINK), ("arms", KEY_ARMS), ("agree", KEY_AGREE))


def mode_for(text: str, default="talk", prev=None) -> str:
    """部長の台詞から所作モードを推定する(決定論的・軽量)。

    2 つの工夫が要る。単純なキーワード優先だと所作が単調になるため:

    1. **AGREE は最後に見る。** 「なるほど」「分かった」「よし」は文頭の相槌として
       ほぼ毎ターン現れるので先に見ると大半が小さな点頭に潰れる。
    2. **直前と同じモードは避ける**(prev)。「棚」「入口」など場所語は連続しやすく、
       優先順だけだと指差しが続いてしまう。候補が複数ある行では 2 番手へ譲る。
       候補が 1 つしか無い行はそのまま(意味を曲げてまで変えない)。
    """
    if not text:
        return default
    cand = [name for name, keys in _KEYS if any(k in text for k in keys)]
    cand.append(default)
    for m in cand:
        if m != prev:
            return m
    return cand[0]
