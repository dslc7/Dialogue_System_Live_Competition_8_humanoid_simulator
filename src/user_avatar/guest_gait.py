"""guest_gait.py — 被案内者(部長)の**足が接地する**歩容。旧実装は hip/knee を正弦で振るだけで
接地脚が滑る(=足が地面に着かず「飘」)ので、**接地脚は地面の一点に固定・遊脚は持ち上げて前へ運ぶ**
フットステップ軌道 + 2リンク(腿+脛)IK に置換。multiview_render(MuJoCo) と guest_bake(Isaac) が
共通で使うので、両描画で同一の見た目になる。

leg(ph, amp) → (hip_angle, knee_bend)  [rad]。amp=0 で直立(足まっすぐ)、amp=1 で全歩幅。
符号は MuJoCo hinge(axis=(0,1,0))基準: hip_angle>0=腿を前へ、knee_bend>0=膝を後ろへ曲げる。
これを描画側で J("hip_x", SIGN*hip) の形で適用(SIGN は preview で較正済み)。
"""
import math

L1 = 0.378    # 0.42*0.9 (avatar 0.9倍 2026-08-17)       # 腿(hip→knee)長 [m] (guest_human.xml の h_calf_l pos ≈ -0.42)
L2 = 0.45     # 0.50*0.9       # 脛(knee→foot)長 [m]
# ★ このアバターは腿と脛が**別メッシュ**なので、膝を曲げると継ぎ目が開いて
#   「膝が割れて」見える。実測(knee_sweep)で **0.3rad(17°)を超えると隙間が見える**。
#   従来の設定は歩行中つねに 0.77〜1.35rad 曲がっていたため、歩くと常時割れていた。
#   → 脚をほぼ伸ばしたまま歩く設定にし、最後に KNEE_MAX でクランプする。
#   代償として歩容は硬めになるが、割れと膝の跳ねは消える。
KNEE_MAX = 0.30   # rad メッシュが破綻しない膝の上限
HIP_STAND = 0.826  # 0.918*0.9 # 直立時の hip→foot 到達 [m](L1+L2=0.92 にほぼ届かせる)
CROUCH = 0.005  # 歩行中に腰を沈める量 [m]。0.06 は膝を 44°も曲げていた。
# ★ STEP は **必ず STRIDE/2** にすること。位相は「歩いた距離/STRIDE」で進むので、
#   ここを小さくすると体が進む距離に足が追いつかず、脚がほとんど振れないまま
#   体だけ滑る絵になる(実測: 1周期で体 0.62m に対し足 0.44m = 0.18m/周期の滑り)。
#   膝は D_MIN/上限の「脚長の帯」で守っているので STEP を戻しても割れない。
STEP = 0.279  # 0.31*0.9     # 1歩の足前後移動 = STRIDE/2
STRIDE = 2.0 * STEP   # 1歩容周期で体が進む距離 [m](描画側の位相計算はこれを使う)
LIFT = 0.036  # 0.04*0.9     # 遊脚の足上げ量 [m](脚長帯に丸められるので実効は小さい)
# 膝角の上限は「脚の長さの下限」と等価。角度で頭打ちにすると膝が固まって見えるので、
# **足目標の距離**を下限で丸める(=脚をほぼ伸ばしたまま運ぶ)。歩容はコンパス歩行に近くなる。
#   d_min = sqrt(L1^2+L2^2+2*L1*L2*cos(KNEE_MAX))
D_MIN = math.sqrt(L1*L1 + L2*L2 + 2*L1*L2*math.cos(KNEE_MAX))
HIP_SIGN = -1.0 # preview 較正: MuJoCo hip hinge(axis (0,1,0))で +IK角=足後方 なので反転して前方へ
KNEE_SIGN = 1.0


def _ik(fx, fz):
    """足目標(hip 相対, fx=前方, fz=上; 足は下=fz<0)→ (hip_angle, knee_bend)。"""
    d = math.hypot(fx, fz)
    # 0.985 だと膝が 44° 曲がってしまうので、ほぼ全伸(0.998)まで許す。
    # 全伸付近は acos の傾きが大きく膝角が跳ねやすいが、下の KNEE_MAX クランプで抑える。
    d = max(min(d, (L1 + L2) * 0.998), D_MIN)   # 膝が KNEE_MAX を超えない距離に丸める
    cosK = (L1*L1 + L2*L2 - d*d) / (2*L1*L2)
    knee_bend = math.pi - math.acos(max(-1.0, min(1.0, cosK)))   # 0=直, +=膝曲げ
    alpha = math.atan2(fx, -fz)                                  # hip→foot 線の直下からの角(前+)
    cosB = (L1*L1 + d*d - L2*L2) / (2*L1*d)
    beta = math.acos(max(-1.0, min(1.0, cosB)))                 # 腿が hip→foot 線より前に出る角
    return alpha + beta, knee_bend


def leg(ph, amp):
    """phase ph[rad], amp[0..1] → (hip_angle, knee_bend)。接地脚は地面に固定。
    歩行中は hip_h = HIP_STAND - CROUCH*amp と腰を沈め、膝を曲げて特異点を避ける(閃き防止)。"""
    if amp <= 1e-3:
        return 0.0, 0.0
    hip_h = HIP_STAND - CROUCH * amp
    th = ph % (2.0 * math.pi)
    S = STEP * amp
    if th < math.pi:                                   # 立脚(接地): 足は地面上を後方へ(体が前進する分)
        fx = 0.5 * S * (1.0 - 2.0 * th / math.pi)      # +S/2 → -S/2
        fz = -hip_h
    else:                                              # 遊脚: 持ち上げて前方へ運ぶ
        u = (th - math.pi) / math.pi                   # 0..1
        fx = -0.5 * S * math.cos(math.pi * u)          # -S/2 → +S/2 (滑らか)
        fz = -hip_h + LIFT * amp * math.sin(math.pi * u)
    return _ik(fx, fz)


def legs(ph, amp):
    """両脚(左は ph、右は ph+π)。符号較正済みで renderer はそのまま関節へ代入すればよい。"""
    hl, kl = leg(ph, amp)
    hr, kr = leg(ph + math.pi, amp)
    kl = min(kl, KNEE_MAX); kr = min(kr, KNEE_MAX)   # 念のための保険(通常 D_MIN 側で満たす)
    return {"hip_l": HIP_SIGN * hl, "knee_l": KNEE_SIGN * kl,
            "hip_r": HIP_SIGN * hr, "knee_r": KNEE_SIGN * kr}
