#!/usr/bin/env python3
"""ツアーを **多視点(2x2グリッド)を1本のMP4** に。真値xqから3アングルは robot 追従、
1アングルは **店全体を真上から見た固定パノラマ(運鏡なし)**。
被案内者(user model)= guest.npz があれば、robot に追従して**歩いて**付いてくる(足の打滑なし)。
地図(店内)はそのまま(床円盤 + 静的 user body のみ非表示)。日本語字幕 + 音声を mux。
使い方: multiview_render.py <perf_dir> <out.mp4> [max_dur] [title]"""
import os, sys, json, wave, bisect, subprocess, math
import numpy as np
os.environ.setdefault("MUJOCO_GL", "glfw"); os.environ.setdefault("DISPLAY", ":1")
import mujoco, cv2
from PIL import Image, ImageDraw, ImageFont
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import os as _os
_SCN = ("scene_43dof_avatar.xml"
        if _os.environ.get("USER_MODEL", "avatar").lower() in ("avatar", "3d", "real")
        else "scene_43dof.xml")
MODEL = f"{REPO}/extern/GR00T-WholeBodyControl/gear_sonic/data/robot_model/model_data/g1/{_SCN}"
# ── 参賽者フォールバック ─────────────────────────────────────────
# GR00T checkout が無い環境では、公式 sim と同じ mjlab の店舗シーン
# (scene_g1_store.xml = run_sim.sh 起動時に自動生成) で描画する。
# 記録 xq は 43dof レイアウト (base7 + 本体22 + 左手7 + 右腕7 + 右手7) なので
# 29dof へは [7:29]+[36:43] を写像する (RENDER_43DOF フラグで切替)。
# 2026-09-24: GR00T 側の scene_43dof_avatar.xml は参照する tie_avatar メッシュが 456af58 で削除済みで
#   compile できない → 既定は公式 sim と同じ scene_g1_store.xml。旧シーンは TOUR_SCENE=gr00t で。
RENDER_43DOF = _os.path.exists(MODEL) and _os.environ.get("TOUR_SCENE", "store").lower() == "gr00t"
if not RENDER_43DOF:
    MODEL = f"{REPO}/extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1_store.xml"
    if not _os.path.exists(MODEL):
        raise SystemExit(f"[mv] 描画シーンが無い: {MODEL}\n"
                         "  先に bash scripts/core/run_sim.sh を一度起動して"
                         "シーンを生成してください")
GUEST = f"{REPO}/src/user_avatar/guest_human.xml"   # 独立サブシステム src/user_avatar/ が所有(dialogue systemとは別)
sys.path.insert(0, f"{REPO}/src/user_avatar"); import guest_gait   # 接地する歩容(足が滑らない)
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
PERF = sys.argv[1] if len(sys.argv) > 1 else "/tmp/tour12_perf"
OUT = sys.argv[2] if len(sys.argv) > 2 else f"{REPO}/results/robot_tencho_tour_multiview.mp4"
os.makedirs(os.path.dirname(os.path.abspath(OUT)) or ".", exist_ok=True)   # fresh clone に results/ が無い
MAXDUR = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
TITLE = sys.argv[4] if len(sys.argv) > 4 else "Robot store-manager tour"
# 6 セル = 3列x2行 (各 640x540, 総 1920x1080)。
# 俯瞰 4 面に加えて **ロボット/部長 の一人称** を並べる(相手の見え方が分かる)。
CW, CH, FPS, SR = 640, 540, 25, 24000
COLS, ROWS = 3, 2
W, H = CW*COLS, CH*ROWS

d = np.load(f"{PERF}/traj.npz")
TA = (d["xq_t"] if "xq_t" in d.files else d["t_abs"]).astype(np.float64)
Q = d["xq_qpos"] if "xq_qpos" in d.files else None
BASE = d["base"] if Q is None else None; BQ = d["body_q"] if Q is None else None   # fallback (recon)
tl = json.load(open(f"{PERF}/timeline.json"))
T0 = float(tl["t_start"]); T1 = float(tl["t_end"]); DUR = min(T1 - T0, float(TA[-1] - T0))
if MAXDUR > 0: DUR = min(DUR, MAXDUR)
subs = sorted(tl["subs"], key=lambda s: s["t_abs"]); sub_t = [s["t_abs"] - T0 for s in subs]
# 字幕ごとの部長の所作モードを**先に**決める。mode_for は直前のモードを見て同じ所作の
# 連続を避けるので、フレーム単位で呼ぶと prev が毎フレーム変わって意図どおりに効かない。
_REPO_UA = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "user_avatar")
sys.path.insert(0, _REPO_UA)
import guest_expr                                    # noqa: E402  部長の表情動作(視線/腕/相槌)
import user_avatar as _ua                            # noqa: E402  店内障害物(壁/棚)フットプリント


def _los_clear(gx, gy, tx, ty):
    """(gx,gy)→(tx,ty) の視線が壁/仕切り/棚で遮られていないか。
    遮られた場所語は**見ない**(入口で「売り場」と言われて仕切りの向こうを見つめ、
    robot に背を向けて話す絵になっていた。見えない物は見ようがない)。
    端点付近は除外: 目標自体が棚の上などの場合に常時ブロック扱いになるのを防ぐ。"""
    d = math.hypot(tx - gx, ty - gy)
    if d < 0.6:
        return True
    n = max(2, int(d / 0.15))
    for i in range(n + 1):
        f = i / n
        seg = f * d
        if seg < 0.35 or seg > d - 0.45:
            continue
        if _ua._is_solid(gx + (tx - gx) * f, gy + (ty - gy) * f, 0.05):
            return False
    return True
SUBMODE, _pm = [], None
for _s in subs:
    if _s.get("speaker") == "bucho" and _s.get("text"):
        _pm = guest_expr.mode_for(_s["text"], prev=_pm)
        SUBMODE.append(_pm)
    else:
        SUBMODE.append("listen" if _s.get("speaker") == "tencho" else "talk")
if not SUBMODE:
    SUBMODE = ["talk"]

# ── 台詞で話題になっている**場所**を見る ──────────────────────────────────
# 「頭が動かない」の本質は、部長の体が常に robot に正対していて視線目標が動かない
# ことだった。人は「奥の棚に置いたら」と言えば奥の棚を見る。店内の代表点を台詞から
# 拾って、その間はそちらを見る(首で足りない分は体ごと向く)。robot 側の台詞にも
# 適用するので、robot が「入口から右手の棚です」と言えば部長もそちらを見る(共同注視)。
# 座標は tour_demo の格子 world 座標に合わせてある(入口(0,0) / 最奥 x≈7)。
POI_XY = [
    (("会計", "カウンター", "レジ", "テーブル"), (5.0, 0.0)),   # 丸テーブル(展示・商談)
    (("奥",), (7.5, 2.0)),                                      # 店の最奥コーナー
    (("入口", "ドア", "この台", "台に", "玄関"), (0.5, -1.2)),  # 玄関
    (("右手", "東"), (4.0, 2.9)),                               # 奥棚 (旧・東棚=商品棚)
    (("左手", "西"), (7.8, 1.0)),                               # 突き当たり棚 (旧・西棚)
    (("棚",), (4.0, 2.9)),
    (("通路", "導線"), (3.0, 0.0)),
    (("売り場", "フロア", "店内"), (4.5, 0.5)),
    # 「通り」単独は「その通り」に誤マッチするため助詞つきに限定
    (("外から", "外の", "外を", "通りの", "通りを"), (4.0, -2.8)),  # 開放境界の先(通りの客の側)
]


def poi_for(text):
    """台詞に出てくる場所語のうち **最初に現れたもの** の world 座標。無ければ None。"""
    if not text:
        return None
    best, bpos = None, 10 ** 9
    for keys, xy in POI_XY:
        for k in keys:
            i = text.find(k)
            if 0 <= i < bpos:
                bpos, best = i, xy
    return best


SUBPOI = [poi_for(_s.get("text", "")) for _s in subs]
SUBDUR = [(sub_t[i + 1] - sub_t[i]) if i + 1 < len(sub_t) else 4.0
          for i in range(len(sub_t))]

# ─── 被案内者(guest)追従軌跡 ───
GP = None
_gpath = f"{PERF}/guest.npz"
if os.path.exists(_gpath):
    g = np.load(_gpath)
    GP = dict(t=g["t"].astype(np.float64), x=g["x"], y=g["y"], yaw=g["yaw"],
              phase=g["phase"], amp=g["amp"])
    # ★ 歩調(phase)と歩幅(amp)は、記録された値ではなく **実際に動いた距離** から作り直す。
    #   Follower は「動こうとした量」で amp を出していたので、壁や什器に阻まれて実際には
    #   進んでいない間も脚が全歩幅で動き続け、**その場で歩き続ける**絵になっていた。
    #   実位置の差分から作れば、止まっていれば自動的に脚も止まる。
    _t = GP["t"]
    _dt = np.maximum(np.diff(_t, prepend=_t[0] - 0.05), 1e-3)
    _ds = np.hypot(np.diff(GP["x"], prepend=GP["x"][0]), np.diff(GP["y"], prepend=GP["y"][0]))
    _n = max(3, int(0.45 * len(_t) / max(_t[-1] - _t[0], 1e-6)))     # ≈0.45s の移動平均
    _k = np.ones(_n) / _n

    def _sm(a):
        return np.convolve(np.concatenate([np.full(_n, a[0]), a, np.full(_n, a[-1])]),
                           _k, mode="same")[_n:_n + len(a)]

    _stride = getattr(guest_gait, "STRIDE", 0.62)   # 歩容の STEP と必ず一致させる
    GP["amp"] = np.clip(_sm(_ds / _dt - 0.05) / 0.30, 0.0, 1.0)
    GP["phase"] = 2.0 * np.pi * np.cumsum(_ds) / max(_stride, 1e-3)
    print(f"[mv] guest.npz あり — user model 追従描画 ON (N={len(GP['t'])})", flush=True)
else:
    print("[mv] guest.npz なし — user model 追従なし", flush=True)

# ─── 合成モデル(店+robot に articulated guest を attach) ───
spec = mujoco.MjSpec.from_file(MODEL)
if GP is not None:
    human = mujoco.MjSpec.from_file(GUEST)
    spec.worldbody.add_frame().attach_body(human.worldbody.first_body(), "guest_", "")
m = spec.compile()
m.vis.global_.offwidth = CW; m.vis.global_.offheight = CH; m.site_rgba[:, 3] = 0.0
# 地図そのまま。床円盤のみ非表示。
for gi in range(m.ngeom):
    if m.geom_type[gi] == mujoco.mjtGeom.mjGEOM_CYLINDER and m.geom_pos[gi][2] < 0.05: m.geom_rgba[gi, 3] = 0.0
# 静的 user body(mocap, 剛体脚→打滑)は render では隠す(歩く guest で置換)
if GP is not None:
    try:
        uid = m.body("user").id
        for gi in range(m.ngeom):
            if m.geom_bodyid[gi] == uid: m.geom_rgba[gi, 3] = 0.0
    except Exception as e:
        print("[mv] 静的user非表示スキップ:", e)
    GB = m.joint("guest_hroot").qposadr[0]
    JID = {}
    for k in ("sho_l", "sho_r", "elb_l", "elb_r", "hip_l", "knee_l", "hip_r", "knee_r",
              "neck", "neck_yaw"):
        try: JID[k] = m.joint(f"guest_{k}").qposadr[0]     # 関節は名前で自動発見(v2=8/v4=9関節)
        except Exception: pass
    STAND_H = 0.95
    try:
        import re as _re
        _m = _re.search(r'guest_stand_h" data="([\d.]+)"', open(GUEST).read())
        if _m: STAND_H = float(_m.group(1))          # v3(T7 character)は hips 原点の地上高を XML が持つ
    except Exception: pass
    SWING, KNEE, ARM, ELB = 0.36, 0.62, 0.28, 0.30
    # 襟を胴体側へ移した(guest_human.xml)ので、首は 52° まで破綻しない。
    # 従来 0.40(23°)では画面上ほとんど分からなかったので 0.70(40°)へ広げる。
    NECK_YAW_LIM = 0.70

_expr = guest_expr.GuestExpr()
byaw_last = [0.0]      # 部長の体幹 yaw(一人称カメラ用に set_qpos から渡す)
look_last = [0.0, 3.0] # 部長が今見ている world 位置(一人称の俯角に使う)
neck_last = [0.0]      # 部長の首 yaw
# ── 体幹の向きは **すぐには追従しない** ──────────────────────────────────
# 部長の体は常に robot へ正対していた(Follower の gyaw)。すると視線目標が体幹相対で
# ほぼ 0 になり、首を実装しても回す必要が無く「頭が動かない」ままだった(実測: 首yaw
# 平均 1.5°、6°超はわずか 7%)。人は **まず首で追い、ずれが大きくなったら体を向け直す**。
# ここでは体幹に不感帯と旋回速度上限を入れ、差分を首に担わせる。
_BODY = {"yaw": None}
BODY_RATE = 1.4       # rad/s  立ち止まり中に体を向け直す速度
BODY_RATE_WALK = 3.0  # rad/s  歩行中に進行方向へ追従する速度(即代入=瞬間転向を防ぐ)
# その場旋回の足踏み: 足は体の中心から約 TURN_FOOT_R の位置にあるので、θ 回れば
# 足は θ*TURN_FOOT_R だけ円弧上を動く。これを歩行距離とみなして歩容位相を進める。
TURN_FOOT_R = 0.16    # m  足の左右間隔の半分＋踏み替え代
TURN_FULL = 1.2       # rad/s  これ以上の回頭速度で歩幅が最大になる
TURN_AMP = 0.75       # 旋回時の歩幅上限(並進歩行よりやや小さく)
_TURN = {"prev": None, "rate": 0.0, "ph": 0.0, "s": 0.0}


def set_qpos(dat, f, ta, tau=0.0, spk="idle", gtext="", gmode="talk", look=None):
    if Q is not None:
        if RENDER_43DOF:
            dat.qpos[:50] = Q[f]                     # 43dof モデル: そのまま
        else:                                        # 29dof (mjlab): 手スロットを抜いて写像
            dat.qpos[0:7] = Q[f, 0:7]
            dat.qpos[7:29] = Q[f, 7:29]
            dat.qpos[29:36] = Q[f, 36:43]
    else:
        dat.qpos[0:7] = BASE[f]; dat.qpos[7:29] = BQ[f, 0:22]; dat.qpos[36:43] = BQ[f, 22:29]
    if GP is not None:
        # robot(前半)は上で設定済み。guest を追従pose で配置。
        # ★ 最近傍インデックスで拾うと、記録 20Hz に対し描画 25fps なので同じ値の重複と
        #   飛びが交互に出て、脚の位相・振幅が階段状になる = 「脚が跳ねる」。線形補間する。
        #   (yaw / phase は保存時に unwrap 済みなのでそのまま補間してよい)
        gx = float(np.interp(ta, GP["t"], GP["x"]))
        gy = float(np.interp(ta, GP["t"], GP["y"]))
        gyaw = float(np.interp(ta, GP["t"], GP["yaw"]))
        ph = float(np.interp(ta, GP["t"], GP["phase"]))
        amp = float(np.interp(ta, GP["t"], GP["amp"]))
        sL, sR = math.sin(ph), math.sin(ph+math.pi)
        # 歩行時の上下動(2/歩周期・±1.2cm)+ わずかな前傾(3.5°) — 人らしさ
        # 遊脚が真下を通過する瞬間(ph=π/2, 3π/2)に体が **上がる** = 足が地面を擦らない。
        # 従来は +cos(2ph) で符号が逆(その瞬間に一番沈む)だったため、脚をほぼ伸ばした
        # 歩容にすると遊脚が床に刺さっていた。
        # 上下動は「歩いている量」だけに紐づける。旋回で持ち上げた歩幅(amp_leg)を
        # 使うと、その場で回るたびに体が上下に跳ねてしまう。
        bob = -0.016*amp*math.cos(2.0*ph)
        lean = 0.030*amp                                    # pitch/2 ≈ 3.4°
        # 体幹 yaw は後で決める(視線目標が分かってから)。
        # ★ 歩行中は従来 `_BODY["yaw"] = gyaw` と **即代入** していたため、amp が 0.25 を
        #   跨いだ瞬間に最大 40°(=首の不感帯ぶん)を一気に回る「瞬間転向」が出ていた。
        #   歩行中も速度制限つきで追う。
        if _BODY["yaw"] is None:
            _BODY["yaw"] = gyaw
        if amp > 0.25:
            _e0 = (gyaw - _BODY["yaw"] + math.pi) % (2*math.pi) - math.pi
            _BODY["yaw"] += math.copysign(min(BODY_RATE_WALK/FPS, abs(_e0)), _e0)
        byaw = _BODY["yaw"]
        cy, sy = math.cos(byaw/2), math.sin(byaw/2)
        dat.qpos[GB:GB+3] = [gx, gy, STAND_H + bob - guest_gait.CROUCH*amp]   # 歩行で腰を沈める(膝曲げと整合)
        # quat = yaw ∘ pitch(前傾): (cy,0,0,sy)*(cp,0,sp,0)
        dat.qpos[GB+3:GB+7] = [cy*1.0 - 0, -sy*lean, cy*lean, sy*1.0]
        q = dat.qpos[GB+3:GB+7]; n = math.sqrt(sum(v*v for v in q)); dat.qpos[GB+3:GB+7] = [v/n for v in q]
        def J(k, v):
            if k in JID: dat.qpos[JID[k]] = v
        # ★ その場で向きを変えるときも足を踏み替える。従来は amp が「並進速度」だけから
        #   決まっていたので、体だけ回って **両足が地面に貼り付いたまま** だった。
        #   1 フレーム前の回頭量を「足が円弧上を動く距離」に換算して歩容へ足す。
        # 回頭量は **平滑してから** 使う。生の 1 フレーム差分だと、不感帯を跨いだ瞬間に
        # 0→最大へ跳ね、歩幅と位相が階段状に動いて体が上下に震える(実測 ±1.6cm・2.3Hz)。
        _TURN["s"] += 0.12 * (abs(_TURN["rate"]) - _TURN["s"])
        _TURN["ph"] += 2.0*math.pi * (_TURN["s"] * TURN_FOOT_R) / max(guest_gait.STRIDE, 1e-3)
        amp_t = min(1.0, _TURN["s"] * FPS / TURN_FULL)       # 回頭の速さ → 歩幅
        amp_leg = max(amp, TURN_AMP * amp_t)                 # 脚(踏み替え)はこちら
        ph = ph + _TURN["ph"]
        # ── 部長の表情動作(視線/腕/相槌) ── guest_expr が連続値で組み立てる
        _lg = guest_gait.legs(ph, amp_leg)                     # 接地脚を地面に固定する歩容(滑らない)
        J("hip_l", _lg["hip_l"]); J("hip_r", _lg["hip_r"])
        J("knee_l", _lg["knee_l"]); J("knee_r", _lg["knee_r"])
        # 視線目標: 立ち止まっている間は robot の方を見る(体幹相対 yaw)
        rx, ry = float(dat.qpos[0]), float(dat.qpos[1])
        # 見る先: ①台詞に出た場所(look) ②指差し中は robot の正面 2m ③既定は robot
        if look is not None and not _los_clear(gx, gy, look[0], look[1]):
            look = None                          # 遮られた場所語は見ない → robot を見る
        if look is not None:
            lx, ly = look
        elif gmode == "point" and os.environ.get("TOUR_POI_LOOK", "0") == "1":
            _q = dat.qpos[3:7]
            _ry = math.atan2(2*(_q[0]*_q[3] + _q[1]*_q[2]), 1 - 2*(_q[2]**2 + _q[3]**2))
            lx, ly = rx + 2.0*math.cos(_ry), ry + 2.0*math.sin(_ry)
        else:
            lx, ly = rx, ry
        # ★ 頭が先・体が後: 見たい向きと体幹のズレが **首の可動域を超えたら** 体を回す。
        #   これで「まず首だけで追い、大きく外れると体ごと向き直る」人の挙動になる。
        look_dir = math.atan2(ly - gy, lx - gx)
        if amp <= 0.25:
            _e = (look_dir - _BODY["yaw"] + math.pi) % (2 * math.pi) - math.pi
            if abs(_e) > NECK_YAW_LIM:
                _BODY["yaw"] += math.copysign(min(BODY_RATE / FPS, abs(_e) - NECK_YAW_LIM * 0.5), _e)
            byaw = _BODY["yaw"]
        look_last[0] = lx; look_last[1] = ly
        want = (look_dir - byaw + math.pi) % (2 * math.pi) - math.pi
        ex, info = _expr.update(tau, amp, spk, gaze_target=want, mode=gmode)
        # ★ user model の「腕の所作」(説明/傾聴などの手振り) は既定で**行わない**。
        #   競技では user model を人がキーボード/手柄で操作する。人の操作では
        #   こうした手振りは出せないため、録画も同じ挙動 (腕=自然垂下、
        #   頭の向き/歩行の腕振りのみ) に合わせる。GUEST_ARM_EXPR=1 で従来動作。
        if os.environ.get("GUEST_ARM_EXPR", "0") == "0":
            ex["sho_l"] = ex["sho_r"] = 0.0
            ex["elb_l"] = ex["elb_r"] = -0.25
        for k, v in ex.items():
            J(k, v)
        # ★ 腕は「表情の腕」と「歩行の腕振り」を **連続にブレンド** する。
        #   従来は amp>0.05 で切り替えていたので、その瞬間に肘が -0.57→-0.25 へ跳び、
        #   「手が垂れた状態と前に上げた状態の間で跳ねる」絵になっていた。
        wg = min(1.0, max(0.0, (amp - 0.05) / 0.35))       # 0→1 の滑らかな重み
        if wg > 1e-3:
            def _cl(v, lo, hi):
                return max(lo, min(hi, v))
            gsl = -ARM*amp*sL; gsr = -ARM*amp*sR
            gel = -0.25 - ELB*amp*max(0.0, -sL); ger = -0.25 - ELB*amp*max(0.0, -sR)
            J("sho_l", _cl(ex["sho_l"]*(1-wg) + gsl*wg, guest_expr.SHO_MIN, guest_expr.SHO_MAX))
            J("sho_r", _cl(ex["sho_r"]*(1-wg) + gsr*wg, guest_expr.SHO_MIN, guest_expr.SHO_MAX))
            J("elb_l", _cl(ex["elb_l"]*(1-wg) + gel*wg, guest_expr.ELB_MIN, guest_expr.ELB_MAX))
            J("elb_r", _cl(ex["elb_r"]*(1-wg) + ger*wg, guest_expr.ELB_MIN, guest_expr.ELB_MAX))
        # 視線 yaw は **首の関節** で作る。体幹ごと回すと頭は体に対して動かないので
        # 「頭が動いていない」ように見えていた(指摘済)。首の可動域を超える分だけ体幹を回す。
        gz = info["gaze_yaw"] * info["stand"]
        neck_y = max(-NECK_YAW_LIM, min(NECK_YAW_LIM, gz))
        J("neck_yaw", neck_y)
        # 次フレームの足踏み用に、このフレームの回頭量を残す
        if _TURN["prev"] is not None:
            _TURN["rate"] = (byaw - _TURN["prev"] + math.pi) % (2*math.pi) - math.pi
        _TURN["prev"] = byaw
        byaw_last[0] = byaw; neck_last[0] = neck_y
        # 体幹の quat を確定した byaw で書き直す(冒頭では暫定値で書いてある)
        cy2, sy2 = math.cos(byaw/2), math.sin(byaw/2)
        dat.qpos[GB+3:GB+7] = [cy2*1.0, -sy2*lean, cy2*lean, sy2*1.0]
        q2 = dat.qpos[GB+3:GB+7]; n2 = math.sqrt(sum(v*v for v in q2))
        dat.qpos[GB+3:GB+7] = [v/n2 for v in q2]

# 3視点=robot追従 / 1視点=店全体 固定パノラマ(運鏡なし)
# side = 反対側から壁を越えて見下ろす中高角(旧 "mirror" az-110 は follow に近く冗長; Isaac 版と統一)。
VIEWS = [dict(az=-70, el=-13, dist=3.9, lz=0.6, follow=True,  lab="follow"),
         dict(az=115, el=-40, dist=4.6, lz=0.6, follow=True,  lab="side"),
         dict(az=-70, el=-50, dist=6.5, lz=0.6, follow=True,  lab="overhead"),
         dict(az=180, el=-88, dist=9.5, look=(4.5, 0.5, 0.0), follow=False, lab="map (fixed)"),
         dict(ego="robot", lab="robot POV"),
         dict(ego="guest", lab="manager POV")]

_font = ImageFont.truetype(FONT, 30); _fp = ImageFont.truetype(FONT, 24); _cache = {}
def wrapt(txt, dr, f, mw):
    o, c = [], ""
    for ch in txt.replace("\r", ""):
        if ch == "\n": o.append(c); c = ""; continue
        if dr.textlength(c+ch, font=f) > mw: o.append(c); c = ch
        else: c += ch
    if c: o.append(c)
    return [x for x in o if x != ""] or [""]
def overlay(text, spk):
    key = (text, spk)
    if key in _cache: return _cache[key]
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0)); dr = ImageDraw.Draw(img)
    if text and spk in ("bucho", "tencho"):
        col = (120, 200, 255) if spk == "bucho" else (150, 255, 170)
        lab = "部長" if spk == "bucho" else "店長（ロボット）"
        ls = wrapt(text, dr, _font, W-120); bh = 40+len(ls)*40+16
        dr.rectangle([0, H-bh, W, H], fill=(0, 0, 0, 210))
        dr.text((40, H-bh+8), lab, font=_fp, fill=col)
        for j, ln in enumerate(ls): dr.text((40, H-bh+42+j*40), ln, font=_font, fill=(255, 255, 255))
    a = np.array(img); _cache[key] = a; return a
def comp(bgr, rgba):
    al = rgba[:, :, 3:4].astype(np.float32)/255.0; rgb = rgba[:, :, 2::-1].astype(np.float32)
    return (bgr.astype(np.float32)*(1-al)+rgb*al).astype(np.uint8)

dat = mujoco.MjData(m); opt = mujoco.MjvOption(); ren = mujoco.Renderer(m, height=CH, width=CW)
cams = []
for V in VIEWS:
    c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FREE
    if V.get("ego"):
        cams.append(c); continue          # 一人称は毎フレーム位置を計算する
    c.azimuth = V["az"]; c.elevation = V["el"]; c.distance = V["dist"]; cams.append(c)
raw = OUT + ".raw.mp4"; writer = cv2.VideoWriter(raw, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
# ── 追従カメラを店内に留める ───────────────────────────────────────────
# 店の奥(y≈6)に robot が立つと follow(az-70/dist3.9)の視点が y≈9.4 = **後壁の外**
# へ出てしまい、壁の内側面を至近で写して画面が真っ白になる(実測 414s 中 40s)。
# 視点が壁より低いビューだけ、部屋の内側に収まるまで距離を詰める。
# 高所から見下ろすビュー(side/overhead: 視点 z=3.6/5.6)は壁を越えるので対象外。
ROOM_X = (-1.95 + 0.35, 1.95 - 0.35)      # 壁の内法 - 余裕
ROOM_Y = (-0.95 + 0.35, 8.95 - 0.35)
WALL_TOP = 1.50


_FITD = {}


def fit_dist(lx, ly, az_deg, el_deg, dist, lz, key=0):
    """視点が部屋の外へ出るなら距離を詰めて内側へ戻す(壁より高い視点はそのまま)。

    ★ 以前は 15cm 刻みで縮める while ループだったため、追従点が部屋境界を跨ぐたびに
      距離が階段状に前後し、画面が **前後に跳ねて** 見えた(実測: 往復 144 回・単帧 15cm)。
      境界までの距離を解析的に解き、さらに時間方向へ平滑して滑らかに寄せる。"""
    el = math.radians(el_deg)
    if lz - dist * math.sin(el) > WALL_TOP + 0.15:
        return dist                                   # 壁を越えて見下ろす視点
    az = math.radians(az_deg)
    fx = math.cos(el) * math.cos(az); fy = math.cos(el) * math.sin(az)
    d = dist
    if fx > 1e-6:   d = min(d, (lx - ROOM_X[0]) / fx)
    elif fx < -1e-6: d = min(d, (ROOM_X[1] - lx) / (-fx))
    if fy > 1e-6:   d = min(d, (ly - ROOM_Y[0]) / fy)
    elif fy < -1e-6: d = min(d, (ROOM_Y[1] - ly) / (-fy))
    d = max(1.8, min(dist, d))
    prev = _FITD.get(key)
    if prev is not None:
        d = prev + 0.06 * (d - prev)                      # 時間平滑
        d = prev + max(-0.02, min(0.02, d - prev))        # 1 フレーム 2cm 上限(=50cm/s)
    _FITD[key] = d
    return d


ROBOT_HEAD = m.body("torso_link").id
EGO_CAM = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "ego_view")
GUEST_FWD = [None]      # 部長の顔が向く局所軸 (最初のフレームで自動判定)
GAZE_TARGET_Z = 1.15    # m 見る対象の代表高さ(robot の頭 ≈1.2m / 棚の商品 ≈1.1m)
GUEST_HEAD = None
for _hn in ("guest_h_head", "guest_h_head_b"):   # アバター改修で h_head → h_head_b に改名 (無いと manager POV が黒)
    try:
        GUEST_HEAD = m.body(_hn).id
        break
    except Exception:  # noqa: BLE001
        continue
sm = [None]*8
nout = int(DUR*FPS)
for fo in range(nout):
    tau = fo/FPS; ta = T0 + tau
    f = min(max(int(np.searchsorted(TA, ta)), 0), len(TA)-1)
    si = bisect.bisect_right(sub_t, tau) - 1
    s = subs[si] if si >= 0 else {"text": "", "speaker": "idle"}
    # 台詞の場所語を見る: 発話開始 0.6s 後から 75% まで。残りは相手(robot)へ戻す。
    _si = max(si, 0)
    _look = None
    # ★ 場所語の共同注視は**既定 OFF** (TOUR_POI_LOOK=1 で復活)。
    #   「売り場」で仕切りの向こうを見つめ、「入口」で足元の POI へ振り返るなど、
    #   robot に背を向ける絵が繰り返し出た(利用者指摘 2件)。仕様を単純化:
    #   **立ち止まっている間は常に robot に正対**。歩行中のみ進行方向を向く。
    if os.environ.get("TOUR_POI_LOOK", "0") == "1" and SUBPOI[_si] is not None:
        _el = tau - sub_t[_si]
        if 0.6 < _el < max(1.2, SUBDUR[_si] * 0.75):
            _look = SUBPOI[_si]
    set_qpos(dat, f, ta, tau, s["speaker"], s.get("text", ""), SUBMODE[_si], _look)
    # 描画は幾何のみ必要 — mj_forward の制約ソルバは深い接触で FactorizeHessian 落ちするため呼ばない
    mujoco.mj_kinematics(m, dat); mujoco.mj_camlight(m, dat)
    bx = float(dat.qpos[0]); byv = float(dat.qpos[1])
    canvas = np.zeros((H, W, 3), np.uint8)
    for vi, V in enumerate(VIEWS):
        c = cams[vi]
        if V.get("ego"):
            # ── 一人称: 目の位置に自由カメラを置き、その向きへ見る ──
            #   MuJoCo の自由カメラは lookat から距離 dist だけ後ろに目が来るので、
            #   lookat = 目 + d*視線方向 とすれば目の位置が一致する。
            if V["ego"] == "robot":
                # ロボットは **シーン付属の ego_view カメラ** をそのまま使う
                # (自前で目の位置を作ると自分の胴体の内側を写してしまう)。
                c.type = mujoco.mjtCamera.mjCAMERA_FIXED
                c.fixedcamid = EGO_CAM
                ren.update_scene(dat, camera=c, scene_option=opt)
                cell = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
                cv2.putText(cell, V["lab"], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 220, 255), 2)
                r, cc = divmod(vi, COLS); canvas[r*CH:(r+1)*CH, cc*CW:(cc+1)*CW] = cell
                continue
            if GUEST_HEAD is None:
                continue
            # 部長は動く方(articulated)の頭に合わせる。静止 mocap の user_eye は
            # 隠した剛体側に付いていて位置が合わないので使えない。
            # ★ 顔がモデル局所のどの軸を向くかは決め打ちできない(このアバターは
            #   メッシュの作られ方で ±x/±y のどれか)。頭の回転行列と「robot の方向」を
            #   突き合わせて最も近い軸を **1 度だけ** 判定し、以後それを正面として使う。
            R = dat.xmat[GUEST_HEAD].reshape(3, 3)
            if GUEST_FWD[0] is None:
                gp = dat.xpos[GUEST_HEAD]
                w = np.array([dat.qpos[0] - gp[0], dat.qpos[1] - gp[1], 0.0])
                if np.linalg.norm(w) > 1e-6:
                    w /= np.linalg.norm(w)
                    cand = [(0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)]
                    GUEST_FWD[0] = max(cand, key=lambda c: float(np.dot(R[:, c[0]] * c[1], w)))
                else:
                    GUEST_FWD[0] = (0, 1.0)
            ax, sgn = GUEST_FWD[0]
            f = R[:, ax] * sgn
            yaw = math.atan2(f[1], f[0])
            eye = dat.xpos[GUEST_HEAD].copy()
            eye[0] += 0.20 * math.cos(yaw); eye[1] += 0.20 * math.sin(yaw); eye[2] += 0.17
            # 俯角は **今見ている物の高さ** から決める。固定 -6° だと目線(1.68m)より
            # ずっと低い robot の頭(約1.2m)が画面の下端に切れてしまう。
            _hx = look_last[0] - eye[0]; _hy = look_last[1] - eye[1]
            _hd = max(math.hypot(_hx, _hy), 0.4)
            pit = max(math.radians(-35.0), min(math.radians(5.0),
                                               math.atan2(GAZE_TARGET_Z - eye[2], _hd)))
            dd = 0.35
            fx = math.cos(pit)*math.cos(yaw); fy = math.cos(pit)*math.sin(yaw); fz = math.sin(pit)
            c.lookat[:] = [eye[0] + dd*fx, eye[1] + dd*fy, eye[2] + dd*fz]
            c.azimuth = math.degrees(yaw); c.elevation = math.degrees(pit); c.distance = dd
            ren.update_scene(dat, camera=c, scene_option=opt)
            cell = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
            cv2.putText(cell, V["lab"], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 220, 255), 2)
            r, cc = divmod(vi, COLS); canvas[r*CH:(r+1)*CH, cc*CW:(cc+1)*CW] = cell
            continue
        if V["follow"]:
            if sm[vi] is None: sm[vi] = [bx, byv]
            sm[vi][0] += 0.12*(bx - sm[vi][0]); sm[vi][1] += 0.12*(byv - sm[vi][1])
            c.lookat[:] = [sm[vi][0], sm[vi][1], V["lz"]]
            c.distance = fit_dist(sm[vi][0], sm[vi][1], V["az"], V["el"], V["dist"], V["lz"], key=vi)
        else:
            c.lookat[:] = list(V["look"])            # 固定(運鏡なし)
        ren.update_scene(dat, camera=c, scene_option=opt)
        cell = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
        cv2.putText(cell, V["lab"], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 220, 255), 2)
        r, cc = divmod(vi, COLS); canvas[r*CH:(r+1)*CH, cc*CW:(cc+1)*CW] = cell
    canvas = comp(canvas, overlay(s["text"], s["speaker"]))
    cv2.putText(canvas, TITLE, (16, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (240, 240, 240), 2)  # y=56: セルラベル(y=24)と重ならない
    writer.write(canvas)
writer.release()
print(f"[mv] {nout} frames = {DUR:.1f}s", flush=True)

track = np.zeros(int((DUR+1.0)*SR), np.int32)   # int32 累算(相槌など重ね録りで int16 が回り込むのを防ぐ)
for a in tl["audio"]:
    off = a["t_abs"] - T0
    if off < 0 or off > DUR: continue
    try:
        w = wave.open(a["wav"], "rb"); pcm = np.frombuffer(w.readframes(w.getnframes()), np.int16); w.close()
        if os.path.basename(a["wav"]).startswith("bc_"):
            pcm = (pcm.astype(np.int32) * 0.55).astype(np.int32)   # 相槌は背景レベル(抢话に聞こえない)
        st = int(off*SR); en = min(st+len(pcm), len(track)); track[st:en] += pcm[:en-st]
    except Exception as e: print("aud", e)
track = np.clip(track, -32768, 32767).astype(np.int16)
mixw = OUT + ".mix.wav"; ww = wave.open(mixw, "wb"); ww.setnchannels(1); ww.setsampwidth(2); ww.setframerate(SR); ww.writeframes(track.tobytes()); ww.close()
r = subprocess.run(["ffmpeg", "-y", "-i", raw, "-i", mixw, "-c:v", "libopenh264", "-b:v", "6M",
                    "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "128k", "-shortest", OUT], capture_output=True, text=True)
if r.returncode == 0:
    os.remove(raw); os.remove(mixw); print(f"[mv] wrote {OUT} ({DUR:.1f}s)")
else:
    print("[mv] ffmpeg FAILED:\n", r.stderr[-800:])
