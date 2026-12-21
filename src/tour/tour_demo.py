#!/usr/bin/env python3
"""tour_demo.py — **公式 (unitree_rl_mjlab) スタック**で案内ツアーを走らせ perf_dir を作る。

tour_perform.py の gear-sonic 版と同じ成果物 (traj.npz + timeline.json) を出すので、
そのあとの `user_avatar.py` (部長の随伴軌跡) と `multiview_render.py` (店舗シーン +
user model の 2x2 多視点 MP4) は **そのまま使える**。

gear-sonic 版との違いは駆動層だけ:

  | 層 | gear-sonic 版 (tour_perform.py) | 公式版 (本ファイル) |
  |---|---|---|
  | 移動 | ZMQ 5556 pose stream + GridNavigator | 仮想リモコン UDP + `mjlab_move.MjlabMover` |
  | 身振り | ZMQ 5556 に姿勢列を流す | `rt/arm_sdk` (実機と同一プロトコル) |
  | 位置帰還 | ZMQ 5560 b"gt" | 同左 (sim の UDP テレメトリ、`--gt-url` で ZMQ も可) |
  | 録画入力 | sim の b"gt"/b"xq" | 同一 (mjlab_sim.py --gt-zmq-port 5560) |

前提:
    bash scripts/core/run_sim.sh --gt-zmq-port 5560     # 端末1
    bash scripts/core/run_deploy.sh                       # 端末2

使い方:
    PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
    $PY src/tour/tour_demo.py /tmp/tour12_content /tmp/tour_demo_perf
環境変数:
    TOUR_NAV_ONLY=1   対話を省いて移動+身振りだけ (~90s。パイプライン検証用)
    TOUR_LIVE=1       店長の返答を gpt-realtime で実時間生成 (既定 OFF=台本の間だけ取る)
    TOUR_HOLD=0       身振り中の定点保持を切る (既定 ON)
"""

import json
import math
import os
import subprocess
import sys
import threading
import time
import wave

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import joystick_link as jl                  # noqa: E402
import mjlab_move                        # noqa: E402
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl", "tests"))
from fidelity_probe import Link             # noqa: E402  (rt/arm_sdk の publisher)
sys.path.insert(0, os.path.join(REPO, "src", "user_avatar"))
import user_avatar as ua                    # noqa: E402  (Follower = 部長の随伴モデル)


class GuestAware:
    """**robot が部長の居場所を把握する**ための実時間トラッカ。

    録画時に部長軌跡を作る `user_avatar.Follower` を、演技中も同じパラメータで
    並走させる(入力は robot の GT 位置のみ・決定論的)。よって robot が「部長の方を
    向いた」向きは、あとで描画される部長の実位置と一致する。

    これが無いと robot は航点ごとの固定角を向くだけで、部長がどこに居ようが
    無関係な方を向く = 「独立して動いてる」ように見えていた。"""

    def __init__(self, mover, hz=20.0):
        self.mv = mover
        self.f = ua.Follower()
        self.dt = 1.0 / hz
        self.g = None                       # (gx, gy) 部長の推定位置
        self.log = []                       # (t, x, y, yaw, amp, phase) — 描画へそのまま渡す
        self._stop = False
        self.th = threading.Thread(target=self._loop, daemon=True)
        # ★ ライブビューアの部長 (mjlab_sim GuestDrive, UDP 5572) にも随伴を流す
        #   (2026-08-19)。従来は録画 (guest.npz) 専用の内部計算で、実行中の
        #   MuJoCo 窓では部長が突っ立ったままだった。sim が居なければ黙って無視。
        import socket as _sock  # noqa: PLC0415
        self._push = _sock.socket(_sock.AF_INET, _sock.SOCK_DGRAM)

    def _loop(self):
        import json as _json  # noqa: PLC0415
        last = time.time()
        n = 0
        while not self._stop:
            st = self.mv.state(timeout=0.5)
            now = time.time()
            if st is not None:
                gx, gy, gyaw, amp, ph = self.f.step(st["pos"][0], st["pos"][1], now - last)
                self.g = (gx, gy)
                self.log.append((now, gx, gy, gyaw, amp, ph))
                try:
                    self._push.sendto(_json.dumps({"cmd": "goto", "x": gx, "y": gy}).encode(),
                                      ("127.0.0.1", 5572))
                    if n % 5 == 0:      # 向きは 4Hz で十分
                        self._push.sendto(_json.dumps(
                            {"cmd": "face", "yaw": float(gyaw)}).encode(),
                            ("127.0.0.1", 5572))
                    n += 1
                except OSError:
                    pass
            last = now
            time.sleep(self.dt)

    def start(self):
        st = self.mv.state(timeout=2.0)
        if st is not None:
            self.f.start(st["pos"][0], st["pos"][1])
            self.g = (self.f.gx, self.f.gy)
        self.th.start()

    def stop(self):
        self._stop = True

    def save(self, path):
        """演技中に実際に使った部長軌跡を guest.npz として書く。

        robot はこの軌跡を見て向きを決めたので、描画も同じ軌跡を使わないと
        「部長の居ない方を向いている」絵になる。live=True で user_avatar.py の
        幾何再導出を抑止する(同ファイルの既存フラグ)。"""
        import numpy as np
        if len(self.log) < 10:
            return False
        a = np.asarray(self.log, np.float64)
        yaw = np.unwrap(a[:, 3])
        np.savez(path, t=a[:, 0], x=a[:, 1], y=a[:, 2], yaw=yaw,
                 amp=a[:, 4], phase=a[:, 5], live=True,
                 lag=float(self.f.D), stride=float(self.f.stride))
        return True

    def facing_deg(self):
        """robot が今いる場所から見た **部長の方角**[deg]。取れなければ None。"""
        st = self.mv.state(timeout=0.5)
        if st is None or self.g is None:
            return None
        return math.degrees(math.atan2(self.g[1] - st["pos"][1], self.g[0] - st["pos"][0]))

    def describe(self):
        """部長の**相対位置**を日本語一文で返す(対話 LLM へ渡す用)。

        従来は「いま○○に居ます」と robot 自身の場所しか渡しておらず、相手が
        どこに立っているか・こちらを見ているかは対話に反映されていなかった。
        なお位置は sim の真値(GuestAware)から取る。実機では camera/LiDAR で
        人物検出して同じ形の情報を作る必要がある(本 sim では未実装)。"""
        st = self.mv.state(timeout=0.5)
        if st is None or self.g is None:
            return ""
        dx = self.g[0] - st["pos"][0]; dy = self.g[1] - st["pos"][1]
        dist = math.hypot(dx, dy)
        rel = math.degrees(mjlab_move.wrap_pi(math.atan2(dy, dx) - st["rpy"][2]))
        side = ("正面" if abs(rel) < 30 else "右" if rel < -30 and rel > -150
                else "左" if rel > 30 and rel < 150 else "背後")
        facing = "こちらを見ています" if abs(rel) < 45 else "少し離れた向きです"
        return f"部長は{side}約{dist:.1f}mに居て、{facing}。"

    def yaw_err_deg(self):
        """今の向きと部長方向のズレ[deg]。会話中の向き直り判定に使う。"""
        st = self.mv.state(timeout=0.5)
        if st is None or self.g is None:
            return 0.0
        want = math.atan2(self.g[1] - st["pos"][1], self.g[0] - st["pos"][0])
        return abs(math.degrees(mjlab_move.wrap_pi(want - st["rpy"][2])))

# 台本 (部長の固定台詞+TTS 音声 / 店長のフォールバック音声) は repo 同梱が既定。
# 再生成: .venv/bin/python src/tour/gen_tour12.py data/tour_content
CONTENT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, "data", "tour_content")
OUTDIR = sys.argv[2] if len(sys.argv) > 2 else "/tmp/tour_demo_perf"
NAV_ONLY = bool(os.environ.get("TOUR_NAV_ONLY"))
# ★ 店長(ロボット)の返答は **毎回その場で生成する** のが既定。
#   事前生成した台本の再生は、実時間生成が失敗したときの保険にすぎない
#   (TOUR_LIVE=0 で明示的に台本のみにもできる)。
LIVE = os.environ.get("TOUR_LIVE", "1") != "0"
# ★ 身振り中の定点保持は **既定 OFF**。
#   実測: 保持を回すと 1 身振りあたり 13 回の踏み替え(2.0/s)、切ると 5 回。
#   保持は 5.6cm ずれただけで |cmd|>0.1 を出し、ポリシーの「静止」条件
#   (gait_phase は |cmd|<0.1 で [0,0]) を破って歩行位相に入れてしまうため。
#   帧間速度クランプ + 振幅/速度を下げた今は保持なしでもドリフト 5cm 以下。
HOLD = os.environ.get("TOUR_HOLD", "0") != "0"
# 話者交代の間(ま)。実会話の応答潜時は 0.2〜0.5s 程度。従来は 0.3s 固定 + 身振り待ちで
# 実質 10 秒以上空いていた。
TURN_GAP = float(os.environ.get("TOUR_TURN_GAP", "0.35"))
# 身振りを部長の台詞の何秒前から始めるか。身振り(約8s)は返答(約5s)より長いので、
# 先行させないと返答が終わっても身振りが残り、そのまま移動に食い込んで
# 「動作したら前へ歩き出した」ように見える(実測: 14本中6本が最大1.1m移動)。
# 動作の切り詰めは **やめた**。尺は 8.1s→5.8s に縮むが、ピーク姿勢のまま返却する
# ことになり namaste/point_up/at_ease で足が動いた(実測 2〜5 回の離地・最大 61cm)。
# 「返却時に中立へ戻す」改善を入れても完全には消えない。尺より足の静止を優先。
GEST_TRIM = float(os.environ.get("TOUR_GEST_TRIM", "1.0"))
GEST_TOOL = f"{REPO}/src/motion/arm_sdk_gesture.py"
GEST_PY = f"{REPO}/extern/GR00T-WholeBodyControl/.venv_sim/bin/python"
TRAJ = f"{OUTDIR}/traj.npz"
STOPF = "/tmp/tour_demo_stop"
T0F = "/tmp/tour_demo_t0"
# 会話中に部長の方を向き直すしきい値。22°は「対面で話す」には緩く、実測で発話中の
# ズレが ±30°内 85% まで落ちた。喋る直前に必ず取り直す運用にしたので 12°まで詰める。
FACE_TOL_DEG = 12.0

# ---------------------------------------------------------------- 巡回ルート
# 格子は x∈{0..7} / y∈{-2..2} の 35 セル（丸テーブル(5,0)と玄関(0..1, -1..-2)が
# 塞がっている。ライブコンペ8間取り）。店の外周を一周する 10 停止点(~22m)。
# 各停止点で向きも作り分ける（会話は来た方向を向く）。
POIS = {
    "S0":  "入口(玄関前)",
    "S1":  "入口すぐの通路",
    "S2":  "奥棚の手前端(入口寄り)",
    "S3":  "奥棚の中央",
    "S4":  "奥棚の奥端(突き当たり寄り)",
    "S5":  "突き当たり棚の前",
    "S6":  "突き当たり棚の観客側の角",
    "S7":  "観客側の通路中央",
    "S8":  "丸テーブルの展示前",
    "S9":  "中央通路",
    "S10": "入口(見送り)",
}
# (セルoffset, 担当ターン, POI)。ターンは 12 個を 10 停止点に配る。
ROUTE = [((1, 0),  [2],     "S1"),
         ((1, 2),  [3],     "S2"),
         ((4, 2),  [4],     "S3"),
         ((7, 2),  [5],     "S4"),
         ((7, 1),  [6, 7],  "S5"),
         ((7, -2), [8],     "S6"),
         ((4, -2), [9],     "S7"),
         ((4, 0),  [10],    "S8"),
         ((2, 0),  [11],    "S9"),
         ((0, 0),  [12],    "S10")]

# ---------------------------------------------------------------- 身振り
# ★ arm_sdk_gesture.py の BLOCKED（腰pitch/頸が必要で本機では成立しない動作）を
#   絶対に入れないこと。以前の GEST_ROT には nod / deep_nod / lean_forward_interest が
#   混じっており、3 本に 1 本が「⛔ skip」で無音のまま消えていた（＝映像が寂しくなる原因）。
# ★ ここに並べるのは tests/gesture_check.py で **転倒も暴走もしない**ことを実測した動作のみ。
# 実測で合格した 22 本（tests/gesture_check.py --hold, amp=1.0）。
# 不合格で **入れてはいけない**もの: present_with_both_hands(転倒),
#   double_thumbs_up(暴走 1.0m), banzai(保持と競合して転倒)。
GEST_ROT = [
    # 既存の合格 22 本
    "welcome_arms", "point_forward", "this_way_right", "salute",
    "thumbs_up", "point_up", "shrug", "handshake_offer",
    "arms_akimbo", "point_left", "halt", "at_ease",
    "point_down", "wave", "point_back_over_shoulder", "shoulder_roll_backward",
    "hand_on_chest", "arms_open", "this_way_left", "point_right",
    "clap", "namaste",
    # 2026-08-10 追加。stand_still_bench で amp0.35/speed0.85 の実測 **踏み替え0回**。
    # 接客対話で意味のある所作を選んだ(数を数える/大きさを示す/比べる/考える等)。
    "beckon", "calm_press_down", "after_you_gesture", "balance_scale_compare",
    "chin_stroke_ponder", "show_size_large_hands", "count_one_index",
    "correction_hand_flip", "fist_palm_greeting", "traffic_wave_through",
    "whisper_come_closer",
    # 2026-08-12 追加。**振幅の基準を立ち姿勢に直した**ことで足踏みが消え、
    # 122 本中 121 本が「足の正味移動 5cm 未満」を実測(中央値 0.26cm / 転倒 0)。
    # ここに挙げたのは全て 1cm 前後で、かつ売り場の会話として意味が通る所作。
    # 計測結果は configs/motion_foot_stability.json。
    "hand_to_ear_listen", "offer_turn_palm", "present_with_both_hands",
    "rotate_object_showcase", "sweep_palm_display", "show_price_tag_palm",
    "show_size_small_hands", "size_spread_hands", "sort_items_left_right",
    "trace_rising_graph", "underline_air_emphasis", "draw_arrow_air",
    "draw_checkmark_air", "draw_circle_air", "frame_picture_hands",
    "count_five_open_hand", "tap_count_left_fingers", "finger_count_deliberate",
    "soso_hand_waggle", "temple_rub_troubled", "scratch_head_embarrassed",
    "eager_hand_rub", "please_wait_palms", "offer_change_forearm_support",
    "receive_cupped_hands", "swipe_card_pantomime", "tap_register_keys",
    "pantomime_bag_packing", "pantomime_gift_wrapping", "offer_shopping_bag",
    "scroll_screen_vertical", "tap_imaginary_screen", "shisa_kanko_point",
    "hands_together_apology", "point_to_self", "wave_off", "chop_into_palm",
    "double_thumbs_up", "check_imaginary_watch", "calm_down_pat",
    # 2026-08-24 追加: 実機で一括検証 (官方SLAM 5561 で機体漂移を実測、
    #   閾値=漂移<5cm/傾き<5deg。53/56 合格、全 56 個の完走を確認)。
    "toast_kanpai", "shh_quiet_finger", "street_interview_mic", "tip_imaginary_hat",
    "finger_count_one_two_three", "finger_heart_cheek", "mic_hold_announcement", "relief_brow_wipe",
    "jazz_hands_sparkle", "count_four_fingers", "overhead_two_hand_wave", "heart_hands_chest",
    "peek_wave", "count_two_fingers", "neck_side_stretch", "high_five_offer",
    "proud_chest_thump", "count_three_fingers", "facepalm_disappointed", "salaam_greeting",
    "chin_rest_model_pose", "count_up_fingers", "air_high_five", "overhead_heart",
    "fidget_hands_nervous", "winter_shiver_greeting", "double_v_sign_pose", "receive_award_both_hands",
    "tai_chi_cloud_hands", "triceps_stretch_right", "count_down_fingers", "double_bicep_flex",
    "happy_sway", "idle", "air_toast_kanpai", "torso_twist_swing",
    "count_seven_both_hands", "tai_chi_palm_press", "victory_v_sign", "arm_circles_small",
    "look_around_lost", "conduct_orchestra", "ribbon_cutting", "side_bend_right_arm",
    "kagami_biraki_mallet", "maru_ok_overhead", "overhead_clasp_stretch", "traffic_officer_pose",
    "summer_fan_greeting", "medal_placement", "banzai",
]
# 停止点ごとに 2 本続けて出す（1 本だけだと間延びするので）
GEST_PER_STOP = int(os.environ.get("TOUR_GEST_PER_STOP", "1"))
# 発話が終わっても身振りが残っている場合の追加待ち上限。ここを無制限にすると
# 直列時代と同じ「喋り終わってから延々と身振り」に戻るので上限を切る。
GEST_WAIT_MAX = float(os.environ.get("TOUR_GEST_WAIT", "25.0"))

# LLM(select_motion)が選んだ動作 → **実機で成立する動作**への読み替え。
# 対話生成時に店長が選ぶのは nod / lean_forward_interest / present_with_both_hands /
# bow_slight が大半だが、これらは腰pitch・頸が要る(BLOCKED)か転倒するため GEST_ROT に
# 入れられない。捨ててしまうと身振りが台詞と無関係な輪番になるので、**意味の近い
# 合格動作へ差し替えて**採用する。差し替え先はすべて gesture_check.py 合格。
# LLM(select_motion)が選んだ動作 → **実機で成立する動作**への読み替え。
# 対話生成時に店長が選ぶのは nod / lean_forward_interest / present_with_both_hands /
# bow_slight が大半だが、これらは腰pitch・頸が要る(BLOCKED)か転倒するため使えない。
# ★ 1対1で写すと「nod ばかり → hand_on_chest ばかり」になり身振りが単調になる
#   (実測: 12ターン中 hand_on_chest 5回・arms_open 3回)。**意味の近い合格動作を
#   複数持たせて巡回**し、さらに直前と同じものは避ける。
GEST_SUB = {
    # 受け止め・承知
    "nod":                     ["hand_on_chest", "at_ease", "arms_open", "thumbs_up",
                                "fist_palm_greeting", "calm_press_down"],
    "deep_nod":                ["hand_on_chest", "namaste", "fist_palm_greeting"],
    # 礼
    "bow_slight":              ["namaste", "hand_on_chest", "fist_palm_greeting"],
    "bow_45":                  ["namaste", "fist_palm_greeting"],
    # 傾聴・関心
    "lean_forward_interest":   ["arms_open", "handshake_offer", "at_ease", "whisper_come_closer"],
    # 提示・案内
    "present_with_both_hands": ["arms_open", "welcome_arms", "this_way_right", "this_way_left",
                                "after_you_gesture", "show_size_large_hands"],
    "double_thumbs_up":        ["thumbs_up", "clap"],
    "banzai":                  ["arms_open", "welcome_arms"],
    # 疑問・比較・思案
    "shrug":                   ["shrug", "arms_akimbo", "balance_scale_compare", "chin_stroke_ponder"],
    # 指し示す
    "point_forward":           ["point_forward", "traffic_wave_through", "after_you_gesture"],
    "point_right":             ["point_right", "this_way_right"],
    "point_left":              ["point_left", "this_way_left"],
    "point_up":                ["point_up", "count_one_index"],
    "beckon":                  ["beckon", "whisper_come_closer"],
}
_GEST_RR = {}      # 動作名 → 次に使う候補の番号(巡回)
_GEST_LAST = [""]  # 直前に出した動作(連続同一を避ける)


def gest_for_turn(t):
    """その回の台詞に対して店長(LLM)が選んだ動作を、成立する動作へ写して返す。

    同じ LLM 選択が続いても別の動作が出るよう巡回し、直前と同じなら次の候補へ送る。"""
    for g in (t.get("gestures") or []) + ([t["motion"]] if t.get("motion") else []):
        cands = GEST_SUB.get(g, [g])
        cands = [c for c in cands if c in GEST_ROT]
        if not cands:
            continue
        i = _GEST_RR.get(g, 0)
        for k in range(len(cands)):
            pick = cands[(i + k) % len(cands)]
            if pick != _GEST_LAST[0] or len(cands) == 1:
                _GEST_RR[g] = (i + k + 1) % len(cands)
                _GEST_LAST[0] = pick
                return pick
    return None

# 移動パラメータ: 速度を上げても総時間は縮まらない(区間頭の旋回と待ちが支配的)ので、
# 直進速度は「見た目が速い」0.5、旋回は 0.9、固定待ちは mjlab_move 側で削った。
# 実測: vx0.35/wz0.6=79s・4.1cm → vx0.5/wz0.9 で歩きが速く見え、誤差は 7cm 前後。
# 速度は mjlab_move の速度段 (MJLAB_SPEED=1..7, ツアー既定 4) を使う。
# 歩行/旋回の速度段。既定を L3(vx0.55/wz0.90) から **L4(vx0.70/wz1.00)** へ。
# 停止待ちも 0.20/0.35 → 0.15/0.25 と短くなるので、区間あたりの待ちも減る。
# 精度は実測で 4.6cm → 6cm 台に僅かに悪化するが、見た目のテンポを優先。
SPEED_LEVEL = os.environ.get("MJLAB_SPEED", "4")
# 身振りの緩入/返却/再生速度。既定を詰めてテンポを上げた (従来 1.0/1.0/1.0)。
# ★ 身振りは「足を動かさない」ことを最優先に調整した(実測ベンチ stand_still_bench.py)。
#   speed 0.85 / amp 0.55 / 緩入・返却 1.0s + 帧間速度クランプ + 身振り前の接地待ち
#   (wait_planted) で、最も揺れる 6 動作
#   (at_ease/wave/namaste/clap/point_up/welcome_arms) が **踏み替え 0 回・足の移動 1cm・
#   ドリフト 1cm**。従来値(1.0/1.0/0.6/0.5)では 1 動作 13 回踏み替えていた。
#   なお speed 1.0 / ramp 0.8 まで速めると wave/namaste/point_up が再発する(実測)。
GEST_ENTRY = float(os.environ.get("TOUR_GEST_ENTRY", "1.0"))
GEST_EXIT = float(os.environ.get("TOUR_GEST_EXIT", "1.0"))
GEST_SPEED = float(os.environ.get("TOUR_GEST_SPEED", "0.85"))
# ★ 実測: 足踏みを決めるのは **振幅** で、速度ではない。
#   amp 0.55 / 0.45 は臨界(同じ条件で 0〜7 回とばらつく)、amp 0.45 を速度 0.65 まで
#   落としても 7 回出る。…という旧方針 (一律 0.35) は「上半身は自由に・全振幅で」の
#   要件で廃止した。既知の動作は configs/motion_amp.json の実測値 (原則 1.0、
#   物理的に成立しない動作だけ実測で例外) を使い、**表に無い動作 (実時間生成など) は
#   無制限 = 1.0** で再生する。未知動作の安全網は下の escape catcher (走り出したら
#   振幅を即最小へ落として誤認の源を断つ) が受け持つ。
GEST_AMP = float(os.environ.get("TOUR_GEST_AMP", "1.0"))
GEST_VMAX = float(os.environ.get("TOUR_GEST_VMAX", "4.0"))   # rad/s 帧間速度上限
# 振幅ガバナ: 機体が動き出したら振幅を絞る(閉ループ)。動作ごとの個別調整が要らなくなる。
GOV_V = float(os.environ.get("TOUR_GOV_V", "0.06"))       # m/s これを超えたら絞る
GOV_TILT = float(os.environ.get("TOUR_GOV_TILT", "0.12"))  # rad 機体の傾き
GOV_MIN = float(os.environ.get("TOUR_GOV_MIN", "0.25"))    # 絞る下限
# escape catcher: 身振り開始位置から GOV_CATCH [m] 以上流されたら「ポリシーが誤認して
# 歩き出した」と断定し、以後この身振りの間は振幅を GOV_MIN に固定する (ラッチ)。
# 安定な動作は 5cm も動かないので誤発火しない。表に無い実時間生成動作の暴走上限を
# ~GOV_CATCH+数歩 に抑えるための、動作を選ばない安全網。
GOV_CATCH = float(os.environ.get("TOUR_GOV_CATCH", "0.15"))
# station keeper: escape catcher (GOV_CATCH=15cm) が発動した時だけ、錨点へ戻す速度
# 指令を 10Hz で出し、KEEP_RELEASE 以内へ戻ったら解放する。動作を選ばない実時間補正。
# ★介入条件を catcher と同一にするのが肝★ 8cm の独立死区で試したところ、境界付近の
# 指令が ≈0.10 m/s とポリシーの静止条件 |cmd|<0.1 の門前に張り付き歩行位相を起こして
# しまい、通し 120 本で安定動作まで 5〜10cm 汚染された (7月の常時 hold と同じ病)。
# 介入したら指令は 0.12 m/s 以上 (門を明確に越えて「歩いて戻る」意思表示) にする。
KEEP_RELEASE = float(os.environ.get("TOUR_KEEP_RELEASE", "0.05"))  # m 解放距離
KEEP_K = float(os.environ.get("TOUR_KEEP_K", "1.2"))               # 1/s Pゲイン
KEEP_VMIN = float(os.environ.get("TOUR_KEEP_VMIN", "0.12"))        # m/s 指令下限
KEEP_VMAX = float(os.environ.get("TOUR_KEEP_VMAX", "0.25"))        # m/s 指令上限
GEST_LOG = []      # [{"name","t0","t1"}] 身振り区間(あとで踏み替え/前進を厳密に測るため)
GEST_LOCK = threading.Lock()   # arm_sdk は 1 本しか流せない(二重再生の防止)

# ---------------------------------------------------------------- 台本(店長側)
# realtime 対話を使わない場合の店長の返答（字幕のみ。音声は部長の固定 wav だけ）。
TENCHO_SCRIPT = {
    1:  "はい、清水です。初めまして。",
    2:  "はい。それでは、店内をご案内いたします。",
    3:  "奥はこちらの長い棚が続いています。どうぞ、ご覧ください。",
    4:  "そうですね、流れは作れます。ただ、外を通るお客様からは、この奥は見えないのです。",
    5:  "はい。お客様がどこで足を止めるかは、毎日この目で見ております。",
    6:  "確かに広さはあります。ただ、ここは店の一番奥で、外からは完全に死角になるのです。",
    7:  "新製品は入口の正面に置きたいのです。一度、外からの見え方をご覧いただけますか。",
    8:  "そうなんです。こちら側から店内をご覧ください。",
    9:  "はい。ですので入口の正面に置けば、通りを歩くお客様の目に必ず入るのです。",
    10: "そのお考えは分かります。ただ、このテーブルは外からは見えず、山積みですと手に取りにくいのです。",
    11: "ありがとうございます。それでは、入口までお送りいたします。",
    12: "ありがとうございます。明日の開店までに、入口正面へ整えておきます。",
}

subs, audio = [], []


def sub(text, spk, t=None):
    subs.append({"t_abs": t or time.time(), "text": text, "speaker": spk})
    if text:                                    # 台詞を端末にも流す (観戦用)
        label = {"bucho": "👤 部長", "tencho": "🤖 店長"}.get(spk, spk)
        print(f"{label}: {text}", flush=True)


def say(w, t=None):
    audio.append({"t_abs": t or time.time(), "wav": w})
    # ★ 実時間再生 (2026-08-21)。従来この関数は録画合成 (burn_subs_audio) 用の
    #   記録だけで、ライブ実行は**無音**だった (利用者報告)。スピーカーへも流す。
    #   TOUR_MUTE=1 で従来どおり無音にできる。呼び出し側が尺ぶん sleep するので
    #   非同期再生 (Popen) で時間軸はそのまま。
    if os.environ.get("TOUR_MUTE", "0") != "1" and w and os.path.exists(w):
        try:
            subprocess.Popen(["aplay", "-q", w],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except FileNotFoundError:
            pass                                # aplay が無い環境では字幕のみ


def wdur(path):
    try:
        with wave.open(path) as f:
            return f.getnframes() / float(f.getframerate())
    except Exception:
        return 0.0


# ---- 身振り再生 (プロセス内) ----
# 実装は src/mjlab_ctrl/gesture_player.py へ抽出 (2026-08-17)。参賽者向け
# Robot API (api.py) が tour 一式に依存しないため。ここは従来名を再輸出する。
from gesture_player import (            # noqa: E402
    GEST_LOCK, GEST_LOG, ensure_idle_hold, wait_planted,
    play_gesture, _load_motion, _MOTION_CACHE, _gesture_link,
    _motion_amp, _motion_speed)


def main() -> int:
    os.makedirs(OUTDIR, exist_ok=True)
    for f in (STOPF, T0F):
        try:
            os.remove(f)
        except OSError:
            pass

    # ---- 真値ロガー (gear-sonic 版と同じ。5560 の b"gt"/b"xq" を録る) ----
    logp = subprocess.Popen([sys.executable, f"{os.path.dirname(os.path.abspath(__file__))}"
                             f"/tencho_diag_log.py", "--out", TRAJ, "--stop-file", STOPF,
                             "--t0-file", T0F, "--max-sec", "900"])

    # ---- 店の格子 → world 座標 (静的 JSON。再生成は make_waypoints.py 同様に主催者側) ----
    _sg = json.load(open(os.path.join(REPO, "configs", "store_grid.json")))
    grid = {tuple(int(t) for t in k.split(",")): tuple(v) for k, v in _sg["cells"].items()}
    waypoints = _sg["waypoints"]
    ent = waypoints["entrance"]
    ex, ey = ent["xi"], ent["yi"]

    def cell_world(dx, dy):
        key = (ex + dx, ey + dy)
        return grid.get(key)

    # ---- 公式スタックに接続 ----
    js = jl.MjlabJoystick()
    if not js.wait_ready(timeout=60):
        print("[tour] ⚠ 公式 sim の仮想リモコンに到達できません", flush=True)
        open(STOPF, "w").close(); return 1
    if not js.wait_for_ctrl(timeout=60):
        print("[tour] ⚠ 公式 g1_ctrl の lowcmd が見えません", flush=True)
        open(STOPF, "w").close(); return 1
    mover = mjlab_move.MjlabMover(rate_hz=20.0, verbose=False,
                                        speed_level=int(SPEED_LEVEL) if SPEED_LEVEL else None)
    if not mover.wait_ready(timeout=30):
        print("[tour] ⚠ テレメトリ未受信", flush=True)
        open(STOPF, "w").close(); return 1
    print(f"[tour] 公式スタック接続 OK (速度段 L{mover.prof['level']} "
          f"vx={mover.prof['vx']} wz={mover.prof['wz']}) — 起立させます", flush=True)
    # ★開始前に必ず原点へ復帰させる。直前のテスト等でロボットが移動したまま
    #   ツアーを始めると、開場の立ち位置(入口ドア)がずれる (実測: x=3.33 で録画された)。
    try:
        mover.js.reset()
        time.sleep(0.8)
    except Exception:  # noqa: BLE001
        pass
    if not mover.startup(stand_settle=3.0, settle=2.5):
        print("[tour] ⚠ 起立に失敗", flush=True)
        open(STOPF, "w").close(); return 1
    st = mover.state()
    print(f"[tour] 起立完了 pos=({st['pos'][0]:+.2f},{st['pos'][1]:+.2f}) z={st['pos'][2]:.3f}",
          flush=True)
    ensure_idle_hold()

    # ---- 台本 ----
    turns = {}
    if not NAV_ONLY:
        try:
            turns = {t["i"]: t for t in json.load(open(f"{CONTENT}/dialogue.json"))}
            for t in turns.values():
                t["bwav"] = f"{CONTENT}/bucho_{t['i']}.wav"
                t["bdur"] = wdur(t["bwav"])
                # 店長 wav は生成時の絶対パスの場合がある → CONTENT 相対で解決
                w = t.get("wav")
                if w and not os.path.exists(w):
                    t["wav"] = os.path.join(CONTENT, os.path.basename(w))
        except Exception as e:  # noqa: BLE001
            print(f"[tour] ⚠ 台本読込失敗({e}) — NAV_ONLY に落とします", flush=True)
            turns = {}
    ld = None
    if LIVE and turns:
        try:
            from live_dialogue import LiveDialogue
            ld = LiveDialogue()
            print("[tour] LIVE — 店長の返答を gpt-realtime で実時間生成", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[tour] ⚠ live dialogue 不可({e}) — 台本の間だけ取ります", flush=True)

    gi = [0]

    def face_guest():
        """部長の方へ向き直る(ズレが大きいときだけ)。"""
        if aware is None:
            return
        e = aware.yaw_err_deg()
        if e > FACE_TOL_DEG:
            fd = aware.facing_deg()
            if fd is not None:
                print(f"[tour]   ↻ 部長の方へ向き直り ({e:.0f}°ズレ → {fd:+.0f}°)", flush=True)
                mover.turn_to(fd, hold=0.15)

    # ── 誘導句 (2026-08-21 利用者要望: 移動が無言で「付いてきて」が無い) ──
    # 各区間の歩き出しに店長の固定誘導句を輪番で流す。data/tour_content/guide.json
    # (事前 TTS) なので LIVE でも台本モードでも遅延ゼロで鳴る。
    try:
        _GUIDES = json.load(open(f"{CONTENT}/guide.json"))
    except Exception:  # noqa: BLE001
        _GUIDES = []
    _guide_i = [0]

    def guide_line():
        if NAV_ONLY or not _GUIDES:
            return
        g = _GUIDES[_guide_i[0] % len(_GUIDES)]
        _guide_i[0] += 1
        tg = time.time()
        sub(g["text"], "tencho", t=tg)
        say(os.path.join(CONTENT, g["wav"]), t=tg)
        time.sleep(float(g.get("dur", 2.5)) + 0.2)   # 言い終えてから部長が話す

    def talk_bucho(i, wait=True):
        """部長の台詞を流す。**移動と同時に呼べる**ように待ちを分離してある。

        """
        t = turns.get(i)
        if t is None:
            return 0.0
        tb = time.time()
        sub(t["bucho"], "bucho", t=tb)
        say(t["bwav"], t=tb)
        dur = max(t["bdur"], 1.0)
        if wait:
            time.sleep(dur + TURN_GAP)
        return dur

    def _gen_reply(t, poi_key, moving=False, next_poi=None):
        """店長返答の生成を**非同期に開始**する (発話/移動と並行させるための分離)。

        プロンプトに現在の状態 (停止中/移動中・並行動作の有無) を渡す。
        next_poi があれば「返答の結びで次の場所へ誘う」よう指示する — 移動は
        店長自身の台詞が宣言してから始まる (2026-08-21 利用者要望: 台詞と移動を
        因果で結ぶ。独立の決まり文句は不自然)。"""
        _where = aware.describe() if aware is not None else ""
        state = (f"いま{POIS.get(poi_key, '次の場所')}へ移動しながら話しています"
                 if moving else f"いま{POIS.get(poi_key, '店内')}に停止しています")
        busy = "身振りを再生中です。" if GEST_LOCK.locked() else ""
        invite = ""
        if next_poi:
            invite = (f"返答の結びに、次の目的地「{next_poi}」へ部長を誘う一文を"
                      f"自分の言葉で必ず添えてください"
                      f"(「では次は{next_poi}へご案内します。こちらへどうぞ」の趣旨。"
                      f"場所名は自然な言い方に言い換えて構いません)。")
        return ld.say_now(f"部長:「{t['bucho']}」\n"
                          f"状態: {state}。{busy}{_where}"
                          f"歩行中・身振り中に話して構いません。"
                          f"部長の提案に答えてください(1〜2文)。{invite}",
                          out_wav=f"{OUTDIR}/turn_{t['i']}.wav")

    def talk(i, poi_key, n_gest=None, skip_bucho=False, pre=None, next_poi=None):
        """1 ターン: 部長の台詞(固定 wav) → 店長の返答 → 身振り(発話と同時)。

        skip_bucho=True は「部長の台詞は移動中にもう流し終えている」場合。"""
        t = turns.get(i)
        if t is None:
            return
        if not skip_bucho:
            face_guest()
            # ★ 返答の生成は部長の発話と**並行**に走らせる。
            #   旧実装は発話終了後に生成開始 → 応答まで数秒の沈黙が挟まっていた。
            if ld is not None and pre is None:
                pre = _gen_reply(t, poi_key, next_poi=next_poi)
            talk_bucho(i)

        # 店長の返答。優先順位:
        #   1. TOUR_LIVE=1 の実時間生成が成功したらそれ
        #   2. content/dialogue.json の事前生成(**DSLC8 プロンプトで生成済 + TTS 音声あり**)
        #   3. 最後の砦の台本(字幕のみ)
        # 以前は 2 を使わず 3 に落ちていたため、店長だけ無音で内容も旧シナリオだった。
        tr = time.time()
        reply, rwav, rdur = "", "", 0.0
        if ld is not None:
            h = pre if pre is not None else _gen_reply(t, poi_key, next_poi=next_poi)
            txt, has, dur = ld.wait_done(h, timeout=25.0, fallback="")
            if has and txt:
                reply, rwav, rdur = txt, f"{OUTDIR}/turn_{i}.wav", dur
                if h.get("motion"):          # 実時間で選ばれた動作を採用
                    t = dict(t); t["gestures"] = [h["motion"]]
            else:
                print(f"[tour] ⚠ 実時間生成に失敗 — 台本へフォールバック (turn {i})", flush=True)
        if not reply and t.get("tencho"):
            reply = t["tencho"]
            if t.get("wav") and os.path.exists(t["wav"]):
                rwav, rdur = t["wav"], float(t.get("dur") or wdur(t["wav"]))
        if not reply:
            reply = TENCHO_SCRIPT.get(i, "")
        # ── 身振りは **返答の音声と同時に** 出す ──────────────────────────
        # 従来は「喋り終わってから身振り」を直列に回していたため、身振りだけで
        # 全体の 51%(263s)を占め、発話と身振りの重なりはわずか 1 秒だった。
        # 人は話しながら手を動かす。ここで並行させると尺が半分近くになる。
        n = GEST_PER_STOP if n_gest is None else n_gest
        seq = []
        g0 = gest_for_turn(t)
        if g0 and g0 not in seq:
            seq.append(g0)
        while len(seq) < n:
            g = GEST_ROT[gi[0] % len(GEST_ROT)]
            gi[0] += 1
            if g not in seq:
                seq.append(g)

        gdone = threading.Event()

        def _gestures():
            try:
                for g in seq:
                    print(f"[tour]   身振り: {g}", flush=True)
                    # mover=None: 走行(次区間の goto)と重なっても keeper が
                    # 干渉しない純腕ストリーム。歩行+身振りの併用は v4 ポリシーで
                    # 実測済 (walk_gesture_test 6/6)。
                    play_gesture(g, None)
            finally:
                gdone.set()

        # ★ 喋り出す **直前** に、まず部長の方を向く。
        #   到着時に向き直っても、その後の実時間生成に数秒かかる間に部長は随伴して
        #   動くので、話し始める頃には向きがずれている(実測: 発話中の向きズレが
        #   中央 3°→5°、±30°内 100%→85% に悪化)。
        #   ※ 順序が重要: 身振りより **先** に回すこと。身振り側の wait_planted は
        #     ゼロ速度を送るので、同時に走らせると旋回が打ち消される。
        face_guest()
        gth = threading.Thread(target=_gestures, daemon=True)
        gth.start()                            # 向き直ってから、発話と同時に身振り
        tr = time.time()
        if reply:
            sub(reply, "tencho", t=tr)
            if rwav:
                say(rwav, t=tr)
            time.sleep(max(rdur, 0.8))         # 音声が終わるまで
        # ★ 必ず終わるまで待つ。以前は上限 3〜6s で打ち切っていたため、身振りの
        #   終わり際に次の goto が走り出し、機体が 1.04m/s で歩いて「動作したら
        #   前進した」ように見えていた(実測: namaste 3本で 80〜93cm)。
        # 身振りの完了は待たない(最大 1s の猶予のみ)。残りは次の移動と重ねて再生される
        # (歩行+身振り併用は安定と実測済)。「全部終わってから次」の直列感を断つ。
        gdone.wait(timeout=1.0)
        sub("", "idle")

    t_start = time.time()
    sub("", "idle")
    time.sleep(1.0)
    aware = GuestAware(mover)          # robot が部長の居場所を把握する
    try:
        aware.start()
        print(f"[tour] 部長トラッカ開始 guest≈{aware.g}", flush=True)
    except Exception as e:  # noqa: BLE001
        print("[tour] ⚠ 部長トラッカ起動失敗 — 固定向きで続行:", e, flush=True)
        aware = None
    # ★ 航点間が直進できるかを**事前に判定**する。塞がる区間には迂回点を挿入する
    #   (現レイアウトでは全区間 直進可 = 迂回不要。将来 什器を動かしたときの保険)。
    _pts = [(0.0, 0.0)] + [cell_world(w[0][0], w[0][1]) or (0.0, 0.0) for w in ROUTE]
    _nb = sum(0 if mjlab_move.path_clear(a, b) else 1 for a, b in zip(_pts, _pts[1:]))
    print(f"[tour] 経路検査: {len(_pts)-1} 区間中 直進可 {len(_pts)-1-_nb} / 要迂回 {_nb} "
          f"(余裕 {mjlab_move.CLEAR_R}m)", flush=True)
    print("[tour] === 案内開始 ===", flush=True)

    if turns:
        # S0: 入口で挨拶。結びで最初の目的地へ誘ってから歩き出す
        talk(1, "S0", next_poi=(POIS.get(ROUTE[0][2]) if ROUTE else None))
    prev = (0, 0)
    errs = []
    for _ri, (dxy, turn_ids, poi_key) in enumerate(ROUTE):
        # この停留の**最後の返答**が次の目的地へ誘う (台詞→移動の因果を作る)
        next_label = POIS.get(ROUTE[_ri + 1][2]) if _ri + 1 < len(ROUTE) else None
        w = cell_world(dxy[0], dxy[1])
        if not w:
            print(f"[tour] ⚠ セル{dxy}が grid に無い — スキップ", flush=True)
            continue
        # 向きは到着後に**部長の実位置**を見て決める(下)。ここでは移動のみ。
        face = None
        print(f"[tour] → {poi_key} {POIS.get(poi_key, '')} "
              f"world({w[0]:+.2f},{w[1]:+.2f})", flush=True)
        # ★ 移動と部長の発話を **同時** に走らせる。部長は随伴しながら話しかけるので
        #   これが自然で、しかも尺が縮む(従来は移動 57s と発話 136s がほぼ完全に直列で、
        #   重なりは 1 秒しか無かった)。身振りは移動と重ねない(前進に見えるため)。
        res = {}

        def _go():
            res["r"] = mover.goto(w[0], w[1], facing_deg=face)

        gth_nav = threading.Thread(target=_go, daemon=True)
        gth_nav.start()
        time.sleep(0.5)                        # 歩き出してから話し始める
        if ld is None:
            guide_line()   # 台本モードのみ: 定型の誘導句 (LIVE は直前の返答が誘う)
        first = turn_ids[0] if turn_ids else None
        spoke = False
        pre = None
        if first is not None and turns.get(first) is not None:
            if ld is not None:
                # 部長が歩行中に話し、返答の生成も歩行中に走る → 到着時には返答が
                # ほぼ出来ていて、そのまま話し出せる (旧: 到着→部長→生成→沈黙→返答)
                pre = _gen_reply(turns[first], poi_key, moving=True,
                                 next_poi=(next_label if len(turn_ids) == 1 else None))
            talk_bucho(first)                  # ← 歩いている間に部長が話しかける
            spoke = True
        elif ld is not None:
            # 対話ターンの無い区間は、店長が**歩きながら**つなぎの一言を話す
            hr = ld.say_now(f"いま{POIS.get(poi_key, '次の場所')}へ移動中です。"
                            f"歩きながら 20 字以内でつなぎの一言を話してください。",
                            out_wav=f"{OUTDIR}/route_{poi_key}.wav")
            rtxt, rok, rdur = ld.wait_done(hr, timeout=10.0, fallback="")
            if rtxt:
                sub(rtxt, "tencho")
                if rok:
                    say(f"{OUTDIR}/route_{poi_key}.wav")
        gth_nav.join()
        r = res.get("r", {})
        errs.append(r.get("pos_err", float("nan")))
        print(f"[tour]   到達誤差 {r.get('pos_err', 0) * 100:.0f}cm ({r.get('reason')})", flush=True)
        # 到着したら部長の方へ向き直る(固定角ではなく実位置基準)。
        # ★ 旋回の前に wait_planted を入れてはいけない。ポリシーの gait_phase 観測は
        #   |cmd|<0.1 のとき [0,0](=立位モード)になるので、完全に静止させてから
        #   いきなり wz=-0.9 を出すと立位→歩行モードの飛びで転ぶ(実測: 対照実験で
        #   身振り無しでも旋回だけで転倒し、要求 -63° に対し実測 +32° と逆回りした)。
        #   歩き終わりの余勢が残っているうちに回すのが正しい。
        if aware is not None:
            fd = aware.facing_deg()
            if fd is not None:
                mover.turn_to(fd, hold=0.2)
                print(f"[tour]   部長の方を向く {fd:+.0f}°", flush=True)
        st2 = mover.state()
        if st2 is not None and st2["pos"][2] < 0.5:
            # ★ 転んだら起こして続ける。1 回のつまずきで収録全体を捨てないため。
            print("[tour] ⚠ 転倒を検出 — 起こして続行", flush=True)
            mover.startup(stand_settle=3.0, settle=2.5)
            time.sleep(1.5)
            st2 = mover.state()
            if st2 is None or st2["pos"][2] < 0.5:
                print("[tour] ⚠ 起立に失敗 — 中断", flush=True)
                break
        for k, ti in enumerate(turn_ids):
            talk(ti, poi_key, skip_bucho=(k == 0 and spoke),
                 pre=(pre if k == 0 else None),
                 next_poi=(next_label if k == len(turn_ids) - 1 else None))
        prev = dxy
    if turns:
        # 見送り: bow_* は本機では成立しない(腰pitch硬件ロック=BLOCKED)ので使わない
        play_gesture("namaste", mover)
        play_gesture("welcome_arms", mover)
    if aware is not None:
        aware.stop()
        try:
            if aware.save(f"{OUTDIR}/guest.npz"):
                print(f"[tour] 部長軌跡を保存 ({len(aware.log)} samples) — 描画と向きが一致", flush=True)
        except Exception as e:  # noqa: BLE001
            print("[tour] ⚠ 部長軌跡の保存に失敗:", e, flush=True)
    sub("", "idle")
    time.sleep(1.2)
    t_end = time.time()

    open(STOPF, "w").close()
    if ld is not None:
        try:
            ld.log_usage("tour_demo 店長返答"); ld.close()
        except Exception:  # noqa: BLE001
            pass
    try:
        logp.wait(timeout=20)
    except Exception:  # noqa: BLE001
        logp.kill()
    json.dump({"subs": subs, "audio": audio, "segs": [], "gestures": GEST_LOG,
               "t_start": t_start - 1.0, "t_end": t_end + 0.3},
              open(f"{OUTDIR}/timeline.json", "w"), ensure_ascii=False, indent=1)
    ok = [e for e in errs if e == e]
    print(f"[tour] 保存 {TRAJ} + timeline.json ({t_end - t_start:.0f}s)", flush=True)
    if ok:
        print(f"[tour] waypoint 到達誤差: 平均 {sum(ok) / len(ok) * 100:.1f}cm / "
              f"最大 {max(ok) * 100:.1f}cm", flush=True)
    mover.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
