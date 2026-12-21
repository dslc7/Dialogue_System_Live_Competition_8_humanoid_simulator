#!/usr/bin/env python3
"""gesture_player.py — rt/arm_sdk 身振り再生機構 (プロセス内)。

tour_demo.py から抽出 (2026-08-17)。参賽者向け Robot API (api.py) が
tour(主催者デモ)一式に依存しないための独立モジュール。内容は無変更:
  * ensure_idle_hold : 待機中の腕保持 (v1_armsdk ポリシーは腕が無規律)
  * play_gesture     : 限位クランプ+速度クランプ+entry/exit ランプ+escape catcher
  * _load_motion     : arm_sdk_gesture と同一前処理のキャッシュ
環境変数 (TOUR_GEST_* / TOUR_KEEP_* / TOUR_IDLE_HOLD / TOUR_HOLD) も従来どおり。
"""
import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fidelity_probe import Link      # noqa: E402  (rt/arm_sdk の publisher)

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
HOLD = os.environ.get("TOUR_HOLD", "0") != "0"
GEST_ENTRY = float(os.environ.get("TOUR_GEST_ENTRY", "1.0"))
GEST_EXIT = float(os.environ.get("TOUR_GEST_EXIT", "1.0"))
GEST_SPEED = float(os.environ.get("TOUR_GEST_SPEED", "0.85"))
GEST_AMP = float(os.environ.get("TOUR_GEST_AMP", "1.0"))
GEST_VMAX = float(os.environ.get("TOUR_GEST_VMAX", "4.0"))   # rad/s 帧間速度上限
GEST_TRIM = float(os.environ.get("TOUR_GEST_TRIM", "1.0"))
GOV_CATCH = float(os.environ.get("TOUR_GOV_CATCH", "0.15"))
KEEP_RELEASE = float(os.environ.get("TOUR_KEEP_RELEASE", "0.05"))  # m 解放距離
KEEP_K = float(os.environ.get("TOUR_KEEP_K", "1.2"))               # 1/s Pゲイン
KEEP_VMIN = float(os.environ.get("TOUR_KEEP_VMIN", "0.12"))        # m/s 指令下限
KEEP_VMAX = float(os.environ.get("TOUR_KEEP_VMAX", "0.25"))        # m/s 指令上限
GEST_LOG = []      # [{"name","t0","t1"}] 身振り区間
GEST_LOCK = threading.Lock()   # arm_sdk は 1 本しか流せない(二重再生の防止)

# ---- 身振り再生 (プロセス内) ----
# 以前は 1 本ごとに arm_sdk_gesture.py を subprocess 起動していたが、
# numpy/unitree_sdk2py の import と DDS 初期化で 1 本 ~3 秒の死に時間が出る
# (24 本で ~70 秒)。同じ前処理・同じプロトコルのままプロセス内で流す。
_ARM_HW = list(range(15, 29))
_WAIST_HW = [12]
_MOTION_CACHE = {}
_LINK = [None]


def _gesture_link():
    if _LINK[0] is None:
        _LINK[0] = Link(os.environ.get("MJLAB_IFACE", "lo"))
    return _LINK[0]


# ── 待機中の腕保持 (idle hold) ──────────────────────────────────
# v2/v4 (v1_armsdk) ポリシーは訓練中ずっと腕を外部軌道が駆動していたため、
# ポリシー自前の腕出力は無規律に漂う (待機実測: |qdot| 最大 4.0 rad/s の痙攣)。
# 配備でも「腕は常に外部が持つ」を再現する: 身振りが無い間は arm_sdk で
# 立ち姿勢を保持し続け、腕をポリシーへ返さない。身振り中 (GEST_LOCK 保持中) は
# 一切干渉しない。TOUR_IDLE_HOLD=0 で無効化 (v0 ポリシー使用時など)。
IDLE_HOLD = os.environ.get("TOUR_IDLE_HOLD", "1") != "0"
_IDLE_T = [None]


def ensure_idle_hold():
    if not IDLE_HOLD or _IDLE_T[0] is not None:
        return
    link = _gesture_link()
    joints = _ARM_HW + _WAIST_HW

    def run():
        base = None
        while True:
            if GEST_LOCK.acquire(blocking=False):
                try:
                    if base is None:
                        base = link.q().copy()
                        # 捕獲した生値のままだと、その瞬間の開き具合で腕が固まる
                        # (歩行中に腕が外へ張って見えた)。腕は常に**体側に収めた
                        # 自然姿勢**で保持する (v0 歩行時の見た目に合わせる)。
                        for _j, _v in ((12, 0.0),
                                       (15, 0.30), (16, 0.10), (17, 0.0), (18, 0.95),
                                       (19, 0.0), (20, 0.0), (21, 0.0),
                                       (22, 0.30), (23, -0.10), (24, 0.0), (25, 0.95),
                                       (26, 0.0), (27, 0.0), (28, 0.0)):
                            base[_j] = _v
                    link.send_arm(base, 1.0, 60.0, 1.5, joints)
                finally:
                    GEST_LOCK.release()
            else:
                base = None          # 身振り後は立ち姿勢を取り直す
            time.sleep(0.04)         # 25Hz

    t = threading.Thread(target=run, daemon=True)
    t.start()
    _IDLE_T[0] = t


def _load_motion(name):
    """arm_sdk_gesture.py と同一の前処理 (限位クランプ + hw 順) でキャッシュする。"""
    if name not in _MOTION_CACHE:
        import importlib.util
        spec = importlib.util.spec_from_file_location(
            "ag", os.path.join(REPO, "src", "motion", "arm_sdk_gesture.py"))
        ag = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(ag)
        if name in ag.BLOCKED:
            _MOTION_CACHE[name] = None
        else:
            _MOTION_CACHE[name] = ag.load_motion(name)
    return _MOTION_CACHE[name]


_AMP_TABLE = [None]


def _motion_amp(name):
    """動作ごとの採用振幅 (configs/motion_amp.json)。無ければ GEST_AMP。

    表は src/mjlab_ctrl/tests/motion_amp_tune.py が実測して作る
    (足の正味移動が 5cm 未満になる最大の振幅を 1.0→0.7→0.5→0.35 で探索、
     上限付近はばらつくので 2 回連続で通ったものだけ採用)。"""
    if _AMP_TABLE[0] is None:
        try:
            _AMP_TABLE[0] = json.load(
                open(os.path.join(REPO, "configs", "motion_amp.json")))["motions"]
        except Exception:  # noqa: BLE001
            _AMP_TABLE[0] = {}
    return float(_AMP_TABLE[0].get(name, {}).get("amp", GEST_AMP))


def _motion_speed(name):
    """動作ごとの採用速度 (同じ表)。無ければ GEST_SPEED。"""
    _motion_amp(name)                       # 表の読み込みを共用
    return float(_AMP_TABLE[0].get(name, {}).get("speed", GEST_SPEED))


def wait_planted(mover, timeout=2.5, tol=0.012):
    """**身振りを始める前に、脚が止まって接地しきるのを待つ**。

    これが無いと直前の goto/turn_to の速度指令(TTL付き)がまだ生きていたり、
    ポリシーがまだ歩行位相に居たりする状態で身振りが始まり、そのまま前へ歩き出す。
    ベンチ(stand_still_bench)は毎回 2 秒静置してから測っていたので、この差が
    「ベンチでは踏み替え 0 なのに本番では前進する」の正体。
    ゼロ速度を送り続けながら、0.4 秒あたりの移動が tol 未満になるまで待つ。"""
    if mover is None:
        return True
    mover.js.velocity(0.0, 0.0, 0.0, ttl=max(1.0, timeout + 1.0))
    t0 = time.time()
    prev = None
    while time.time() - t0 < timeout:
        st = mover.state(timeout=0.3)
        if st is not None:
            p = (st["pos"][0], st["pos"][1])
            if prev is not None and math.hypot(p[0] - prev[0], p[1] - prev[1]) < tol:
                return True
            prev = p
        time.sleep(0.4)
    return False


def play_gesture(name, mover, amp=None, speed=None, entry=None, exit_s=None,
                 kp=60.0, kd=1.5):
    """rt/arm_sdk で身振りを 1 本再生する（実機と同じプロトコル・同じ前処理）。

    公式 velocity ポリシーは腕を外部に渡すと重心移動を脚で吸収して流れるので、
    再生中は定点保持を並走させる（実機の公式運控は自前で保持するので不要）。
    """
    if _load_motion(name) is None:
        print(f"[tour] 身振り '{name}' は本機で成立しない動作(BLOCKED) — スキップ", flush=True)
        return
    with GEST_LOCK:                         # arm_sdk は 1 本だけ。二重再生を禁止
        return _play_gesture_locked(name, mover, amp, speed, entry, exit_s, kp, kd)


def _play_gesture_locked(name, mover, amp, speed, entry, exit_s, kp, kd):
    import numpy as np

    hw = _load_motion(name)
    if hw is None:
        return
    entry = GEST_ENTRY if entry is None else entry
    exit_s = GEST_EXIT if exit_s is None else exit_s
    # ★ 振幅は **動作ごとの実測値** (configs/motion_amp.json) を既定にする。
    #   一律 0.35 にしていた頃はどの身振りも似た小さい動きになり(腕の可動域が中央 38°、
    #   banzai は原データ 123°→43°)、「両手を上げている」ようには見えなかった。
    #   実測し直すと **121 本中 107 本は amp=1.0(原データそのまま)でも足が動かない**。
    #   絞る必要があるのは 14 本だけなので、そこだけ 0.7/0.5/0.35 にする。
    amp = _motion_amp(name) if amp is None else amp
    # ★ 速度も動作ごとの実測値 (configs/motion_amp.json)。**振幅は絞らない**方針に
    #   変えた(上半身は全振幅で自由に動かすのが要件)ので、足踏みを抑えるレバーは
    #   再生速度だけ (慣性外乱 ∝ 速度²。ポーズは 100% のまま保たれる)。
    speed = _motion_speed(name) if speed is None else speed
    if speed != 1.0:
        n2 = max(int(len(hw) / max(speed, 0.05)), 2)
        src = np.linspace(0, len(hw) - 1, n2)
        i0 = np.floor(src).astype(int); fr = (src - i0)[:, None]
        i1 = np.minimum(i0 + 1, len(hw) - 1)
        hw = hw[i0] * (1 - fr) + hw[i1] * fr
    if GEST_TRIM < 0.999:
        hw = hw[:max(2, int(len(hw) * GEST_TRIM))]
    wait_planted(mover)                   # 脚が止まってから始める(前進の元を断つ)
    _rec = {"name": name, "t0": time.time()}
    GEST_LOG.append(_rec)                   # 並行再生でも自分の記録を持つ(旧: [-1] で競合)
    link = _gesture_link()
    joints = _ARM_HW + _WAIST_HW
    stop = threading.Event()
    holder = None
    if HOLD and mover is not None:
        holder = threading.Thread(
            target=mover.hold_position,
            kwargs={"seconds": len(hw) / 50.0 + entry + exit_s + 5.0,
                    "stop_flag": stop.is_set}, daemon=True)
        holder.start()
    try:
        base = link.q()
        # ★ 振幅の基準は **いまの立ち姿勢 (base)**。動作データの第1フレームではない。
        #   kimodo の動作は全本が同一の第1フレームから始まり、そこは立ち姿勢から
        #   肘 1.28 rad も離れている。基準を hw[0] にすると、その **最大の一振りだけ
        #   amp が掛からず素通し** になり、amp を 0.35 まで絞っても足踏みが消えなかった。
        #   base 基準なら入場ランプごと縮むので、amp が動作全体の効くレバーになる。
        if amp != 1.0:
            hw = base + amp * (hw - base)
        n_entry = max(1, int(entry * 50))
        for i in range(n_entry):                     # 現姿勢 → 第1フレーム
            a = (i + 1) / n_entry
            link.send_arm(base * (1 - a) + hw[0] * a,
                          min(1.0, (i / 50.0) / 0.4), kp, kd, joints)
            time.sleep(1.0 / 50.0)
        # ★ 帧間の関節速度をクランプする。参照実装 arm_sdk_gesture.py は
        #   vmax*dt = 0.08 rad/frame で切っているのに、こちらは生の hw をそのまま
        #   送っていた。動作データの 151 本中 126 本が 0.08 を超えるジャンプを含み
        #   (最大 1.33 rad = 66 rad/s)、その衝撃が機体を揺らして脚の踏み替えを誘発する。
        lim = GEST_VMAX / 50.0
        sent = hw[0].copy()
        # ★ 実時間の振幅ガバナ。
        #   「どの動作なら足が動かないか」を動作ごとに測って回るのは破綻する
        #   (静的な重心移動でも、腕の運動量でも合否を予測できなかった)。
        #   そこで **機体が揺れ始めたら、その場で振幅を絞る** 閉ループにする。
        #   振幅は実測で唯一効くレバーなので、これが最も確実で動作を選ばない。
        gov = 1.0                                    # 現在の振幅倍率
        base0 = base                                 # 絞る先も立ち姿勢 (amp と同じ基準)
        st_prev = None
        anchor = None                                # 身振り開始位置 (escape catcher 用)
        caught = False
        for i, f in enumerate(hw):                   # 本再生
            if mover is not None and i % 5 == 0:     # 10Hz で機体状態を見る
                stg = mover.peek()      # 待たない(再生を遅らせない)
                if stg is not None:
                    if anchor is None:
                        anchor = (stg["pos"][0], stg["pos"][1])
                    else:
                        ex = stg["pos"][0] - anchor[0]
                        ey = stg["pos"][1] - anchor[1]
                        err = math.hypot(ex, ey)
                        if not caught and err > GOV_CATCH:
                            caught = True            # 走り出した → 脚だけで錨点へ復帰
                            print(f"[tour] 身振り '{name}' escape catcher 発動 "
                                  f"({GOV_CATCH*100:.0f}cm 流出) — 脚で錨点へ復帰 (腕は無修正)", flush=True)
                        # station keeper: catcher 発動中だけ錨点へ戻す (小偏差では絶対に触らない)
                        if caught and err > KEEP_RELEASE:
                            yaw = stg["rpy"][2]
                            wx, wy = -KEEP_K * ex, -KEEP_K * ey          # world 系
                            bx = wx * math.cos(yaw) + wy * math.sin(yaw)  # body 系へ回転
                            by = -wx * math.sin(yaw) + wy * math.cos(yaw)
                            n = math.hypot(bx, by)
                            if n > 1e-6:
                                v = min(max(n, KEEP_VMIN), KEEP_VMAX)
                                bx, by = bx * v / n, by * v / n
                            try:
                                mover.js.velocity(bx, by, 0.0, ttl=0.5)
                            except Exception:  # noqa: BLE001
                                pass
                        elif caught:
                            try:                     # 錨点まで戻った → 指令を 0 に返す
                                mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
                            except Exception:  # noqa: BLE001
                                pass
                    st_prev = (stg["pos"][0], stg["pos"][1])
            # ★上半身は kimodo 生成データに完全に忠実 (利用者の明示要件 2026-08-13)★
            #   連続ガバナ (微振動で絞る) も catcher 発動時の振幅ラッチも**廃止**。
            #   ガバナは banzai 保持中に「腕が押し下げられて震える」脈動を生み (肩roll 2.25
            #   目標が 2.02 止まり)、その脈動自体が外乱だった。走り出しへの対処は
            #   station keeper (脚の速度指令で錨点へ復帰) だけ = 下半身のみで調整する。
            tgt = base0 + gov * (f - base0)
            sent = sent + np.clip(tgt - sent, -lim, lim)
            link.send_arm(sent, 1.0, kp, kd, joints)
            time.sleep(1.0 / 50.0)
        # ★ 返却は「今の姿勢のまま weight を下げる」ではなく、**第1フレーム(=立ち姿勢)へ
        #   戻しながら** 返す。動作を途中で切る(GEST_TRIM)とピーク姿勢のまま手を離すことに
        #   なり、腕がポリシー側へ跳ね返って機体が揺れる(実測: namaste が 47〜61cm 前進)。
        n_exit = max(1, int(exit_s * 50))
        # 起点は **最後に実際に送った姿勢** (sent)。目標列の末帧 hw[-1] から始めると、
        # 帧間速度クランプで腕が遅れている分だけ 1 帧目が跳んで衝撃になる。
        # 戻り先は **base(=身振り開始時の実姿勢=ポリシーが保つ姿勢)**。hw[0] ではない。
        # amp を掛けた hw[0] は「立ち姿勢と原データ初帧の中間」であって立ち姿勢ではないので、
        # そこで weight を 0 にすると腕がポリシー既定姿勢へ弾かれ、同時に観測マスクが
        # 外れて大きな段差がポリシーへ入る(= 身振りの最後に機体が煽られる)。
        qe = sent.copy()
        for i in range(n_exit):
            a = (i + 1) / n_exit
            link.send_arm(qe * (1 - a) + base * a, 1.0 - a, kp, kd, joints)
            time.sleep(1.0 / 50.0)
        # catcher 発動済みで錨点の外へ流されたままなら、戻り切るまで station keeper を続ける
        if mover is not None and anchor is not None and caught:
            t_end = time.time() + 4.0
            while time.time() < t_end:
                stg = mover.peek()
                if stg is None:
                    break
                ex = stg["pos"][0] - anchor[0]
                ey = stg["pos"][1] - anchor[1]
                err = math.hypot(ex, ey)
                if err <= KEEP_RELEASE:
                    break
                yaw = stg["rpy"][2]
                wx, wy = -KEEP_K * ex, -KEEP_K * ey
                bx = wx * math.cos(yaw) + wy * math.sin(yaw)
                by = -wx * math.sin(yaw) + wy * math.cos(yaw)
                n = math.hypot(bx, by)
                if n > 1e-6:
                    v = min(max(n, KEEP_VMIN), KEEP_VMAX)
                    bx, by = bx * v / n, by * v / n
                try:
                    mover.js.velocity(bx, by, 0.0, ttl=0.5)
                except Exception:  # noqa: BLE001
                    break
                time.sleep(0.1)
            try:
                mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
            except Exception:  # noqa: BLE001
                pass
    except Exception as e:  # noqa: BLE001
        print(f"[tour] 身振り '{name}' 失敗: {e}", flush=True)
    finally:
        stop.set()
        if holder is not None:
            holder.join(timeout=3.0)
        _rec["t1"] = time.time()               # 解析用に区間を残す


