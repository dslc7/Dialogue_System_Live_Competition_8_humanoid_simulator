#!/usr/bin/env python3
"""motion_amp_tune.py — 動作ごとに「足が動かない範囲で最速の再生速度」を実測して決める。

方針 (重要な転換):
    以前は振幅(amp)を絞って足踏みを止めていたが、それでは身振りそのものが縮む
    (banzai の腕可動域が 123°→43° になり「両手を上げている」ように見えない)。
    **上半身は自由に・全振幅で動かすのが要件** なので、振幅は全動作 1.0 に固定し、
    代わりに **再生速度** を 0.85→0.65→0.5→0.4 と下げながら実測する。
    慣性外乱は概ね速度の 2 乗で効くため、速度こそ「ポーズを一切変えずに
    動量だけ抑える」正しいレバー。ポーズは 100% のまま保たれる。

    「下半身を固定する」案 (MJLAB_ARM_SDK_LOCK_LEGS で脚を高剛性 PD 保持) は
    実測済みで **1〜2 秒で転倒する** (純粋な関節保持には平衡制御が無い)。
    脚の安定は公式 velocity ポリシー(=平衡制御)に任せるのが正しく、
    こちらは腕の動量を速度で抑えるだけにする。

    採用条件: 同じ速度で 2 回連続、足の正味移動 < 4cm (判定門の 5cm より厳しめ。
    端の速度は成否がばらつくので、余裕を持って通った速度だけ採用する)。

    PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
    $PY src/mjlab_ctrl/tests/motion_amp_tune.py          # 旧表で振幅を絞っていた動作だけ再調整
    $PY src/mjlab_ctrl/tests/motion_amp_tune.py --all    # 全数を測り直す
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl"))
import mjlab_move  # noqa: E402
from motion_showcase import FootWatch, executable_motions, load_tour  # noqa: E402

LADDER = [0.85, 0.65, 0.5, 0.4]
ACCEPT = 0.04        # m 2回ともこれ未満なら採用 (判定門 5cm より厳しめ=余裕)
OUT_DEFAULT = f"{REPO}/configs/motion_amp.json"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=OUT_DEFAULT)
    ap.add_argument("--only", default="", help="カンマ区切りで対象を指定")
    ap.add_argument("--all", action="store_true", help="種を使わず全数を測り直す")
    ap.add_argument("--gap", type=float, default=1.0)
    a = ap.parse_args()

    mot = executable_motions()
    names = [n for n, _ in mot]

    # 旧表: amp=1.0 (速度 0.85) で 2 回通っている動作は種として引き継ぐ。
    old = {}
    try:
        old = json.load(open(a.out))["motions"]
    except Exception:  # noqa: BLE001
        pass
    if a.only:
        targets = [x for x in a.only.split(",") if x in names]
    elif a.all or not old:
        targets = list(names)
    else:
        targets = [n for n in names if float(old.get(n, {}).get("amp", 0)) != 1.0]

    T = load_tour()
    T.HOLD = False
    mover = mjlab_move.MjlabMover(verbose=False)
    if mover.state(timeout=5.0) is None:
        print("テレメトリが取れません — sim/ctrl を確認", file=sys.stderr)
        return 1
    watch = FootWatch()

    def recover():
        mover.startup(stand_settle=3.0, settle=2.5)
        time.sleep(1.5)

    def trial(name, speed):
        """amp=1.0 固定で 1 回再生し、足の正味移動[m]を返す。転倒は 9.99。"""
        st = mover.state(timeout=1.0)
        if st is None or st["pos"][2] < 0.5:
            mover.js.reset()
            time.sleep(0.8)
            recover()
        elif math.hypot(st["pos"][0], st["pos"][1]) > 1.2:
            # 前の試行で滑走した場合は原点へ戻す (棚・壁の近くで測ると汚染される)
            mover.js.reset()
            time.sleep(0.8)
            recover()
        mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
        time.sleep(a.gap)
        t0 = time.time()
        T.play_gesture(name, mover, amp=1.0, speed=speed, entry=0.6, exit_s=0.5)
        t1 = time.time()
        time.sleep(0.4)
        L, R = watch.net_move(t0, t1 + 0.4)
        st2 = mover.state(timeout=1.0)
        if st2 is None or st2["pos"][2] < 0.5:
            return 9.99
        return max(L, R)

    out = {}
    for n in names:                       # 対象外は種をそのまま書く (全動作 amp=1.0)
        if n in targets:
            continue
        o = old.get(n, {})
        if o and float(o.get("amp", 1.0)) != 1.0:
            # 振幅例外 (at_ease / calm_press_down 等) は実測済みの採用値をそのまま温存
            out[n] = dict(o)
            out[n]["seeded"] = True
        else:
            out[n] = {"amp": 1.0, "speed": float(o.get("speed", 0.85)),
                      "foot_m": o.get("foot_m"), "seeded": True}

    print(f"[tune] 速度梯子 {LADDER} / amp=1.0 固定 / 対象 {len(targets)} 本 "
          f"(種 {len(out)} 本は速度 0.85 で実証済み)", flush=True)

    def save():
        json.dump({"_note": ("動作ごとの採用パラメータ。**振幅は原則 1.0(原データそのまま)** — "
                             "上半身は自由に動かすのが要件。足踏みを抑えるのは再生速度で、"
                             "足の正味移動が 4cm 未満で 2 回連続通る最速値を "
                             "0.85→0.65→0.5→0.4 の順で実測して採用した。"
                             "amp<1.0 の項は腕胴干渉・両足跳躍など物理的に全振幅が成立しない"
                             "実測済み例外で、note に理由を記す。"
                             "tour_demo.play_gesture が既定でこれを読む。"),
                   "_measured": "2026-08-13", "_ladder_speed": LADDER,
                   "motions": out}, open(a.out, "w"), ensure_ascii=False, indent=1)

    for i, name in enumerate(targets):
        chosen, meas, unstable = LADDER[-1], {}, True
        for sp in LADDER:
            mv1 = trial(name, sp)
            meas[f"{sp}"] = round(mv1, 4)
            if mv1 >= ACCEPT:
                recover()
                continue
            mv2 = trial(name, sp)
            meas[f"{sp}_2"] = round(mv2, 4)
            if mv2 < ACCEPT:
                chosen, unstable = sp, False
                break
            recover()
        rec = {"amp": 1.0, "speed": chosen,
               "foot_m": meas.get(f"{chosen}_2", meas.get(f"{chosen}")), "tried": meas}
        if unstable:
            rec["unstable"] = True
        out[name] = rec
        print(f"[{i+1:3d}/{len(targets)}] {name:30s} → speed {chosen:.2f}"
              f"{' ★不安定(0.4でも不成立)' if unstable else ''}  試行 {meas}", flush=True)
        save()

    save()
    import collections
    c = collections.Counter(v["speed"] for v in out.values())
    print(f"\n== 速度分布 {dict(sorted(c.items(), reverse=True))} / "
          f"不安定 {sum(1 for v in out.values() if v.get('unstable'))} 本 ==", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
