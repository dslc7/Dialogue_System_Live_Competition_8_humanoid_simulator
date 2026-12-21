#!/usr/bin/env python3
"""motion_showcase.py — **実行できる動作を全部続けて再生し、足の動きを記録する**。

「どの動作が使えるのか」「本当に足が動かないのか」を目で確認するための収録台。
`configs/motion_foot_stability.json` の数値だけでは納得しにくいので、同じ再生経路
(tour_demo.play_gesture = rt/arm_sdk・振幅0.35・速度0.85) で全数を通しで流し、
1 本ごとに **動作前後の足の正味移動** を測って JSON に残す。

    PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
    $PY src/mjlab_ctrl/tests/motion_showcase.py --out /tmp/showcase

出力:
    <out>/showcase.json   各動作の {name, t0, t1, foot_L, foot_R, ok}
    <out>/traj.npz        tencho_diag_log.py が同時に録る軌跡(描画用)

そのあと `src/tour/showcase_render.py` で MP4 にする。
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import zmq

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "mjlab_ctrl"))
import mjlab_move  # noqa: E402


def load_tour():
    argv = sys.argv[:]
    sys.argv = ["tour_demo.py", "/tmp/_sc_in", "/tmp/_sc_out"]
    try:
        spec = importlib.util.spec_from_file_location(
            "_tour_showcase", os.path.join(REPO, "src", "tour", "tour_demo.py"))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.argv = argv
    return mod


class FootWatch:
    """b"xq" から両足の world 位置だけを拾い続ける(区間ごとに切り出して使う)。"""

    def __init__(self, port=5560):
        c = zmq.Context.instance()
        self.s = c.socket(zmq.SUB)
        self.s.connect(f"tcp://127.0.0.1:{port}")
        self.s.setsockopt(zmq.SUBSCRIBE, b"xq")
        self.rows = []
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        p = zmq.Poller(); p.register(self.s, zmq.POLLIN)
        while True:
            if not p.poll(200):
                continue
            m = self.s.recv()
            a = np.frombuffer(m[2:], np.float32)
            if len(a) < 58:
                continue
            self.rows.append((time.time(), *[float(v) for v in a[50:56]]))
            if len(self.rows) > 200000:
                del self.rows[:50000]

    def net_move(self, t0, t1):
        """区間 [t0,t1] の前後で足がどれだけずれたか [m] を返す。"""
        a = np.asarray([r for r in self.rows if t0 <= r[0] <= t1], float)
        if len(a) < 10:
            return float("nan"), float("nan")
        k = min(20, len(a) // 4)

        def net(P):
            return float(math.hypot(P[-k:, 0].mean() - P[:k, 0].mean(),
                                    P[-k:, 1].mean() - P[:k, 1].mean()))
        return net(a[:, 1:3]), net(a[:, 4:6])


def executable_motions():
    """黒名単外かつ実測で足が動かない動作を、カタログ順に返す。"""
    blocked = json.load(open(f"{REPO}/configs/waist_pitch_blocked.json"))["blocked"]
    stab = json.load(open(f"{REPO}/configs/motion_foot_stability.json"))["motions"]
    cat = json.load(open(f"{REPO}/configs/motions.json"))
    ms = cat.get("motions") if isinstance(cat, dict) else cat
    out = []
    for m in ms:
        n = m["name"]
        if n in blocked or not stab.get(n, {}).get("ok"):
            continue
        if os.path.exists(f"{REPO}/data/motions/{n}/sample_1.npz"):
            out.append((n, m.get("desc", "")))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/showcase")
    ap.add_argument("--gap", type=float, default=1.0, help="動作間の静止秒")
    ap.add_argument("--limit", type=int, default=0, help=">0 なら先頭 N 本だけ")
    ap.add_argument("--amp", type=float, default=None,
                    help="振幅 (立ち姿勢基準)。既定は configs/motion_amp.json の逐動作値")
    ap.add_argument("--only", default="", help="カンマ区切りで動作を指定")
    ap.add_argument("--speed", type=float, default=None,
                    help="再生速度。既定は configs/motion_amp.json の逐動作値")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    mot = executable_motions()
    if a.only:
        want = [x for x in a.only.split(",") if x]
        d = dict(mot)
        mot = [(n, d.get(n, "")) for n in want if n in d]
    if a.limit:
        mot = mot[:a.limit]
    T = load_tour()
    T.HOLD = False
    T.ensure_idle_hold()
    mover = mjlab_move.MjlabMover(verbose=False)
    st = mover.state(timeout=5.0)
    if st is None:
        print("テレメトリが取れません — sim/ctrl を確認", file=sys.stderr); return 1
    if st["pos"][2] < 0.5:
        mover.startup(stand_settle=3.0, settle=2.5); time.sleep(2.0)
    # ★ sim なら初期位置(原点)へ戻してから始める。前のセッションの転倒などで機体が
    #   什器の際まで流れていると、身振りが棚に当たって連鎖全滅する
    #   (実測: 別試験で 20 回転倒した直後の通し収録は序盤 23 本が 40〜214cm)。
    if mover.js.reset():
        time.sleep(0.8)
        mover.startup(stand_settle=3.0, settle=2.5)
        time.sleep(1.5)

    # 軌跡ロガー(描画用)。ツアーと同じものを使う。
    stopf = f"{a.out}/stop"; t0f = f"{a.out}/t0"
    for f in (stopf, t0f):
        try: os.remove(f)
        except OSError: pass
    log = subprocess.Popen([sys.executable, f"{REPO}/src/tour/tencho_diag_log.py",
                            "--out", f"{a.out}/traj.npz", "--stop-file", stopf,
                            "--t0-file", t0f, "--max-sec", str(len(mot) * 14 + 120)])
    time.sleep(2.0)
    watch = FootWatch()
    t_start = time.time()
    open(t0f, "w").write(str(t_start))
    print(f"[showcase] {len(mot)} 本を通しで再生します (amp={a.amp})", flush=True)

    recs = []
    dirty = False
    for i, (name, desc) in enumerate(mot):
        s = mover.state(timeout=1.0)
        # ★ 転倒だけでなく「前の動作で足がずれた」場合も立て直す。ずれた直後は
        #   ポリシーがまだ補正で歩いていることがあり、次の動作の測定を汚染する
        #   (実測: at_ease 46cm の 2 本後に banzai が 51cm — 単発では 0.7cm で通る)。
        far = s is not None and math.hypot(s["pos"][0], s["pos"][1]) > 1.2
        if s is None or s["pos"][2] < 0.5 or dirty or far:
            print(f"[showcase] {'転倒' if (s is None or s['pos'][2]<0.5) else '前の動作で乱れ'}検出 — 立て直し ({name} の前)", flush=True)
            if s is None or s["pos"][2] < 0.5 or far:
                mover.js.reset(); time.sleep(0.8)   # 原点へ (什器・壁の際から離す)
            mover.startup(stand_settle=3.0, settle=2.5); time.sleep(1.5)
            dirty = False
        mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0)
        # ★ 「静定するまで」待つ (固定 1 秒では足りない)。連続再生では前の動作の
        #   残り揺れが次の測定窓に混ざり、5〜8cm 級の偽 NG がランダムに出る
        #   (単発では同じ動作が必ず通る)。0.6 秒の移動 <0.8cm が 2 回続いたら静定。
        settled, t_w = 0, time.time()
        while time.time() - t_w < 8.0 and settled < 2:
            s1 = mover.peek()
            time.sleep(0.6)
            s2 = mover.peek()
            if s1 and s2 and math.hypot(s2["pos"][0]-s1["pos"][0], s2["pos"][1]-s1["pos"][1]) < 0.008:
                settled += 1
            else:
                settled = 0
        if settled < 2:                      # 8 秒揺れが収まらない → 立て直し
            mover.startup(stand_settle=3.0, settle=2.5); time.sleep(1.5)
        time.sleep(a.gap * 0.4)
        # ★ 超過したら復帰して最大 3 回まで撮り直す。ポリシーは同条件でも
        #   時々だけ歩き出す(実測: 単発常勝の動作が 121 本通しで 5〜25cm を
        #   ランダムに出す)。2 回連続で出る確率は ~1% なので再試行で収束する。
        #   採用した試行の窓だけを記録し、失敗テイクは JSON に回数として残す。
        fell = False
        for attempt in range(6):
            if attempt:
                # ★ 転倒に限らず、NG テイクの後は必ず原点へ戻す。戻さないと 1 テイク
                #   40〜70cm の流れが積み重なり、壁際〜店外に出て以降のテイクが
                #   腕と壁の衝突で全滅する (実測: 機体が x=5m まで漂って 3 連敗)。
                mover.js.reset(); time.sleep(0.8)
                mover.startup(stand_settle=3.0, settle=2.5); time.sleep(1.5)
                mover.js.velocity(0.0, 0.0, 0.0, ttl=30.0); time.sleep(1.0)
            t0 = time.time()
            T.play_gesture(name, mover, amp=a.amp, speed=a.speed, entry=0.6, exit_s=0.5)
            t1 = time.time()
            time.sleep(0.4)
            L, R = watch.net_move(t0, t1 + 0.4)
            s2 = mover.state(timeout=1.0)
            fell = s2 is None or s2["pos"][2] < 0.5
            ok = (not fell) and max(L, R) < 0.05
            if ok:
                break
            print(f"[{i+1:3d}/{len(mot)}] {name:30s} 足L {L*100:5.1f}cm 足R {R*100:5.1f}cm "
                  f"{'★転倒' if fell else 'NG'} → 撮り直し {attempt+1}/6", flush=True)
        dirty = not ok
        recs.append(dict(name=name, desc=desc, t0=t0, t1=t1 + 0.4,
                         foot_L=L, foot_R=R, ok=bool(ok), fell=bool(fell), tries=attempt + 1))
        print(f"[{i+1:3d}/{len(mot)}] {name:30s} 足L {L*100:5.1f}cm 足R {R*100:5.1f}cm "
              f"{'OK' if ok else ('★転倒' if fell else 'NG')}"
              f"{f' (試行{attempt+1})' if attempt else ''}", flush=True)
        json.dump(dict(t_start=t_start, motions=recs),
                  open(f"{a.out}/showcase.json", "w"), ensure_ascii=False, indent=1)

    open(stopf, "w").write("1")
    log.wait(timeout=60)
    good = sum(1 for r in recs if r["ok"])
    print(f"\n== {good}/{len(recs)} 本が「足の移動 5cm 未満」で完走 ==", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
