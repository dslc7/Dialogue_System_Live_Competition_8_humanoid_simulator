#!/usr/bin/env python3
"""dialogue_demo.py — **robot 単体開発のための対話参考実装** (公式スタック)。

参加者が「自分のロボットプログラム」を書くときの最小の手本。
Robot API (api.py) + gpt-realtime (live_dialogue.py) の結線だけでできている。

起動 (3 端末):
    端末1: bash scripts/core/run_sim.sh
           → 店舗シーンが開き、**部長(user model)を矢印キー/WASD/手柄で手動操作できる**
    端末2: bash scripts/core/run_deploy.sh
    端末3: .venv/bin/python src/mjlab_ctrl/dialogue_demo.py

使い方 (端末3):
    あなたが部長役。テキストで話しかけると、店長(robot)が gpt-realtime で
    返答を生成し、音声を再生し、会話に合う身振りを自動で選んで再生する。
    部長の**立ち位置**は端末1のキー操作で動かす → robot は位置関係を認識して応える。

    部長> こんにちは、売り場を見に来たよ
    部長> /go 7 2            ← robot を座標 (7,2)=店の奥へ移動 (移動 API の動作確認)
    部長> /pos               ← robot の現在位置
    部長> /motions           ← 再生できる動作 ID 一覧
    部長> /play banzai       ← 動作を直接再生
    部長> /quit

音声出力: aplay があればスピーカへ再生 (無ければ wav 保存のみ)。

対話は「システムリセット」(ビューアで Backspace / status 窓の RESET / コントローラ操作) で
始まり 5 分で終わる (r.session())。リセットのたびに会話は最初から (前の履歴は捨てる)。
"""
from __future__ import annotations

import os
import subprocess
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
sys.path.insert(0, _HERE)

from api import Robot  # noqa: E402


def main() -> int:
    print("[demo] 公式スタックへ接続中…", flush=True)
    r = Robot.attach()
    print(f"[demo] 接続 OK: {r.position()}", flush=True)

    from live_dialogue import LiveDialogue  # noqa: PLC0415 (要 config.local.yaml の API キー)
    ld = None
    seq = None          # 今の会話が属するシステムリセットの番号 (r.session()["reset_seq"])
    sess = None         # 最後に読めた session (テレメトリが一瞬途切れても None に戻さない)

    out_dir = "/tmp/dialogue_demo"
    os.makedirs(out_dir, exist_ok=True)
    turn = 0
    print("\nあなたが部長役です。話しかけてください (/quit で終了)。", flush=True)
    while True:
        # 予選の進行 (システムリセット → 5 分 → 終了) は sim が管理し、r.session() で読める。
        # 会話はリセットごとに最初から: reset_seq が変わったら gpt-realtime の会話を作り直す
        # (前の会話履歴を引きずらない)。/go 等の動作確認は時間外でも使える
        sess = r.session() or sess
        if sess is None:                       # session を持たない古い sim: 従来どおり
            tag = ""
        elif sess["state"] == "active":
            tag = f" [#{sess['reset_seq']} 残り {sess['remaining_s']:.0f}s]"
        else:
            tag = f" [{sess['state']}: システムリセットで対話開始]"
        try:
            line = input(f"部長{tag}> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        if line in ("/quit", "/q"):
            break
        if line == "/pos":
            print(r.position()); continue
        if line == "/motions":
            print(", ".join(r.list_motions())); continue
        if line.startswith("/play "):
            try:
                r.wait_motion(timeout=15.0)    # 会話ターンの身振りと重なっても待つ
                r.play_motion(line.split(None, 1)[1], wait=True)
            except (KeyError, RuntimeError) as e:
                print(f"再生できません: {e}")
            continue
        if line.startswith("/go "):
            try:
                a = line.split()[1:]
                res = r.goto(float(a[0]), float(a[1]),
                             facing=(float(a[2]) if len(a) > 2 else None))
                print(f"到達 {res.get('ok')}  現在 {r.position()}")
            except (ValueError, IndexError):
                print("使い方: /go x y [facing]   例: /go 7 2  /  /go 4 2 90")
            continue

        if sess is not None:
            sess = r.session() or sess         # 打鍵の間に時間切れ/リセットが来ていないか
            if sess["state"] != "active":
                print(f"[demo] 対話時間外 ({sess['state']})", flush=True)
                continue
            if sess["reset_seq"] != seq:
                if ld is not None:
                    ld.close()
                ld = LiveDialogue()
                seq = sess["reset_seq"]
                turn = 0
                print(f"★ 対話開始 #{seq}", flush=True)
        elif ld is None:
            ld = LiveDialogue()

        # ── 通常の対話ターン ──────────────────────────────
        turn += 1
        wav = f"{out_dir}/turn_{turn}.wav"
        pos = r.position()
        st = r.motion_status()
        state = (f"現在位置 ({pos['x']},{pos['y']})"
                 + ("、身振りを再生中" if st["state"] == "playing" else "、静止中"))
        h = ld.say_now(f"部長:「{line}」\n状態: {state}。"
                       f"部長に 1〜2 文で答えてください。", out_wav=wav)
        txt, has_audio, dur = ld.wait_done(h, timeout=30.0, fallback="(生成失敗)")
        print(f"店長> {txt}", flush=True)
        if h.get("motion"):
            try:
                r.play_motion(h["motion"])      # 会話と同時に身振り (non-blocking)
                print(f"      [身振り: {h['motion']}]", flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"      [身振り失敗: {e}]", flush=True)
        if has_audio and os.path.exists(wav):
            try:
                subprocess.Popen(["aplay", "-q", wav])
            except FileNotFoundError:
                print(f"      [音声: {wav}]", flush=True)
        time.sleep(0.2)

    if ld is not None:
        try:
            ld.log_usage("dialogue_demo"); ld.close()
        except Exception:  # noqa: BLE001
            pass
    print("[demo] 終了", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
