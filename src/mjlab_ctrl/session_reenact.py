#!/usr/bin/env python3
"""session_reenact.py — 記録した操作 (api_io.jsonl の参賽者 API + inputs.jsonl の部長操作) を
**同じタイミングで sim に流し直し**、新しく録れた記録を原本と逐帧比較する。

    .venv/bin/python src/mjlab_ctrl/session_reenact.py logs/sessions/<原本>   [--sessions-dir logs/sessions] [--every 5]

前提: run_sim_remote.sh が起動済み (sim + sim_bridge, 参賽者プログラムは起動しない — 参賽者の
API 呼び出しはこのスクリプトが代行する)。手順:
  1. system_reset → active を待つ (この瞬間 = 新しい記録の t0)
  2. 原本の各行を t_rel どおりに再送: API (goto/motion/turn/volume/stop/estop/say; say は同じ長さの
     無音 — 記録は音声本体を持たないため) / 部長操作 (user model API 5572: key/goto/gesture/face/look/stop、
     ビューアのキーは同じ写像の key、手柄 A/B/X/Y は 1-4 のキー)。status 窓のクリックは効果が
     api_io 側に既に入っているので送らない。
  3. 原本と同じ長さ経過 (または idle) で終了 → 新フォルダに reenact_report.json / reenact_<view>_worst.jpg。
比較指標は session_compare.diff_sessions を参照。sim の物理・RL は実時間で回るので完全一致はせず、
差 (位置 [m] / 向き [deg] / 画素) の大きさがそのまま「再現性」の実測になる。"""
from __future__ import annotations

import argparse
import base64
import glob
import json
import math
import os
import socket
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))


def load_rows(path):
    return [json.loads(l) for l in open(path, encoding="utf-8")] if os.path.exists(path) else []


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("orig")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--sessions-dir", default=os.environ.get("DSLC8_SESSION_LOG_DIR") or str(REPO / "logs" / "sessions"))
    ap.add_argument("--every", type=int, default=5)
    ap.add_argument("--no-compare", action="store_true")
    ap.add_argument("--user-from-inputs", action="store_true",
                    help="部長を inputs.jsonl の操作で再現する (既定は state.jsonl の記録位姿を 30Hz で流し込む = "
                         "手柄スティック等の連続操作も含め正確)")
    a = ap.parse_args()
    orig = a.orig.rstrip("/")
    man = json.load(open(os.path.join(orig, "manifest.json"), encoding="utf-8"))
    api = [r for r in load_rows(os.path.join(orig, "api_io.jsonl"))
           if r.get("cmd") in ("goto", "motion", "turn", "volume", "stop", "estop", "say", "set_table")]
    ins = [r for r in load_rows(os.path.join(orig, "inputs.jsonl")) if r.get("source") in ("user_api", "viewer_key", "gamepad")]
    dur = float(man.get("duration_s") or 0) or (max([r["t_rel"] for r in api + ins] + [30.0]))
    # 部長の位姿列 (state.jsonl): 帧 f → t_rel = f/30 (video_sync の fps)
    import session_replay as SR
    gq_rows = []
    if not a.user_from_inputs and os.path.exists(os.path.join(orig, "state.jsonl")):
        fps = float((json.load(open(os.path.join(orig, "video_sync.json"))) if os.path.exists(os.path.join(orig, "video_sync.json")) else {}).get("fps", 30))
        for r in SR.load_states(orig):
            g = r.get("gq")
            if g and len(g) >= 7:
                w, x, y, z = g[3], g[4], g[5], g[6]
                yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
                gq_rows.append((int(r["f"]) / fps, float(g[0]), float(g[1]), yaw))
        # 位姿を流し込む間は、移動系の離散操作は重ねない (身振りだけ inputs から)
        def _is_gesture(r):
            if r.get("source") == "user_api":
                return r.get("cmd") == "gesture" or (r.get("cmd") == "key" and 49 <= int(r.get("code", -1)) <= 52)
            if r.get("source") == "viewer_key":
                return 49 <= int(r.get("key", -1)) <= 52
            return r.get("source") == "gamepad" and r.get("pressed") and r.get("button") in (0, 1, 2, 3)
        ins = [r for r in ins if _is_gesture(r)]
        print(f"[reenact] 部長は state.jsonl の位姿 {len(gq_rows)} 帧を流し込む (set_pose, 主催者環境)", flush=True)
    print(f"[reenact] 原本 {orig}: API {len(api)} 件 / 部長操作 {len(ins)} 件 / {dur:.0f}s", flush=True)

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(5)
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    def q(d):
        s.sendto(json.dumps(d).encode(), (a.host, 5570))
        try:
            return json.loads(s.recvfrom(65535)[0].decode())
        except socket.timeout:
            return {"ok": False, "error": "timeout"}
    def sess():
        return (q({"cmd": "ping"}).get("session") or {})
    before = set(glob.glob(os.path.join(a.sessions_dir, "*_s*")))
    print("[reenact] system_reset →", q({"cmd": "system_reset"}), flush=True)
    t_req = time.time()
    while time.time() - t_req < 40 and sess().get("state") != "active":
        time.sleep(0.2)
    if sess().get("state") != "active":
        print("[reenact] active にならない — 中止"); return 1
    t0 = time.time()
    print(f"[reenact] active (t0). 再送開始", flush=True)
    if gq_rows:
        def _pose_thread():
            for trel, x, y, yaw in gq_rows:
                w = t0 + trel - time.time()
                if w > 0:
                    time.sleep(w)
                u.sendto(json.dumps({"cmd": "set_pose", "x": x, "y": y, "yaw_deg": yaw}).encode(), (a.host, 5572))
        threading.Thread(target=_pose_thread, daemon=True).start()

    # 送信スケジュール (t_rel 順)
    sched = sorted([("api", r["t_rel"], r) for r in api] + [("in", r["t_rel"], r) for r in ins], key=lambda x: x[1])
    n_sent = 0
    for kind, trel, r in sched:
        wait = t0 + trel - time.time()
        if wait > 0:
            time.sleep(wait)
        if sess().get("state") == "idle":
            print("[reenact] セッションが先に終了", flush=True); break
        if kind == "api":
            req = dict(r["req"]); cmd = req.get("cmd")
            if cmd == "say":
                nbytes = 0
                m_ = str(req.get("pcm", ""))
                try:
                    nbytes = int(m_.strip("<>").split()[0]) * 3 // 4   # base64 文字数 → PCM バイト
                except Exception:  # noqa: BLE001
                    nbytes = 1800
                req["pcm"] = base64.b64encode(bytes(max(2, nbytes // 2 * 2))).decode()
            rep = q(req)
            if cmd == "motion" and "別の動作を再生中" in str(rep):
                # 原本では直前の身振りが終わった直後に送られた (数百 ms の揺らぎで再生中に当たる) → 少し待って再送
                t_try = time.time()
                while time.time() - t_try < 5.0 and "別の動作を再生中" in str(rep):
                    time.sleep(0.2); rep = q(req)
            if cmd != "say":
                print(f"[reenact] {trel:7.2f}s API {json.dumps({k: v for k, v in req.items() if k != 'pcm'}, ensure_ascii=False)} → {str(rep)[:60]}", flush=True)
        else:
            src = r.get("source")
            if src == "user_api":
                m_ = {k: v for k, v in r.items() if k not in ("t", "t_rel", "source", "peer")}
            elif src == "viewer_key":
                m_ = {"cmd": "key", "code": int(r.get("key", -1))}
            elif src == "gamepad" and r.get("pressed") and r.get("button") in (0, 1, 2, 3):
                m_ = {"cmd": "key", "code": ord("1") + int(r["button"])}
            else:
                continue
            u.sendto(json.dumps(m_).encode(), (a.host, 5572))
            print(f"[reenact] {trel:7.2f}s 部長 {json.dumps(m_, ensure_ascii=False)}", flush=True)
        n_sent += 1
    # 原本と同じ長さまで待つ (時間切れで sim が idle にする)
    while time.time() - t0 < dur + 40 and sess().get("state") != "idle":
        time.sleep(1.0)
    time.sleep(8)          # 記録の締め (wav 変換・動画保存)
    new_dirs = sorted(set(glob.glob(os.path.join(a.sessions_dir, "*_s*"))) - before)
    if not new_dirs:
        print("[reenact] 新しい記録フォルダが見つからない"); return 1
    new = new_dirs[-1]
    print(f"[reenact] 送信 {n_sent} 件 / 新記録 {new}", flush=True)
    if a.no_compare:
        return 0
    for _ in range(30):                     # 動画の保存完了を待つ
        if all(os.path.exists(os.path.join(new, f"video_{v}.mp4")) for v in ("robot", "third")):
            break
        time.sleep(2)
    os.environ.setdefault("MUJOCO_GL", "glfw")
    from session_compare import diff_sessions
    rep = diff_sessions(orig, new, every=a.every)
    print(json.dumps(rep, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
