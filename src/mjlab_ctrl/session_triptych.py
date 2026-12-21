#!/usr/bin/env python3
"""session_triptych.py — 見比べ用の 3 面動画:  [原本の録画 (third)] | [state.jsonl からの再描画] | [再演の録画 (third)]

    .venv/bin/python src/mjlab_ctrl/session_triptych.py <原本dir> [--reenact <再演dir>] [--out compare_triptych.mp4] [--fps 30]

帧 k を 3 面とも同じ瞬間に揃える (原本の動画帧 k / state.jsonl の f=k / 再演動画の帧 k)。再演が無ければ右は黒。
各面に見出しと時刻、下段に差分率 (原本 vs 再描画 / 原本 vs 再演) を焼き込む。音声は原本の mic (L) と
robot_voice (R) を付ける (あれば)。"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("MUJOCO_GL", "glfw")
FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("orig")
    ap.add_argument("--reenact", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--cell-w", type=int, default=640, help="各面の幅 (高さは比率維持)")
    ap.add_argument("--third-camera", choices=("auto", "fixed", "follow"), default="auto")
    a = ap.parse_args()
    import cv2
    import mujoco
    import numpy as np
    import session_replay as SR

    orig = a.orig.rstrip("/"); out = a.out or os.path.join(orig, "compare_triptych.mp4")
    cap_o = cv2.VideoCapture(os.path.join(orig, "video_third.mp4"))
    W, H = int(cap_o.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap_o.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cap_r = cv2.VideoCapture(os.path.join(a.reenact, "video_third.mp4")) if a.reenact else None
    rows = {int(r["f"]): r for r in SR.load_states(orig)}
    sync = json.load(open(os.path.join(orig, "video_sync.json"))) if os.path.exists(os.path.join(orig, "video_sync.json")) else {}
    spec = sync.get("third_camera") or {"mode": "follow"}
    if a.third_camera == "fixed":
        spec = {"mode": "fixed", "azimuth": 90.0, "elevation": -45.0, "distance": 9.5, "lookat": [3.7, 0.6, 0.4]}
    elif a.third_camera == "follow":
        spec = {"mode": "follow"}
    m, d, gb, gjadr = SR.build_scene()
    m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), W); m.vis.global_.offheight = max(int(m.vis.global_.offheight), H)
    ren = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    if spec.get("mode") == "fixed":
        cam.azimuth, cam.elevation, cam.distance = spec["azimuth"], spec["elevation"], spec["distance"]; cam.lookat[:] = spec["lookat"]
    else:
        cam.azimuth, cam.elevation, cam.distance = 135.0, -28.0, 5.0; cam.lookat[:] = [0.6, 0.6, 0.7]

    cw = a.cell_w; ch = int(H * cw / W); bar = 36; foot = 30
    OW, OH = cw * 3, bar + ch + foot
    tmp = out + ".video.mp4"
    p = subprocess.Popen([FF, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{OW}x{OH}",
                          "-r", str(a.fps), "-i", "pipe:", "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
                          "-pix_fmt", "yuv420p", tmp], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    def frac(a_, b_):
        return float((cv2.absdiff(a_, b_).max(axis=2) > 24).mean())
    k = 0
    while True:
        ok, fo = cap_o.read()
        if not ok or k not in rows:
            break
        SR.apply_row(m, d, gb, gjadr, rows[k])
        if spec.get("mode") != "fixed":
            SR.track_third(cam, d, gb)
        ren.update_scene(d, camera=cam); fr = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
        fe = None
        if cap_r is not None:
            okr, fe = cap_r.read()
            if not okr:
                fe = None
        f1, f2 = frac(fo, fr), (frac(fo, fe) if fe is not None else None)
        canvas = np.zeros((OH, OW, 3), np.uint8)
        for i, (img, title) in enumerate(((fo, "original recording (third)"), (fr, "re-render from state.jsonl"),
                                          (fe, "re-enacted run (third)"))):
            x0 = i * cw
            if img is not None:
                canvas[bar:bar + ch, x0:x0 + cw] = cv2.resize(img, (cw, ch))
            else:
                cv2.putText(canvas, "(no re-enactment)", (x0 + 20, bar + ch // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (120, 120, 120), 2)
            cv2.putText(canvas, title, (x0 + 10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (80, 230, 255), 2)
        t = k / a.fps
        cv2.putText(canvas, f"t = {t:6.2f} s   frame {k}", (10, OH - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1)
        cv2.putText(canvas, f"diff vs state re-render: {f1*100:4.1f}%", (cw + 10, OH - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (120, 255, 120) if f1 < 0.02 else (80, 80, 255), 1)
        if f2 is not None:
            cv2.putText(canvas, f"diff vs re-enactment: {f2*100:4.1f}%", (2 * cw + 10, OH - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (120, 255, 120) if f2 < 0.05 else (80, 80, 255), 1)
        p.stdin.write(canvas.tobytes()); k += 1
        if k % 900 == 0:
            print(f"[triptych] {k} frames", flush=True)
    p.stdin.close(); p.wait(timeout=600)
    # 音声 (原本の mic L / robot_voice R)
    try:
        from session_video import _mux_audio
        made = _mux_audio(orig, [(tmp, out)], lambda s: print(f"[triptych] {s}", flush=True))
        if not made:
            os.replace(tmp, out)
    except Exception as e:  # noqa: BLE001
        print(f"[triptych] 音声合成なし ({e})"); os.replace(tmp, out)
    print(f"[triptych] wrote {out} ({k} frames, {k / a.fps:.1f}s, {OW}x{OH})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
