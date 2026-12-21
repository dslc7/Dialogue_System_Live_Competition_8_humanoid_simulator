#!/usr/bin/env python3
"""session_replay.py — セッション記録 (state.jsonl) を **MuJoCo 上で完全再現**する。

session_video.py が録った state.jsonl (30Hz: robot qpos[0:36] + 部長 [pos3,quat4,関節10]) を、
録画時と同じシーン (店舗 + 関節つき部長) に流し込んで再生する。物理は回さない (記録値をそのまま
姿勢に反映) ので、録画時と寸分違わぬ動きになる。視点は自由 (マウスで回す / 固定カメラ)。

    .venv/bin/python src/mjlab_ctrl/session_replay.py logs/sessions/20260926_141125_s1            # viewer で再生
    .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --speed 2 --start 30                   # 2 倍速, 30 秒から
    .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render out.mp4 --camera third        # 任意視点を MP4 に
    .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --render out.mp4 --camera ego_view --size 960x960
    .venv/bin/python src/mjlab_ctrl/session_replay.py <dir> --snapshot t=12.5 out.png             # 1 枚だけ

  viewer 内キー:
    1 第三人称 (robot と部長を自動で追う)   2 ロボット一人称   3 部長一人称   0 自由視点 (マウスで回す)
    Space 一時停止   ← → 5 秒移動   [ ] 速度 (0.5〜2 倍は音声も追従、それ以外は無音)   Esc 終了
  音声: 会場マイク (部長の声) と robot の声を記録の時刻に合わせて再生 (ffplay)。--no-audio で無効。
  --render は音声 (mic.wav L / robot_voice.wav R) があれば合成する。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"


def load_states(d: str):
    rows = []
    with open(os.path.join(d, "state.jsonl"), encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except Exception:  # noqa: BLE001  (途中で落ちた最終行など)
                continue
    if not rows:
        raise SystemExit(f"state.jsonl が空: {d}")
    t0 = rows[0]["t"]
    for r in rows:
        r["rel"] = r["t"] - t0
    return rows


def build_scene():
    """session_video.StateMirror と同じモデル (店舗 + 関節つき部長)。購読はしない。"""
    import mujoco
    from session_video import _default_scene
    spec = mujoco.MjSpec.from_file(_default_scene())
    gb, gjadr = -1, []
    try:
        h = mujoco.MjSpec.from_file(str(REPO / "src" / "user_avatar" / "guest_human.xml"))
        spec.worldbody.add_frame().attach_body(h.worldbody.first_body(), "guest_", "")
        guest_ok = True
    except Exception as exc:  # noqa: BLE001
        print(f"[replay] guest attach 失敗 ({exc}) — robot のみ", file=sys.stderr)
        guest_ok = False
    # ★ user_eye は XML では旧 mocap 人形 (静止) に付いているため、関節つき部長の頭へ付け替える
    #   (これが無いと部長一人称が初期位置のまま動かない: 2026-10-04 指摘)
    from session_scene import attach_user_eye
    attach_user_eye(spec)
    m = spec.compile()
    d = mujoco.MjData(m)
    uid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "user")
    if uid >= 0:
        for gi in range(m.ngeom):
            if m.geom_bodyid[gi] == uid:
                m.geom_rgba[gi, 3] = 0.0
    if guest_ok:
        try:
            gb = int(m.joint("guest_hroot").qposadr[0])
            for k in ("neck", "neck_yaw", "hip_l", "knee_l", "hip_r", "knee_r", "sho_l", "sho_r", "elb_l", "elb_r"):
                try:
                    gjadr.append(int(m.joint(f"guest_{k}").qposadr[0]))
                except Exception:  # noqa: BLE001
                    gjadr.append(-1)
        except Exception:  # noqa: BLE001
            gb = -1
    return m, d, gb, gjadr


def apply_row(m, d, gb, gjadr, row) -> None:
    import mujoco
    rq = row.get("rq") or []
    n = min(len(rq), 36)
    d.qpos[0:n] = rq[:n]
    gq = row.get("gq")
    if gb >= 0 and gq and len(gq) >= 7:
        d.qpos[gb:gb + 7] = gq[0:7]
        for j, adr in enumerate(gjadr):
            if adr >= 0 and 7 + j < len(gq):
                d.qpos[adr] = gq[7 + j]
    mujoco.mj_forward(m, d)


def row_at(rows, rel: float):
    """rel 秒に最も近い行 (二分探索)。"""
    lo, hi = 0, len(rows) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if rows[mid]["rel"] < rel:
            lo = mid + 1
        else:
            hi = mid
    return rows[lo]


USER_BACK = dict(ahead=1.8, dist=4.2, elev=-24.0, z=1.0)   # 部長の背後カメラ (ゲーム風): 注視点は前方 1.8m 高さ 1.0m, 距離 4.2m, 俯角 24°


def user_back_camera(cam, d, gb) -> None:
    """部長 (guest) の少し後ろ上から、部長の向いている方を見るカメラ (ゲームの三人称視点)。
    gq の quat (w,x,y,z) から yaw を取り、lookat = 部長の位置 + 前方 ahead、azimuth = yaw。"""
    if gb < 0:
        return
    x, y = float(d.qpos[gb]), float(d.qpos[gb + 1])
    w, qx, qy, qz = (float(v) for v in d.qpos[gb + 3:gb + 7])
    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    cam.type = 0                               # mjCAMERA_FREE
    cam.lookat[:] = [x + USER_BACK["ahead"] * math.cos(yaw), y + USER_BACK["ahead"] * math.sin(yaw), USER_BACK["z"]]
    cam.azimuth = math.degrees(yaw)
    cam.elevation = USER_BACK["elev"]
    cam.distance = USER_BACK["dist"]


def make_camera(m, name: str):
    import mujoco
    cam = mujoco.MjvCamera()
    if name in ("third", "user_back"):
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = 135.0, -28.0, 5.0
        cam.lookat[:] = [0.6, 0.6, 0.7]
        return cam
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, name)
    if cid < 0:
        raise SystemExit(f"camera '{name}' がシーンに無い (ego_view / user_eye / third / user_back)")
    cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
    cam.fixedcamid = cid
    return cam


def track_third(cam, d, gb) -> None:
    rx, ry = float(d.qpos[0]), float(d.qpos[1])
    if gb >= 0:
        gx, gy = float(d.qpos[gb]), float(d.qpos[gb + 1])
        cx, cy = (rx + gx) / 2, (ry + gy) / 2
        dist = max(4.5, 1.5 * math.hypot(rx - gx, ry - gy) + 2.5)
    else:
        cx, cy, dist = rx, ry, 4.5
    cam.lookat[0] = 0.9 * cam.lookat[0] + 0.1 * cx
    cam.lookat[1] = 0.9 * cam.lookat[1] + 0.1 * cy
    cam.lookat[2] = 0.7
    cam.distance = 0.9 * cam.distance + 0.1 * dist


def render(rows, m, d, gb, gjadr, out: str, camera: str, size: str, fps: int, outdir: str) -> None:
    import mujoco
    import numpy as np
    w, h = (int(v) for v in size.lower().split("x"))
    m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), w)
    m.vis.global_.offheight = max(int(m.vis.global_.offheight), h)
    r = mujoco.Renderer(m, h, w)
    cam = make_camera(m, camera)
    tmp = out + ".video.mp4"
    p = subprocess.Popen([FF, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                          "-s", f"{w}x{h}", "-r", str(fps), "-i", "pipe:", "-an",
                          "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", tmp],
                         stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, bufsize=0)
    total = rows[-1]["rel"]
    n = int(total * fps) + 1
    for k in range(n):
        row = row_at(rows, k / fps)
        apply_row(m, d, gb, gjadr, row)
        if camera == "third":
            track_third(cam, d, gb)
        elif camera == "user_back":
            user_back_camera(cam, d, gb)
        r.update_scene(d, camera=cam)
        p.stdin.write(np.ascontiguousarray(r.render()).tobytes())
        if k % (fps * 10) == 0:
            print(f"[replay] render {k / fps:5.1f}/{total:.1f}s", flush=True)
    p.stdin.close(); p.wait(timeout=300)
    from session_video import _mux_audio
    made = _mux_audio(outdir, [(tmp, out)], lambda s: print(f"[replay] {s}", flush=True))
    print(f"[replay] 出力: {made or [tmp]}  ({n} 帧, {total:.1f}s, {camera} {w}x{h} {fps}fps)", flush=True)


def build_replay_audio(d: str, state_t0: float) -> str | None:
    """mic.wav (部長の声, mic_t_first_wall 起点) と robot_voice.wav (t0_wall 起点) を state.jsonl の
    先頭時刻に揃えて 1 本の wav (L=部長 / R=robot の 16k 立体声、混ぜない) にする。無ければ None。"""
    import numpy as np
    import wave
    try:
        man = json.load(open(os.path.join(d, "manifest.json"), encoding="utf-8"))
    except Exception:  # noqa: BLE001
        man = {}
    t0_wall = float(man.get("t0_wall") or state_t0)
    mic_t = man.get("mic_t_first_wall")
    mic_t = float(mic_t) if mic_t else t0_wall
    tracks = []
    for name, start in (("mic.wav", mic_t), ("robot_voice.wav", t0_wall)):
        p = os.path.join(d, name)
        if not (os.path.exists(p) and os.path.getsize(p) > 44):
            continue
        with wave.open(p, "rb") as wf:
            sr = wf.getframerate()
            x = np.frombuffer(wf.readframes(wf.getnframes()), np.int16).astype(np.float32)
        off = int(round((start - state_t0) * sr))       # state 先頭からのサンプル位置 (負なら先頭を切る)
        if off < 0:
            x = x[-off:]; off = 0
        tracks.append((off, x, sr))
    if not tracks:
        return None
    sr = tracks[0][2]
    n = max(off + len(x) for off, x, _ in tracks)
    mix = np.zeros((n, 2), np.float32)
    for i, (off, x, _) in enumerate(tracks):
        rms = float(np.sqrt((x ** 2).mean())) if len(x) else 0.0
        g = min(6000.0 / rms, 8.0) if rms > 50 else 1.0
        mix[off:off + len(x), i] += x * g                              # L=部長 (会場マイク) / R=robot。混ぜない
    out = os.path.join(d, "replay_audio.wav")
    with wave.open(out, "wb") as wf:
        wf.setnchannels(2); wf.setsampwidth(2); wf.setframerate(sr)
        wf.writeframes(np.clip(mix, -32767, 32767).astype(np.int16).tobytes())
    return out


class AudioPlayer:
    """ffplay を位置指定で起動し直すだけの単純な再生器 (seek / pause / 速度変更に追従)。"""

    def __init__(self, path: str | None):
        self.path = path
        self.p = None
        self.pos0 = 0.0
        self.t_start = 0.0
        self.speed = 1.0

    def _kill(self):
        if self.p is not None and self.p.poll() is None:
            try:
                self.p.terminate(); self.p.wait(timeout=2)
            except Exception:  # noqa: BLE001
                self.p.kill()
        self.p = None

    def play_from(self, rel: float, speed: float):
        self._kill()
        if not self.path or not (0.5 <= speed <= 2.0):
            return
        ff = "/usr/bin/ffplay" if os.path.exists("/usr/bin/ffplay") else "ffplay"
        args = [ff, "-nodisp", "-autoexit", "-loglevel", "quiet", "-ss", f"{max(0.0, rel):.3f}"]
        if abs(speed - 1.0) > 1e-3:
            args += ["-af", f"atempo={speed:.3f}"]
        try:
            self.p = subprocess.Popen(args + [self.path], stdin=subprocess.DEVNULL,
                                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.pos0, self.t_start, self.speed = rel, time.monotonic(), speed
        except Exception:  # noqa: BLE001
            self.p = None

    def stop(self):
        self._kill()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dir", help="logs/sessions/<日時>_s<seq>")
    ap.add_argument("--no-audio", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--start", type=float, default=0.0, help="再生開始 (秒)")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--render", default=None, help="viewer を出さず MP4 へ描画 (出力パス)")
    ap.add_argument("--camera", default="third", help="third | ego_view | user_eye | <シーンのカメラ名>")
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--snapshot", nargs=2, metavar=("t=SEC", "OUT.png"), default=None)
    a = ap.parse_args()
    os.environ.setdefault("MUJOCO_GL", "glfw")
    import mujoco

    rows = load_states(a.dir)
    m, d, gb, gjadr = build_scene()
    print(f"[replay] {a.dir}: {len(rows)} 行, {rows[-1]['rel']:.1f}s, 部長 {'あり' if gb >= 0 and rows[0].get('gq') else 'なし'}", flush=True)

    if a.snapshot:
        import cv2
        import numpy as np
        t = float(a.snapshot[0].split("=")[-1])
        w, h = (int(v) for v in a.size.lower().split("x"))
        m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), w)
        m.vis.global_.offheight = max(int(m.vis.global_.offheight), h)
        apply_row(m, d, gb, gjadr, row_at(rows, t))
        cam = make_camera(m, a.camera)
        if a.camera == "third":
            for _ in range(60):
                track_third(cam, d, gb)
        r = mujoco.Renderer(m, h, w); r.update_scene(d, camera=cam)
        cv2.imwrite(a.snapshot[1], cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
        print(f"[replay] snapshot t={t}s → {a.snapshot[1]}")
        return 0

    if a.render:
        render(rows, m, d, gb, gjadr, a.render, a.camera, a.size, a.fps, a.dir)
        return 0

    import mujoco.viewer
    state = {"paused": False, "speed": a.speed, "rel": a.start, "seek": 0.0, "view": "third", "dirty": True}
    VIEWS = {49: "third", 50: "ego_view", 51: "user_eye", 48: "free"}     # 1 / 2 / 3 / 0

    def key_cb(key):
        if key == 32:                       # Space
            state["paused"] = not state["paused"]; state["dirty"] = True
        elif key == 263:                    # ←
            state["seek"] -= 5.0; state["dirty"] = True
        elif key == 262:                    # →
            state["seek"] += 5.0; state["dirty"] = True
        elif key == 91:                     # [
            state["speed"] = max(0.1, state["speed"] / 1.5); state["dirty"] = True
        elif key == 93:                     # ]
            state["speed"] = min(8.0, state["speed"] * 1.5); state["dirty"] = True
        elif key in VIEWS:
            state["view"] = VIEWS[key]; state["cam_dirty"] = True

    audio = AudioPlayer(None if a.no_audio else build_replay_audio(a.dir, rows[0]["t"]))
    if audio.path:
        print(f"[replay] 音声: {audio.path}", flush=True)
    else:
        print("[replay] 音声なし (mic.wav / robot_voice.wav が無い か --no-audio)", flush=True)
    fixed_ids = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, n) for n in ("ego_view", "user_eye")}
    total = rows[-1]["rel"]
    with mujoco.viewer.launch_passive(m, d, key_callback=key_cb, show_left_ui=False, show_right_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        v.cam.azimuth, v.cam.elevation, v.cam.distance = 135.0, -28.0, 5.0
        v.cam.lookat[:] = [0.6, 0.6, 0.7]
        state["cam_dirty"] = True
        last = time.monotonic()
        try:
            while v.is_running():
                now = time.monotonic()
                dt = now - last
                last = now
                if not state["paused"]:
                    state["rel"] += dt * state["speed"]
                if state["seek"]:
                    state["rel"] = max(0.0, state["rel"] + state["seek"]); state["seek"] = 0.0
                if state["rel"] > total:
                    if a.loop:
                        state["rel"] = 0.0; state["dirty"] = True
                    else:
                        state["rel"] = total
                        if not state["paused"]:
                            state["paused"] = True; state["dirty"] = True
                if state["dirty"]:                                   # 再生位置/速度/一時停止が変わった → 音声を張り直す
                    state["dirty"] = False
                    if state["paused"]:
                        audio.stop()
                    else:
                        audio.play_from(state["rel"], state["speed"])
                apply_row(m, d, gb, gjadr, row_at(rows, state["rel"]))
                if state.get("cam_dirty"):
                    state["cam_dirty"] = False
                    vw = state["view"]
                    if vw in fixed_ids and fixed_ids[vw] >= 0:
                        v.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                        v.cam.fixedcamid = fixed_ids[vw]
                    else:
                        v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                        if vw == "third":
                            v.cam.azimuth, v.cam.elevation, v.cam.distance = 135.0, -28.0, 5.0
                if state["view"] == "third":
                    track_third(v.cam, d, gb)
                try:
                    v.set_texts([(mujoco.mjtFont.mjFONT_BIG, mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                                  f"REPLAY {os.path.basename(a.dir.rstrip('/'))}  [{state['view']}]",
                                  f"{state['rel']:6.1f} / {total:.1f}s  x{state['speed']:.2g}"
                                  + ("  (paused)" if state["paused"] else "")),
                                 (mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                                  "1 third  2 robot  3 user  0 free", "Space pause   <- -> 5s   [ ] speed")])
                except Exception:  # noqa: BLE001
                    pass
                v.sync()
                time.sleep(1 / 60)
        finally:
            audio.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
