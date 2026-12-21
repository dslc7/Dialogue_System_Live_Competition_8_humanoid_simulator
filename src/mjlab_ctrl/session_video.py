#!/usr/bin/env python3
"""session_video.py — 対話セッションの **視点動画を MuJoCo から直接 30fps で録る** (別プロセス)。

status 窓の REC (ZMQ の JPEG 15fps を再編碼) とは別物。sim の状態 (b"xq" 50Hz + 部長 b"gq") を
鏡写しにした MuJoCo モデルをこのプロセスで持ち、3 つの視点を **オフスクリーン描画** して
生 RGB のまま ffmpeg (x264 ultrafast) へ流す。物理ループには触れない (ego_camera.py と同じ設計:
描画を物理プロセスに入れると実時間率が落ちる)。本機の描画は 1 枚 ~1ms (glfw+NVIDIA) なので
3 視点 × 30fps でも 1 割未満。

  出力 (セッション記録フォルダ logs/sessions/<日時>_s<seq>/ に直接):
    video_robot.mp4   ロボット一人称 (カメラ ego_view)      640x640 30fps
    video_user.mp4    部長一人称     (カメラ user_eye)      640x640 30fps
    video_third.mp4   第三人称全景   (固定: 観客側から斜め 45° 俯瞰で売り場全体。SESSION_THIRD_FOLLOW=1 で
                                      旧来の robot と部長を追う自由カメラ) 1280x720 30fps
    video_sync.json   t_first_wall / fps / frames (各行の t と突き合わせる)
    state.jsonl       ★再現用の全状態 (描画と同じ 30Hz): 1 行 = {"t": 壁時計, "f": 帧番号,
                      "rq": robot qpos[0:36] (base pos3+quat4 + 29 関節), "gq": 部長 [pos3, quat4, 関節10] or null}
                      → session_replay.py で MuJoCo 上に完全再現 (視点も自由に描き直せる)
  ★途中保存: 録画中は *.video.mp4 (fragmented MP4, 音声なし) が 2 秒ごとに伸びる = いつ落ちても
    その時点まで再生できる。停止 (SIGTERM/SIGINT) で、フォルダに mic.wav / robot_voice.wav が
    あれば L=会場マイク / R=robot 声 を合成した video_*.mp4 を作り *.video.mp4 を消す。無ければ
    *.video.mp4 をそのまま video_*.mp4 に改名 (音声なし)。

  起動は sim_bridge.py がセッション開始 (リセット受理) で行い、終了 (5 分満了 / 次のリセット) で
  SIGTERM する。手動:
    DISPLAY=:1 MUJOCO_GL=glfw .venv/bin/python src/mjlab_ctrl/session_video.py --outdir /tmp/x
  環境変数: DSLC8_SESSION_VIDEO=0 (橋が起動しない) / DSLC8_SESSION_VIDEO_FPS (既定 30)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
NQ_STORE = 50
FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"
RATE = 16000


def _default_scene() -> str:
    scn = ("scene_g1.xml" if os.environ.get("MJLAB_SCENE", "store").lower() == "plain"
           else "scene_g1_store.xml")
    return str(REPO / "extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls" / scn)


class StateMirror:
    """mjlab_sim の b"xq" (robot qpos) と部長 (b"gq" / UDP 5572 pose) を MjData に写す。ego_camera.py と同じ。"""

    def __init__(self, scene: str, gt_port: int, guest_port: int):
        import mujoco
        import zmq
        self.mujoco = mujoco
        spec = mujoco.MjSpec.from_file(scene)
        guest_ok = False
        try:
            h = mujoco.MjSpec.from_file(str(REPO / "src" / "user_avatar" / "guest_human.xml"))
            spec.worldbody.add_frame().attach_body(h.worldbody.first_body(), "guest_", "")
            guest_ok = True
        except Exception as exc:  # noqa: BLE001
            print(f"[session_video] guest attach 失敗 ({exc}) — robot のみ描画", file=sys.stderr, flush=True)
        # ★ user_eye を関節つき部長の頭へ付け替える (XML のままだと旧 mocap 人形の初期位置に固定され、
        #   video_user.mp4 が部長の移動に追従しない: 2026-10-04 指摘)
        from session_scene import attach_user_eye
        attach_user_eye(spec)
        self.m = spec.compile()
        self.d = mujoco.MjData(self.m)
        uid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "user")
        if uid >= 0:                                     # 旧 mocap 人形は透明化
            for gi in range(self.m.ngeom):
                if self.m.geom_bodyid[gi] == uid:
                    self.m.geom_rgba[gi, 3] = 0.0
        self.gb, self.gjadr = -1, []
        if guest_ok:
            try:
                self.gb = int(self.m.joint("guest_hroot").qposadr[0])
                for k in ("neck", "neck_yaw", "hip_l", "knee_l", "hip_r", "knee_r", "sho_l", "sho_r", "elb_l", "elb_r"):
                    try:
                        self.gjadr.append(int(self.m.joint(f"guest_{k}").qposadr[0]))
                    except Exception:  # noqa: BLE001
                        self.gjadr.append(-1)
            except Exception:  # noqa: BLE001
                self.gb = -1
        ctx = zmq.Context.instance()
        self.sub = ctx.socket(zmq.SUB)
        # ★ CONFLATE は connect **前** に設定しないと無効 (ZMQ 仕様)。以前は connect 後に
        #   設定していたため xq (50Hz) が溜まり、update() が 1 帧 1 通しか取らないので
        #   動画の robot だけ (1 - fps/50)·t 遅れていった (2026-10-03 大会ログで判明)。
        #   部長の gq は元から connect 前に設定していたので正しかった。
        self.sub.setsockopt(zmq.SUBSCRIBE, b"xq")
        self.sub.setsockopt(zmq.CONFLATE, 1)
        self.sub.setsockopt(zmq.RCVTIMEO, 0)
        self.sub.connect(f"tcp://127.0.0.1:{gt_port}")
        self.gsub = ctx.socket(zmq.SUB)
        self.gsub.setsockopt(zmq.SUBSCRIBE, b"gq")
        self.gsub.setsockopt(zmq.CONFLATE, 1)
        self.gsub.setsockopt(zmq.RCVTIMEO, 0)
        self.gsub.connect(f"tcp://127.0.0.1:{guest_port}")
        self.zmq = zmq
        self.psock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.psock.settimeout(0.02)
        self.got_xq = False
        self.guest_xy = None

    def _guest_pose(self):
        try:
            self.psock.sendto(b'{"cmd": "pose"}', ("127.0.0.1", 5572))
            r = json.loads(self.psock.recvfrom(4096)[0].decode())
            return float(r["x"]), float(r["y"]), math.radians(float(r["yaw_deg"]))
        except Exception:  # noqa: BLE001
            return None

    def update(self) -> bool:
        import numpy as np
        zmq = self.zmq
        d, m = self.d, self.m
        try:
            msg = self.sub.recv(flags=zmq.NOBLOCK)
            arr = np.frombuffer(msg[2:], np.float32)
            if len(arr) >= 43:
                d.qpos[0:29] = arr[0:29]
                d.qpos[29:36] = arr[36:43]
                self.got_xq = True
        except zmq.Again:
            pass
        if self.gb >= 0:
            got = False
            try:
                graw = self.gsub.recv(flags=zmq.NOBLOCK)
                garr = np.frombuffer(graw[2:], np.float32)
                if len(garr) >= 17:
                    d.qpos[self.gb:self.gb + 7] = garr[0:7]
                    for j, adr in enumerate(self.gjadr):
                        if adr >= 0:
                            d.qpos[adr] = garr[7 + j]
                    got = True
            except zmq.Again:
                pass
            if not got:
                gp = self._guest_pose()
                if gp is not None:
                    d.qpos[self.gb:self.gb + 3] = [gp[0], gp[1], 0.9413]
                    d.qpos[self.gb + 3:self.gb + 7] = [math.cos(gp[2] / 2), 0.0, 0.0, math.sin(gp[2] / 2)]
            self.guest_xy = (float(d.qpos[self.gb]), float(d.qpos[self.gb + 1]))
        self.mujoco.mj_forward(m, d)
        return self.got_xq

    def guest_vec(self):
        """部長の状態ベクトル [pos3, quat4, 関節10] (無ければ None)。"""
        if self.gb < 0:
            return None
        d = self.d
        base = [float(v) for v in d.qpos[self.gb:self.gb + 7]]
        joints = [float(d.qpos[a]) if a >= 0 else 0.0 for a in self.gjadr]
        return base + joints


def _ffmpeg(path: str, w: int, h: int, fps: int) -> subprocess.Popen:
    return subprocess.Popen(
        [FF, "-y", "-loglevel", "error",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "pipe:",
         "-an", "-c:v", "libx264", "-preset", "ultrafast", "-crf", "21", "-pix_fmt", "yuv420p",
         "-g", str(fps * 2), "-keyint_min", str(fps * 2),
         "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-frag_duration", "2000000",
         path],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, bufsize=0)


def _mux_audio(outdir: str, videos: list[tuple[str, str]], log, t_first_wall: float | None = None) -> list[str]:
    """mic.wav (L=部長/会場) + robot_voice.wav (R=robot) を **映像 1 帧目の時刻に揃えて** 合成
    (mic は manifest の mic_t_first_wall 起点、robot_voice は t0_wall 起点。映像は t_first_wall 起点)。
    L/R は混ぜない (利用者要望: 部長と系統の声は別チャンネル)。無ければ映像のみで改名。"""
    import numpy as np
    import wave
    mic_p, rob_p = os.path.join(outdir, "mic.wav"), os.path.join(outdir, "robot_voice.wav")
    try:
        man = json.load(open(os.path.join(outdir, "manifest.json"), encoding="utf-8"))
    except Exception:  # noqa: BLE001
        man = {}
    t0 = float(man.get("t0_wall") or (t_first_wall or 0.0))
    starts = {mic_p: float(man.get("mic_t_first_wall") or t0), rob_p: t0}
    v0 = float(t_first_wall or t0)
    apath = None
    try:
        chans = []
        for p in (mic_p, rob_p):
            if os.path.exists(p) and os.path.getsize(p) > 44:
                with wave.open(p, "rb") as wf:
                    x = np.frombuffer(wf.readframes(wf.getnframes()), np.int16).astype(np.float32)
                off = int(round((v0 - starts[p]) * RATE))     # 映像 1 帧目より前の音は切る / 後なら無音で埋める
                x = x[off:] if off >= 0 else np.concatenate([np.zeros(-off, np.float32), x])
                chans.append(x)
            else:
                chans.append(np.zeros(0, np.float32))
        n = max(len(chans[0]), len(chans[1]))
        if n > RATE // 2:
            mic = np.pad(chans[0], (0, n - len(chans[0]))); rob = np.pad(chans[1], (0, n - len(chans[1])))
            for ch in (mic, rob):
                rms = float(np.sqrt((ch ** 2).mean())) if len(ch) else 0.0
                if rms > 50:
                    ch *= min(6000.0 / rms, 8.0)
            st = np.clip(np.stack([mic, rob], axis=1), -32767, 32767).astype(np.int16)
            apath = os.path.join(outdir, "video_audio.tmp.wav")
            with wave.open(apath, "wb") as wf:
                wf.setnchannels(2); wf.setsampwidth(2); wf.setframerate(RATE); wf.writeframes(st.tobytes())
    except Exception as e:  # noqa: BLE001
        log(f"音声読込失敗 ({e}) → 映像のみ")
        apath = None
    made = []
    for tmp, final in videos:
        if not (os.path.exists(tmp) and os.path.getsize(tmp) > 1000):
            continue
        try:
            if apath:
                subprocess.run([FF, "-y", "-loglevel", "error", "-i", tmp, "-i", apath,
                                "-c:v", "copy", "-c:a", "aac", "-b:a", "128k", "-shortest", final],
                               check=True, timeout=180)
                os.remove(tmp)
            else:
                os.replace(tmp, final)
            made.append(os.path.basename(final))
        except Exception as e:  # noqa: BLE001
            log(f"合成失敗 {os.path.basename(final)} ({e}) — 映像のみ {os.path.basename(tmp)} を残す")
    if apath:
        try:
            os.remove(apath)
        except OSError:
            pass
    return made


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--scene", default=_default_scene())
    ap.add_argument("--fps", type=int, default=int(os.environ.get("DSLC8_SESSION_VIDEO_FPS", "30")))
    ap.add_argument("--gt-port", type=int, default=5560)
    ap.add_argument("--guest-port", type=int, default=int(os.environ.get("MJLAB_GUEST_PORT", 5564)))
    ap.add_argument("--pov-size", type=int, default=640)
    ap.add_argument("--third-size", default="1280x720")
    ap.add_argument("--max-sec", type=float, default=0.0, help="test: stop by itself after N s")
    ap.add_argument("--parent-pid", type=int, default=0, help="この PID が消えたら停止 (橋の巻き添え防止)")
    ap.add_argument("--spool", default=None, help="armed 時の一時書き先 (記録ルートと同じ FS。GO 後に outdir へ rename)")
    ap.add_argument("--armed", default=None, metavar="GO_FILE",
                    help="初期化だけ済ませて待機し、SIGUSR1 で GO_FILE ({\"outdir\": ...}) を読んで録画開始 (起動遅延 ~0.7s を隠す)")
    a = ap.parse_args()
    os.environ.setdefault("MUJOCO_GL", "glfw")
    import mujoco
    import numpy as np

    log = lambda s: print(f"[session_video] {s}", flush=True)  # noqa: E731
    mir = StateMirror(a.scene, a.gt_port, a.guest_port)
    m, d = mir.m, mir.d
    tw, th = (int(v) for v in a.third_size.lower().split("x"))
    m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), tw, a.pov_size)
    m.vis.global_.offheight = max(int(m.vis.global_.offheight), th, a.pov_size)
    r_pov = mujoco.Renderer(m, a.pov_size, a.pov_size)
    r_third = mujoco.Renderer(m, th, tw)

    def fixed(name):
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, name)
        if cid < 0:
            return None
        c = mujoco.MjvCamera(); c.type = mujoco.mjtCamera.mjCAMERA_FIXED; c.fixedcamid = cid
        return c
    cam_robot, cam_user = fixed("ego_view"), fixed("user_eye")
    cam_third = mujoco.MjvCamera()
    cam_third.type = mujoco.mjtCamera.mjCAMERA_FREE
    # 既定は**固定**の全景 (2026-09-27 主催者要望): 観客側 (y<0) の斜め上 45° から売り場全体
    # (x 0..7, y -2..2, 奥棚・突き当たり棚・丸テーブル・入口) が 1 画面に収まる構図。
    # 追う構図が欲しいときだけ SESSION_THIRD_FOLLOW=1 (旧挙動)。
    THIRD_FOLLOW = os.environ.get("SESSION_THIRD_FOLLOW", "0") == "1"
    if THIRD_FOLLOW:
        cam_third.azimuth, cam_third.elevation, cam_third.distance = 135.0, -28.0, 5.0
        cam_third.lookat[:] = [0.6, 0.6, 0.7]
    else:
        cam_third.azimuth, cam_third.elevation, cam_third.distance = 90.0, -45.0, 9.5
        cam_third.lookat[:] = [3.7, 0.6, 0.4]

    views = []          # (name, renderer, camera, w, h)
    if cam_robot is not None:
        views.append(("robot", r_pov, cam_robot, a.pov_size, a.pov_size))
    if cam_user is not None:
        views.append(("user", r_pov, cam_user, a.pov_size, a.pov_size))
    views.append(("third", r_third, cam_third, tw, th))

    # 書き先: armed + --spool なら GO 前に spool (記録ルートと同じ FS) へ ffmpeg を起動しておき、
    # GO 後に outdir へ rename する (ffmpeg は開いたまま書き続けられる) = 起動遅延ゼロで 1 帧目から
    spool = a.spool if (a.armed and a.spool) else None
    wdir = spool or a.outdir
    os.makedirs(wdir, exist_ok=True)
    procs = {}
    for name, _, _, w, h in views:
        procs[name] = _ffmpeg(os.path.join(wdir, f"video_{name}.video.mp4"), w, h, a.fps)
    state_f = open(os.path.join(wdir, "state.jsonl"), "a", encoding="utf-8")   # 再現用 (30Hz)

    if a.armed:
        go = {"flag": False}
        signal.signal(signal.SIGUSR1, lambda *_: go.__setitem__("flag", True))
        armed_stop = {"flag": False}
        signal.signal(signal.SIGTERM, lambda *_: armed_stop.__setitem__("flag", True))
        signal.signal(signal.SIGINT, lambda *_: armed_stop.__setitem__("flag", True))
        log(f"armed: 初期化完了 (encoders ready in {wdir})、GO (SIGUSR1) 待ち")
        while not go["flag"]:
            dead = a.parent_pid and not os.path.exists(f"/proc/{a.parent_pid}")
            if armed_stop["flag"] or dead:
                log("armed のまま停止 (仕切り直し / 親消失)")
                for pr in procs.values():
                    try:
                        pr.stdin.close(); pr.wait(timeout=10)
                    except Exception:  # noqa: BLE001
                        pr.kill()
                state_f.close()
                if spool:
                    import shutil
                    shutil.rmtree(spool, ignore_errors=True)
                return 0
            mir.update()                      # 待機中も状態を追う (GO の瞬間に最新姿勢で 1 帧目)
            time.sleep(0.02)
        try:
            a.outdir = json.load(open(a.armed, encoding="utf-8"))["outdir"]
        except Exception as e:  # noqa: BLE001
            log(f"GO ファイル読めず ({e}) — 停止")
            return 1
        os.makedirs(a.outdir, exist_ok=True)
    files = [(os.path.join(a.outdir, f"video_{name}.video.mp4"), os.path.join(a.outdir, f"video_{name}.mp4"))
             for name, _, _, _, _ in views]
    try:                                        # 以後のログは記録フォルダの video.log にも残す
        _vlog = open(os.path.join(a.outdir, "video.log"), "a", encoding="utf-8")
        _log0 = log
        def log(s, _f=_vlog, _l=_log0):  # noqa: E306
            _l(s)
            try:
                _f.write(s + "\n"); _f.flush()
            except Exception:  # noqa: BLE001
                pass
    except Exception:  # noqa: BLE001
        pass
    # spool → outdir への移動。state.jsonl は今すぐ。動画は ffmpeg が **1 帧目を受けて出力を開いた後**
    # でないとファイルが無い (先に spool を消すと ffmpeg が出力を作れず死ぬ) ので、ループ内で存在を見て移す
    pending_moves: dict[str, str] = {}
    if spool:
        try:
            os.rename(os.path.join(spool, "state.jsonl"), os.path.join(a.outdir, "state.jsonl"))
        except OSError as e:
            log(f"state.jsonl 移動失敗: {e}")
        for name, _, _, _, _ in views:
            pending_moves[os.path.join(spool, f"video_{name}.video.mp4")] = os.path.join(a.outdir, f"video_{name}.video.mp4")

    def _move_pending(final: bool = False) -> None:
        for src in list(pending_moves):
            if os.path.exists(src):
                try:
                    os.rename(src, pending_moves[src])
                    del pending_moves[src]
                except OSError as e:
                    if final:
                        log(f"spool 移動失敗 {os.path.basename(src)}: {e}")
        if spool and not pending_moves:
            try:
                os.rmdir(spool)
            except OSError:
                pass
    log(f"開始 → {a.outdir}  views={[v[0] for v in views]}  {a.fps}fps  (xq@{a.gt_port}, gq@{a.guest_port})")

    stop = {"flag": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("flag", True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("flag", True))

    period = 1.0 / a.fps
    t_first_wall = None
    nf = 0
    t_start = time.time()
    nxt = time.monotonic()
    last_sync = 0.0
    sync_path = os.path.join(a.outdir, "video_sync.json")
    render_ms = []
    last_frames: dict[str, bytes] = {}
    dup = 0
    last_flush = 0.0

    def write_sync(final=False):
        try:
            with open(sync_path + ".tmp", "w", encoding="utf-8") as f:
                json.dump({"t_first_wall": t_first_wall, "fps": a.fps, "frames": nf,
                           "duration_s": round(nf / a.fps, 3), "final": final, "dup_frames": dup,
                           "views": {v[0]: f"{v[3]}x{v[4]}" for v in views},
                           "state_log": "state.jsonl (same frames: rq=robot qpos[0:36], gq=guest [pos3,quat4,joints10])",
                           "third_camera": ({"mode": "follow"} if THIRD_FOLLOW else
                                            {"mode": "fixed", "azimuth": 90.0, "elevation": -45.0, "distance": 9.5,
                                             "lookat": [3.7, 0.6, 0.4]}),
                           "render_ms_avg": round(sum(render_ms) / len(render_ms), 2) if render_ms else None,
                           "note": "video frame k is at t_first_wall + k/fps"}, f, indent=1)
            os.replace(sync_path + ".tmp", sync_path)
        except Exception:  # noqa: BLE001
            pass

    while not stop["flag"]:
        now = time.monotonic()
        if now < nxt:
            time.sleep(min(0.004, nxt - now))
            continue
        nxt += period
        if nxt < now - 0.5:                     # 大幅遅延 → 追い付き放棄
            nxt = now + period
        if a.max_sec and time.time() - t_start > a.max_sec:
            break
        if a.parent_pid and nf % a.fps == 0:
            try:
                os.kill(a.parent_pid, 0)
            except OSError:
                log("親プロセス消失 → 停止")
                break
        if not mir.update():
            if time.time() - t_start > 15 and nf == 0:
                log("xq が来ない (sim 未起動?) — 待機継続")
                t_start = time.time()
            continue
        if THIRD_FOLLOW:
            # (旧) 第三人称: robot と部長の中点を注視、距離は両者の間隔に応じて
            rx, ry = float(d.qpos[0]), float(d.qpos[1])
            if mir.guest_xy:
                gx, gy = mir.guest_xy
                cx, cy = (rx + gx) / 2, (ry + gy) / 2
                dist = max(4.5, 1.5 * math.hypot(rx - gx, ry - gy) + 2.5)
            else:
                cx, cy, dist = rx, ry, 4.5
            cam_third.lookat[0] = 0.9 * cam_third.lookat[0] + 0.1 * cx
            cam_third.lookat[1] = 0.9 * cam_third.lookat[1] + 0.1 * cy
            cam_third.lookat[2] = 0.7
            cam_third.distance = 0.9 * cam_third.distance + 0.1 * dist
        t0 = time.perf_counter()
        # 遅れた分 (描画/書込みの hiccup) は直前の帧を複製して、動画の時間軸を壁時計に一致させる
        if t_first_wall is not None:
            expected = int((time.time() - t_first_wall) * a.fps)
            while nf < expected and last_frames:
                for name, _, _, _, _ in views:
                    p = procs[name]
                    if p.poll() is None and name in last_frames:
                        try:
                            p.stdin.write(last_frames[name])
                        except Exception:  # noqa: BLE001
                            pass
                nf += 1
                dup += 1
        for name, rend, cam, w, h in views:
            rend.update_scene(d, camera=cam)
            buf = np.ascontiguousarray(rend.render()).tobytes()
            last_frames[name] = buf
            p = procs[name]
            if p.poll() is None:
                try:
                    p.stdin.write(buf)
                except Exception:  # noqa: BLE001
                    pass
        render_ms.append((time.perf_counter() - t0) * 1000)
        if len(render_ms) > 300:
            del render_ms[:150]
        if t_first_wall is None:
            t_first_wall = time.time()
        if pending_moves:
            _move_pending()
        try:
            state_f.write(json.dumps({"t": round(time.time(), 4), "f": nf,
                                      "rq": [round(float(v), 5) for v in d.qpos[0:36]],
                                      "gq": ([round(v, 5) for v in mir.guest_vec()] if mir.gb >= 0 else None)},
                                     separators=(",", ":")) + "\n")
            if time.time() - last_flush >= 1.0:          # 途中保存: 1 秒ごとにディスクへ
                last_flush = time.time()
                state_f.flush()
        except Exception:  # noqa: BLE001
            pass
        nf += 1
        if time.time() - last_sync >= 5.0:
            last_sync = time.time()
            write_sync(False)

    log(f"停止 ({nf} 帧, うち複製 {dup}, {nf / a.fps:.1f}s, 描画 {sum(render_ms) / max(1, len(render_ms)):.1f} ms/帧×{len(views)}) → 合成")
    try:
        state_f.close()
    except Exception:  # noqa: BLE001
        pass
    for p in procs.values():
        try:
            p.stdin.close()
        except Exception:  # noqa: BLE001
            pass
    for p in procs.values():
        try:
            p.wait(timeout=60)
        except Exception:  # noqa: BLE001
            p.kill()
    _move_pending(final=True)
    made = _mux_audio(a.outdir, files, log, t_first_wall)
    write_sync(True)
    log(f"保存: {made}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
