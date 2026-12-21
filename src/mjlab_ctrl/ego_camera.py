#!/usr/bin/env python3
"""ego_camera.py — ロボット一人称カメラ(ego_view)を **別プロセス** で配信する。

なぜ別プロセスか (重要):
    以前はこの描画を mjlab_sim.py の物理ループ内で直接呼んでいた。ところが
    本機では MuJoCo のオフスクリーン描画が **1 枚 84ms** かかる (EGL/osmesa は
    使えず、GLFW でも GPU に載らない)。15fps だと 1 秒あたり 1.26 秒を描画に
    使うことになり、物理が回らなくなる。

        実測: カメラ内蔵時 実時間率 0.056x  /  カメラ無し 1.000x

    実時間率が 0.06 倍になると、移動 API の壁時計タイムアウトが軒並み先に切れる。
    実際 tour_demo のツアーで「2m 歩けずに timeout」「旋回が終わらない」
    「転倒」が多発したが、原因は歩行制御ではなく **シムが 17 倍遅かった** こと
    だった。物理ループから描画を追い出せば全部消える。

構成:
    mjlab_sim.py が出している b"xq" (qpos[50] + 足 xyz + 接地) を購読し、
    こちらで mj_forward → 描画 → JPEG → ZMQ PUB する。物理には一切触れない。
    配信形式・ポートは従来のまま (gear-sonic と同一) なので受信側は無改造:

        tcp://*:5555 (ZMQ PUB) / msgpack
        {"timestamps": {"ego_view": t}, "images": {"ego_view": <base64 JPEG>}}

使い方 (run_sim.sh が自動で起動する):
    PY=.venv/bin/python
    $PY src/mjlab_ctrl/ego_camera.py --gt-port 5560 --port 5555
環境変数:
    MJLAB_CAM_SIZE (既定 512) / MJLAB_CAM_FPS (既定 15) / MJLAB_CAM_PORT (5555)
    MJLAB_CAM=0 で起動しない (run_sim.sh 側で判定)
"""
from __future__ import annotations

import argparse
import base64
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCN = ("scene_g1.xml" if os.environ.get("MJLAB_SCENE", "store").lower() == "plain"
        else "scene_g1_store.xml")
DEFAULT_SCENE = REPO / f"extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/{_SCN}"
NQ_STORE = 50          # mjlab_sim.build_xq と同じ (qpos の先頭 50 要素を載せる)


_ORGANIZER = os.environ.get("DSLC8_ORGANIZER", "0") == "1"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=str(DEFAULT_SCENE))
    ap.add_argument("--gt-port", type=int, default=5560, help="mjlab_sim の b\"xq\" 配信ポート")
    ap.add_argument("--port", type=int, default=int(os.environ.get("MJLAB_CAM_PORT", 5555)))
    ap.add_argument("--size", type=int, default=int(os.environ.get("MJLAB_CAM_SIZE", 512)))
    ap.add_argument("--fps", type=float, default=float(os.environ.get("MJLAB_CAM_FPS", 15)))
    ap.add_argument("--guest-port", type=int,
                    default=int(os.environ.get("MJLAB_GUEST_PORT", 5564)),
                    help="部長の描画用状態 (b'gq') の**専用**ポート。"
                         "GT (5560) とは分けてある。")
    ap.add_argument("--camera", default="ego_view")
    a = ap.parse_args()

    import cv2
    import msgpack
    import mujoco
    import numpy as np
    import zmq

    if not os.path.exists(a.scene):
        print(f"[ego_camera] シーンが無い: {a.scene}", file=sys.stderr)
        return 1
    # ★ 生シーンには旧 mocap 人形 (黒スーツ) が見えたまま残っている。live sim と
    #   同じ見た目にする: mocap 人形は透明化し、関節つき中性 user model を attach
    #   して UDP:5572 の pose で毎帧動かす (位置+向き。所作は POV 用途では省略)。
    _spec = mujoco.MjSpec.from_file(a.scene)
    _guest_ok = False
    try:
        _h = mujoco.MjSpec.from_file(os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
            "src", "user_avatar", "guest_human.xml"))
        _spec.worldbody.add_frame().attach_body(_h.worldbody.first_body(), "guest_", "")
        _guest_ok = True
    except Exception as exc:  # noqa: BLE001
        print(f"[ego_camera] guest attach 失敗 ({exc}) — robot のみ描画", file=sys.stderr)
    m = _spec.compile()
    d = mujoco.MjData(m)
    _uid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "user")
    if _uid >= 0:
        for _gi in range(m.ngeom):
            if m.geom_bodyid[_gi] == _uid:
                m.geom_rgba[_gi, 3] = 0.0
    _gb = -1
    _gjadr = []
    if _guest_ok:
        try:
            _gb = m.joint("guest_hroot").qposadr[0]
            for _k in ("neck", "neck_yaw", "hip_l", "knee_l", "hip_r",
                       "knee_r", "sho_l", "sho_r", "elb_l", "elb_r"):
                try:
                    _gjadr.append(int(m.joint(f"guest_{_k}").qposadr[0]))
                except Exception:  # noqa: BLE001
                    _gjadr.append(-1)
        except Exception:  # noqa: BLE001
            _gb = -1
    import json as _json
    import socket as _sock
    _psock = _sock.socket(_sock.AF_INET, _sock.SOCK_DGRAM)
    _psock.settimeout(0.05)
    def _guest_pose():
        try:
            _psock.sendto(_json.dumps({"cmd": "pose"}).encode(), ("127.0.0.1", 5572))
            import math as _math  # noqa: PLC0415
            r = _json.loads(_psock.recvfrom(4096)[0].decode())
            return (float(r["x"]), float(r["y"]), _math.radians(float(r["yaw_deg"])))
        except Exception:  # noqa: BLE001
            return None
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, a.camera)
    if cid < 0:
        print(f"[ego_camera] カメラ '{a.camera}' がシーンに無い — 終了", file=sys.stderr)
        return 1
    try:
        renderer = mujoco.Renderer(m, a.size, a.size)
    except Exception as exc:  # noqa: BLE001
        print(f"[ego_camera] 描画器を作れません ({exc})", file=sys.stderr)
        return 1
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
    cam.fixedcamid = cid
    # 店舗全景 (自由カメラ)。MuJoCo ビューアが再描画しない環境向けの生存確認ビュー
    scam = mujoco.MjvCamera()
    scam.azimuth, scam.elevation, scam.distance = 135.0, -30.0, 4.5
    scam.lookat[:] = [0.6, 0.6, 0.6]

    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB)
    sub.connect(f"tcp://127.0.0.1:{a.gt_port}")
    sub.setsockopt(zmq.SUBSCRIBE, b"xq")
    sub.setsockopt(zmq.CONFLATE, 1)          # 最新だけ見る (描画が遅れても溜めない)
    sub.setsockopt(zmq.RCVTIMEO, 1000)
    # 部長の全状態 (b"gq") は **専用ポート** から購読する。GT (5560) に混ぜると
    # 参加者が自機位置の購読ついでに部長の真位置を読めてしまうため分離した。
    gsub = ctx.socket(zmq.SUB)
    gsub.setsockopt(zmq.SUBSCRIBE, b"gq")
    gsub.setsockopt(zmq.CONFLATE, 1)
    gsub.setsockopt(zmq.RCVTIMEO, 0)
    gsub.connect(f"tcp://127.0.0.1:{a.guest_port}")
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 20)
    pub.setsockopt(zmq.LINGER, 0)
    pub.bind(f"tcp://*:{a.port}")
    print(f"[ego_camera] 一人称カメラ配信: tcp://*:{a.port} "
          f"({a.camera} {a.size}x{a.size} {a.fps:.0f}fps, gear-sonic と同一形式) "
          f"← b\"xq\"@{a.gt_port}", flush=True)

    period = 1.0 / max(a.fps, 0.1)
    nxt = 0.0
    n = 0
    while True:
        try:
            msg = sub.recv()
        except zmq.Again:
            continue
        except KeyboardInterrupt:
            break
        now = time.monotonic()
        if now < nxt:
            continue                          # fps 間引き (壁時計)
        # ★ 累積ペーシング: `nxt = now + period` だと xq 到着 (~21ms 粒度) に量子化
        #   されて平均 12fps に落ちる。位相を累積すれば平均で正確に fps を満たす。
        nxt += period
        if nxt < now - period:                # 大幅遅延時は追い付きを放棄
            nxt = now + period
        arr = np.frombuffer(msg[2:], np.float32)
        if len(arr) < NQ_STORE:
            continue
        # xq は 43dof レイアウト [base7|本体22|左手7|右腕7|右手7]。29dof へは
        # [0:29] + [36:43] を写像する (以前の先頭 36 コピーは右腕が左手枠とズレていた)
        if len(arr) >= 43:
            d.qpos[0:29] = arr[0:29]
            d.qpos[29:36] = arr[36:43]
        if _gb >= 0:
            _got_gq = False
            try:
                graw = gsub.recv(flags=zmq.NOBLOCK)
                garr = np.frombuffer(graw[2:], np.float32)
                if len(garr) >= 17:
                    d.qpos[_gb:_gb + 7] = garr[0:7]
                    for _j, _adr in enumerate(_gjadr):
                        if _adr >= 0:
                            d.qpos[_adr] = garr[7 + _j]
                    _got_gq = True
            except zmq.Again:
                pass
            if not _got_gq:
                gp = _guest_pose()
                if gp is not None:
                    import math as _math  # noqa: PLC0415
                    d.qpos[_gb:_gb + 3] = [gp[0], gp[1], 0.9413]
                    d.qpos[_gb + 3:_gb + 7] = [_math.cos(gp[2] / 2), 0.0, 0.0, _math.sin(gp[2] / 2)]
        mujoco.mj_forward(m, d)               # 物理は進めない。姿勢だけ反映する
        renderer.update_scene(d, camera=cam)
        rgb = renderer.render()
        # 追跡: robot を注視 (店内を歩いても見失わない)
        scam.lookat[0] = 0.5 * scam.lookat[0] + 0.5 * float(d.qpos[0])
        scam.lookat[1] = 0.5 * scam.lookat[1] + 0.5 * float(d.qpos[1])
        renderer.update_scene(d, camera=scam)
        rgb2 = renderer.render()
        ok2, buf2 = cv2.imencode(".jpg", rgb2[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        ok, buf = cv2.imencode(".jpg", rgb[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            continue
        t = time.time()
        imgs = {a.camera: base64.b64encode(buf.tobytes()).decode()}
        # ★ 店舗俯瞰 (store_view) は **主催者専用**。上から見れば部長の位置が
        #   丸わかりで、「感知は一人称カメラだけ」という競技ルールが崩れる。
        #   主催者の手動操作窓 (user_avatar/user_control.py) だけが使う。
        if ok2 and _ORGANIZER:
            imgs["store_view"] = base64.b64encode(buf2.tobytes()).decode()
        pub.send(msgpack.packb({
            "timestamps": {a.camera: t},
            "images": imgs,
        }, use_bin_type=True))
        n += 1
        if n == 1:
            print("[ego_camera] 1 枚目を配信", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
