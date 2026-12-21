#!/usr/bin/env python3
"""live_viewer.py — シミュレータの様子を見る**独立プロセス**の 3D ビューア。

なぜ独立プロセスか:
    run_sim.sh の内蔵ビューア (--viewer / 既定) は物理と同じプロセスで動く。
    GPU の無い環境 (コンテナ / Xvfb / 素の WSL) では描画がソフトウェア
    レンダリングに落ち、描画の遅さが物理を巻き添えにする — その結果、
    **無入力でもロボットが転倒する** (制御は壁時計 200Hz で回るのに物理が
    止まり、再開時の姿勢ズレで PD 出力が定格を超えるため)。

    このビューアは sim が常時配信している状態 (ZMQ b"xq" / b"gq") を購読し、
    **自分のプロセスで**シーンを組み直して表示する。物理には一切触れない。
    描画が遅い環境では画面のコマ数が落ちるだけで、ロボットは倒れない。

使い方 (sim は --headless で起動しておく):
    # 端末1
    bash scripts/core/run_sim.sh --headless
    # 端末2
    bash scripts/core/run_deploy.sh
    # 端末3 (この窓)
    .venv/bin/python src/mjlab_ctrl/live_viewer.py

    マウスでカメラ操作 (回転=左ドラッグ / 平行移動=右ドラッグ / ズーム=ホイール)。
    窓を閉じれば終了 (sim は落ちない)。

キーは内蔵ビューアと同じ (README のキー一覧のまま使える):
    ↑/↓ (W/S)   部長の前進/後退          ←/→ (A/D)  部長の転向
    Q/E          部長の首                  Space       180° 反転
    1〜4         部長の所作                PgUp/PgDn   高さ調整
    0            視角: 自由 ⇔ ロボット追跡  [ / ]      視角循環 (部長追跡・固定カメラ込み)
    M            API status 窓 開閉        P           一人称の小窓 開閉
    BackSpace    安全リセット              Esc         無効 (誤爆防止。終了は窓を閉じる)

部長操作は sim の UDP 5572 (user model API) へ転送する — 内蔵ビューアの
専用操控窓 (user_control.py) と同じ経路なので、sim 側は無改造で効く。
WASD/QE/Space/数字は X レベルで**グラブ**し、MuJoCo 内蔵ショートカット
(W=線框など) に届かせない (内蔵ビューアと同じ対策。python-xlib が無い環境では
矢印キーのみ有効で、WASD は内蔵機能と二重に効く)。
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

_SCN = ("scene_g1.xml" if os.environ.get("MJLAB_SCENE", "store").lower() == "plain"
        else "scene_g1_store.xml")
DEFAULT_SCENE = REPO / f"extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/{_SCN}"
NQ_STORE = 50          # mjlab_sim.build_xq と同じ


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scene", default=str(DEFAULT_SCENE))
    ap.add_argument("--gt-port", type=int, default=5560,
                    help="mjlab_sim の b\"xq\" 配信ポート")
    ap.add_argument("--guest-port", type=int,
                    default=int(os.environ.get("MJLAB_GUEST_PORT", 5564)),
                    help="部長の描画用状態 (b'gq') のポート")
    ap.add_argument("--host", default=os.environ.get("MJLAB_HOST", "127.0.0.1"),
                    help="sim が動いている PC (別 PC から見るとき)")
    ap.add_argument("--fps", type=float, default=30.0,
                    help="表示の上限 fps (遅い環境では自然に下がる)")
    ap.add_argument("--no-follow", action="store_true",
                    help="ロボット追従をやめて自由カメラにする")
    a = ap.parse_args()

    import mujoco
    import mujoco.viewer
    import numpy as np
    import zmq

    if not os.path.exists(a.scene):
        print(f"[live_viewer] シーンが無い: {a.scene}", file=sys.stderr)
        print("               先に run_sim.sh を一度起動してください (シーンを自動生成します)",
              file=sys.stderr)
        return 1

    # ── シーン構築: ego_camera.py と同じ (mocap 人形は透明化し、関節つき部長を attach)
    _spec = mujoco.MjSpec.from_file(a.scene)
    _guest_ok = False
    try:
        _h = mujoco.MjSpec.from_file(str(REPO / "src" / "user_avatar" / "guest_human.xml"))
        _spec.worldbody.add_frame().attach_body(_h.worldbody.first_body(), "guest_", "")
        _guest_ok = True
    except Exception as exc:  # noqa: BLE001
        print(f"[live_viewer] guest attach 失敗 ({exc}) — robot のみ表示", file=sys.stderr)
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

    # ── 状態の購読 (CONFLATE = 最新だけ。描画が遅れても溜めない) ──────────
    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB)
    sub.setsockopt(zmq.SUBSCRIBE, b"xq")
    sub.setsockopt(zmq.CONFLATE, 1)
    sub.setsockopt(zmq.RCVTIMEO, 1000)
    sub.connect(f"tcp://{a.host}:{a.gt_port}")
    gsub = ctx.socket(zmq.SUB)
    gsub.setsockopt(zmq.SUBSCRIBE, b"gq")
    gsub.setsockopt(zmq.CONFLATE, 1)
    gsub.setsockopt(zmq.RCVTIMEO, 0)
    gsub.connect(f"tcp://{a.host}:{a.guest_port}")

    # ── キー転送先 (sim の user model API / 仮想リモコン) ───────────────
    import json as _json
    import socket as _socket
    _usock = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)
    _uaddr = (a.host, 5572)          # 部長操作 (user_control.py と同じ協議)
    _jaddr = (a.host, 5570)          # BackSpace の安全リセット

    def _send_key(code: int) -> None:
        try:
            _usock.sendto(_json.dumps({"cmd": "key", "code": int(code)}).encode(), _uaddr)
        except OSError:
            pass

    print(f"[live_viewer] 表示開始 ← b\"xq\"@{a.host}:{a.gt_port} "
          f"(物理には触れない独立プロセス。窓を閉じれば終了)", flush=True)

    # 最初の 1 フレームを待ってから窓を開く (真っ黒画面を避ける)
    got = False
    for _ in range(10):
        try:
            msg = sub.recv()
            got = True
            break
        except zmq.Again:
            continue
    if not got:
        print("[live_viewer] sim からの配信 (b\"xq\") が届きません。", file=sys.stderr)
        print("              run_sim.sh は動いていますか。別 PC なら --host を指定します。",
              file=sys.stderr)
        return 1

    def _apply(msg: bytes) -> None:
        arr = np.frombuffer(msg[2:], np.float32)
        if len(arr) >= 43:
            # xq は 43dof レイアウト [base7|本体22|左手7|右腕7|右手7] → 29dof へ写像
            d.qpos[0:29] = arr[0:29]
            d.qpos[29:36] = arr[36:43]
        if _gb >= 0:
            try:
                graw = gsub.recv(flags=zmq.NOBLOCK)
                garr = np.frombuffer(graw[2:], np.float32)
                if len(garr) >= 17:
                    d.qpos[_gb:_gb + 7] = garr[0:7]
                    for _j, _adr in enumerate(_gjadr):
                        if _adr >= 0:
                            d.qpos[_adr] = garr[7 + _j]
            except zmq.Again:
                pass

    _apply(msg)
    mujoco.mj_forward(m, d)

    period = 1.0 / max(a.fps, 1.0)
    look = [float(d.qpos[0]), float(d.qpos[1]), 0.8]
    follow = {"on": not a.no_follow, "who": "robot"}

    def _key_cb(key):
        # 矢印 / PgUp / PgDn は内蔵ショートカットと衝突しないので回調で転送
        if key in (262, 263, 264, 265, 266, 267):
            _send_key(key)

    with mujoco.viewer.launch_passive(m, d, show_left_ui=False,
                                      show_right_ui=False,
                                      key_callback=_key_cb) as viewer:
        if follow["on"]:
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.distance = 4.0
            viewer.cam.elevation = -18.0
            viewer.cam.azimuth = 135.0

        # ── WASD/QE/Space/数字/M/P/0/[/]/BackSpace を X グラブで捕獲 ──────
        #   (内蔵ビューアと同じ対策: 内蔵ショートカットに届かせない)
        import subprocess as _sp
        import threading as _th
        _wins = {"status": None, "pov": None}

        def _toggle(name, script):
            pr = _wins.get(name)
            if pr is not None and pr.poll() is None:
                pr.terminate(); _wins[name] = None
                print(f"[live_viewer] {name} 窓を閉じました", flush=True)
            else:
                _wins[name] = _sp.Popen([sys.executable,
                                         str(REPO / "src/mjlab_ctrl" / script)])
                print(f"[live_viewer] {name} 窓を開きました", flush=True)

        def _cam_cycle(step):
            cyc = getattr(_cam_cycle, "_c", None)
            if cyc is None:
                cyc = ([("track", -1), ("gtrack", -1)]
                       + [("fixed", ci) for ci in range(m.ncam)] + [("free", -1)])
                _cam_cycle._c = cyc
                _cam_cycle._i = 0
            _cam_cycle._i = (_cam_cycle._i + step) % len(cyc)
            kind, ci = cyc[_cam_cycle._i]
            if kind in ("track", "gtrack"):
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                viewer.cam.distance = 3.5 if kind == "track" else 3.0
                viewer.cam.elevation = -15.0 if kind == "track" else -18.0
                viewer.cam.azimuth = 135.0
                follow["on"] = True
                follow["who"] = "robot" if kind == "track" else "guest"
                print(f"[live_viewer] 視角: {'ロボット' if kind=='track' else '部長'}追跡",
                      flush=True)
            elif kind == "fixed":
                follow["on"] = False
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = ci
                nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_CAMERA, ci) or f"cam{ci}"
                print(f"[live_viewer] 視角: {nm} (固定)", flush=True)
            else:
                follow["on"] = False
                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                print("[live_viewer] 視角: 自由 (マウス操作)", flush=True)

        def _grab_keys():
            try:
                from Xlib import X as _X, XK as _XK, display as _xd  # noqa: PLC0415
            except Exception:  # noqa: BLE001
                print("[live_viewer] python-xlib 無し — WASD/QE 等は内蔵機能と二重に"
                      "効きます (矢印キーは正常)", flush=True)
                return
            while True:
                try:
                    dp = _xd.Display()
                    root = dp.screen().root
                    atom = dp.intern_atom('_NET_WM_PID')
                    me = os.getpid()
                    win = None
                    while win is None:
                        stack = [root]
                        while stack and win is None:
                            w = stack.pop()
                            try:
                                pr = w.get_full_property(atom, _X.AnyPropertyType)
                                if pr and int(pr.value[0]) == me:
                                    nm = None
                                    try:
                                        nm = w.get_wm_name()
                                    except Exception:  # noqa: BLE001
                                        pass
                                    if nm and "MuJoCo" in str(nm):
                                        win = w
                                        break
                            except Exception:  # noqa: BLE001
                                pass
                            try:
                                stack.extend(w.query_tree().children)
                            except Exception:  # noqa: BLE001
                                pass
                        if win is None:
                            time.sleep(0.3)
                    keys = {}
                    for name, code in (("w", 87), ("s", 83), ("a", 65), ("d", 68),
                                       ("q", 81), ("e", 69), ("space", 32),
                                       ("0", 48), ("p", 80), ("m", 77),
                                       ("bracketleft", 91), ("bracketright", 93),
                                       ("1", 49), ("2", 50), ("3", 51), ("4", 52),
                                       ("5", 53), ("6", 54),
                                       ("BackSpace", 259), ("Escape", 256)):
                        kc = dp.keysym_to_keycode(_XK.string_to_keysym(name))
                        if kc:
                            keys[kc] = code
                            win.grab_key(kc, _X.AnyModifier, True,
                                         _X.GrabModeAsync, _X.GrabModeAsync)
                    dp.sync()
                    print(f"[live_viewer] キー捕獲 ON ({len(keys)}鍵。内蔵ビューアと同じ操作)",
                          flush=True)
                    while True:
                        ev = dp.next_event()
                        if getattr(ev, "type", None) != _X.KeyPress:
                            continue
                        code = keys.get(ev.detail)
                        if code is None:
                            continue
                        if code in (87, 83, 65, 68, 81, 69, 32) or 49 <= code <= 52:
                            _send_key(code)          # 部長操作 → sim (UDP 5572)
                        elif code in (53, 54):
                            pass                     # 5,6 は握るだけ (誤爆防止)
                        elif code == 77:
                            _toggle("status", "status_view.py")
                        elif code == 80:
                            _toggle("pov", "pov_view.py")
                        elif code == 48:
                            if follow["on"]:
                                follow["on"] = False
                                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                print("[live_viewer] 視角: 自由 (マウスで操作)", flush=True)
                            else:
                                viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                viewer.cam.distance = 3.5
                                viewer.cam.elevation = -15.0
                                viewer.cam.azimuth = 135.0
                                follow["on"] = True
                                follow["who"] = "robot"
                                print("[live_viewer] 視角: 追跡 (既定)", flush=True)
                        elif code in (91, 93):
                            _cam_cycle(1 if code == 93 else -1)
                        elif code == 259:
                            try:
                                _usock.sendto(_json.dumps({"cmd": "reset"}).encode(), _jaddr)
                                print("[live_viewer] リセットを送信 (BackSpace)", flush=True)
                            except OSError:
                                pass
                        elif code == 256:
                            print("[live_viewer] Esc は無効です (終了は窓を閉じる)", flush=True)
                except Exception as exc:  # noqa: BLE001
                    print(f"[live_viewer] キー捕獲が切れました ({exc}) — 3 秒後に再確立",
                          flush=True)
                    try:
                        dp.close()
                    except Exception:  # noqa: BLE001
                        pass
                    time.sleep(3.0)

        _th.Thread(target=_grab_keys, daemon=True).start()

        while viewer.is_running():
            t0 = time.monotonic()
            try:
                msg = sub.recv()
                _apply(msg)
                mujoco.mj_forward(m, d)       # 姿勢を反映するだけ。物理は進めない
            except zmq.Again:
                pass                          # sim が止まっていても窓は生かす
            if follow["on"]:
                # lookat を対象へローパス追従 (回転/ズームはマウスで自由)
                if follow["who"] == "guest" and _gb >= 0:
                    tx, ty = float(d.qpos[_gb]), float(d.qpos[_gb + 1])
                else:
                    tx, ty = float(d.qpos[0]), float(d.qpos[1])
                look[0] += 0.10 * (tx - look[0])
                look[1] += 0.10 * (ty - look[1])
                viewer.cam.lookat[0] = look[0]
                viewer.cam.lookat[1] = look[1]
                viewer.cam.lookat[2] = 0.8
            viewer.sync()
            dt = period - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)
    for pr in _wins.values():
        if pr is not None and pr.poll() is None:
            pr.terminate()
    print("[live_viewer] 終了 (sim はそのまま動いています)", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
