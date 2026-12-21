#!/usr/bin/env python3
"""公式 (Unitree) スタック用 MuJoCo シミュレータ。gear-sonic 側とは完全に独立。

構成:
  * モデル   : extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1.xml
               （unitree_rl_mjlab が deploy 検証用に同梱している 29dof G1。
                 29 motor + jointpos/vel/torque センサ + imu_quat/gyro/acc + frame_pos/vel）
  * DDS 橋渡し: extern/unitree_mujoco/simulate_python/unitree_sdk2py_bridge.py を
               **無改造のまま import** して使う（rt/lowcmd 購読 → mj ctrl、
               mj sensordata → rt/lowstate / rt/sportmodestate 発行）。
  * リモコン : 実機ゲームパッドの代わりに UDP 経由の仮想リモコン（joystick_link.py）を
               LowState.wireless_remote に載せる。公式 g1_ctrl は FSM 遷移も速度指令も
               この 40 バイトから読むので、ゲームパッド無しで完全にプログラム駆動できる。

公式 C++ 版 GUI シム（extern/unitree_rl_mjlab/simulate/build/unitree_mujoco）は
実ゲームパッド前提・ウィンドウ必須なので、CI / 自動テスト / 対話システム連携には
こちらの Python 版を使う。物理・モデル・DDS バイト列は同一。

例:
    # ヘッドレスで 60 秒
    python src/mjlab_ctrl/mjlab_sim.py --seconds 60
    # ビューア付きで無制限
    python src/mjlab_ctrl/mjlab_sim.py --viewer
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

import joystick_link as jl  # noqa: E402
from dialogue_session import DialogueSession, LocalSpeaker  # noqa: E402
import stack_guard  # noqa: E402

# 既定は **店舗レイアウト + 実写アバター(部長)** 入りのシーン。
# ロボットは mjlab の 29dof のままなので方策の挙動は変わらない
# (什器は静的 geom、部長は mocap body)。
#   MJLAB_SCENE=plain … 何もない平地 (従来の scene_g1.xml)
_SCN = ("scene_g1.xml" if os.environ.get("MJLAB_SCENE", "store").lower() == "plain"
        else "scene_g1_store.xml")
DEFAULT_SCENE = REPO / f"extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/{_SCN}"
BRIDGE_DIR = REPO / "extern/unitree_mujoco/simulate_python"


def _install_mjlab_bridge(robot: str):
    """公式 `unitree_sdk2py_bridge` を import する（extern は無改造）。

    公式ブリッジは import 時に `import config` して `config.ROBOT` を見る（G1 は
    unitree_hg IDL、それ以外は unitree_go IDL）。extern にファイルを置きたくないので、
    同名モジュールを sys.modules に注入してから import する。
    """
    if not BRIDGE_DIR.is_dir():
        raise SystemExit(
            f"公式ブリッジが見つかりません: {BRIDGE_DIR}\n"
            "  git submodule update --init extern/unitree_mujoco  を実行してください。"
        )
    # 公式ブリッジは pygame を無条件 import するが、使うのは SetupJoystick()
    # の中だけ。ここでは仮想リモコンを使うので、無い環境ではスタブで代替する。
    try:
        import pygame  # noqa: F401, PLC0415
    except ImportError:
        stub = types.ModuleType("pygame")
        stub.init = lambda *a, **k: None
        stub.event = types.SimpleNamespace(get=lambda *a, **k: [])
        stub.joystick = types.SimpleNamespace(
            init=lambda: None, get_count=lambda: 0, Joystick=None
        )
        sys.modules["pygame"] = stub

    cfg = types.ModuleType("config")
    cfg.ROBOT = robot
    # 公式ブリッジが参照するのは ROBOT だけだが、将来の参照に備えて既定値も入れる
    cfg.USE_JOYSTICK = 0
    cfg.PRINT_SCENE_INFORMATION = False
    cfg.ENABLE_ELASTIC_BAND = False
    sys.modules.setdefault("config", cfg)

    sys.path.insert(0, str(BRIDGE_DIR))
    import unitree_sdk2py_bridge as bridge_mod  # noqa: PLC0415

    return bridge_mod


# 公式 velocity ポリシーの既定姿勢が読めなかったときのフォールバック
# (deploy/robots/g1/config/policy/velocity/v0/params/deploy.yaml の default_joint_pos)
FALLBACK_STANCE = [
    -0.1, 0, 0, 0.3, -0.2, 0,
    -0.1, 0, 0, 0.3, -0.2, 0,
    0, 0, 0,
    0.35, 0.18, 0, 0.87, 0, 0, 0,
    0.35, -0.18, 0, 0.87, 0, 0, 0,
]

DEPLOY_YAML = (REPO / "extern/unitree_rl_mjlab/deploy/robots/g1/config/policy"
                      "/velocity/v0/params/deploy.yaml")


def load_stance(path: Path = DEPLOY_YAML) -> tuple[list[float], str]:
    """公式 deploy.yaml の `default_joint_pos` を読む（pyyaml 不要）。

    FixStand の目標姿勢と velocity ポリシーの既定姿勢は同一なので、
    公式設定を単一の真実として使い、ハードコードのずれを防ぐ。
    """
    try:
        text = path.read_text()
        mt = re.search(r"^default_joint_pos:\s*\[([^\]]*)\]", text, re.M)
        if mt:
            vals = [float(v) for v in mt.group(1).replace("\n", " ").split(",") if v.strip()]
            if len(vals) >= 12:
                return vals, str(path)
    except OSError:
        pass
    return list(FALLBACK_STANCE), "(fallback: 内蔵既定値)"


# --- 既存ツアー録画 (src/tour) が期待する 43dof 店舗シーンの qpos レイアウト ---
# scene_43dof.xml: nq=50 = base7 + 本体22 + 左手7 + 本体7 + 右手7
#   qpos[0:7]=base / qpos[7:29]=関節0..21 / qpos[29:36]=左手 /
#   qpos[36:43]=関節22..28 / qpos[43:50]=右手
# 本 sim は 29dof G1 (nq=36) なので、手の 14 自由度は 0 のまま同レイアウトへ詰め直す。
# （multiview_render.py の `dat.qpos[:50] = Q[f]` がそのまま使える）
NQ_STORE = 50


TURN_STEP = None


def _fine_turn(uc, sgn):
    """A/D・←/→ の転向: 既定 10°/回 (MJLAB_TURN_STEP で変更)。キーの自動リピートで
    押しっぱなし=連続旋回になり、ゲームの操作感に近い。旧来の 90° スナップは廃止。"""
    global TURN_STEP
    if TURN_STEP is None:
        import math as _m  # noqa: PLC0415
        TURN_STEP = _m.radians(float(os.environ.get("MJLAB_TURN_STEP", "10")))
    uc._user_yaw_rad += sgn * TURN_STEP
    uc._apply_user_pose()


def _make_user_ctl(mj_model, mj_data):
    """mujoco_base_sim.DefaultEnv から user 操作メソッドだけを借りたアダプタ。

    実装を二重に持たないため importlib で読み込んで束ねる。user body が無い
    シーン(平地版)では None を返す。"""
    import importlib.util
    import mujoco  # noqa: PLC0415
    if mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "user") < 0:
        return None
    try:
        path = str(REPO / "src/mjlab_ctrl/mujoco_base_sim.py")
        spec = importlib.util.spec_from_file_location("_bs_userctl", path)
        bs = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bs)
        D = bs.DefaultEnv

        class _UC:
            USER_R = D.USER_R; ROBOT_R = D.ROBOT_R
            HEAD_MAX = D.HEAD_MAX; HEAD_STEP = D.HEAD_STEP
            _JS_DEV = D._JS_DEV
            _init_user_ctl = D._init_user_ctl
            _user_solid = D._user_solid
            _user_fence = D._user_fence          # 黄線フェンス (2026-09-27)
            _user_try_move = D._user_try_move
            _apply_user_pose = D._apply_user_pose
            turn_user_head = D.turn_user_head
            move_user = D.move_user
            toggle_user_facing = D.toggle_user_facing
            _gamepad_loop = D._gamepad_loop
            _user_tick = D._user_tick            # 手柄の積分 (sim ループから呼ぶ, 2026-09-27)

        uc = _UC.__new__(_UC)
        uc.mj_model = mj_model
        uc.mj_data = mj_data
        uc._init_user_ctl()
        print("[mjlab_sim] 部長(user)操作 ON: 矢印/WASD=移動・転身, "
              "Q/E=転頭, Space=反転, Xbox 手柄可", flush=True)
        return uc
    except Exception as exc:  # noqa: BLE001
        print(f"[mjlab_sim] user 操作の初期化に失敗 ({exc})")
        return None


class EgoCamera:
    """ロボット一人称カメラ(ego_view)を **gear-sonic と同じ形式** で ZMQ 配信する。

    既定の運動制御を公式(unitree_rl_mjlab)へ移したことで、gear-sonic 側にあった
    画像配信(`gear_sonic/utils/mujoco_sim/sensor_server.py`)が使えなくなっていた。
    参加者はロボット視点の映像を前提に組むので、**同一の線路形式**で出し直す:

        tcp://*:5555 (ZMQ PUB) / msgpack
        {"timestamps": {"ego_view": t}, "images": {"ego_view": <base64 JPEG>}}

    既存の受信コードをそのまま使えるように、トピック名・ポート・符号化を合わせてある。
    512x512 / 15fps 既定 (MJLAB_CAM_SIZE / MJLAB_CAM_FPS / MJLAB_CAM_PORT)。
    """

    def __init__(self, mj_model, mj_data, cam_name="ego_view",
                 size=None, fps=None, port=None):
        import mujoco  # noqa: PLC0415
        self.ok = False
        self.size = int(size or os.environ.get("MJLAB_CAM_SIZE", 512))
        self.fps = float(fps or os.environ.get("MJLAB_CAM_FPS", 15))
        self.port = int(port or os.environ.get("MJLAB_CAM_PORT", 5555))
        self.name = cam_name
        self.cid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
        if self.cid < 0:
            print(f"[mjlab_sim] カメラ '{cam_name}' がシーンに無い — 画像配信なし", flush=True)
            return
        try:
            import cv2, msgpack, zmq  # noqa: PLC0415,F401
            self._renderer = mujoco.Renderer(mj_model, self.size, self.size)
            self._cam = mujoco.MjvCamera()
            self._cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            self._cam.fixedcamid = self.cid
            ctx = zmq.Context.instance()
            self.sock = ctx.socket(zmq.PUB)
            self.sock.setsockopt(zmq.SNDHWM, 20)
            self.sock.setsockopt(zmq.LINGER, 0)
            self.sock.bind(f"tcp://*:{self.port}")
            self.mj_model, self.mj_data = mj_model, mj_data
            self._next = 0.0
            self.ok = True
            print(f"[mjlab_sim] 一人称カメラ配信: tcp://*:{self.port} "
                  f"({cam_name} {self.size}x{self.size} {self.fps:.0f}fps, "
                  f"gear-sonic と同一形式)", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[mjlab_sim] 画像配信を開けません ({exc})", flush=True)

    def maybe_publish(self, _sim_t=None):
        """1 枚描画して送る。fps で間引く。

        間引きは **壁時計** で行う。sim 時刻だと物理一時停止中(起立待ち)に時間が
        進まず、最初の 1 枚しか出なくなる(実測: 受信 0 枚)。"""
        if not self.ok:
            return
        now = time.monotonic()
        if now < self._next:
            return
        self._next = now + 1.0 / max(self.fps, 1.0)
        try:
            import base64, cv2, msgpack, time as _t  # noqa: PLC0415
            self._renderer.update_scene(self.mj_data, camera=self._cam)
            rgb = self._renderer.render()
            ok, buf = cv2.imencode(".jpg", rgb[:, :, ::-1], [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if not ok:
                return
            msg = {"timestamps": {self.name: _t.time()},
                   "images": {self.name: base64.b64encode(buf.tobytes()).decode("ascii")}}
            self.sock.send(msgpack.packb(msg, use_bin_type=True), flags=1)  # NOBLOCK
        except Exception:  # noqa: BLE001
            pass


class GuestDrive:
    """実時間ビューアの部長を **関節つき** にして所作を操作できるようにする。

    店舗シーンの部長は mocap(単一剛体)なので手も首も動かない = 「歩位を変える
    だけ」だった。ここでは描画側(multiview_render.py)と同じ articulated モデル
    (src/user_avatar/guest_human.xml)を MjSpec で attach し、

      * 位置/体向き … 既存の mocap 操作(矢印/WASD/手柄)を **そのまま** 流用
                       (mocap body を不可視の状態ホルダとして残す)
      * 所作       … 数字キー 1-4 / 手柄 A,B,X,Y で**単発再生**(数秒で自動終了)

    guest の geom は contype=0/conaffinity=0(モデル側で設定済)なので物理には
    干渉しない。毎ステップ qpos を上書きするので重力で崩れることもない。"""

    # ロボットに詰められたときに保つ距離の上乗せ [m] と、退く速さ [m/s]。
    # 退く速さは robot の歩行 (~0.5 m/s) より速くして、追いかけられても
    # すり抜けられないようにする。
    YIELD_MARGIN = 0.10
    YIELD_SPEED = 0.9

    # 単発所作 (2026-08-18: 待機アニメ既定OFF化で常時モード式の所作が死んでいた
    # のを、押した時だけ数秒再生して自動で中立へ戻る方式に置換)
    #   1/A=手振り(左右ランダム) 2/B=双手を開く 3/X=思案(顎に手, 左右ランダム) 4/Y=うなずき
    MODES = ["wave", "open", "think", "agree"]
    GEST_DUR = {"wave": 2.8, "open": 2.4, "think": 3.0, "agree": 1.8}
    # 旧 API 名 (talk/listen/doubt/arms/point) も受ける
    GEST_ALIAS = {"talk": "wave", "listen": "agree", "doubt": "think",
                  "arms": "open", "point": "open"}

    def __init__(self, mj_model, mj_data, uc):
        import mujoco  # noqa: PLC0415
        import math as _m  # noqa: PLC0415
        self.mj_model, self.mj_data, self.uc, self._m = mj_model, mj_data, uc, _m
        self.ok = False
        try:
            self.gb = mj_model.joint("guest_hroot").qposadr[0]
        except Exception:
            return
        self.jid = {}
        for k in ("sho_l", "sho_r", "elb_l", "elb_r", "hip_l", "knee_l", "hip_r", "knee_r",
                  "neck", "neck_yaw"):
            try:
                self.jid[k] = mj_model.joint(f"guest_{k}").qposadr[0]
            except Exception:
                pass
        sys.path.insert(0, str(REPO / "src/user_avatar"))
        import guest_expr  # noqa: PLC0415
        import guest_gait  # noqa: PLC0415
        self.expr = guest_expr.GuestExpr()
        self.gait = guest_gait
        self._ph = 0.0; self._spd = 0.0; self._prev_p = None   # 歩容 (脚が接地して動く)
        self.mode = "wave"
        self._gest = None          # (name, 開始時刻) — 単発所作の再生状態
        self.stand_h = 0.8473   # avatar 0.9倍
        self.t = 0.0
        # 元の mocap 部長は状態ホルダとして残し、見た目だけ消す
        uid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "user")
        if uid >= 0:
            for gi in range(mj_model.ngeom):
                if mj_model.geom_bodyid[gi] == uid:
                    mj_model.geom_rgba[gi, 3] = 0.0
        self.ok = True
        # ★ 初期同期: 物理は起動直後**停止中**で step() が呼ばれないため、従来は
        #   articulated 部長が attach 既定位置 (原点) に残り robot と重なって見えた。
        #   ここで mocap 位置 (ドア) へ即写し、向きも robot (spawn=原点) へ向ける。
        if uc is not None and getattr(uc, "_user_mid", -1) >= 0:
            try:
                pu = mj_data.mocap_pos[uc._user_mid]
                uc._user_yaw_rad = _m.atan2(-float(pu[1]), -float(pu[0]))  # 原点方向
                uc._apply_user_pose()
                self.step(0.0)
                mujoco.mj_forward(mj_model, mj_data)
            except Exception:  # noqa: BLE001
                pass

    # ── 参加者向け UDP 制御 (src/user_avatar/api.py の UserModel が話す相手) ──
    #   {"cmd":"goto","x":..,"y":..} / {"cmd":"look","x":..,"y":..} /
    #   {"cmd":"gesture","mode":"point"} / {"cmd":"face","yaw":rad} /
    #   {"cmd":"pose"} → {"x","y","yaw_deg","gaze_deg"} を返信
    def serve(self, host="127.0.0.1", port=5572):
        import json as _json
        import os as _os
        import socket as _sock
        import threading as _th
        self._goto = None          # (x, y) 目標。None=手動操作のみ
        self._look = None          # (x, y) 注視点
        srv = _sock.socket(_sock.AF_INET, _sock.SOCK_DGRAM)
        try:
            srv.bind((host, port))
        except OSError as exc:
            print(f"[mjlab_sim] user API ポート {port} を開けません ({exc})", flush=True)
            return
        srv.settimeout(0.5)

        def _loop():
            while True:
                try:
                    data, addr = srv.recvfrom(4096)
                except _sock.timeout:
                    continue
                except OSError:
                    break
                try:
                    m = _json.loads(data.decode())
                except Exception:  # noqa: BLE001
                    continue
                c = m.get("cmd")
                _icb = getattr(self, "_input_cb", None)
                if _icb is not None:
                    _icb("user_api", peer=f"{addr[0]}:{addr[1]}", **m)
                if c == "goto":
                    self._goto = (float(m["x"]), float(m["y"]))
                elif c == "look":
                    self._look = (float(m["x"]), float(m["y"]))
                elif c == "face":
                    self.uc._user_yaw_rad = float(m["yaw"]); self.uc._apply_user_pose()
                elif c == "gesture":
                    _nm = m.get("mode", "wave")
                    _nm = self.GEST_ALIAS.get(_nm, _nm)
                    if _nm in self.MODES:
                        self.set_mode(self.MODES.index(_nm))
                elif c == "stop":
                    self._goto = None
                elif c == "key":
                    # 専用操控窓 (src/user_avatar/user_control.py) からのキー転送。
                    # ビューア回調 (_key_cb) と同一の写像。MuJoCo ビューアの内蔵
                    # ショートカット (W=線框等) と衝突しない独立経路。
                    k = int(m.get("code", -1))
                    if ord('1') <= k <= ord('4'):
                        self.set_mode(k - ord('1'))
                    elif k == 259:                       # Backspace → システムリセット
                        _rcb = getattr(self, "_reset_cb", None)
                        if _rcb is not None:
                            _rcb()
                    elif self.uc is not None:
                        if k in (264, 265, 266, 267):
                            self.uc.move_user(k)
                        elif k in (263, 65):
                            _fine_turn(self.uc, +1.0)
                        elif k in (262, 68):
                            _fine_turn(self.uc, -1.0)
                        elif k in (87, 83):
                            self.uc.move_user({87: 265, 83: 264}[k])
                        elif k == ord('Q'):
                            self.uc.turn_user_head(self.uc.HEAD_STEP)
                        elif k == ord('E'):
                            self.uc.turn_user_head(-self.uc.HEAD_STEP)
                        elif k == 32:
                            self.uc.toggle_user_facing()
                elif c == "set_pose":
                    # ★ 再演専用 (主催者環境のみ): 記録した部長の位姿 (state.jsonl の gq) をそのまま置く。
                    #   参賽者には開放しない (部長を動かせるのは操作者だけ)。
                    if _os.environ.get("DSLC8_ORGANIZER", "0") != "1" or self.uc is None or self.uc._user_mid < 0:
                        continue
                    self._goto = None
                    p = self.mj_data.mocap_pos[self.uc._user_mid].copy()
                    p[0], p[1] = float(m["x"]), float(m["y"])
                    self.mj_data.mocap_pos[self.uc._user_mid] = p
                    if m.get("yaw_deg") is not None:
                        self.uc._user_yaw_rad = self._m.radians(float(m["yaw_deg"]))
                    if m.get("head_deg") is not None:
                        self.uc._user_head_yaw = self._m.radians(float(m["head_deg"]))
                    self.uc._apply_user_pose()
                elif c == "pose":
                    # ★ 部長の真位置は主催者環境でしか返さない。
                    #   参加者が部長を感知してよいのは一人称カメラだけ。
                    if _os.environ.get("DSLC8_ORGANIZER", "0") != "1":
                        srv.sendto(_json.dumps({
                            "error": "部長の位置は取得できません "
                                     "(感知は UserModel.camera() のみ)"}).encode(), addr)
                        continue
                    p = self.mj_data.mocap_pos[self.uc._user_mid]
                    srv.sendto(_json.dumps({
                        "x": float(p[0]), "y": float(p[1]),
                        "yaw_deg": self._m.degrees(self.uc._user_yaw_rad),
                        "gaze_deg": self._m.degrees(getattr(self, "_neck_last", 0.0))}).encode(), addr)

        _th.Thread(target=_loop, daemon=True).start()
        print(f"[mjlab_sim] user model API: udp://{host}:{port} "
              f"(src/user_avatar/api.py の UserModel から操作可)", flush=True)
        print("[mjlab_sim] 手動キー操作は専用窓を推奨: "
              ".venv/bin/python src/user_avatar/user_control.py", flush=True)

    def set_mode(self, i):
        """単発所作を開始する (再押しで最初から再生し直す)。片手系は左右ランダム。"""
        if 0 <= i < len(self.MODES):
            import random as _rnd  # noqa: PLC0415
            self.mode = self.MODES[i]
            self._side = _rnd.choice(("l", "r"))    # wave/think が使う手 (2026-08-19)
            self._gest = (self.mode, self.t)
            _sd = f" ({'左' if self._side == 'l' else '右'}手)" if self.mode in ("wave", "think") else ""
            print(f"[User] 所作 → {self.mode}{_sd} ({self.GEST_DUR[self.mode]:.1f}s)", flush=True)

    def step(self, dt, robot_xy=None):
        """mocap の位置/向き + 転頭 を articulated guest へ写す。"""
        if not self.ok or self.uc is None or self.uc._user_mid < 0:
            return
        m = self._m
        self.t += dt
        mid = self.uc._user_mid
        # API の goto: 什器を避けながら目標へ寄せる(手動キー操作と同じ衝突判定)
        if getattr(self, "_goto", None) is not None:
            p0 = self.mj_data.mocap_pos[mid]
            dx = self._goto[0] - p0[0]; dy = self._goto[1] - p0[1]
            dd = self._m.hypot(dx, dy)
            if dd < 0.08:
                self._goto = None
            else:
                st = min(0.9 * dt, dd)
                self.uc._user_try_move(dx / dd * st, dy / dd * st)
                self.uc._user_yaw_rad = self._m.atan2(dy, dx)
                self.uc._apply_user_pose()
        # ── ロボットに詰められたら **部長が退く** ──────────────────────
        #   部長の geom は contype=0 (robot を突き倒さないため) なので、物理的な
        #   押し返しは起きない。放っておくと robot が部長を**すり抜けて**見える。
        #   競技の想定は「ぶつかっても避けるのは部長側」なので、ここで能動的に退く。
        #   什器は _user_try_move が見るので、壁際でも埋まらない。
        if robot_xy is not None:
            _p = self.mj_data.mocap_pos[mid]
            _dx = float(_p[0]) - float(robot_xy[0])
            _dy = float(_p[1]) - float(robot_xy[1])
            _d = self._m.hypot(_dx, _dy)
            _keep = self.uc.ROBOT_R + self.uc.USER_R + self.YIELD_MARGIN
            if _d < _keep:
                if _d < 1e-3:            # ほぼ真上に重なった → 適当な向きへ逃げる
                    _dx, _dy, _d = 1.0, 0.0, 1.0
                _need = _keep - _d
                _st = min(_need, self.YIELD_SPEED * dt)
                self.uc._user_try_move(_dx / _d * _st, _dy / _d * _st)

        p = self.mj_data.mocap_pos[mid]
        yaw = self.uc._user_yaw_rad
        # 首は**手動が既定** (Q/E, LB/RB)。自動で robot の方を向くのは
        # スクリプト操作 (API の look_at / MJLAB_GUEST_EXPR=1 の所作モード) だけ。
        gaze = self.uc._user_head_yaw
        _tgt = getattr(self, "_look", None)
        if _tgt is None and os.environ.get("MJLAB_GUEST_EXPR", "0") == "1":
            _tgt = robot_xy
        if _tgt is not None:
            a = m.atan2(_tgt[1] - p[1], _tgt[0] - p[0]) - yaw
            gaze += (a + m.pi) % (2 * m.pi) - m.pi
        # ── 脚の歩容: 実移動距離から位相/振幅を作る (滑り無しの見た目) ──
        if self._prev_p is None:
            self._prev_p = (float(p[0]), float(p[1]))
        _mv = m.hypot(float(p[0]) - self._prev_p[0], float(p[1]) - self._prev_p[1])
        self._prev_p = (float(p[0]), float(p[1]))
        self._ph += 2.0 * m.pi * _mv / max(self.gait.STRIDE, 1e-3)
        self._spd = 0.7 * self._spd + 0.3 * (_mv / max(dt, 1e-3))
        _amp = min(max((self._spd - 0.05) / 0.30, 0.0), 1.0)
        _lg = self.gait.legs(self._ph, _amp)
        for _k in ("hip_l", "knee_l", "hip_r", "knee_r"):
            if _k in self.jid:
                self.mj_data.qpos[self.jid[_k]] = _lg[_k]
        # ★ 待機アニメ (呼吸/視線游移/腕の微動 = GuestExpr) は既定 OFF (2026-08-17)。
        #   実機で人が操作する時に出せない動きは sim でも出さない (利用者指摘:
        #   「手が勝手に揺れる」)。MJLAB_GUEST_EXPR=1 で従来の所作つき挙動に戻る。
        if os.environ.get("MJLAB_GUEST_EXPR", "0") == "1":
            # listen は「店長の話を聞いてうなずく」= 話者は店長側。
            spk = "tencho" if self.mode == "listen" else "bucho"
            ex, info = self.expr.update(self.t, 0.0, spk, gaze_target=gaze, mode=self.mode)
            gz = info["gaze_yaw"]
        else:
            # 単発所作: 押した時だけ滑らかに再生し中立へ戻る (待機中は完全静止)。
            ex = {"sho_l": 0.0, "sho_r": 0.0, "elb_l": -0.25, "elb_r": -0.25, "neck": 0.0}
            if self._gest is not None:
                _nm, _t0 = self._gest
                _gt = self.t - _t0
                _D = self.GEST_DUR[_nm]
                if _gt >= _D:
                    self._gest = None
                else:
                    e = max(0.0, min(1.0, _gt / 0.35, (_D - _gt) / 0.35))
                    e = e * e * (3 - 2 * e)              # smoothstep 出入り
                    _sd = getattr(self, "_side", "r")    # 片手系の使用側 (ランダム)
                    if _nm == "wave":                    # 手振り: 上腕を上げ前腕を振る
                        ex[f"sho_{_sd}"] = -1.05 * e
                        ex[f"elb_{_sd}"] = -0.25 + e * (-0.90 + 0.35 * m.sin(2 * m.pi * 2.2 * _gt))
                    elif _nm == "open":                  # 双手を開く (両腕)
                        ex["sho_l"] = -0.30 * e
                        ex["sho_r"] = -0.30 * e
                        ex["elb_l"] = -0.25 - 1.05 * e
                        ex["elb_r"] = -0.25 - 1.05 * e
                    elif _nm == "think":                 # 思案: 顎に手 (肘 -2.0 が破綻限界)
                        # 2026-09-27: user model は腕が短く、肩 -0.32 では手が胸の前で止まって「思案」に見えなかった。
                        # 肩を大きく上げて前腕を顔の高さへ、頭を少し下げて使う手の側へ逸らし、ゆっくり揺らす。
                        # オフライン描画で当たりを取った値: 肩 -1.3 / 肘 -2.3 で手が顎に届き、首 0.25 で顎を引く
                        _sw = 0.05 * m.sin(2 * m.pi * 0.6 * _gt)
                        ex[f"sho_{_sd}"] = (-1.30 + _sw) * e
                        ex[f"elb_{_sd}"] = -0.25 - 2.05 * e                    # → -2.30 (think だけ肘の下限を広げる)
                        ex["neck"] = 0.25 * e                                   # 顎を引く (pitch)
                        ex["_gz_off"] = (0.35 if _sd == "r" else -0.35) * e     # 目を横へ逸らす (yaw)
                    elif _nm == "agree":                 # うなずき (首 pitch)
                        ex["neck"] = 0.18 * e * max(0.0, m.sin(2 * m.pi * 1.0 * _gt))
                    for _sk in ("sho_l", "sho_r"):
                        ex[_sk] = max(-1.30, min(0.20, ex[_sk]))
                    _elb_min = -2.35 if _nm == "think" else -2.00      # think は顎まで曲げる (描画確認済)
                    for _ek in ("elb_l", "elb_r"):
                        ex[_ek] = max(_elb_min, min(-0.10, ex[_ek]))
            gz = gaze + ex.pop("_gz_off", 0.0)     # 首は手動 (Q/E, LB/RB) に即応 (+所作の逸らし)
        # 視線は首の関節で作る(体ごと回すと頭が動いて見えない)。可動域超過分だけ体幹を回す。
        neck_y = max(-0.70, min(0.70, gz))   # 襟は胴体側なので 40° まで可
        rest = gz - neck_y
        h = (yaw + rest) * 0.5
        self.mj_data.qpos[self.gb:self.gb + 3] = [p[0], p[1], self.stand_h]
        self.mj_data.qpos[self.gb + 3:self.gb + 7] = [m.cos(h), 0.0, 0.0, m.sin(h)]
        for k, v in ex.items():
            if k in self.jid:
                self.mj_data.qpos[self.jid[k]] = v
        if "neck_yaw" in self.jid:
            self.mj_data.qpos[self.jid["neck_yaw"]] = neck_y
        self._neck_last = neck_y
        # 自由関節の速度をゼロに保つ(重力で沈まない・物理へ運動量を渡さない)
        gv = self.mj_model.jnt_dofadr[self.mj_model.joint("guest_hroot").id]
        self.mj_data.qvel[gv:gv + 6] = 0.0



class _NoCam:
    """プロセス内描画をしない場合の空実装 (配信は ego_camera.py が担当)。"""

    ok = False

    def maybe_publish(self, _sim_t=None):
        return

def build_xq(mj_model, mj_data, foot_ids) -> bytes:
    """b"xq" のペイロード: qpos[50] + 左右足 world xyz + 左右接地フラグ。"""
    import mujoco  # noqa: PLC0415
    import numpy as np  # noqa: PLC0415

    q = np.zeros(NQ_STORE, dtype=np.float32)
    src = mj_data.qpos
    n_body = min(29, max(0, len(src) - 7))
    q[0:7] = src[0:7]
    q[7:7 + min(22, n_body)] = src[7:7 + min(22, n_body)]
    if n_body > 22:
        tail = n_body - 22
        q[36:36 + tail] = src[29:29 + tail]

    feet = np.zeros(6, dtype=np.float32)
    con = np.zeros(2, dtype=np.float32)
    for k, bid in enumerate(foot_ids[:2]):
        feet[k * 3:k * 3 + 3] = mj_data.xpos[bid]
    for ci in range(mj_data.ncon):
        c = mj_data.contact[ci]
        b1 = int(mj_model.geom_bodyid[c.geom1])
        b2 = int(mj_model.geom_bodyid[c.geom2])
        for k, bid in enumerate(foot_ids[:2]):
            if bid in (b1, b2):
                con[k] = 1.0
    return q.tobytes() + feet.tobytes() + con.tobytes()


def quat_to_rpy(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sp)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="公式 unitree_rl_mjlab / unitree_mujoco ベースの G1 シミュレータ",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--scene", default=str(DEFAULT_SCENE), help="MuJoCo シーン XML")
    ap.add_argument("--robot", default="g1", help="ロボット種別 (IDL 選択: g1 は unitree_hg)")
    ap.add_argument("--domain-id", type=int,
                    default=int(os.environ.get("MJLAB_DOMAIN_ID", "0")),
                    help="DDS domain id (公式 g1_ctrl は 0 固定で Init する)")
    ap.add_argument("--interface", default=os.environ.get("MJLAB_IFACE", "lo"),
                    help="DDS ネットワークインタフェース")
    ap.add_argument("--seconds", type=float, default=0.0, help="実行秒数 (0=無制限)")
    ap.add_argument("--viewer", action="store_true", help="MuJoCo ビューアを開く")
    ap.add_argument("--realtime", dest="realtime", action="store_true", default=True,
                    help="実時間ペーシング")
    ap.add_argument("--no-realtime", dest="realtime", action="store_false",
                    help="全力で回す（自動テスト向け）")
    ap.add_argument("--timestep", type=float, default=0.005,
                    help="物理ステップ [s] (0=XML の既定。公式 unitree_mujoco の "
                         "simulate_python も 0.005 を使う)")
    ap.add_argument("--lowstate-hz", type=float, default=500.0,
                    help="rt/lowstate の発行レート")
    ap.add_argument("--highstate-hz", type=float, default=50.0,
                    help="rt/sportmodestate の発行レート (0=停止。g1_ctrl は未使用)")
    ap.add_argument("--joy-host",
                    default=os.environ.get("MJLAB_BIND", "0.0.0.0"),
                    help="指令 (5570) / user model API (5572) の待ち受けアドレス。"
                         "既定 0.0.0.0 = **別 PC の参加者プログラムから使える**。"
                         "同一機だけに限るなら 127.0.0.1。"
                         "※ 部長描画 (5564) は常に loopback 限定。")
    ap.add_argument("--joy-port", type=int, default=jl.DEFAULT_JOY_PORT,
                    help="仮想リモコン受信 UDP ポート")
    ap.add_argument("--joy-timeout", type=float, default=1.0,
                    help="速度指令の既定 TTL 秒（切れたら中立へ）")
    ap.add_argument("--telemetry-port", type=int, default=jl.DEFAULT_TELEMETRY_PORT,
                    help="GT テレメトリ送信先 UDP ポート (0=無効)")
    ap.add_argument("--telemetry-hz", type=float, default=50.0)
    # 既定で publish する。一人称カメラ(別プロセスの ego_camera.py)がこの b"xq" を
    # 見て描画するので、0 にすると画像配信も止まる。購読者が居なければ実質無コスト。
    ap.add_argument("--guest-zmq-port", type=int, default=5564,
                    help="部長の描画用状態 (b'gq') を出す**専用**ポート。"
                         "GT (5560) と分けてあるのは、参加者が自機の位置を取るために"
                         "購読する口へ部長の真位置を相乗りさせないため。0 で無効。")
    ap.add_argument("--gt-zmq-port", type=int, default=5560,
                    help="0 以外なら既存 nav と同じ b'gt'+struct 7f(xyz+quat) で GT を "
                         "ZMQ publish する (src/move や run_waypoint_accuracy_test.py が "
                         "そのまま購読できる / pyzmq がある環境のみ)")
    ap.add_argument("--mode-machine", type=int, default=5,
                    help="LowState.mode_machine (29dof=5, 23dof=4)")
    ap.add_argument("--print-scene", action="store_true",
                    help="公式ブリッジの PrintSceneInformation を出す")
    ap.add_argument("--init-stance", dest="init_stance", action="store_true",
                    default=True,
                    help="公式 default_joint_pos の姿勢で接地させて開始する（既定 ON）")
    ap.add_argument("--no-init-stance", dest="init_stance", action="store_false",
                    help="XML そのままの直立姿勢 (全関節 0) で開始する")
    ap.add_argument("--settle-sec", type=float, default=0.3,
                    help="--init-stance の接地なじませ時間 [s]")
    ap.add_argument("--start-paused", dest="start_paused", action="store_true",
                    default=True,
                    help="公式 g1_ctrl の接続待ちの間、物理を止めておく（既定 ON）")
    ap.add_argument("--no-start-paused", dest="start_paused", action="store_false",
                    help="最初から物理を回す（実ゲームパッドで手動操作する場合など）")
    # 既定 0 = 自動再開しない (2026-08-17)。旧既定 180s は「ctrl 未接続のまま
    # 3 分放置 → 物理再開 → 無制御で転倒」という罠で、user model の手動テスト
    # (run_sim だけ起動) を確実に壊していた。再開は run_deploy.sh / startup /
    # resume が明示的に行う。
    ap.add_argument("--pause-timeout", type=float, default=0.0,
                    help="--start-paused の自動解除時間 [s] (0=解除しない)")
    ap.add_argument("--drop-band", action="store_true",
                    help="骨盤を吊る（バランス崩れを無視して単体確認したいとき）")
    ap.add_argument("--drop-band-sec", type=float, default=0.0,
                    help="吊り紐を自動解放する時刻 [s] (0=解放しない / --drop-band 時のみ)")
    ap.add_argument("--force", action="store_true",
                    help="gear-sonic との排他チェックを無視する")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    # ---- gear-sonic との排他 ----
    if not (args.force or os.environ.get("MJLAB_FORCE") == "1"):
        bad = stack_guard.conflicts_for("mjlab-sim")
        if bad:
            print("[mjlab_sim] rt/lowstate を占有する別スタックが稼働中です:",
                  file=sys.stderr)
            print(stack_guard.format_report(bad), file=sys.stderr)
            print("公式スタックと gear-sonic は排他です。停止してから再実行してください。",
                  file=sys.stderr)
            return 1

    import mujoco  # noqa: PLC0415
    import numpy as np  # noqa: PLC0415
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: PLC0415

    bridge_mod = _install_mjlab_bridge(args.robot)

    scene = Path(args.scene)
    if not scene.is_file():
        print(f"[mjlab_sim] シーンが見つかりません: {scene}", file=sys.stderr)
        return 1

    print(f"[mjlab_sim] scene   : {scene}")
    # MJLAB_GUEST=articulated(既定): 描画側と同じ関節つき部長を attach して
    # 実時間ビューアでも所作(手/首/視線)を操作できるようにする。mocap=従来の剛体。
    _gmode = os.environ.get("MJLAB_GUEST", "articulated").lower()
    mj_model = None
    if _gmode == "articulated":
        try:
            _spec = mujoco.MjSpec.from_file(str(scene))
            _h = mujoco.MjSpec.from_file(str(REPO / "src/user_avatar/guest_human.xml"))
            _spec.worldbody.add_frame().attach_body(_h.worldbody.first_body(), "guest_", "")
            # ★ user_eye (部長一人称) を関節つき部長の頭へ付け替える。XML のままだと旧 mocap 人形の
            #   初期位置に固定され、ビューアの部長一人称が移動に追従しない (2026-10-04 指摘)
            from session_scene import attach_user_eye  # noqa: PLC0415
            attach_user_eye(_spec)
            mj_model = _spec.compile()
            print("[mjlab_sim] 部長: 関節つき(guest_human.xml) — 所作キー "
                  "1=手振り 2=双手を開く 3=思案 4=うなずき (手柄 A/B/X/Y)", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[mjlab_sim] 関節つき部長の合成に失敗 ({exc}) — mocap 版で続行", flush=True)
            mj_model = None
    if mj_model is None:
        mj_model = mujoco.MjModel.from_xml_path(str(scene))
    mj_data = mujoco.MjData(mj_model)
    # Backspace (X グラブ) → 主ループへのリセット要求 (スレッド境界は旗のみで渡す)
    _pending_reset = {}
    # ★ RESET ロック (2026-09-26 利用者要望): 受理〜active+RESET_LOCK_S の間は次の RESET を受け付けない。
    #   参賽者プログラムは reset_seq の変化を ~1 秒周期で見て打ち切る → 立て続けに押しても各リセットが
    #   確実に参賽側へ届くよう、resetting 中と active 直後 (輪詢 1s + 中継遅延の余裕) は無視する。
    RESET_LOCK_S = float(os.environ.get("DSLC8_RESET_LOCK_SEC", "3.0"))
    _reset_notice = {"until": 0.0, "text": ""}

    def _reset_locked() -> float:
        """ロック中なら残り秒 (>0)、受け付け可なら 0。"""
        st = session.state
        if st == "resetting":
            return 99.0
        if st == "active":
            left = RESET_LOCK_S - (time.time() - session.t_reset)
            return max(0.0, left)
        return 0.0
    # 予選の対話セッション (システムリセット → 5 分 → 終了)。リセットの実行時に開始し、
    # テレメトリの "session" で参賽者へ伝える。アナウンスはこの PC のスピーカー
    _slog = lambda m: print(f"[mjlab_sim] session: {m}", flush=True)  # noqa: E731
    # ローカルの参賽者 stream (api.py の speaker_open/close) の数。一度でも見えていて 0 なら
    # 待たずにアナウンスへ進む (ロボットが黙ったまま時間切れ → 上限 30 秒待ちを避ける)。
    # 会場では参賽者の音声は橋が持つので sim には見えず、橋の session_drained を待つ
    _spk_open = {"n": 0, "seen": False}

    def _quiet_if_no_stream(phase):
        if _spk_open["seen"] and _spk_open["n"] == 0:
            session.drained()
    session = DialogueSession(speak=LocalSpeaker(_slog).enqueue, on_await_quiet=_quiet_if_no_stream,
                              log=_slog)
    if args.timestep > 0:
        mj_model.opt.timestep = args.timestep
    dt = mj_model.opt.timestep
    print(f"[mjlab_sim] nu={mj_model.nu} nsensor={mj_model.nsensor} dt={dt}")

    # ---- 初期姿勢 ----
    # XML そのままだと「全関節 0 = 膝伸ばしの直立」で始まる。公式コントローラの
    # FixStand は単純な関節 PD 保持なのでこの姿勢からの遷移に耐えられず、
    # scene_g1.xml では 1.5 秒ほどで前に転ぶ（gains は公式のまま / 実測）。
    # そこで既定では公式ポリシーの既定姿勢 (deploy.yaml default_joint_pos) で
    # 接地させてから始める。= 実機で「立たせた状態から始める」のと同じ状況。
    if args.init_stance:
        stance, src = load_stance()
        # ★ 平衡姿勢で始める (2026-08-19)。deploy.yaml の default_joint_pos は
        #   FixStand の目標姿勢であって、**velocity ポリシーが実際に落ち着く姿勢
        #   ではない**。素の default から始めると、物理再開の瞬間にポリシーが
        #   自分の平衡へ移る過程で足が出て 21-35cm 前へ這う (利用者報告
        #   「启动 deploy 后 robot 会不自觉地往前窜」)。実測した平衡姿勢
        #   (脚のみ / 左右対称化) を初期姿勢にすると遷移が消える。
        #   MJLAB_INIT_EQUILIBRIUM=0 で従来の default_joint_pos に戻す。
        if os.environ.get("MJLAB_INIT_EQUILIBRIUM", "1") != "0" and len(stance) >= 12:
            stance = list(stance)
            #                hip_p    hip_r    hip_y   knee    ank_p    ank_r
            stance[0:6] = [-0.019,  0.033, -0.025,  0.344, -0.211, -0.032]   # 左脚
            stance[6:12] = [-0.019, -0.033,  0.025,  0.344, -0.211,  0.032]  # 右脚
            src += " + 実測平衡姿勢(脚)"
        njnt = min(mj_model.nu, len(stance), max(0, mj_model.nq - 7))
        mj_data.qpos[7:7 + njnt] = stance[:njnt]
        mj_data.qpos[2] = 0.80
        mujoco.mj_forward(mj_model, mj_data)
        stance_arr = np.asarray(stance[:njnt], dtype=float)
        kp, kd = 200.0, 5.0
        for _ in range(max(0, int(args.settle_sec / dt))):
            mj_data.ctrl[:njnt] = (
                kp * (stance_arr - mj_data.qpos[7:7 + njnt])
                - kd * mj_data.qvel[6:6 + njnt]
            )
            mujoco.mj_step(mj_model, mj_data)
        mj_data.qvel[:] = 0.0
        mj_data.ctrl[:] = 0.0
        mj_data.time = 0.0
        mujoco.mj_forward(mj_model, mj_data)
        print(f"[mjlab_sim] 初期姿勢: default_joint_pos で接地 "
              f"(base z={mj_data.qpos[2]:.3f}, 出典 {src})")

    # ---- DDS ----
    print(f"[mjlab_sim] DDS     : domain={args.domain_id} iface={args.interface}")
    ChannelFactoryInitialize(args.domain_id, args.interface)

    class _DeferredThread:
        """公式ブリッジが `__init__` で起動する RecurrentThread を無効化するスタブ。

        公式実装は lowstate / highstate を物理 dt (=500Hz)、wirelesscontroller を
        100Hz で **別スレッド** から publish する。Python では GIL の取り合いで
        物理ループが 0.3 倍速まで落ち、壁時計で動く公式コントローラ
        (FSM 1kHz / policy 50Hz) と時間軸がずれて必ず転倒する。
        そこでスレッド起動だけ止め、publish は物理ループから間引いて呼ぶ。
        """

        def __init__(self, interval: float = 1.0, target=None, name=None,
                     args=(), kwargs=None):
            self.interval, self.target, self.name = interval, target, name

        def Start(self):  # noqa: N802 - 公式 API に合わせる
            return None

        def Wait(self, timeout=None):  # noqa: N802
            return None

    class MjlabBridge(bridge_mod.UnitreeSdk2Bridge):
        """公式ブリッジ + 仮想リモコン注入 + シングルスレッド化。

        - wireless_remote: 公式実装は `if self.joystick != None:` のガード内でしか
          触らないので、joystick=None のまま publish 直前に 40 バイトを書けば競合しない。
        - lowcmd: DDS コールバックでは参照を掴むだけにして、実際の ctrl 反映は
          物理ループから行う（1kHz のコールバック内で 29 関節ループを回すと重い）。
        """

        def __init__(self, model, data, joy_state, mode_machine: int):
            self._joy_state = joy_state
            self._last_cmd = None
            self.cmd_seen = False
            self.cmd_count = 0
            real_thread = bridge_mod.RecurrentThread
            bridge_mod.RecurrentThread = _DeferredThread
            try:
                super().__init__(model, data)
            finally:
                bridge_mod.RecurrentThread = real_thread
            try:
                self.low_state.mode_machine = mode_machine
            except AttributeError:
                pass  # unitree_go IDL には mode_machine が無い

        def _fence_rect(self):
            """黄線 (boundary_* geom) の矩形 [xmin, xmax, ymin, ymax] を 1 度だけ読む (無ければ None)。"""
            r = getattr(self, "_fence", 0)
            if r != 0:
                return r
            rect = None
            try:
                xs, ys = [], []
                for i in range(self.mj_model.ngeom):
                    nm = mujoco.mj_id2name(self.mj_model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
                    if nm.startswith("boundary_"):
                        p, s_ = self.mj_model.geom_pos[i], self.mj_model.geom_size[i]
                        (ys if s_[0] > s_[1] else xs).append(float(p[1] if s_[0] > s_[1] else p[0]))
                if len(xs) >= 2 and len(ys) >= 2:
                    rect = [min(xs), max(xs), min(ys), max(ys)]
                    print(f"[mjlab_sim] 黄線フェンス: x {rect[0]:+.1f}〜{rect[1]:+.1f}, y {rect[2]:+.1f}〜{rect[3]:+.1f} "
                          f"(robot は外向きの速度指令を境界で止める)", flush=True)
            except Exception:  # noqa: BLE001
                rect = None
            self._fence = rect
            return rect

        def _fence_axes(self, lx, ly):
            """黄線 = 見えない壁 (2026-09-27 主催者要望)。境界の外へ向かう速度成分だけ落とす (沿いは可)。"""
            rect = self._fence_rect()
            if rect is None or (lx == 0.0 and ly == 0.0):
                return lx, ly
            # 単純な空気壁: 境界の内側 M で外向きの速度成分を 0 に (沿いは可)。物理の空気壁 (store_layout の
            # airwall_*) が最後の砦なので、ここは「壁に突っ込ませない」ためのブレーキだけ (2026-09-27 主催者: 単純に)。
            M = 0.40
            q = self.mj_data.qpos
            x, y = float(q[0]), float(q[1])
            w, qx, qy, qz = float(q[3]), float(q[4]), float(q[5]), float(q[6])
            yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            vx, vy = ly, -lx                           # 体座標 (describe() と同じ写像)
            c, s_ = math.cos(yaw), math.sin(yaw)
            wx, wy = vx * c - vy * s_, vx * s_ + vy * c
            if (x <= rect[0] + M and wx < 0) or (x >= rect[1] - M and wx > 0):
                wx = 0.0
            if (y <= rect[2] + M and wy < 0) or (y >= rect[3] - M and wy > 0):
                wy = 0.0
            vx, vy = wx * c + wy * s_, -wx * s_ + wy * c
            if os.environ.get("MJLAB_FENCE_DEBUG") == "1":
                _t = time.monotonic()
                if _t - getattr(self, "_fence_dbg_t", 0.0) > 0.5:
                    self._fence_dbg_t = _t
                    print(f"[fence] x={x:+.2f} y={y:+.2f} yaw={math.degrees(yaw):+.0f} in(lx,ly)=({lx:+.2f},{ly:+.2f}) "
                          f"world(wx,wy)=({wx:+.2f},{wy:+.2f}) out(lx,ly)=({-vy:+.2f},{vx:+.2f})", flush=True)
            return -vy, vx

        def PublishLowState(self):  # noqa: N802 - 公式の命名に合わせる
            _now = time.monotonic()
            lx, ly, rx, ry = self._joy_state.axes(_now)
            lx, ly = self._fence_axes(lx, ly)
            self.low_state.wireless_remote[:] = list(jl.wr.pack(lx=lx, ly=ly, rx=rx, ry=ry,
                                                                 keys=self._joy_state.keys_mask(_now)))
            # 公式 C++ ブリッジ (unitree_mujoco/simulate) は imu_state.rpy と tick も
            # 埋めるが、python 版 (simulate_python) は quaternion/gyro/acc しか埋めない。
            # 実機の lowstate には rpy も tick も入っているので、ここで揃える。
            # （publish は super() の末尾で行われるため、先に書いておく必要がある）
            sd = self.mj_data.sensordata
            base = self.dim_motor_sensor
            w, x, y, z = (float(sd[base + i]) for i in range(4))
            self.low_state.imu_state.rpy[0] = math.atan2(2 * (w * x + y * z),
                                                         1 - 2 * (x * x + y * y))
            self.low_state.imu_state.rpy[1] = math.asin(
                max(-1.0, min(1.0, 2 * (w * y - z * x))))
            self.low_state.imu_state.rpy[2] = math.atan2(2 * (w * z + x * y),
                                                         1 - 2 * (y * y + z * z))
            self.low_state.tick = int(round(self.mj_data.time / 1e-3))
            super().PublishLowState()

        def LowCmdHandler(self, msg):  # noqa: N802 - 公式の命名に合わせる
            self._last_cmd = msg
            self.cmd_seen = True
            self.cmd_count += 1

        def apply_cmd(self) -> None:
            """最後に受け取った lowcmd を mj_data.ctrl に反映する（公式と同式）。"""
            msg = self._last_cmd
            if msg is None:
                return
            mc = msg.motor_cmd
            sd = self.mj_data.sensordata
            ctrl = self.mj_data.ctrl
            n = self.num_motor
            for i in range(n):
                c = mc[i]
                ctrl[i] = c.tau + c.kp * (c.q - sd[i]) + c.kd * (c.dq - sd[i + n])

    joy = jl.JoystickServer(host=args.joy_host, port=args.joy_port,
                            default_ttl=args.joy_timeout)
    print(f"[mjlab_sim] joystick: udp://{args.joy_host}:{args.joy_port} "
          f"(default ttl={args.joy_timeout}s)")

    bridge = MjlabBridge(mj_model, mj_data, joy.state, args.mode_machine)
    if args.print_scene:
        bridge.PrintSceneInformation()

    # publish 間引き（物理ステップ数単位）
    lowstate_every = max(1, round(1.0 / (max(1.0, args.lowstate_hz) * dt)))
    highstate_every = (max(1, round(1.0 / (args.highstate_hz * dt)))
                       if args.highstate_hz > 0 else 0)
    print(f"[mjlab_sim] publish : rt/lowstate {1.0 / (lowstate_every * dt):.0f}Hz"
          + (f" / rt/sportmodestate {1.0 / (highstate_every * dt):.0f}Hz"
             if highstate_every else " / rt/sportmodestate 停止"))

    # ---- テレメトリ ----
    tele_sock = None
    tele_addr = None
    if args.telemetry_port:
        tele_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # 既定の宛先。実際には「最後に指令をくれた相手」へ送る (下記) ので、
        # 別 PC の参加者にも自動で届く。0.0.0.0 宛ては送れないので loopback に読替。
        _th = "127.0.0.1" if args.joy_host in ("0.0.0.0", "") else args.joy_host
        tele_addr = (_th, args.telemetry_port)
        print(f"[mjlab_sim] telemetry: udp://{tele_addr[0]}:{tele_addr[1]} "
              f"@{args.telemetry_hz}Hz")
    gt_pub = None
    guest_pub = None
    if args.gt_zmq_port:
        try:
            import zmq  # noqa: PLC0415

            ctx = zmq.Context()
            gt_pub = ctx.socket(zmq.PUB)
            gt_pub.bind(f"tcp://*:{args.gt_zmq_port}")
            print(f"[mjlab_sim] GT ZMQ : tcp://*:{args.gt_zmq_port} (topic b'gt')")
            # 部長 (user model) の状態は **別ソケット** に隔離する。
            # 5560 は参加者が自機の位置を取るために購読する口なので、
            # そこへ部長の真位置を相乗りさせると「感知はカメラだけ」という
            # 競技ルールが数行で破れてしまう (2026-08-25)。
            if args.guest_zmq_port:
                guest_pub = ctx.socket(zmq.PUB)
                # ★ loopback 限定。tcp://*: だと **LAN の誰でも** 部長の真位置を
                #   購読できてしまう (GT の 5560 と違い、この口は描画専用)。
                guest_pub.bind(f"tcp://127.0.0.1:{args.guest_zmq_port}")
                print(f"[mjlab_sim] 部長描画用: tcp://*:{args.guest_zmq_port} "
                      f"(topic b'gq' — 描画専用。参加者プログラムは使用禁止)")
        except Exception as exc:  # noqa: BLE001 - pyzmq 無し環境では黙って無効化
            print(f"[mjlab_sim] GT ZMQ 無効化 ({type(exc).__name__}: {exc})")
            gt_pub = None

    # ── 旧プロトコル (gear-sonic ZMQ 5556) の見張り ────────────────────────
    # 旧版のプログラムは planner 指令を tcp://5556 へ投げっぱなしにする開ループで、
    # 新スタックでは誰も受け取らないため **エラーも出ずロボットが動かないまま
    # 「到着」と報告し続ける** (実測)。ここで 5556 を購読しておき、旧指令が来たら
    # 一度だけ大きく警告する。物理には一切触れない (受けて捨てるだけ)。
    # MJLAB_NO_LEGACY_TRIPWIRE=1 で無効 (旧スタックを同じ機で動かす時など)。
    if os.environ.get("MJLAB_NO_LEGACY_TRIPWIRE", "0") != "1":
        def _legacy_tripwire():
            try:
                import zmq  # noqa: PLC0415
                _c = zmq.Context.instance()
                _s = _c.socket(zmq.SUB)
                _s.setsockopt(zmq.SUBSCRIBE, b"")
                _s.setsockopt(zmq.RCVTIMEO, 1000)
                _s.bind("tcp://*:5556")
            except Exception:  # noqa: BLE001 (pyzmq 無し / 既に使用中なら黙って諦める)
                return
            _warned = 0.0
            while True:
                try:
                    _s.recv()
                except Exception:  # noqa: BLE001 (timeout)
                    continue
                _now = time.time()
                if _now - _warned < 30.0:
                    continue
                _warned = _now
                print("\n" + "=" * 72 + "\n"
                      "[mjlab_sim] ⚠ 旧版 (gear-sonic) の移動指令を tcp://5556 で検出しました。\n"
                      "  新スタックはこのプロトコルを解釈しないため、**ロボットは動きません**。\n"
                      "  旧 API は応答を待たない開ループなので、あなたのプログラムは\n"
                      "  何事もなかったかのように『到着』と表示し続けます。\n"
                      "  → 移行手順と対応表: MIGRATION.md\n"
                      "  → 互換層 (旧コードを無改変で動かす): src/move/g1_move_test.py\n"
                      + "=" * 72 + "\n", flush=True)
        threading.Thread(target=_legacy_tripwire, daemon=True).start()

    # ★ 部長(user model)のドライバと参加者向け API は **ビューアの有無に関係なく** 用意する。
    #   以前はビューア分岐の中でしか作っていなかったので、ヘッドレス起動だと
    #   src/user_avatar/api.py から一切操作できなかった。
    _uc0 = _make_user_ctl(mj_model, mj_data)
    def _input_pub(source, **kv):
        """操作者の入力 1 件を 5564 topic b"in" へ (sim_bridge がセッション記録 inputs.jsonl に残す)。"""
        if guest_pub is None:
            return
        try:
            import json as _j  # noqa: PLC0415
            guest_pub.send(b"in" + _j.dumps({"t": time.time(), "source": source, **kv},
                                             ensure_ascii=False, default=str).encode())
        except Exception:  # noqa: BLE001
            pass

    _gd = GuestDrive(mj_model, mj_data, _uc0) if _uc0 is not None else None
    if _gd is not None and not _gd.ok:
        _gd = None
    if _gd is not None:
        _gd.serve(host=args.joy_host)   # udp://<bind>:5572 (UserModel.attach())
        _uc0._gesture_cb = _gd.set_mode   # 手柄 A/B/X/Y → 所作 1-4
    if _uc0 is not None:
        _uc0._reset_cb = lambda: _pending_reset.__setitem__("do", True)   # 手柄 Start → システムリセット
        _uc0._input_cb = _input_pub                                          # 手柄の全操作を記録へ
        _uc0._user_cmd_in_loop = True      # 手柄の積分は sim ループ (_user_tick) で行う = 歩行の抖え防止 (2026-09-27)
    if _gd is not None:
        _gd._reset_cb = lambda: _pending_reset.__setitem__("do", True)    # 操控窓 Backspace → 同上
        _gd._input_cb = _input_pub                                           # user model API / 操控窓のキーを記録へ
    _cam = None
    if os.environ.get("MJLAB_CAM", "1") != "0":
        # ★ 一人称カメラは **既定で別プロセス** (src/mjlab_ctrl/ego_camera.py)。
        #   本機ではオフスクリーン描画が 1 枚 84ms かかり、物理ループ内で回すと
        #   実時間率が 1.00x → 0.06x に落ちて移動 API のタイムアウトが総崩れになる
        #   (「2m 歩けず timeout」「旋回が終わらない」「転倒」の真因はこれだった)。
        #   どうしてもプロセス内で出したいときだけ MJLAB_CAM_INPROC=1。
        _cam = (EgoCamera(mj_model, mj_data)
                if os.environ.get("MJLAB_CAM_INPROC") == "1" else _NoCam())
        if not _cam.ok:
            _cam = None
    next_guest = 0.0
    last_guest_t = 0.0
    viewer = None
    if args.viewer:
        import mujoco.viewer  # noqa: PLC0415

        # UI パネル非表示（動作観察優先）+ 機体追跡カメラ（歩いても見失わない）
        # 部長(user mocap)の操作を gear-sonic 版と共通の実装から借りる
        #   矢印/WASD=移動・転身, Q/E=転頭(±75°), Space=180°反転, Xbox 手柄対応
        _uc = _uc0                  # 上で作ったものを使う(二重生成しない)
        def _key_cb(key):
            _input_pub("viewer_key", key=int(key))
            if os.environ.get("MJLAB_KEY_DEBUG", "0") == "1":
                print(f"[viewer] key={key}", flush=True)
            if _gd is not None and ord('1') <= key <= ord('4'):
                _gd.set_mode(key - ord('1'))
                return
            if key == 259:
                # X のキー捕獲が無い環境 (python-xlib 無し / Wayland) でも Backspace を
                # システムリセットに。捕獲があればここには届かない (二重発火なし)
                _pending_reset["do"] = True
                return
            if _uc is None:
                return
            if key in (264, 265, 266, 267):
                _uc.move_user(key)
            elif key == 263:                          # ← 細粒度転向
                _fine_turn(_uc, +1.0)
            elif key == 262:                          # →
                _fine_turn(_uc, -1.0)
            elif key in (87, 83):                     # W/S 前後
                _uc.move_user({87: 265, 83: 264}[key])
            elif key == 65:                           # A
                _fine_turn(_uc, +1.0)
            elif key == 68:                           # D
                _fine_turn(_uc, -1.0)
            elif key == ord('Q'):
                _uc.turn_user_head(_uc.HEAD_STEP)
            elif key == ord('E'):
                _uc.turn_user_head(-_uc.HEAD_STEP)
            elif key == 32:
                _uc.toggle_user_facing()
        # 平滑追跡カメラの状態 (骨盤剛結の震え対策。既定 ON, 視角切替で OFF)
        _strack = {"on": False, "la": None}

        def _apply_strack():
            """viewer.sync 直前に呼ぶ: lookat を骨盤位置へローパス追従させる。
            α=0.08@50Hz ≈ 遮断 0.6Hz — 歩行 (0.5m/s) は追い、4Hz の立位微振は
            ~85% 減衰してカメラが震えない。"""
            if not _strack["on"]:
                return
            try:
                import numpy as _np  # noqa: PLC0415
                if _strack.get("who") == "gback":
                    # 部長の背後カメラ: 注視点 = 部長の前方 1.8m (高さ 1.0m), 方位 = 部長の向き, 俯角 24°, 距離 4.2m
                    if _uc0 is None or getattr(_uc0, "_user_mid", -1) < 0:
                        return
                    _pu = mj_data.mocap_pos[_uc0._user_mid]
                    _yaw = float(_uc0._user_yaw_rad)
                    tgt = _np.array([_pu[0] + 1.8 * math.cos(_yaw), _pu[1] + 1.8 * math.sin(_yaw), 1.0])
                    la = _strack["la"]
                    _strack["la"] = tgt if la is None else la + 0.15 * (tgt - la)
                    viewer.cam.lookat[:] = _strack["la"]
                    _az = math.degrees(_yaw)
                    _d = ((_az - viewer.cam.azimuth + 180.0) % 360.0) - 180.0
                    viewer.cam.azimuth = viewer.cam.azimuth + 0.15 * _d
                    viewer.cam.elevation = -24.0
                    viewer.cam.distance = 4.2
                    return
                if _strack.get("who") == "guest":
                    _gbid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "guest_hbase")
                    tgt = _np.array(mj_data.xpos[_gbid]) if _gbid >= 0                         else _np.array(mj_data.xpos[base_id])
                else:
                    tgt = _np.array(mj_data.xpos[base_id])
                la = _strack["la"]
                _strack["la"] = tgt if la is None else la + 0.08 * (tgt - la)
                viewer.cam.lookat[:] = _strack["la"]
            except Exception:  # noqa: BLE001
                pass

        # ── ビューア右上のセッション表示 (名称 + 分:秒 の残り時間 / 終了後は finished) ──
        #    status 窓 (M) を開かなくても残り時間が見えるように (利用者要望 2026-09-26)。
        _sov = {"t": 0.0, "key": None}

        def _session_overlay() -> None:
            now_ = time.time()
            if now_ - _sov["t"] < 0.25:          # 4Hz で十分 (秒表示)
                return
            _sov["t"] = now_
            ss = session.snapshot()
            st, seq = ss.get("state"), int(ss.get("reset_seq") or 0)
            name = f"Session #{seq}" if seq else "Session"
            if st == "active":
                left = int(max(0.0, float(ss.get("remaining_s") or 0.0)) + 0.999)
                right = f"{left // 60:02d}:{left % 60:02d}"
            elif st == "resetting":
                right = "resetting"
            elif st == "closing":
                right = "00:00  finishing"
            elif seq:
                right = "finished"
            else:
                right = "none  (Backspace = reset)"
            if _reset_notice["until"] > now_:
                right = _reset_notice["text"]
            key = (name, right)
            if key == _sov["key"]:
                return
            _sov["key"] = key
            try:
                # 引数 font は mjtFont (NORMAL/SHADOW/BIG) — mjtFontScale の値を渡しても NORMAL 扱い
                # (実測 2026-09-26)。BIG = 通常の約 2 倍で、status 窓を開かなくても読める大きさ。
                viewer.set_texts([(mujoco.mjtFont.mjFONT_BIG,
                                   mujoco.mjtGridPos.mjGRID_TOPRIGHT, name, right)])
            except Exception:  # noqa: BLE001  (古い mujoco には set_texts が無い)
                pass

        viewer = mujoco.viewer.launch_passive(
            mj_model, mj_data, key_callback=_key_cb,
            show_left_ui=False, show_right_ui=False)

        def _view_cb(name: str) -> None:
            """手柄の十字キーからの視角切替 (2026-09-27 更新)。
            上=全体固定俯瞰(overview) / 下=部長の背後(gback) / 左=部長一人称(user) / 右=robot一人称(ego)。"""
            try:
                if name in ("ego", "user"):
                    cam_nm = "ego_view" if name == "ego" else "user_eye"
                    _ci = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_CAMERA, cam_nm)
                    if _ci >= 0:
                        _strack["on"] = False
                        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                        viewer.cam.fixedcamid = _ci
                        print(f"[mjlab_sim] 視角: {cam_nm} ({'robot' if name == 'ego' else 'user model'} 一人称)",
                              flush=True)
                elif name == "gback":                  # 部長の背後 (ゲーム風三人称, 平滑追従)
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    _strack["on"] = True; _strack["la"] = None
                    _strack["who"] = "gback"
                    print("[mjlab_sim] 視角: user model 背後 (ゲーム風)", flush=True)
                elif name == "overview":               # 全体固定俯瞰 (session_video の video_third と同じ構図)
                    _strack["on"] = False
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    viewer.cam.lookat[:] = [3.7, 0.6, 0.4]
                    viewer.cam.azimuth = 90.0
                    viewer.cam.elevation = -45.0
                    viewer.cam.distance = 9.5
                    print("[mjlab_sim] 視角: 全体固定俯瞰 (斜め 45°)", flush=True)
                elif name == "fixed1":                 # counter カメラ (店内固定)
                    _ci = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_CAMERA, "counter")
                    if _ci >= 0:
                        _strack["on"] = False
                        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                        viewer.cam.fixedcamid = _ci
                        print("[mjlab_sim] 視角: counter (固定)", flush=True)
                elif name == "fixed2":                 # 店全体の俯瞰 (自由カメラ預設)
                    _strack["on"] = False
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    viewer.cam.lookat[:] = [0.0, 4.0, 0.0]
                    viewer.cam.distance = 11.0
                    viewer.cam.elevation = -55.0
                    viewer.cam.azimuth = 90.0
                    print("[mjlab_sim] 視角: 俯瞰 (固定)", flush=True)
            except Exception as _e:  # noqa: BLE001
                print(f"[mjlab_sim] 視角切替失敗 ({_e})", flush=True)

        if _uc is not None:
            _uc._view_cb = _view_cb                   # 手柄十字キー → 視角切替
        # ★ ビューア内蔵ショートカットとの衝突対策: A/D/Q/E は user model 操作と
        #   重ねて mjvOption の可視化トグル (AutoConnect/StaticBody/Camera/Equality)
        #   も切り替えてしまう。これらは句柄経由で毎 sync 既定値へ強制し**実質無効化**。
        #   (W/S の Wireframe/Shadow はシーン側フラグで句柄から触れないため打ち消し
        #    不可 — 前後移動は ↑/↓ を推奨。README 参照)
        # ★ 完全な衝突根絶: WASD/QE/Space/1-6 を X レベルで**グラブ**する。
        #   グラブされたキーはビューアの GLFW に一切届かないので、内蔵ショートカット
        #   (W=線框, S=影, 数字=グループ表示 等) は発火しない。動作はこのスレッドが
        #   直接 user 操作へ写す。矢印/PgUp/PgDn は内蔵衝突が無いので従来の回調のまま。
        def _grab_keys_thread():
            try:
                from Xlib import X as _X, XK as _XK, display as _xdisp  # noqa: PLC0415
            except Exception:
                print("[mjlab_sim] python-xlib 無し — キー捕獲は無効 (WASD は内蔵機能と二重に効く)")
                return
            while True:   # ★ キー捕獲は死なない: 失敗しても再確立し続ける (2026-08-19)
                try:
                    _d = _xdisp.Display()
                    _root = _d.screen().root
                    _NETPID = _d.intern_atom('_NET_WM_PID')
                    _me = os.getpid()
                    _win = None
                    for _try in range(50):                    # 窓生成を待つ (最大 ~10s)
                        stack = [_root]
                        while stack and _win is None:
                            w = stack.pop()
                            try:
                                pr = w.get_full_property(_NETPID, _X.AnyPropertyType)
                                if pr and int(pr.value[0]) == _me:
                                    try:
                                        nm = w.get_wm_name()
                                    except Exception:
                                        nm = None
                                    if nm and "MuJoCo" in str(nm):
                                        _win = w
                                        break
                            except Exception:
                                pass
                            try:
                                stack.extend(w.query_tree().children)
                            except Exception:
                                pass
                        if _win is not None:
                            break
                        time.sleep(0.2)
                        if _try == 49:
                            # ★ 10 秒で見つからなくても諦めない (2026-08-19)。起動が
                            #   重い環境ではビューア窓の生成が遅れ、旧実装はここで
                            #   **黙って死んで** WASD/QE が全滅していた (実測)。
                            print("[mjlab_sim] キー捕獲: ビューア窓待ち (再試行継続)…", flush=True)
                    while _win is None:
                        time.sleep(2.0)
                        stack = [_root]
                        while stack and _win is None:
                            w = stack.pop()
                            try:
                                pr = w.get_full_property(_NETPID, _X.AnyPropertyType)
                                if pr and int(pr.value[0]) == _me:
                                    nm = None
                                    try:
                                        nm = w.get_wm_name()
                                    except Exception:  # noqa: BLE001
                                        pass
                                    if nm and "MuJoCo" in str(nm):
                                        _win = w
                                        break
                            except Exception:  # noqa: BLE001
                                pass
                            try:
                                stack.extend(w.query_tree().children)
                            except Exception:  # noqa: BLE001
                                pass
                    _keys = {}
                    for _name, _code in (("w", 87), ("s", 83), ("a", 65), ("d", 68),
                                         ("q", 81), ("e", 69), ("space", 32),
                                         ("0", 48), ("p", 80),
                                         ("bracketleft", 91), ("bracketright", 93),
                                         ("1", 49), ("2", 50), ("3", 51),
                                         ("4", 52), ("5", 53), ("6", 54),
                                     ("m", 77),
                                         # 内蔵の罠キーも捕獲して安全化 (2026-08-19):
                                         #   BackSpace: 内蔵 mj_resetData は棒立ち姿勢+時刻 0 で
                                         #   転倒や部長凍結を誘発 → 安全な初期化に置換
                                         #   Escape: ビューアごと sim が死ぬ → 無効化
                                         ("BackSpace", 259), ("Escape", 256)):
                        _kc = _d.keysym_to_keycode(_XK.string_to_keysym(_name))
                        if _kc:
                            _keys[_kc] = _code
                            _win.grab_key(_kc, _X.AnyModifier, True,
                                          _X.GrabModeAsync, _X.GrabModeAsync)
                    _d.sync()
                    print(f"[mjlab_sim] キー捕獲 ON ({len(_keys)}鍵: WASD/QE/Space/1-4 は"
                          "内蔵ショートカットに届かず user 操作のみ)", flush=True)
                    while True:
                        ev = _d.next_event()
                        if getattr(ev, "type", None) == _X.KeyPress and \
                                _keys.get(ev.detail) == 259:      # BackSpace
                            _pending_reset["do"] = True
                            continue
                        if getattr(ev, "type", None) == _X.KeyPress and \
                                _keys.get(ev.detail) == 256:      # Escape
                            print("[mjlab_sim] Esc は無効化しています (終了は端末で Ctrl-C)",
                                  flush=True)
                            continue
                        if ev.type != _X.KeyPress:
                            continue
                        code = _keys.get(ev.detail)
                        if code is None:
                            continue
                        _input_pub("viewer_key", key=int(code), via="xgrab")
                        if code in (91, 93):                  # [ / ] = 視角循環 (自由視角込み)
                            try:
                                _cyc = getattr(_grab_keys_thread, "_cam_cycle", None)
                                if _cyc is None:
                                    _cyc = ([("track", -1), ("gtrack", -1), ("gback", -1)]
                                            + [("fixed", _ci) for _ci in range(mj_model.ncam)]
                                            + [("free", -1)])
                                    _grab_keys_thread._cam_cycle = _cyc
                                    _grab_keys_thread._cam_i = 0
                                _i = (_grab_keys_thread._cam_i + (1 if code == 93 else -1)) % len(_cyc)
                                _grab_keys_thread._cam_i = _i
                                _kind, _ci = _cyc[_i]
                                if _kind == "track":
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    viewer.cam.distance = 3.5
                                    viewer.cam.elevation = -15.0
                                    viewer.cam.azimuth = 135.0
                                    _strack["on"] = True; _strack["la"] = None
                                    _strack["who"] = "robot"
                                    print("[mjlab_sim] 視角: 追跡 (既定, 平滑)", flush=True)
                                elif _kind == "gtrack":
                                    # user model (部長) を平滑追跡 (2026-08-19 利用者要望)
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    viewer.cam.distance = 3.0
                                    viewer.cam.elevation = -18.0
                                    viewer.cam.azimuth = 135.0
                                    _strack["on"] = True; _strack["la"] = None
                                    _strack["who"] = "guest"
                                    print("[mjlab_sim] 視角: user model 追跡 (平滑)", flush=True)
                                elif _kind == "gback":
                                    # 部長の背後 (ゲームの三人称視点): 部長の向きに追従 (2026-09-27)
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    _strack["on"] = True; _strack["la"] = None
                                    _strack["who"] = "gback"
                                    print("[mjlab_sim] 視角: user model 背後 (ゲーム風)", flush=True)
                                elif _kind == "fixed":
                                    _strack["on"] = False
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
                                    viewer.cam.fixedcamid = _ci
                                    _nm = mujoco.mj_id2name(mj_model, mujoco.mjtObj.mjOBJ_CAMERA, _ci) or f"cam{_ci}"
                                    print(f"[mjlab_sim] 視角: {_nm}", flush=True)
                                else:
                                    _strack["on"] = False
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    print("[mjlab_sim] 視角: 自由 (マウス操作可)", flush=True)
                            except Exception as _e:  # noqa: BLE001
                                print(f"[mjlab_sim] 視角切替失敗 ({_e})", flush=True)
                            continue
                        if code == 80:                        # P = ロボット一人称の小窓 開閉
                            try:
                                import subprocess as _sp  # noqa: PLC0415
                                _pv = getattr(_grab_keys_thread, "_pov", None)
                                if _pv is not None and _pv.poll() is None:
                                    _pv.terminate()
                                    _grab_keys_thread._pov = None
                                    print("[mjlab_sim] POV 小窓を閉じました", flush=True)
                                else:
                                    _grab_keys_thread._pov = _sp.Popen(
                                        [sys.executable, str(REPO / "src/mjlab_ctrl/pov_view.py")])
                                    print("[mjlab_sim] POV 小窓を開きました (P で閉じる)", flush=True)
                            except Exception as _e:  # noqa: BLE001
                                print(f"[mjlab_sim] POV 小窓失敗 ({_e})", flush=True)
                            continue
                        if code == 77:                # M = API status 窓 開閉 (2026-08-19)
                            try:
                                import subprocess as _sp  # noqa: PLC0415
                                _sv = getattr(_grab_keys_thread, "_status", None)
                                if _sv is not None and _sv.poll() is None:
                                    _sv.terminate()
                                    _grab_keys_thread._status = None
                                    print("[mjlab_sim] API status 窓を閉じました", flush=True)
                                else:
                                    _grab_keys_thread._status = _sp.Popen(
                                        [sys.executable, str(REPO / "src/mjlab_ctrl/status_view.py")])
                                    print("[mjlab_sim] API status 窓を開きました (M で閉じる)", flush=True)
                            except Exception as _e:  # noqa: BLE001
                                print(f"[mjlab_sim] API status 窓失敗 ({_e})", flush=True)
                            continue
                        if code == 48:                        # 0 = 自由視角 ⇔ 追跡 切替
                            try:
                                if _strack["on"]:
                                    _strack["on"] = False
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    print("[mjlab_sim] 視角: 自由 (マウスで操作)", flush=True)
                                else:
                                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                                    viewer.cam.distance = 3.5
                                    viewer.cam.elevation = -15.0
                                    viewer.cam.azimuth = 135.0
                                    _strack["on"] = True; _strack["la"] = None
                                    _strack["who"] = "robot"
                                    print("[mjlab_sim] 視角: 追跡 (既定, 平滑)", flush=True)
                            except Exception:  # noqa: BLE001
                                pass
                            continue
                        if 49 <= code <= 54:                  # 1-4 = 所作 (5,6 は握るだけ:
                            if _gd is not None and code <= 52:  # 内蔵の group 切替を防ぐ)
                                _gd.set_mode(code - 49)
                            continue
                        if _uc is None:
                            continue
                        if code in (87, 83):
                            _uc.move_user({87: 265, 83: 264}[code])
                        elif code == 65:
                            _fine_turn(_uc, +1.0)
                        elif code == 68:
                            _fine_turn(_uc, -1.0)
                        elif code == 81:
                            _uc.turn_user_head(_uc.HEAD_STEP)
                        elif code == 69:
                            _uc.turn_user_head(-_uc.HEAD_STEP)
                        elif code == 32:
                            _uc.toggle_user_facing()
                except Exception as exc:  # noqa: BLE001
                    print(f"[mjlab_sim] キー捕獲失敗 ({exc}) — 従来の回調で継続")
                    try:
                        _d.close()          # 旧接続のグラブを確実に解放
                    except Exception:  # noqa: BLE001
                        pass
                    print("[mjlab_sim] キー捕獲を 3 秒後に再確立します", flush=True)
                    time.sleep(3.0)
                    continue
        threading.Thread(target=_grab_keys_thread, daemon=True).start()

        _VIS_ENFORCE = []
        for _i, _row in enumerate(mujoco.mjVISSTRING):
            if _row[2] in ("A", "D", "Q", "E"):
                _VIS_ENFORCE.append((_i, 1 if _row[1] == "1" else 0))
        def _enforce_vis():
            try:
                for _i, _v in _VIS_ENFORCE:
                    viewer.opt.flags[_i] = _v
            except Exception:  # noqa: BLE001
                pass
        try:
            base_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
            if base_id < 0:
                base_id = 1
            # ★ 追跡は mjCAMERA_TRACKING (骨盤に剛結) を使わない: RL 立位の骨盤は
            #   数 mm/4Hz で常に揺れており、カメラごと揺れて「ロボットが抖動して
            #   いる」ように見える (関節実測は ≤0.1°/20ms で静止。2026-08-18)。
            #   自由カメラ + lookat をローパスで骨盤へ追従させる (歩行は追い、
            #   高周波だけ吸収)。_strack が ON の間、sync 直前に適用する。
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.distance = 3.5
            viewer.cam.elevation = -15.0
            viewer.cam.azimuth = 135.0
            viewer.cam.lookat[:] = mj_data.xpos[base_id]
            _strack["on"] = True
            _strack["la"] = None
        except Exception as exc:  # noqa: BLE001
            print(f"[mjlab_sim] 追跡カメラ設定失敗 ({exc}) — 自由カメラのまま")

    # ---- 吊り紐（FixStand 立ち上げ保護） ----
    # 公式の実機手順「吊った状態で電源投入 → zero-torque → FixStand → 接地」を
    # sim で再現するための保護。解放は時間指定 (--drop-band-sec) か
    # 仮想リモコン経由 (mjlab_joystick.py band --off) のどちらでも可。
    band_body = -1
    band_z = float(mj_data.qpos[2])
    band_kp, band_kd = 1500.0, 200.0
    # 吊り紐は自重を支える必要があるので重力分をフィードフォワードする
    # （PD だけだと kp を極端に上げないと沈む）。
    band_ff = float(mj_model.body_mass.sum()) * abs(float(mj_model.opt.gravity[2]))
    if args.drop_band:
        for name in ("torso_link", "pelvis", "base_link"):
            bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, name)
            if bid >= 0:
                band_body = bid
                break
        if band_body >= 0:
            print(f"[mjlab_sim] drop band on body id={band_body} "
                  f"(release at {args.drop_band_sec}s)")
        else:
            print("[mjlab_sim] drop band: 対象 body が見つからず無効")

    # 診断用: 足先 body の z（接地確認）と関節角
    foot_ids = []
    for name in ("left_ankle_roll_link", "right_ankle_roll_link"):
        bid = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, name)
        if bid >= 0:
            foot_ids.append(bid)
    njoint = min(mj_model.nu, max(0, mj_model.nq - 7))
    # 脚 12 関節のトルク上限（ctrlrange）。飽和判定に使う。
    leg_lim = [max(1e-6, float(abs(mj_model.actuator_ctrlrange[i][1])))
               for i in range(min(12, mj_model.nu))]

    tele_period = 1.0 / max(1.0, args.telemetry_hz)
    next_tele = 0.0
    next_view = 0.0
    t_wall0 = time.perf_counter()
    step_i = 0
    pause_total = 0.0          # 一時停止していた実時間の合計
    pause_start = 0.0
    was_paused = False
    next_tele_wall = 0.0
    # 実時間ペーシングの基準: wall_ref + mj_data.time が目標の壁時計
    wall_ref = t_wall0

    def resync() -> None:
        nonlocal wall_ref
        wall_ref = time.perf_counter() - mj_data.time

    def emit_telemetry(force: bool = False) -> None:
        """GT テレメトリ（UDP JSON / 任意で ZMQ b'gt'）を 1 件送る。"""
        nonlocal next_tele
        if tele_sock is None:
            return
        if next_tele > mj_data.time + tele_period * 2:   # 時刻後退の自己修復 (保険)
            next_tele = mj_data.time
        if not force and mj_data.time < next_tele:
            return
        next_tele = mj_data.time + tele_period
        qpos = mj_data.qpos
        qvel = mj_data.qvel
        roll, pitch, yaw = quat_to_rpy(qpos[3], qpos[4], qpos[5], qpos[6])
        msg = {
            "t": float(mj_data.time),
            "wall": time.perf_counter() - t_wall0,
            "pos": [float(qpos[0]), float(qpos[1]), float(qpos[2])],
            "quat": [float(qpos[3]), float(qpos[4]), float(qpos[5]), float(qpos[6])],
            "rpy": [roll, pitch, yaw],
            "vel": [float(qvel[0]), float(qvel[1]), float(qvel[2])],
            "joy": joy.state.describe(),
            "paused": bool(joy.state.paused),
            "band": band_body >= 0,
            "cmd_seen": bool(bridge.cmd_seen),
            "reset_seq": session.reset_seq,
            "session": session.snapshot(),
            "feet_z": [float(mj_data.xpos[b][2]) for b in foot_ids],
            "qj": [float(v) for v in qpos[7:7 + njoint]],
            # 脚 12 関節の実トルクと ctrlrange 使用率（飽和しているかの判定用）
            "tau_leg": [float(v) for v in mj_data.ctrl[:12]],
            "tau_leg_use": [float(abs(mj_data.ctrl[i]) / lim) for i, lim in enumerate(leg_lim)],
        }
        # ★ 指令をくれたクライアントへ返す (別 PC の参加者に届かせるため)。
        #   まだ誰も指令していなければ既定の宛先へ。tele_hello をくれた客には
        #   その送信元 (IP, port) へも返す (Windows/WSL は固定 5571 宛が
        #   防火墙/NAT に落ちるため。joystick_link.TelemetryReader が送る)。
        _peer = getattr(joy, "peer", None)
        _dsts = {(_peer[0], tele_addr[1]) if _peer else tele_addr}
        _now = time.time()
        _dsts |= {ep for ep, t in getattr(joy, "tele_peers", {}).items()
                  if _now - t < 600.0}
        _payload = json.dumps(msg).encode()
        for _dst in _dsts:
            try:
                tele_sock.sendto(_payload, _dst)
            except OSError:
                pass
        if gt_pub is not None:
            # 既存 nav / 精度計測 / ツアー録画 (src/move, src/tour/tencho_diag_log.py,
            # gear-sonic の base_sim.py) と同一の線上フォーマットで出す:
            #   b"gt" + struct("<7f", x, y, z, qw, qx, qy, qz)
            #   b"xq" + float32[ qpos[50] | 左右足 world xyz(6) | 左右接地(2) ]
            # ここを独自形式にすると既存の購読側が読めないので必ず合わせること。
            try:
                gt_pub.send(b"gt" + struct.pack(
                    "<7f", float(qpos[0]), float(qpos[1]), float(qpos[2]),
                    float(qpos[3]), float(qpos[4]), float(qpos[5]), float(qpos[6])))
                gt_pub.send(b"xq" + build_xq(mj_model, mj_data, foot_ids))
                # b"gq": 部長 (articulated guest) の全状態 [base7 | 関節10]。
                # ego_camera はこれで腕/脚/首も含めて描画する (2026-08-19。
                # 従来は pose(x,y,yaw) のみで手足が動かない絵だった)。
                # ★ 送り先は **guest_pub (専用ポート)**。GT (5560) へ出すと
                #   参加者が自機位置の購読ついでに部長の真位置を読めてしまう。
                if guest_pub is not None and _gd is not None and _gd.ok:
                    _gq = [float(v) for v in mj_data.qpos[_gd.gb:_gd.gb + 7]]
                    for _k in ("neck", "neck_yaw", "hip_l", "knee_l", "hip_r",
                               "knee_r", "sho_l", "sho_r", "elb_l", "elb_r"):
                        _adr = _gd.jid.get(_k)
                        _gq.append(float(mj_data.qpos[_adr]) if _adr is not None else 0.0)
                    guest_pub.send(b"gq" + struct.pack(f"<{len(_gq)}f", *_gq))
            except Exception:  # noqa: BLE001
                pass

    # ---- 起立前の自壊を防ぐための物理一時停止 ----
    # 公式 g1_ctrl は接続・ONNX ロードに数秒かかる。その間 Passive(減衰のみ)で
    # 物理を回すとロボットは崩れてしまうため、既定では lowcmd を受け取っても
    # 「resume が来るまで」物理を止め、直立姿勢を保ったまま待つ。
    # startup シーケンス（joystick_link.MjlabJoystick.startup）が
    #   FixStand 送信 → resume
    # の順に叩くので、FixStand の 2 秒補間がそのまま実際の起立動作になる。
    joy.state.paused = bool(args.start_paused)

    def sim_status() -> dict:
        return {
            "t": float(mj_data.time),
            "paused": bool(joy.state.paused),
            "cmd_seen": bool(bridge.cmd_seen),
            "cmd_count": int(bridge.cmd_count),
            "band": band_body >= 0,
            "base_z": float(mj_data.qpos[2]),
            "session": session.snapshot(),
        }

    joy.status_provider = sim_status

    # 初期状態のスナップショット（reset 用）
    init_qpos = mj_data.qpos.copy()
    init_mocap_pos = mj_data.mocap_pos.copy()     # 部長 (mocap) の初期位置も控える
    init_mocap_quat = mj_data.mocap_quat.copy()

    def handle_sim_cmd(cmd: str, msg: dict):
        """sim 固有コマンド。reset = 初期姿勢に戻して一時停止 / rehome = 位置だけ初期化。"""
        nonlocal was_paused
        if cmd == "rehome":
            # ★ 起立直後の整定で 5-20cm 流れた分を初期位置へ戻す (2026-08-19)。
            #   ポリシーの観測は全て機体系 (IMU/関節) で world 位置・yaw を含まない
            #   ため、平行移動+yaw 回転のテレポートは制御に一切影響しない。
            import math as _math  # noqa: PLC0415
            w0, x0, y0, z0 = (float(v) for v in mj_data.qpos[3:7])
            yaw = _math.atan2(2 * (w0 * z0 + x0 * y0), 1 - 2 * (y0 * y0 + z0 * z0))
            c, sn = _math.cos(-yaw / 2), _math.sin(-yaw / 2)   # yaw 成分だけ打ち消す
            w1 = c * w0 - sn * z0
            x1 = c * x0 - sn * y0
            y1 = c * y0 + sn * x0
            z1 = c * z0 + sn * w0
            mj_data.qpos[0] = float(init_qpos[0])
            mj_data.qpos[1] = float(init_qpos[1])
            mj_data.qpos[3:7] = [w1, x1, y1, z1]
            mj_data.qvel[0:2] = 0.0
            mj_data.qvel[5] = 0.0
            mujoco.mj_forward(mj_model, mj_data)
            print(f"[mjlab_sim] rehome: 基座を初期位置へ (roll/pitch と関節は不変)")
            return {"ok": True, "rehome": True}
        if cmd == "session_drained":
            # 時間切れ後にロボットが話し終えた (橋 / api.py / 参賽者プログラムが知らせる)
            session.drained()
            return {"ok": True}
        if cmd == "speaker_open":
            _spk_open["n"] += 1; _spk_open["seen"] = True
            return {"ok": True}
        if cmd == "speaker_close":
            _spk_open["n"] = max(0, _spk_open["n"] - 1)
            if _spk_open["n"] == 0:
                session.drained()
            return {"ok": True}
        if cmd == "system_reset":
            # 「システムリセット」(橋: 対話者の音声 / status 窓)。Backspace と同じ経路で
            # 主ループに実行させ、テレメトリの reset_seq で橋へ確定を返す
            _lk = _reset_locked()
            _pending_reset["do"] = True
            if _lk > 0:
                return {"ok": False, "queued": False, "locked": True, "locked_s": round(_lk, 1),
                        "error": "reset locked (前のリセットを参賽側が受け取るまで)"}
            return {"ok": True, "queued": True}
        if cmd != "reset":
            return None
        mj_data.qpos[:] = init_qpos
        mj_data.qvel[:] = 0.0
        mj_data.qacc[:] = 0.0
        mj_data.ctrl[:] = 0.0
        mj_data.xfrc_applied[:] = 0.0
        bridge._last_cmd = None
        # ★ 部長 (user model) も初期位置へ戻す (2026-08-21 利用者要望:
        #   Backspace のリセットは robot だけでなく全員を初期配置に)。
        try:
            import math as _math2  # noqa: PLC0415
            mj_data.mocap_pos[:] = init_mocap_pos
            mj_data.mocap_quat[:] = init_mocap_quat
            if _uc0 is not None and getattr(_uc0, "_user_mid", -1) >= 0:
                _pu = mj_data.mocap_pos[_uc0._user_mid]
                _uc0._user_yaw_rad = _math2.atan2(-float(_pu[1]), -float(_pu[0]))
                _uc0._apply_user_pose()
            if _gd is not None:
                _gd._goto = None
                _gd._look = None
                _gd._gest = None
                _gd.step(0.0)
        except Exception as _e:  # noqa: BLE001
            print(f"[mjlab_sim] ⚠ 部長のリセットに失敗: {_e}", flush=True)
        mujoco.mj_forward(mj_model, mj_data)
        joy.state.stop()
        joy.state.paused = True
        was_paused = False   # 次のループで pause 計測を張り直させる
        print(f"[mjlab_sim] reset: 初期姿勢へ復帰し一時停止 (t={mj_data.time:.2f}s)")
        return {"ok": True, "reset": True, "paused": True,
                "base_z": float(mj_data.qpos[2])}

    joy.command_hook = handle_sim_cmd

    if joy.state.paused:
        print("[mjlab_sim] 物理は一時停止で待機中 "
              "(resume または python src/mjlab_ctrl/mjlab_joystick.py startup)")
    print("[mjlab_sim] running. 停止は Ctrl-C")

    _last_sim_t = 0.0
    try:
        while True:
            sim_t = mj_data.time
            # ★ 時刻の後退 (mujoco 内蔵 Backspace リセット等で mj_resetData が
            #   走ると time=0 になる) を検出したら、sim 時刻基準の全ゲートを
            #   巻き戻す (2026-08-19)。これを怠ると next_tele/next_guest/next_view
            #   が古い大時刻のまま残り、**時刻が追いつくまで数百秒間** テレメトリ
            #   沈黙・部長凍結 (attach 原点で robot と重なる)・描画停止になる (実測)。
            if sim_t < _last_sim_t - 1e-6:
                next_tele = sim_t
                next_view = sim_t
                next_guest = sim_t
                last_guest_t = sim_t
                resync()
                print(f"[mjlab_sim] 時刻後退を検出 ({_last_sim_t:.1f}→{sim_t:.1f}s) — "
                      "ゲートを再同期", flush=True)
            _last_sim_t = sim_t
            if args.seconds > 0 and sim_t >= args.seconds:
                break
            if viewer is not None and not viewer.is_running():
                break

            joy.poll()

            # grab スレッドからの安全なリセット要求 (Backspace) を主ループで実行
            _do_reset = bool(_pending_reset.pop("do", None))
            if _do_reset and (_lk := _reset_locked()) > 0:
                # ロック中: 無視して知らせるだけ (位置も戻さない = 進行中の仕切り直しを壊さない)
                _do_reset = False
                _reset_notice.update(until=time.time() + 2.5,
                                     text="RESET ignored (locked)" if _lk > 60 else f"RESET ignored ({_lk:.0f}s)")
                print(f"[mjlab_sim] RESET 無視: {'受理→アナウンス中' if _lk > 60 else f'active 直後 {_lk:.1f}s'} "
                      f"(参賽側が前のリセットを確実に受け取るまでロック)", flush=True)
            if _do_reset:
                handle_sim_cmd("reset", {})
                joy.state.paused = False       # 温かい ctrl がそのまま立て直す
                _pending_reset["rehome_at"] = mj_data.time + 2.0
                print("[mjlab_sim] システムリセット: 初期位置へリセット (2 秒後に再整列)", flush=True)
                _spk_open["n"] = 0        # 閉じずに死んだ参賽者プログラムの分を引きずらない
                # ★ 受理はここ (押下の瞬間): reset_seq が進み参賽者プログラムは進行中の対話を即打ち切る。
                #   計時・記録・対話開始 (active) は再整列 + アナウンス終了後 (DialogueSession 側)。
                session.reset("sim")
            # リセット 2 秒後: 整定で流れた分を初期位置へ吸収 (起動時の rehome と同じ)
            _rh = _pending_reset.get("rehome_at")
            if _rh is not None and mj_data.time >= _rh:
                _pending_reset.pop("rehome_at", None)
                handle_sim_cmd("rehome", {})

            # ---- 一時停止中: lowstate/テレメトリは流し続け、物理だけ止める ----
            if joy.state.paused:
                now = time.perf_counter()
                if not was_paused:
                    was_paused = True
                    pause_start = now
                if args.pause_timeout > 0 and (now - pause_start) > args.pause_timeout:
                    print(f"[mjlab_sim] pause-timeout {args.pause_timeout}s "
                          "→ 物理を自動再開します")
                    joy.state.paused = False
                    continue
                # lowstate は止めない: 止めると g1_ctrl が timeout で Passive に落ちる
                bridge.PublishLowState()
                if now >= next_tele_wall:
                    next_tele_wall = now + tele_period
                    emit_telemetry(force=True)
                    # 物理一時停止中でも部長は操作できる(参加者が起立前に配置を
                    # 決められるように)。ビューアの有無に依存させない。
                    if _cam is not None:
                        _cam.maybe_publish(mj_data.time)
                    if _uc0 is not None:
                        _uc0._user_tick(tele_period)     # 手柄 (停止中は壁時計の tele 周期で)
                    if _gd is not None:
                        _gd.step(tele_period, robot_xy=mj_data.qpos[0:2])
                    # ★ 物理停止中は mj_step が走らないため、qpos を書いても
                    #   正運動学 (xpos) が更新されず、ビューアは**起動時の絵のまま**
                    #   になる (ビューアは xpos を描く)。手動操作/API 移動を
                    #   画面に反映するにはここで forward が必須。
                    mujoco.mj_forward(mj_model, mj_data)
                    if viewer is not None:
                        _enforce_vis()
                        _apply_strack()
                        _session_overlay()
                        viewer.sync()
                        if os.environ.get("MJLAB_KEY_DEBUG", "0") == "1":
                            _dbg = globals().setdefault("_vdbg", {"t": 0.0})
                            if now - _dbg["t"] > 5.0:
                                _dbg["t"] = now
                                try:
                                    _sim_obj = viewer._get_sim()
                                except Exception as _e:  # noqa: BLE001
                                    _sim_obj = f"ERR:{_e}"
                                print(f"[viewer-dbg] sim={'DEAD' if _sim_obj is None else 'alive'} "
                                      f"running={viewer.is_running()} guest_y={mj_data.qpos[int(_gd.gb)+1] if _gd else '?':.2f}",
                                      flush=True)
                time.sleep(1.0 / max(1.0, min(args.lowstate_hz, 500.0)))
                continue

            # 一時停止から復帰した瞬間に実時間の基準を張り直す。
            # これを忘れると「止まっていた分を取り戻そう」として sim が
            # 十数倍速で走り、壁時計で動く公式コントローラの 2 秒補間が
            # 一瞬で終わってロボットが跳ね飛ぶ。
            if was_paused:
                was_paused = False
                pause_total += time.perf_counter() - pause_start
                resync()
                print(f"[mjlab_sim] 物理再開 (t={mj_data.time:.2f}s)")

            if band_body >= 0:
                timed_out = args.drop_band_sec > 0 and sim_t >= args.drop_band_sec
                if timed_out or not joy.state.band_enabled:
                    mj_data.xfrc_applied[band_body, :] = 0.0
                    band_body = -1
                    why = "timeout" if timed_out else "command"
                    print(f"[mjlab_sim] drop band released at t={sim_t:.2f}s ({why})")
                else:
                    # 骨盤を初期高さに保つバネダンパ（xy・姿勢は拘束しない）
                    z = mj_data.qpos[2]
                    vz = mj_data.qvel[2]
                    mj_data.xfrc_applied[band_body, 2] = (
                        band_ff + band_kp * (band_z - z) - band_kd * vz
                    )

            bridge.apply_cmd()
            mujoco.mj_step(mj_model, mj_data)
            step_i += 1

            if step_i % lowstate_every == 0:
                bridge.PublishLowState()
            if highstate_every and step_i % highstate_every == 0:
                bridge.PublishHighState()

            emit_telemetry()

            # ★ 部長の更新は **描画とは独立** に回す。以前はビューアの sync 直前でしか
            #   呼んでいなかったので、ヘッドレス起動だと API の move_to/look_at を
            #   受け取っても一切動かなかった(実測: 位置が初期値から変わらない)。
            if _cam is not None:
                _cam.maybe_publish(mj_data.time)
            if _gd is not None and mj_data.time >= next_guest:
                if _uc0 is not None:
                    _uc0._user_tick(mj_data.time - last_guest_t)   # 手柄の積分 (sim 時間刻み)
                _gd.step(mj_data.time - last_guest_t, robot_xy=mj_data.qpos[0:2])
                last_guest_t = mj_data.time
                next_guest = mj_data.time + 0.02

            if viewer is not None and mj_data.time >= next_view:
                next_view = mj_data.time + 0.02
                _enforce_vis()
                _apply_strack()
                _session_overlay()
                viewer.sync()

            if args.realtime:
                lag = (wall_ref + mj_data.time) - time.perf_counter()
                if lag > 0:
                    time.sleep(lag)
                elif lag < -0.25:
                    # 一時的な遅れを一気に取り戻すと制御と時間軸がずれるので、
                    # 遅れを認めて基準を張り直す（取り戻し暴走の防止）。
                    resync()
    except KeyboardInterrupt:
        print("\n[mjlab_sim] Ctrl-C")
    finally:
        joy.close()
        if tele_sock is not None:
            tele_sock.close()
        if viewer is not None:
            viewer.close()

    if was_paused:
        pause_total += time.perf_counter() - pause_start
    wall = time.perf_counter() - t_wall0
    run = max(1e-9, wall - pause_total)
    print(f"[mjlab_sim] done: sim={mj_data.time:.2f}s wall={wall:.2f}s "
          f"(pause {pause_total:.2f}s) → 実時間倍率 x{mj_data.time / run:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
