#!/usr/bin/env python3
"""status_view.py — **API で取れる情報のライブ表示窓** (俯瞰マップ + 数値)。

テスト中に「今 API は何を見ているのか」を 1 窓で確認する:

    .venv/bin/python src/mjlab_ctrl/status_view.py

  左: 店の俯瞰マップ (什器 / 1m 格子=waypoint 円 / robot の実位置と向き・軌跡)
  右: 数値パネル (robot x,y,yaw,z / 速度指令 vx,vy,wz / API 実行状態 / 一人称カメラ)

**表示専用の観測窓** — 指令の入力はここからは行わない (入力側は Robot API /
test_basic.sh / 対話デモ)。データ源は参加者 API と同じ線路のみ:
  robot 位置  : ZMQ 5560 b"gt"   (api.Robot.position と同じ)
  速度指令    : UDP 5570 ping    (goto が内部で送っている仮想リモコン値の実況)
  実行状態    : UDP 5573         (api.goto / play_motion の開始・終了通知)
  一人称camera: ZMQ 5555         (robot が部長を感知する唯一の手段)

**user model (部長) の位置は表示しない**: robot からは部長の位置は見えない設計
(一人称カメラで感知する) なので、この窓にも出さない — 参加者に「部長の位置が
API で取れる」と誤解させないため。俯瞰で部長も見たい時は MuJoCo ビューアで見る。

閉じる: この窓で q / Esc (sim には影響しない)。
"""
from __future__ import annotations

import json
import math
import os
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.join(_HERE, "..", "user_avatar"))

# ---- 店のレイアウト (回避と同じ矩形表を共有) ----
try:
    import user_avatar as _ua
    RECTS = list(_ua._RECTS)
except Exception:  # noqa: BLE001
    RECTS = []


def _grid_circles() -> list[tuple[float, float]]:
    """床の青い円 (= 移動できる waypoint) の座標を store_layout.xml から読む。"""
    import re
    path = os.path.join(_HERE, "assets", "store_layout.xml")
    out = []
    try:
        for m in re.finditer(r'name="grid_[^"]*"[^>]*pos="\s*([-\d.]+)\s+([-\d.]+)', open(path).read()):
            out.append((float(m.group(1)), float(m.group(2))))
    except OSError:
        pass
    return out


GRID = _grid_circles()

# ---- 描画パラメータ ----
W, H = 900, 470                       # マップ部のピクセル (横長の間取りに合わせ landscape)
MARGIN_L = 38                         # 左端の y 軸目盛り帯 (マップの外)
PANEL_W = 470
HINT_H = 30                           # 最下段の操作ヒント帯 (マップの外)
LOG_H = 150                           # 右下の操作ログ枠 (実機)
BTN_H = 44                            # 実機のボタン帯 (E-STOP / preset 動作)
PRESETS = ["bow_slight", "deep_nod", "clap", "double_thumbs_up", "bow_deep"]
EGO_Y = 34 + 14 * 26                  # 一人称サムネの上端 y (パネル文字の下)
EGO_PX = 300                          # 一人称サムネの一辺
X0, X1 = -0.75, 9.75                  # world 範囲 (部屋 x∈[-0.5,9.5])
Y0, Y1 = -2.35, 3.15                  # world 範囲 (部屋 y∈[-2,3])


def to_px(x: float, y: float) -> tuple[int, int]:
    """world → 画素 (上=店の奥/+y, 右=+x)。マップは左の目盛り帯ぶん右へずれる。"""
    px = MARGIN_L + int((x - X0) / (X1 - X0) * W)
    py = int(H - (y - Y0) / (Y1 - Y0) * H)
    return px, py


class Feeds:
    """受信スレッド (gt / joystick / ego / events)。最新値だけ保持。"""

    def __init__(self) -> None:
        self.robot = None           # (x, y, yaw_deg, z, 受信時刻)
        self.joy = None             # dict (vx, vy, wz, paused, cmd_seen)
        self.ego = None             # 一人称カメラの最新フレーム (BGR)
        self.move = None            # {"state","target","reached","t"} 最後の移動イベント
        self.motion = None          # {"state","motion","duration","t"} 最後の動作イベント
        self.trail: list[tuple[float, float]] = []
        for fn in (self._gt, self._joy, self._ego, self._events):
            threading.Thread(target=fn, daemon=True).start()
        self.real = False
        self.wps = None            # 実機の航点 {name: {"x","y"}} (橋から取得)
        self.buttons = []          # 直近フレームのボタン矩形 [(x0,y0,x1,y1,act,arg)]
        self.last_act = ""         # 最後にクリックで送った指令 (ヒント帯に出す)
        self._cmd_sock = None
        self.motions = None        # 実機で再生できる動作名 (橋の "motions" から)
        from collections import deque as _dq
        self.log = _dq(maxlen=300)   # 操作履歴 (右下のログ枠に表示)
        self.log_scroll = 0          # 0=最新に追従。ホイールで遡る
        self.log_box = None          # ログ枠の画面矩形 (ホイール判定用)
        self.rec = _Recorder(log=self.add_log)  # REC ボタンの録画屋 (操作系とは完全分離)
        self.rec_ext = False       # 外接(前置)カメラも並列録画するか (REC 横の □ ext)
        self.rec_auto_dir = None   # セッション連動の自動録画中ならその保存先
        self.rec_manual_stop_dir = None   # その保存先で手動 STOP した (同じ回では再開しない)
        self.mic_buf = None        # 会場マイクの直近 2 秒 (int16)
        self.mic_t = 0.0           # 最終受信時刻
        self.rob_buf = None        # robot の声 (橋 5597 b"spk") の直近 2 秒
        self.rob_t = 0.0
        self.vol_edit = None       # 音量の手入力中文字列 (None=非編集)
        self.reanchor_arm = 0.0    # RE-ANCHOR の二段確認 (期限 epoch)
        self._reanchor_seen = ""
        self.session = None        # 橋の対話セッション {"state","reset_seq","remaining_s"}
        threading.Thread(target=self._mic, daemon=True).start()
        threading.Thread(target=self._spk, daemon=True).start()
        self.sel_motion = None     # 下拉で選んだ動作
        self.dd_open = False       # 下拉パネル表示中か
        self.dd_page = 0
        self.dd_items = []         # 下拉パネルの当たり判定 [(x0,y0,x1,y1,kind,arg)]
        self.pick_table = False    # 次に踏んだ航点を机の位置にする (TABLE ボタン)
        self.locked = True         # ★安全ロック 既定ON: 移動不可 (地図灰色)。UNLOCK まで goto/turn を送らない
        threading.Thread(target=self._wps_poll, daemon=True).start()

    def add_log(self, txt: str) -> None:
        print(f"[status] {txt}", flush=True)
        self.log.append(time.strftime("%H:%M:%S ") + str(txt))
        if self.log_scroll:
            self.log_scroll += 1     # 遡り中は位置を保つ (新着で流されない)

    def ui_event(self, **kv) -> None:
        """操作 (クリック/キー) を橋へ通知するだけ (応答を待たない)。橋がセッション記録に残す。"""
        import socket as _sk
        try:
            if getattr(self, "_evt_sock", None) is None:
                self._evt_sock = _sk.socket(_sk.AF_INET, _sk.SOCK_DGRAM)
                self._evt_sock.setblocking(False)
            self._evt_sock.sendto(json.dumps({"cmd": "ui_event", **kv}).encode(), ("127.0.0.1", 5570))
        except Exception:  # noqa: BLE001
            pass

    def send_cmd(self, d: dict) -> None:
        """クリック操作を橋へ送る (実機のみ。応答はログだけ)。"""
        import socket as _sk
        try:
            if self._cmd_sock is None:
                self._cmd_sock = _sk.socket(_sk.AF_INET, _sk.SOCK_DGRAM)
                self._cmd_sock.settimeout(1.0)
            self._cmd_sock.sendto(json.dumps(d).encode(), ("127.0.0.1", 5570))
            try:
                rep = json.loads(self._cmd_sock.recvfrom(65535)[0].decode())
                print(f"[status] {d.get('cmd')} → {rep}", flush=True)
            except Exception:  # noqa: BLE001
                pass
        except OSError:
            pass

    def _ego(self) -> None:
        """robot 一人称 (ZMQ 5555, api.UserModel.camera と同じ線路)。"""
        try:
            import base64
            import msgpack
            import zmq
            ctx = zmq.Context.instance()
            sub = ctx.socket(zmq.SUB)
            sub.setsockopt(zmq.SUBSCRIBE, b"")
            sub.setsockopt(zmq.RCVTIMEO, 1000)
            sub.setsockopt(zmq.CONFLATE, 1)
            sub.connect("tcp://127.0.0.1:5555")
        except Exception:  # noqa: BLE001
            return
        while True:
            try:
                m = msgpack.unpackb(sub.recv(), raw=False)
                v = m.get("images", {}).get("ego_view")
                if v:
                    img = cv2.imdecode(np.frombuffer(base64.b64decode(v), np.uint8),
                                       cv2.IMREAD_COLOR)
                    if img is not None:
                        self.ego = img
            except Exception:  # noqa: BLE001
                time.sleep(0.2)

    def _events(self) -> None:
        """API の実行状態 (api.py の _notify, UDP 5573)。"""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.bind(("127.0.0.1", 5573))
        except OSError:
            print("[status] 5573 使用中 — 実行状態は非表示", flush=True)
            return
        s.settimeout(1.0)
        while True:
            try:
                ev = json.loads(s.recv(4096).decode())
            except (socket.timeout, ValueError):
                continue
            if ev.get("kind") == "move":
                self.move = ev
            elif ev.get("kind") == "motion":
                self.motion = ev

    def _gt(self) -> None:
        import zmq
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"gt")
        sub.setsockopt(zmq.RCVTIMEO, 500)
        sub.connect("tcp://127.0.0.1:5560")
        while True:
            try:
                raw = sub.recv()
            except zmq.Again:
                continue
            while True:                          # ドレンして最新のみ
                try:
                    raw = sub.recv(flags=zmq.NOBLOCK)
                except zmq.Again:
                    break
            if len(raw) != 30:
                continue
            x, y, z, w, qx, qy, qz = struct.unpack("<7f", raw[2:])
            yaw = math.degrees(math.atan2(2 * (w * qz + qx * qy),
                                          1 - 2 * (qy * qy + qz * qz)))
            self.robot = (x, y, yaw, z, time.time())
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.05:
                self.trail.append((x, y))
                if len(self.trail) > 600:
                    self.trail.pop(0)
            time.sleep(0.05)

    def _joy(self) -> None:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.6)
        while True:
            try:
                s.sendto(json.dumps({"cmd": "ping"}).encode(), ("127.0.0.1", 5570))
                rep = json.loads(s.recv(8192).decode())
                st = rep.get("state", {})
                st["paused"] = (rep.get("sim") or {}).get("paused")
                st["cmd_seen"] = (rep.get("sim") or {}).get("cmd_seen")
                self.joy = st
                # 橋は返信の直下、sim 直結は "sim" の中に載せる
                self.session = rep.get("session") or (rep.get("sim") or {}).get("session")
                self.real = bool(rep.get("real") or st.get("real"))
                ra = st.get("reanchor") or ""
                if ra and ra != self._reanchor_seen:
                    self._reanchor_seen = ra
                    self.add_log(f"RE-ANCHOR {ra}")
            except Exception:  # noqa: BLE001
                self.joy = None
            time.sleep(0.5)

    def _mic(self) -> None:
        """会場マイク (橋 5595) を購読して波形表示用の直近 2 秒を保持。"""
        try:
            import numpy as _np
            import zmq  # noqa: PLC0415
        except ImportError:
            return
        sub = zmq.Context.instance().socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"mic")
        sub.setsockopt(zmq.RCVTIMEO, 2000)
        sub.connect("tcp://127.0.0.1:5595")
        buf = _np.zeros(0, _np.int16)
        while True:
            try:
                _, d = sub.recv_multipart()
            except Exception:  # noqa: BLE001
                continue
            buf = _np.concatenate([buf, _np.frombuffer(d, dtype=_np.int16)])[-32000:]
            self.mic_buf = buf
            self.mic_t = time.time()

    def _spk(self) -> None:
        """robot の声 (橋 5597 b"spk", 16k mono) を購読して波形表示用に保持。"""
        try:
            import numpy as _np
            import zmq  # noqa: PLC0415
        except ImportError:
            return
        sub = zmq.Context.instance().socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"spk")
        sub.setsockopt(zmq.RCVTIMEO, 2000)
        sub.connect("tcp://127.0.0.1:5597")
        buf = _np.zeros(0, _np.int16)
        while True:
            try:
                _, d = sub.recv_multipart()
            except Exception:  # noqa: BLE001
                continue
            buf = _np.concatenate([buf, _np.frombuffer(d, dtype=_np.int16)])[-32000:]
            self.rob_buf = buf
            self.rob_t = time.time()

    def _wps_poll(self) -> None:
        """実機のとき、橋から航点一覧を取る (sim では応答が無いだけ)。"""
        import socket as _sk
        s = _sk.socket(_sk.AF_INET, _sk.SOCK_DGRAM)
        s.settimeout(1.5)
        while True:
            if self.real and self.wps is None:
                try:
                    s.sendto(json.dumps({"cmd": "wps"}).encode(), ("127.0.0.1", 5570))
                    rep = json.loads(s.recvfrom(65535)[0].decode())
                    if rep.get("ok") and rep.get("wps"):
                        self.wps = rep["wps"]
                        print(f"[status] 実機の航点 {len(self.wps)} 個を取得", flush=True)
                except Exception:  # noqa: BLE001
                    pass
            if self.real and self.motions is None:
                try:
                    s.sendto(json.dumps({"cmd": "motions"}).encode(), ("127.0.0.1", 5570))
                    rep = json.loads(s.recvfrom(65535)[0].decode())
                    if rep.get("ok") and rep.get("motions"):
                        self.motions = rep["motions"]
                        print(f"[status] 動作庫 {len(self.motions)} 個を取得", flush=True)
                except Exception:  # noqa: BLE001
                    pass
            time.sleep(3.0)


def draw_arrow(img, x, y, yaw_deg, color, label, r=14) -> None:
    px, py = to_px(x, y)
    a = math.radians(yaw_deg)
    tip = (int(px + r * 1.6 * math.cos(a)), int(py - r * 1.6 * math.sin(a)))
    cv2.circle(img, (px, py), r, color, 2, cv2.LINE_AA)
    cv2.arrowedLine(img, (px, py), tip, color, 2, cv2.LINE_AA, tipLength=0.5)
    cv2.putText(img, label, (px + r + 3, py - r - 3),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)


def render(feeds) -> "np.ndarray":
    """1 フレーム描画して返す (表示はしない)。オフスクリーン検証にも使う。"""
    # 画布高 = 地図と数値パネルの高い方 (横長間取りだと地図が低く、一人称
    # サムネ (EGO_Y 起点) がはみ出して消えていた — 2026-08-21)
    canvas_h = max(H, EGO_Y + EGO_PX + 10) + HINT_H
    if getattr(feeds, "real", False):
        canvas_h += BTN_H + LOG_H              # 実機: ボタン帯 + 右下の操作ログ枠
    else:
        canvas_h += BTN_H                      # ローカル sim: RESET ボタンだけの帯
    img = np.full((canvas_h, MARGIN_L + W + PANEL_W, 3), 28, np.uint8)
    # ---- マップ ----
    # 境界線 (実会場に物理壁は無い。y=-2 は観客側の開放境界で waypoint が線上にある)
    if getattr(feeds, "real", False):
        # 実会場: x 0..7 × y -2..2 (sim の什器や部屋枠は実在しないので描かない)
        cv2.rectangle(img, to_px(-0.5, 2.5), to_px(7.5, -2.5), (70, 70, 70), 2)
    else:
        cv2.rectangle(img, to_px(-0.5, 3.0), to_px(9.5, -2.0), (70, 70, 70), 2)
        for x0, x1, y0, y1 in RECTS:            # 什器 (sim のみ)
            cv2.rectangle(img, to_px(x0, y1), to_px(x1, y0), (90, 110, 130), -1)
    _r = max(3, int(0.18 / (X1 - X0) * W))      # 円の半径 (実機分岐より先に定義)
    # 実機: 橋から取った航点を描く + 机 (赤=本体, 枠=通過禁止帯)
    if getattr(feeds, "real", False):
        # 机 (5,0): 進入も通過も禁止 — 赤帯で塗る
        _tb = (feeds.joy or {}).get("table")   # None = 机の概念なし (sim_bridge 等)
        _tx, _ty = (float(_tb[0]), float(_tb[1])) if _tb else (None, None)
        if _tb:
            cv2.rectangle(img, to_px(_tx - 0.9, _ty + 0.9), to_px(_tx + 0.9, _ty - 0.9),
                          (45, 45, 110), 1)      # 進入禁止帯 (隣接 waypoint の縁まで)
            cv2.rectangle(img, to_px(_tx - 0.45, _ty + 0.45), to_px(_tx + 0.45, _ty - 0.45),
                          (50, 50, 160), -1)
            cv2.putText(img, "TABLE", (to_px(_tx - 0.38, 0)[0], to_px(0, _ty)[1] + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 120, 230), 1, cv2.LINE_AA)
        if feeds.wps:
            for _nm, _w in feeds.wps.items():
                if _tb and (round(float(_w["x"])), round(float(_w["y"]))) == (round(_tx), round(_ty)):
                    continue
                _p = to_px(float(_w["x"]), float(_w["y"]))
                cv2.circle(img, _p, _r, (190, 150, 60), 1, cv2.LINE_AA)
                cv2.putText(img, _nm, (_p[0] - 12, _p[1] - _r - 3),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.32, (150, 150, 150), 1, cv2.LINE_AA)
        else:
            cv2.putText(img, "real robot: waypoints not loaded yet (SLAM?)",
                        (40, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (80, 80, 200), 1, cv2.LINE_AA)
    # 床の青い円 = **すべて waypoint** (行ける場所)。名前つきの特別な点は無い。
    for gx, gy in GRID:
        if getattr(feeds, "real", False):
            break                       # 実機は上で実航点を描いた
        cv2.circle(img, to_px(gx, gy), _r, (190, 150, 60), 1, cv2.LINE_AA)
        # 座標ラベル: go x y の行き先が地図で分かるように (2026-08-19)
        lx = max(2, to_px(gx, gy)[0] - 14)
        cv2.putText(img, f"{gx:g},{gy:g}", (lx, to_px(gx, gy)[1] - _r - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, (140, 120, 70), 1, cv2.LINE_AA)
    # 軸の目盛り (下端に x、左端に y)
    for gx in range(0, 10, 2):
        px, _ = to_px(gx, Y0)
        cv2.putText(img, f"x={gx:+d}", (px - 18, H - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 120, 120), 1, cv2.LINE_AA)
    for gy in range(-2, 4, 2):
        _, py = to_px(X0, gy)
        # 専用の左帯に描く (マップ内に描くと什器と重なる)
        cv2.putText(img, f"y={gy:+d}", (3, py + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (150, 150, 150), 1, cv2.LINE_AA)
    for tx, ty in feeds.trail:                  # robot の軌跡
        cv2.circle(img, to_px(tx, ty), 1, (60, 120, 60), -1)

    rb = feeds.robot
    if rb and time.time() - rb[4] < 2.0:
        draw_arrow(img, rb[0], rb[1], rb[2], (80, 220, 80), "robot")
    if getattr(feeds, "locked", False):        # ★ロック中は地図を灰色で覆う
        _ov = img[0:H, 0:MARGIN_L + W].copy()
        cv2.rectangle(_ov, (0, 0), (MARGIN_L + W, H), (60, 60, 60), -1)
        cv2.addWeighted(_ov, 0.55, img[0:H, 0:MARGIN_L + W], 0.45, 0,
                        img[0:H, 0:MARGIN_L + W])
        cv2.putText(img, "LOCKED - click UNLOCK to move", (MARGIN_L + 24, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.68, (80, 80, 240), 2, cv2.LINE_AA)

    # ---- 数値パネル ----
    px0 = MARGIN_L + W + 14

    def put(i, text, color=(220, 220, 220), size=0.52):
        # 幅に収まるまで字号を自動で下げる (文字切れを構造的に防ぐ)
        sc = size
        while sc > 0.34:
            tw = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, sc, 1)[0][0]
            if tw <= PANEL_W - 24:
                break
            sc -= 0.02
        cv2.putText(img, text, (px0, 34 + i * 26),
                    cv2.FONT_HERSHEY_SIMPLEX, sc, color, 1, cv2.LINE_AA)

    # この窓は**表示専用** (robot が知り得る情報だけを映す)。指令の入力は
    # Robot API (api.py) / test_basic.sh / 対話デモから行う。部長 (user model)
    # の位置は robot からは見えない設計なので表示しない — 一人称カメラで感知する。
    if getattr(feeds, "real", False):
        put(0, "input: Robot API / click waypoints & buttons below", (150, 150, 150), 0.44)
    else:
        put(0, "input: Robot API (api.py) / RESET button = system reset", (150, 150, 150), 0.44)
    put(1, "== robot pose (telemetry) ==", (120, 230, 120))
    if rb and time.time() - rb[4] < 2.0:
        put(2, f"x={rb[0]:+6.2f}  y={rb[1]:+6.2f} m")
        put(3, f"yaw={rb[2]:+5.0f} deg   z={rb[3]:.2f} m")
    else:
        put(2, "(no telemetry)", (90, 90, 200))
    put(5, "== velocity cmd (sent by goto, 20Hz) ==", (120, 230, 120))
    jy = feeds.joy
    if jy:
        put(6, f"vx={float(jy.get('vx') or 0):+.2f}  vy={float(jy.get('vy') or 0):+.2f}  "
               f"wz={float(jy.get('wz') or 0):+.2f}")
        put(7, f"paused={jy.get('paused')}  cmd_seen={jy.get('cmd_seen')}")
    else:
        put(6, "(sim not reachable)", (90, 90, 200))
    ss = feeds.session
    if ss:
        if ss.get("state") == "active":
            put(8, f"SESSION #{ss.get('reset_seq')}: {ss.get('remaining_s', 0):.0f}s left",
                (80, 220, 80))
        elif ss.get("state") == "closing":
            put(8, f"SESSION #{ss.get('reset_seq')}: time over, robot finishing", (60, 200, 230))
        elif ss.get("state") == "resetting":
            put(8, f"SESSION #{ss.get('reset_seq')}: resetting (announcement)", (60, 200, 230))
        else:
            put(8, "SESSION: idle (say RESET / press RESET)", (90, 90, 200))
    put(9, "== API exec status (goto / play_motion) ==", (120, 230, 120))
    mv = feeds.move
    if mv:
        tgt = mv.get("target", ["?", "?"])
        if mv.get("state") == "start":
            age = time.time() - mv.get("t", 0)
            if age > 120:          # done が来ないまま長時間 = 発行元が中断された可能性
                put(10, f"move: -> ({tgt[0]},{tgt[1]}) RUNNING? "
                        f"({age:.0f}s stale)", (90, 90, 220))
            else:
                put(10, f"move: -> ({tgt[0]},{tgt[1]})  RUNNING "
                        f"({age:.0f}s)", (100, 220, 250))
        else:
            rc = mv.get("reached")
            err = ""
            if rc:
                err = f"  err={math.hypot(rc[0] - tgt[0], rc[1] - tgt[1]) * 100:.0f}cm"
            put(10, f"move: ({tgt[0]},{tgt[1]}) DONE ok={mv.get('ok')}{err}")
    else:
        put(10, "move: (idle)", (150, 150, 150))
    mo = feeds.motion
    if mo:
        _mn = str(mo.get("motion") or "")
        if not _mn.isascii():
            mo = dict(mo); mo["motion"] = "".join(c if c.isascii() else "" for c in _mn) or "(motion)"
        if mo.get("state") == "start":
            el = time.time() - mo.get("t", 0)
            put(11, f"motion: {mo.get('motion')}  PLAYING "
                    f"({el:.1f}/{mo.get('duration', 0):.1f}s)", (100, 220, 250))
        else:
            put(11, f"motion: {mo.get('motion')}  DONE")
    else:
        put(11, "motion: (idle)", (150, 150, 150))
    put(13, "== robot ego camera (sole user sensor) ==", (120, 230, 120))
    ego = feeds.ego
    ey = EGO_Y
    if ego is not None:
        th = cv2.resize(ego, (EGO_PX, EGO_PX))
        img[ey:ey + EGO_PX, px0:px0 + EGO_PX] = th
        cv2.rectangle(img, (px0, ey), (px0 + EGO_PX, ey + EGO_PX), (90, 90, 90), 1)
    else:
        put(14, "(no camera stream)", (90, 90, 200))
    # ---- 関節パネル (実機): 温度/使能/故障を 29 タイルで。地図の下の空きに描く ----
    # sim_bridge (no_joints) では丸ごと非表示 (simulation に温度は無い)
    if getattr(feeds, "real", False) and not (feeds.joy or {}).get("no_joints"):
        jd = (feeds.joy or {}).get("joints") or {}
        jl = jd.get("joints") or []
        py0 = H + 14
        cv2.putText(img, "joints: temp / enabled (grey=OFF, red border=ERR)",
                    (MARGIN_L + 4, py0 + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (150, 150, 150), 1, cv2.LINE_AA)
        if jl:
            groups = [("L leg", 0, 6), ("R leg", 6, 12), ("waist", 12, 15),
                      ("L arm", 15, 22), ("R arm", 22, 29)]
            warn, trip_t = jd.get("warn", 65), jd.get("trip_temp", 78)
            TW, TH, GAP = 54, 30, 4
            gy = py0 + 20
            for gname, a, b_ in groups:
                cv2.putText(img, gname, (MARGIN_L + 4, gy + 20), cv2.FONT_HERSHEY_SIMPLEX,
                            0.4, (170, 170, 170), 1, cv2.LINE_AA)
                gx = MARGIN_L + 58
                for j in jl[a:b_]:
                    t = int(j.get("t", 0))
                    if not j.get("on", 0):
                        col = (70, 70, 70)
                    elif t >= trip_t:
                        col = (40, 40, 220)
                    elif t >= warn:
                        col = (40, 170, 220)
                    else:
                        col = (60, 140, 60)
                    cv2.rectangle(img, (gx, gy), (gx + TW, gy + TH), col, -1)
                    if j.get("err"):
                        cv2.rectangle(img, (gx, gy), (gx + TW, gy + TH), (0, 0, 255), 2)
                    cv2.putText(img, j.get("n", "")[:8], (gx + 3, gy + 12),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.32, (230, 230, 230), 1, cv2.LINE_AA)
                    cv2.putText(img, f"{t}C" + ("" if j.get("on", 0) else " OFF"),
                                (gx + 3, gy + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                                (240, 240, 240), 1, cv2.LINE_AA)
                    gx += TW + GAP
                gy += TH + GAP
            trip = jd.get("trip")
            if trip and (jd.get("trip_age") is None or jd["trip_age"] < 120):
                cv2.putText(img, "!! " + trip[:70], (MARGIN_L + 4, gy + 16),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 60, 255), 2, cv2.LINE_AA)
        else:
            cv2.putText(img, "(no joint stream — g1_joint_monitor on robot?)",
                        (MARGIN_L + 4, py0 + 34), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (90, 90, 200), 1, cv2.LINE_AA)
    # ---- 操作ログ枠 (右下: カメラ下)。ホイールで遡る / 右端にスクロールバー ----
    if getattr(feeds, "real", False):
        lx0 = px0
        ly0 = EGO_Y + EGO_PX + 12
        lx1 = px0 + PANEL_W - 24
        ly1 = ly0 + LOG_H - 6
        feeds.log_box = (lx0, ly0, lx1, ly1)
        cv2.rectangle(img, (lx0, ly0), (lx1, ly1), (38, 38, 38), -1)
        cv2.rectangle(img, (lx0, ly0), (lx1, ly1), (110, 110, 110), 1)
        title = "operation log"
        cv2.putText(img, title, (lx0 + 4, ly0 - 4), cv2.FONT_HERSHEY_SIMPLEX,
                    0.42, (150, 150, 150), 1, cv2.LINE_AA)
        if getattr(feeds, "rec", None) and feeds.rec.on:
            # 録画中インジケータ: 赤丸 (1Hz 点滅) + "REC"。経過時間は出さない。
            if int(time.time() * 2) % 2 == 0:
                cv2.circle(img, (lx1 - 60, ly0 + 9), 6, (40, 40, 240), -1, cv2.LINE_AA)
            cv2.putText(img, "REC", (lx1 - 48, ly0 + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (70, 70, 250), 2, cv2.LINE_AA)
        lines = list(getattr(feeds, "log", []))
        LH = 16
        nfit = (LOG_H - 16) // LH
        sc = min(getattr(feeds, "log_scroll", 0), max(0, len(lines) - nfit))
        feeds.log_scroll = sc
        show = lines[max(0, len(lines) - nfit - sc): len(lines) - sc] if lines else []
        for i, ln in enumerate(show):
            cv2.putText(img, ln[:60], (lx0 + 6, ly0 + 14 + i * LH),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1, cv2.LINE_AA)
        if len(lines) > nfit:                       # スクロールバー
            frac = nfit / len(lines)
            bar_h = max(12, int((LOG_H - 8) * frac))
            top_frac = max(0, len(lines) - nfit - sc) / len(lines)
            bar_y = ly0 + 4 + int((LOG_H - 8 - bar_h) * top_frac * len(lines) / max(1, len(lines) - nfit))
            bar_y = min(max(ly0 + 4, bar_y), ly1 - 4 - bar_h)
            cv2.rectangle(img, (lx1 - 6, ly0 + 4), (lx1 - 2, ly1 - 4), (55, 55, 55), -1)
            cv2.rectangle(img, (lx1 - 6, bar_y), (lx1 - 2, bar_y + bar_h), (140, 140, 140), -1)
    # ---- 音声波形 2 枠 (関節パネルの下): venue mic (L) / robot voice (R) ----
    if getattr(feeds, "real", False):
        def _wave_box(x0, y0, w, h, title, buf, t, quiet_txt):
            cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (45, 45, 45), -1)
            cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (110, 110, 110), 1)
            cv2.putText(img, title, (x0 + 4, y0 + 13), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (170, 170, 170), 1, cv2.LINE_AA)
            fresh = time.time() - t < 2.0
            if buf is None or not fresh:
                cv2.putText(img, quiet_txt, (x0 + w // 2 - 40, y0 + h // 2 + 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (60, 60, 230) if quiet_txt == "NO SIGNAL" else (120, 120, 120),
                            1, cv2.LINE_AA)
                return
            x = buf.astype(np.float32)
            rms = float(np.sqrt((x ** 2).mean())) if len(x) else 0.0
            n = max(1, len(x) // w)
            ys = x[: n * w].reshape(-1, n)
            hi, lo = ys.max(axis=1) / 32768.0, ys.min(axis=1) / 32768.0
            mid = y0 + h // 2 + 6
            col = (90, 200, 90) if rms >= 50 else (60, 170, 220) if rms >= 5 else (70, 70, 200)
            for i in range(len(hi)):
                y1 = int(mid - hi[i] * (h // 2 - 10))
                y2 = int(mid - lo[i] * (h // 2 - 10))
                cv2.line(img, (x0 + i, y1), (x0 + i, max(y2, y1 + 1)), col, 1)
            if rms < 5:
                cv2.putText(img, "SILENT", (x0 + w - 66, y0 + 13),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (60, 60, 230), 1, cv2.LINE_AA)
            cv2.putText(img, f"RMS {rms:.0f}", (x0 + w - 90, y0 + h - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
        wy = H + 218
        _wave_box(MARGIN_L + 4, wy, 345, 66, "venue mic (rec L)",
                  getattr(feeds, "mic_buf", None), getattr(feeds, "mic_t", 0), "NO SIGNAL")
        _wave_box(MARGIN_L + 368, wy, 345, 66, "robot voice (rec R)",
                  getattr(feeds, "rob_buf", None), getattr(feeds, "rob_t", 0), "idle")
    hint_y = canvas_h - 10
    if not getattr(feeds, "real", False):
        # ローカル sim (橋なし): 移動系のボタンは出さず、システムリセットだけ押せる
        hint_y -= BTN_H
        feeds.buttons = []
        by0, by1 = canvas_h - BTN_H + 4, canvas_h - 6
        tw = cv2.getTextSize("RESET", cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0][0]
        cv2.rectangle(img, (10, by0), (10 + tw + 22, by1), (30, 120, 200), -1)
        cv2.rectangle(img, (10, by0), (10 + tw + 22, by1), (200, 200, 200), 1)
        cv2.putText(img, "RESET", (21, by1 - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (235, 235, 235), 1, cv2.LINE_AA)
        cv2.putText(img, "= system reset (robot & user model to start, 5-min dialogue)",
                    (10 + tw + 34, by1 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (170, 170, 170), 1,
                    cv2.LINE_AA)
        feeds.buttons.append((10, by0, 10 + tw + 22, by1, "sysreset", None))
    if getattr(feeds, "real", False):
        hint_y -= BTN_H
        # ---- ボタン帯 (1 段固定; motion ボタンを細くして RUN まで収める) ----
        feeds.buttons = []
        _row_top = canvas_h - BTN_H + 4
        by0 = _row_top
        by1 = canvas_h - 6
        bx = 10
        n_mot = len(feeds.motions or [])
        _tb0 = (feeds.joy or {}).get("table")
        _tbx, _tby = (float(_tb0[0]), float(_tb0[1])) if _tb0 else (float("nan"), float("nan"))
        sel = feeds.sel_motion or f"choose({n_mot})"
        rec_on = getattr(feeds, "rec", None) and feeds.rec.on
        # sizing: 文字が切り替わるボタンは**最長ラベル**で定幅にする (列が動かない)
        _locked = getattr(feeds, "locked", False)
        for label, act, arg, color, sizing in (
                (("LOCKED" if _locked else "UNLOCKED"), "lock", None,
                 (40, 40, 160) if _locked else (40, 130, 40), "UNLOCKED"),
                ("E-STOP", "estop", None, (40, 40, 200), None),
                ("RESET", "sysreset", None, (30, 120, 200), None),
                (("STOP REC" if rec_on else "REC"), "rec", None,
                 (30, 30, 230) if rec_on else (60, 60, 120), "STOP REC"),
                (("[x] ext" if feeds.rec_ext else "[ ] ext"), "recext", None,
                 (60, 110, 60) if feeds.rec_ext else (55, 55, 55), "[x] ext"),
                ("<- L90", "turn", 90.0, (60, 120, 60), None),
                ("R90 ->", "turn", -90.0, (60, 120, 60), None),
                ("Vol-5", "vol", -5, (90, 90, 90), None),
                ((f"vol:{feeds.vol_edit}_" if feeds.vol_edit is not None
                  else f"vol:{(feeds.joy or {}).get('vol', '?')}"), "voledit", None,
                 (40, 90, 120) if feeds.vol_edit is not None else (55, 55, 55), "vol:100_"),
                ("Vol+5", "vol", 5, (90, 90, 90), None),
                *([] if (feeds.joy or {}).get("no_reanchor") else
                  [(("SURE? click again" if getattr(feeds, "reanchor_arm", 0) > time.time()
                     else "RE-ANCHOR"), "reanchor", None,
                    (30, 120, 200) if getattr(feeds, "reanchor_arm", 0) > time.time()
                    else (70, 100, 120), "SURE? click again")]),
                ((f"TABLE:{_tbx:g},{_tby:g}" if _tb0 else "TABLE:-"), "table", None,
                 (60, 60, 170) if feeds.pick_table else (50, 50, 120), "TABLE:7,-2"),
                (f"m: {sel[:8]} v", "dropdown", None, (120, 80, 50),
                 "m: MMMMMM v"),
                ("RUN", "run", None, (50, 140, 50), None)):
            tw = cv2.getTextSize(sizing or label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0][0]
            bx1 = bx + tw + 22
            cv2.rectangle(img, (bx, by0), (bx1, by1), color, -1)
            cv2.rectangle(img, (bx, by0), (bx1, by1), (200, 200, 200), 1)
            cv2.putText(img, label, (bx + 11, by1 - 11),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1, cv2.LINE_AA)
            feeds.buttons.append((bx, by0, bx1, by1, act, arg))
            bx = bx1 + 6      # 実機 (RE-ANCHOR あり) + RESET で 1 段 1408px に収める実測値

        # ---- 下拉パネル (動作庫)。ボタン帯の直上に重ねる ----
        feeds.dd_items = []
        if feeds.dd_open and feeds.motions:
            COLS, ROWS, RW, RH = 3, 14, 300, 22
            per = COLS * ROWS
            pages = max(1, (n_mot + per - 1) // per)
            feeds.dd_page = min(feeds.dd_page, pages - 1)
            pw, ph = COLS * RW + 20, ROWS * RH + 40
            px0d, py0d = 10, _row_top - ph - 6
            cv2.rectangle(img, (px0d, py0d), (px0d + pw, py0d + ph), (45, 45, 45), -1)
            cv2.rectangle(img, (px0d, py0d), (px0d + pw, py0d + ph), (180, 180, 180), 1)
            page_items = feeds.motions[feeds.dd_page * per:(feeds.dd_page + 1) * per]
            for k, name in enumerate(page_items):
                c, r_ = divmod(k, ROWS)
                ix0 = px0d + 10 + c * RW
                iy0 = py0d + 8 + r_ * RH
                hot = (name == feeds.sel_motion)
                cv2.putText(img, name[:34], (ix0, iy0 + RH - 6), cv2.FONT_HERSHEY_SIMPLEX,
                            0.42, (120, 230, 250) if hot else (210, 210, 210), 1, cv2.LINE_AA)
                feeds.dd_items.append((ix0 - 4, iy0, ix0 + RW - 12, iy0 + RH, "pick", name))
            fy = py0d + ph - 10
            for lab, kind in ((" < prev ", "prev"), (" next > ", "next"), (" close X ", "close")):
                tw = cv2.getTextSize(lab, cv2.FONT_HERSHEY_SIMPLEX, 0.46, 1)[0][0]
                fx1 = px0d + 10 + tw
                cv2.rectangle(img, (px0d + 10, fy - 18), (fx1, fy + 4), (90, 90, 90), -1)
                cv2.putText(img, lab, (px0d + 10, fy), cv2.FONT_HERSHEY_SIMPLEX,
                            0.46, (230, 230, 230), 1, cv2.LINE_AA)
                feeds.dd_items.append((px0d + 10, fy - 18, fx1, fy + 4, kind, None))
                px0d = fx1 + 8
            cv2.putText(img, f"page {feeds.dd_page + 1}/{pages}", (px0d + 12, fy),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.46, (160, 160, 160), 1, cv2.LINE_AA)
        # (操作の文字表示は右下の operation log 枠へ集約 — ボタン列は不変)
        hint = "click waypoint = goto (auto-detour around table) | E-STOP = stop+stand | close: M / q / Esc"
    else:
        hint = "blue circles = walkable waypoints (all) | close: M / q / Esc"
    if not (getattr(feeds, "real", False) and getattr(feeds, "dd_open", False)):
        cv2.putText(img, hint, (10, hint_y), cv2.FONT_HERSHEY_SIMPLEX, 0.46,
                    (150, 150, 150), 1, cv2.LINE_AA)
    return img


class _Recorder:
    """REC ボタンの録画屋。**操作系とは完全分離** (この窓プロセス内の別スレッド。
    橋・API・導航には一切触れない。映像/音声は横流し PUB を購読するだけ)。

    video : 橋 5598 b"hd" (機体 C920 1280x720 JPEG) → 15fps MP4
    audio : L = 会場マイク (5595 b"mic"), R = robot の声 (5597 b"spk"), 16k 立体声
            停止時に両チャンネルの響度を揃えて (RMS 正規化) AAC で合成。
    """

    FPS = 15                               # 配信元 (ego_camera / 機体) が 15fps。重複フレームを編碼しない

    def __init__(self, log=None):
        import numpy as _np
        self.np = _np
        self.on = False
        self.msg = ""
        self._stop = False
        self._log = log or (lambda s: None)
        # 前回の窓が録画中に落ちた場合の孤児 AVI を救出 (映像のみで保存)
        threading.Thread(target=self._salvage, daemon=True).start()

    def _salvage(self):
        # 流式版の中断残骸を回収 (実時間編碼済み一時 mp4 を音声なしで保存)
        import glob
        import subprocess
        for p in sorted(glob.glob("/tmp/rec_*_fv.mp4") + glob.glob("/tmp/rec_*_pv.mp4")):
            if os.path.getsize(p) < 2000:
                try: os.remove(p)
                except OSError: pass
                continue
            base = os.path.basename(p).replace("_fv.mp4", "_full_noaudio.mp4").replace("_pv.mp4", "_participant_noaudio.mp4")
            out = os.path.expanduser("~/recordings/" + base)
            FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"
            try:
                os.makedirs(os.path.dirname(out), exist_ok=True)
                subprocess.run([FF, "-y", "-loglevel", "error", "-i", p, "-c", "copy", out], check=True, timeout=120)
                os.remove(p); self._log(f"salvaged: {out}")
            except Exception as e:  # noqa: BLE001
                print(f"[rec] 救出失敗 {p}: {e}", flush=True)
        for w in glob.glob("/tmp/rec_*.wav"):
            try: os.remove(w)
            except OSError: pass
        return
        for p in glob.glob("/tmp/rec_*.avi"):
            out = os.path.expanduser(
                "~/recordings/" + os.path.basename(p).replace(".avi", "_video_only.mp4"))
            try:
                os.makedirs(os.path.dirname(out), exist_ok=True)
                FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"
                try:
                    subprocess.run([FF, "-y", "-loglevel", "error", "-i", p,
                                    "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
                                    out], check=True, timeout=600)
                except subprocess.CalledProcessError:
                    subprocess.run([FF, "-y", "-loglevel", "error", "-i", p,
                                    "-c:v", "mpeg4", "-q:v", "3", out],
                                   check=True, timeout=600)
                os.remove(p)
                self._log(f"salvaged: {out}")
                print(f"[rec] 前回の中断録画を救出: {out}", flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"[rec] 救出失敗 {p}: {e}", flush=True)

    def start(self, ext: bool = False, outdir: str | None = None, stem: str | None = None):
        if self.on:
            return
        self.ext = bool(ext)
        self.outdir, self.stem = outdir, stem      # セッション連動: logs/sessions/<...>/rec_*.mp4
        self.on, self._stop, self.msg = True, False, "REC"
        self._log("REC start" + (" (ext side-by-side)" if self.ext else ""))
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self):
        self._stop = True

    def _run(self):
        """★流式編碼: 帧を ffmpeg へ逐次 pipe → 中間 jpg を貯めない (6.7GB→数十MB)、
        停止時は既に編碼済みなので mux だけ秒級。操作系とは完全分離のまま。"""
        import subprocess
        import cv2 as _cv2
        import zmq
        np = self.np
        FF = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"
        FPS = 15                                  # 配信元が 15fps。25 だと重複フレームを編碼して負担だけ増える
        off = float(os.environ.get("REC_AV_OFFSET", "0.20"))
        ts = time.strftime("%Y%m%d_%H%M%S")
        outdir = getattr(self, "outdir", None) or os.path.expanduser("~/recordings")
        os.makedirs(outdir, exist_ok=True)
        stem = getattr(self, "stem", None) or f"rec_{ts}"
        apath = f"/tmp/rec_{ts}.wav"
        # 同じセッション folder で録画が再開された時 (M で窓を閉じて開き直した等) は
        # 前の区間を上書きせず rec_2 / rec_3 … として残す
        base = os.path.join(outdir, stem)
        k = 2
        while any(os.path.exists(base + sfx) for sfx in ("_full.mp4", "_participant.mp4", "_full.video.mp4")):
            base = os.path.join(outdir, f"{stem}_{k}")
            k += 1
        out = base + "_full.mp4"                 # 合成 (ビューア抓屏 | robot一人称 | [ext])
        out_pv = base + "_participant.mp4"       # robot 一人称 512 (参賽者が見ていたもの)
        wav_partial = base + "_audio.partial.wav"
        # ★ 途中保存: 映像は最初から**保存先フォルダ**に fragmented MP4 で書く (moov 待ちが無いので
        #   窓が落ちても・強制終了しても、その時点までの映像がそのまま再生できる)。停止時に音声を
        #   合成した *.mp4 を作り、成功したら *.video.mp4 / *_audio.partial.wav は消す。
        tmp_full = out[:-4] + ".video.mp4"
        tmp_pv = out_pv[:-4] + ".video.mp4"
        t_first_wall = [None]                    # 最初の映像フレームの壁時計 (同期用)

        # ---- MuJoCo viewer (今の視角) を抓屏 — sim 環境のみ ----
        viewer_latest = [None]
        viewer_grab = [False]                    # 抓屏スレッドを起動したか
        try:
            import re as _re
            outp = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True,
                                  text=True, timeout=5).stdout
            best = None
            for m in _re.finditer(r'"([^"]*[Mm]u[Jj]o[Cc]o[^"]*)".*?(\d+)x(\d+)\+[-\d]+\+[-\d]+\s+\+([-\d]+)\+([-\d]+)', outp):
                w_, h_ = int(m.group(2)), int(m.group(3))
                if best is None or w_ * h_ > best[2] * best[3]:
                    best = (int(m.group(4)), int(m.group(5)), w_, h_)
            if best and best[2] > 300:
                self._log(f"MuJoCo viewer capture: {best[2]}x{best[3]}")
                def _vr(reg):
                    from PIL import ImageGrab
                    x0v, y0v, wv, hv = reg
                    while not self._stop and self.on:
                        try:
                            im = ImageGrab.grab(bbox=(x0v, y0v, x0v + wv, y0v + hv))
                            fr = _cv2.cvtColor(np.array(im), _cv2.COLOR_RGB2BGR)
                            if fr.shape[0] > 720:
                                fr = _cv2.resize(fr, (int(fr.shape[1] * 720 / fr.shape[0]), 720))
                            viewer_latest[0] = fr
                        except Exception:  # noqa: BLE001
                            pass
                        time.sleep(0.08)
                threading.Thread(target=_vr, args=(best,), daemon=True).start()
                viewer_grab[0] = True
        except Exception:  # noqa: BLE001
            pass

        # ---- 前置カメラ (ext チェック時) ----
        ext_latest = [None]
        ext_cap = None
        if getattr(self, "ext", False):
            try:
                ext_cap = _cv2.VideoCapture(int(os.environ.get("REC_EXT_CAM", "0")))
                if not ext_cap.isOpened():
                    raise RuntimeError("open failed")
                def _er():
                    while not self._stop and self.on:
                        okf, fr = ext_cap.read()
                        if okf:
                            ext_latest[0] = fr
                        else:
                            time.sleep(0.1)
                threading.Thread(target=_er, daemon=True).start()
                self._log("ext camera opened")
            except Exception as e:  # noqa: BLE001
                self._log(f"ext camera unavailable ({e}) -> robot only")
                ext_cap = None

        # ---- zmq subs (RCVHWM 小さく = 積滞を溜めない) ----
        ctx = zmq.Context.instance()
        subs = {}
        for name, port, topic in (("hd", 5598, b"hd"), ("pv", 5598, b"pv"),
                                  ("mic", 5595, b"mic"), ("spk", 5597, b"spk")):
            sk = ctx.socket(zmq.SUB)
            sk.setsockopt(zmq.SUBSCRIBE, topic)
            sk.setsockopt(zmq.RCVHWM, 4)
            sk.setsockopt(zmq.RCVTIMEO, 0)
            sk.connect(f"tcp://127.0.0.1:{port}")
            subs[name] = sk

        def _start_ff(path):
            return subprocess.Popen(
                [FF, "-y", "-loglevel", "error", "-f", "image2pipe",
                 "-probesize", "32", "-analyzeduration", "0",                  # 入力探測待ちなしで即開始
                 "-framerate", str(FPS), "-i", "pipe:", "-an",
                 "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23",
                 "-pix_fmt", "yuv420p",
                 "-g", str(FPS * 2), "-keyint_min", str(FPS * 2),                # 2 秒ごとに keyframe
                 "-movflags", "+frag_keyframe+empty_moov+default_base_moof",   # 途中でも再生可
                 "-frag_duration", "2000000", path],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL, bufsize=0)

        latest_hd = [None]; latest_pv = [None]
        L = []; R = []; r_cursor = [0]
        proc_full = [None]; proc_pv = [None]
        t_first = [None]; next_t = [0.0]; nf = [0]
        last_wav = [0.0]

        def _write_wav(path):
            """L=会場マイク / R=robot 声 を 16k 立体声 wav に (途中保存と最終合成の両方で使う)。"""
            mic = (np.concatenate(L) if L else np.zeros(1600, np.int16)).astype(np.float32)
            rob = np.zeros(len(mic), np.float32)
            for pos, x in R:
                if pos >= len(rob):
                    rob = np.concatenate([rob, np.zeros(pos + len(x) - len(rob), np.float32)])
                end = min(pos + len(x), len(rob))
                rob[pos:end] = x[: end - pos].astype(np.float32)
            n = max(len(mic), len(rob))
            mic = np.pad(mic, (0, n - len(mic))); rob = np.pad(rob, (0, n - len(rob)))
            TARGET = 6000.0
            for ch in (mic, rob):
                rms = float(np.sqrt((ch ** 2).mean()))
                if rms > 50:
                    ch *= min(TARGET / rms, 8.0)
            stereo = np.clip(np.stack([mic, rob], axis=1), -32767, 32767).astype(np.int16)
            import wave
            tmpp = path + ".tmp"
            with wave.open(tmpp, "wb") as wf:
                wf.setnchannels(2); wf.setsampwidth(2); wf.setframerate(16000)
                wf.writeframes(stereo.tobytes())
            os.replace(tmpp, path)

        def _pv_512(jpg):
            f = _cv2.imdecode(np.frombuffer(jpg, np.uint8), _cv2.IMREAD_COLOR)
            if f is None:
                return jpg
            h, w = f.shape[:2]
            if (h, w) == (512, 512):
                return jpg
            s = min(h, w)
            sq = f[(h - s) // 2:(h + s) // 2, (w - s) // 2:(w + s) // 2]
            sq = _cv2.resize(sq, (512, 512), interpolation=_cv2.INTER_AREA)
            ok, jb = _cv2.imencode(".jpg", sq, [int(_cv2.IMWRITE_JPEG_QUALITY), 85])
            return jb.tobytes() if ok else jpg

        def _full_jpg(hd):
            panes = []
            if viewer_latest[0] is not None:
                panes.append(viewer_latest[0])
                if latest_pv[0] is not None:
                    panes.append(_cv2.imdecode(np.frombuffer(latest_pv[0], np.uint8),
                                               _cv2.IMREAD_COLOR))
            else:
                panes.append(_cv2.imdecode(np.frombuffer(hd, np.uint8), _cv2.IMREAD_COLOR))
            if ext_cap is not None and ext_latest[0] is not None:
                panes.append(ext_latest[0])
            panes = [p for p in panes if p is not None]
            if len(panes) == 1 and viewer_latest[0] is None:
                return hd                     # 720p 直通 (再エンコード無し)
            h = panes[0].shape[0]
            panes = [p if p.shape[0] == h else
                     _cv2.resize(p, (int(p.shape[1] * h / p.shape[0]), h)) for p in panes]
            comp = np.hstack(panes)
            ok, jb = _cv2.imencode(".jpg", comp, [int(_cv2.IMWRITE_JPEG_QUALITY), 85])
            return jb.tobytes() if ok else hd

        try:
            while not self._stop:
                for name, sk in subs.items():
                    while True:
                        try:
                            parts = sk.recv_multipart(zmq.NOBLOCK)
                        except zmq.Again:
                            break
                        data = parts[1] if len(parts) > 1 else parts[0]
                        now = time.monotonic()
                        if name == "hd":
                            if t_first[0] is None:
                                t_first[0] = now; next_t[0] = now
                                t_first_wall[0] = time.time()
                                L.clear(); R.clear(); r_cursor[0] = 0
                            latest_hd[0] = data
                        elif name == "pv":
                            latest_pv[0] = data
                        elif t_first[0] is None:
                            continue
                        elif name == "mic":
                            L.append(np.frombuffer(data, dtype=np.int16))
                        else:
                            x = np.frombuffer(data, dtype=np.int16)
                            ln = sum(len(a) for a in L)
                            pos = max(r_cursor[0], ln)
                            R.append((pos, x)); r_cursor[0] = pos + len(x)
                now = time.monotonic()
                if t_first[0] is not None and now >= next_t[0] and latest_hd[0] is not None:
                    if (viewer_grab[0] and viewer_latest[0] is None and nf[0] == 0
                            and now - t_first[0] < 2.0):
                        # ビューア抓屏の 1 枚目待ち (最初のフレームで動画サイズが決まるため)
                        time.sleep(0.02)
                        continue
                    fj = _full_jpg(latest_hd[0])
                    if proc_full[0] is None:
                        proc_full[0] = _start_ff(tmp_full)
                    try:
                        proc_full[0].stdin.write(fj)
                    except Exception:  # noqa: BLE001
                        pass
                    pv_src = latest_pv[0] if latest_pv[0] is not None else latest_hd[0]
                    pj = _pv_512(pv_src)
                    if proc_pv[0] is None:
                        proc_pv[0] = _start_ff(tmp_pv)
                    try:
                        proc_pv[0].stdin.write(pj)
                    except Exception:  # noqa: BLE001
                        pass
                    nf[0] += 1
                    next_t[0] += 1.0 / FPS
                    if now - last_wav[0] >= 10.0:                    # 途中保存 (音声): 10 秒ごと
                        last_wav[0] = now
                        try:
                            _write_wav(wav_partial)
                        except Exception:  # noqa: BLE001
                            pass
                    self.msg = "REC"                       # 計時は出さない (利用者要望 2026-09-26)
                else:
                    time.sleep(0.004)
        finally:
            if ext_cap is not None:
                try:
                    ext_cap.release()
                except Exception:  # noqa: BLE001
                    pass
            for p in (proc_full[0], proc_pv[0]):
                if p is not None:
                    try:
                        p.stdin.close()
                    except Exception:  # noqa: BLE001
                        pass
            for p in (proc_full[0], proc_pv[0]):
                if p is not None:
                    try:
                        p.wait(timeout=60)
                    except Exception:  # noqa: BLE001
                        p.kill()
            for sk in subs.values():
                sk.close(0)

        self.msg = "saving... (mux)"
        _t_save = time.time()
        try:
            if nf[0] < 2:
                self.msg = "no video frames"
                raise RuntimeError("no frames")
            _write_wav(apath)                         # 音声 (L=mic, R=robot声)
            # ---- mux (映像は既に編碼済み → copy, 音声のみ aac; 秒級) ----
            made = []
            for vp, op in ((tmp_full, out), (tmp_pv, out_pv)):
                if os.path.exists(vp) and os.path.getsize(vp) > 1000:
                    subprocess.run([FF, "-y", "-loglevel", "error",
                                    "-i", vp, "-itsoffset", f"{off}", "-i", apath,
                                    "-c:v", "copy", "-c:a", "aac", "-b:a", "128k",
                                    "-shortest", op], check=True, timeout=120)
                    made.append(os.path.basename(op))
            dur_s = nf[0] / FPS
            try:                                   # 同期情報 (セッション記録の manifest と突き合わせる)
                with open(out[:-len("_full.mp4")] + "_video_sync.json", "w", encoding="utf-8") as sf:
                    json.dump({"t_first_wall": t_first_wall[0], "fps": FPS, "frames": nf[0],
                               "duration_s": round(dur_s, 3), "audio_offset_s": off,
                               "files": made,
                               "note": "video frame k is at t_first_wall + k/fps; audio was delayed by audio_offset_s at mux"}, sf, indent=1)
            except Exception:  # noqa: BLE001
                pass
            for vp in (tmp_full, tmp_pv, wav_partial):   # 合成できたので途中保存分は片付ける
                try:
                    os.remove(vp)
                except OSError:
                    pass
            self.msg = f"saved: {out}"
            self._log(f"REC saved: {', '.join(made)} "
                      f"({nf[0]}f {dur_s:.0f}s, save {time.time()-_t_save:.1f}s)")
            print(f"[rec] 保存: {out} / {out_pv} ({nf[0]}f, {dur_s:.1f}s)", flush=True)
        except Exception as e:  # noqa: BLE001
            if str(e) != "no frames":
                self.msg = f"save failed: {e}"
                self._log(f"REC save FAILED: {e}")
                print(f"[rec] 保存失敗: {e}", flush=True)
        finally:
            for p in (apath,):                     # 映像のみの途中保存 (*.video.mp4) は**残す** = 失敗時の保険
                try:
                    os.remove(p)
                except OSError:
                    pass
            self.on = False

def _commit_vol(feeds) -> None:
    """音量の手入力を確定 (0-100 に制限して橋へ。確認音は橋が鳴らす)。"""
    txt, feeds.vol_edit = feeds.vol_edit, None
    if not txt:
        return
    try:
        n = max(0, min(100, int(txt)))
    except ValueError:
        feeds.add_log(f"vol: invalid '{txt}'")
        return
    feeds.add_log(f"vol -> {n}")
    feeds.ui_event(kind="volume_input", v=n)
    feeds.send_cmd({"cmd": "volume", "v": n})


def _on_mouse(event, mx, my, flags, feeds) -> None:
    """クリック操作 (実機のみ): ボタン → estop/motion、航点の円 → goto。

    地図のどこでも動くのではなく **航点の円を踏んだときだけ** 移動する
    (誤クリックで歩き出さないため; 2026-08-28 主催者要望)。"""
    if not getattr(feeds, "real", False):
        # ローカル sim: RESET ボタンだけ効く (地図クリックの移動は無い)
        if event == cv2.EVENT_LBUTTONDOWN:
            for x0, y0, x1, y1, act, _a in getattr(feeds, "buttons", []):
                if act == "sysreset" and x0 <= mx <= x1 and y0 <= my <= y1:
                    feeds.add_log("SYSTEM RESET (new 5-min dialogue)")
                    feeds.send_cmd({"cmd": "system_reset"})
        return
    if event == cv2.EVENT_MOUSEWHEEL and getattr(feeds, "log_box", None):
        x0, y0, x1, y1 = feeds.log_box
        if x0 <= mx <= x1 and y0 <= my <= y1:
            step = 3 if flags > 0 else -3
            feeds.log_scroll = max(0, feeds.log_scroll + step)
        return
    if event == cv2.EVENT_MOUSEMOVE and feeds.vol_edit is not None:
        for x0, y0, x1, y1, act, _a in getattr(feeds, "buttons", []):
            if act == "voledit" and x0 <= mx <= x1 and y0 <= my <= y1:
                return                      # まだボタンの上 — 編集続行
        _commit_vol(feeds)
        return
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    if feeds.dd_open:
        for x0, y0, x1, y1, kind, arg in getattr(feeds, "dd_items", []):
            if x0 <= mx <= x1 and y0 <= my <= y1:
                if kind == "pick":
                    feeds.sel_motion = arg
                    feeds.dd_open = False
                elif kind == "prev":
                    feeds.dd_page = max(0, feeds.dd_page - 1)
                elif kind == "next":
                    feeds.dd_page += 1
                elif kind == "close":
                    feeds.dd_open = False
                return
        feeds.dd_open = False          # パネル外クリック = 閉じる (誤 goto 防止)
        return
    for x0, y0, x1, y1, act, arg in getattr(feeds, "buttons", []):
        if x0 <= mx <= x1 and y0 <= my <= y1:
            feeds.ui_event(kind="button", act=act, arg=arg, x=mx, y=my)
            if act == "lock":
                feeds.locked = not feeds.locked
                feeds.add_log("LOCKED (movement disabled)" if feeds.locked
                              else "UNLOCKED (movement enabled)")
                return
            if act == "rec":
                if feeds.rec.on:
                    feeds.rec.stop()
                    if feeds.rec_auto_dir:          # セッション連動中の手動停止: この回は再開しない
                        feeds.rec_manual_stop_dir = feeds.rec_auto_dir
                        feeds.rec_auto_dir = None
                    feeds.add_log("REC stop -> saving...")
                else:
                    feeds.rec.start(ext=feeds.rec_ext)
                return
            if act == "recext":
                if feeds.rec.on:
                    feeds.add_log("ext toggle: stop recording first")
                else:
                    feeds.rec_ext = not feeds.rec_ext
                    feeds.add_log(f"ext camera: {'ON (side-by-side)' if feeds.rec_ext else 'OFF'}")
                return
            if act == "estop":
                feeds.add_log("E-STOP")
                feeds.send_cmd({"cmd": "estop"})
            elif act == "sysreset":
                feeds.add_log("SYSTEM RESET (new 5-min dialogue)")
                feeds.send_cmd({"cmd": "system_reset"})
            elif act == "turn":
                if getattr(feeds, "locked", False):
                    feeds.add_log("turn blocked (LOCKED)")
                else:
                    feeds.add_log(f"turn {arg:+.0f} deg")
                    feeds.send_cmd({"cmd": "turn", "deg": arg})
            elif act == "vol":
                feeds.add_log(f"vol {arg:+d}")
                feeds.send_cmd({"cmd": "volume", "delta": arg})
            elif act == "reanchor":
                if getattr(feeds, "reanchor_arm", 0) > time.time():
                    feeds.reanchor_arm = 0
                    feeds.add_log("RE-ANCHOR start (robot must be at (0,0) facing (6,0))")
                    feeds.send_cmd({"cmd": "reanchor"})
                else:
                    feeds.reanchor_arm = time.time() + 5.0
                    feeds.add_log("RE-ANCHOR: click again within 5s to confirm")
            elif act == "voledit":
                if feeds.vol_edit is None:
                    feeds.vol_edit = ""
                    feeds.add_log("vol: type 0-100 (move mouse away to apply)")
            elif act == "table":
                feeds.pick_table = not feeds.pick_table
                if feeds.pick_table:
                    feeds.add_log("TABLE: click a waypoint dot")
            elif act == "dropdown":
                feeds.dd_open = not feeds.dd_open
            elif act == "run":
                if feeds.sel_motion:
                    feeds.add_log(f"motion {feeds.sel_motion}")
                    feeds.send_cmd({"cmd": "motion", "name": feeds.sel_motion})
                else:
                    feeds.add_log("select a motion first")
            return
    if not feeds.wps:
        return
    _r = max(3, int(0.18 / (X1 - X0) * W)) + 6
    for _nm, w in feeds.wps.items():
        px, py = to_px(float(w["x"]), float(w["y"]))
        if (mx - px) ** 2 + (my - py) ** 2 <= _r * _r:
            gx, gy = round(float(w["x"])), round(float(w["y"]))
            feeds.ui_event(kind="waypoint_click", wp=[gx, gy], pick_table=bool(feeds.pick_table),
                           locked=bool(getattr(feeds, "locked", False)))
            if feeds.pick_table:
                feeds.pick_table = False
                feeds.add_log(f"TABLE -> ({gx},{gy})")
                feeds.send_cmd({"cmd": "set_table", "x": gx, "y": gy})
                feeds.wps = None            # 航点一覧を取り直す (机セルが入れ替わる)
                return
            if getattr(feeds, "locked", False):
                feeds.add_log(f"goto ({gx},{gy}) blocked (LOCKED)")
                return
            feeds.add_log(f"goto ({gx},{gy})")
            feeds.send_cmd({"cmd": "goto", "x": float(gx), "y": float(gy)})
            return


def _auto_rec(feeds) -> None:
    """橋のセッション (リセット受理〜終了) に連動して録画を自動で開始/停止し、
    保存先はセッション記録フォルダ (ping の session.rec_dir)。手動 REC/STOP は従来どおり。"""
    rec = getattr(feeds, "rec", None)
    if rec is None or not getattr(feeds, "real", False):
        return
    ss = feeds.session or {}
    st, d = ss.get("state"), ss.get("rec_dir")
    if d and st in ("resetting", "active", "closing"):
        if not rec.on and feeds.rec_manual_stop_dir != d and feeds.rec_auto_dir != d:
            rec.start(ext=feeds.rec_ext, outdir=d, stem="rec")
            feeds.rec_auto_dir = d
            feeds.add_log(f"REC auto-start (session #{ss.get('reset_seq')})")
    elif rec.on and feeds.rec_auto_dir and (not d or d != feeds.rec_auto_dir or st in (None, "idle")):
        rec.stop()
        feeds.add_log("REC auto-stop (session end) -> saving...")
        feeds.rec_auto_dir = None


def main() -> int:
    feeds = Feeds()
    win = "API status"
    try:
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    except Exception:  # noqa: BLE001
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, _on_mouse, feeds)
    print("[status] 表示開始 (q / Esc で終了)", flush=True)
    while True:
        _auto_rec(feeds)
        cv2.imshow(win, render(feeds))
        k = cv2.waitKey(100) & 0xFF
        if feeds.vol_edit is not None and k != 255:
            if ord("0") <= k <= ord("9") and len(feeds.vol_edit) < 3:
                feeds.vol_edit += chr(k)
            elif k == 8:                               # Backspace
                feeds.vol_edit = feeds.vol_edit[:-1]
            elif k in (13, 10):                        # Enter でも確定
                _commit_vol(feeds)
            elif k == 27:                              # Esc = 取消 (窓は閉じない)
                feeds.vol_edit = None
            continue
        if k in (27, ord("q"), ord("m"), ord("M")):   # M = ビューア側の開閉キーと対応
            break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
