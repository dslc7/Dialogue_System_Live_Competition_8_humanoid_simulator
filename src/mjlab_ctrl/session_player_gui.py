#!/usr/bin/env python3
"""session_player_gui.py — 対話セッション記録 (logs/sessions/<日時>_s<N>/) の **窓付き再現ツール** (Qt)。

    .venv/bin/python src/mjlab_ctrl/session_player_gui.py                # 窓だけ開く → フォルダをドラッグ&ドロップ
    .venv/bin/python src/mjlab_ctrl/session_player_gui.py <session_dir>  # 起動時に読み込む

- session フォルダ (または logs-X / sessions のような親フォルダ) を窓にドロップすると自動で読み込む。
  完全なログ (manifest.json + state.jsonl) があれば再現を始め、無ければ何もしない (状態行に理由だけ表示)。
  親フォルダに複数 session があれば左のリストに並べて先頭を再現 (クリックで切替)。
- 3D 再現は MuJoCo 直接描画 (session_replay.py と同じ場面: 店舗 + 関節つき部長):
  主視点 (既定 = 部長の視界) = 部長の視界 / 俯瞰固定 (録画と同じ 45°) / 追跡 / robot 一人称 / 自由 (ドラッグで回転・ホイールで距離)。
  主視点の下に、主視点以外の 2 つ (部長の視界 / 俯瞰固定 / robot 一人称) の小窓 (クリックで主視点に)。
  **部長の視界** = 現場で来場者 (user model を手柄で操作した人) がノート PC の画面で見ていたもの = 実時間 sim の
  live viewer「部長の背後」カメラ (user model の後ろ上から、向いている方を見る。1 フレーム 15% のローパスで追従) を
  同じパラメータで再現し、縦横比も現場の画面 (GALLERIA ノート 16:9; 環境変数 DSLC8_USER_SCREEN_ASPECT で変更) に合わせる。
- 「⛶ 大画面」ボタン (キー F): 右側のパネルと小窓を隠して主視点を空きいっぱいに拡大。もう一度押すと戻る。
- 動画プレーヤー式: シークバー (ドラッグ可)、再生/一時停止 (Space)、±5 s (←/→)、速度 0.5/1/2、
  タイムライン (マイク/robot 音声包絡 + goto/動作/stop/音声送出/vel/入力/イベントのマーカー) をクリック・ドラッグでも移動。
- 音声 (L=マイク=来場者, R=robot) を映像に完全同期で再生 (PortAudio のコールバックが再生時計を進める)。
- 右側パネル: セッション状態 / robot (位置・向き・姿勢・速度・発話・実行中の goto・動作・vel・関節 29) /
  部長 (位置・向き・頭・速度・発話・手柄入力・腕脚) / 操作ログ (API 指令・イベント・手柄ボタン、行クリックでその時刻へ)。

依存: PySide6-Essentials (requirements.txt) + pyaudio (音声; 無ければ時計のみ)。
WSL/Ubuntu で Qt の xcb プラグインが読めない場合: sudo apt install libxcb-cursor0 libxkbcommon-x11-0
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import sys
import time
import wave
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
os.environ.setdefault("MUJOCO_GL", "glfw")
import session_replay as SR  # noqa: E402

if hasattr(SR, "prepare_render_environment"):   # WSL: Mesa 設定を読み込んで再 exec (非 WSL / 旧 session_replay では何もしない)
    SR.prepare_render_environment()


def _ensure_qt_libs() -> None:
    """LD_LIBRARY_PATH に /usr/lib/... が入っていると系統の古い Qt6 が先に読まれて PySide6 が壊れる
    (本機で実測: libQt6DBus undefined symbol)。PySide6 同梱の Qt/lib を先頭にして一度だけ再 exec する。"""
    if os.environ.get("_DSLC8_PLAYER_QT_REEXEC") == str(os.getpid()):
        return
    spec = importlib.util.find_spec("PySide6")
    if not spec or not spec.submodule_search_locations:
        return
    qtlib = Path(list(spec.submodule_search_locations)[0]) / "Qt" / "lib"
    cur = os.environ.get("LD_LIBRARY_PATH", "")
    if not qtlib.is_dir() or cur.startswith(str(qtlib)):
        return
    env = dict(os.environ, LD_LIBRARY_PATH=f"{qtlib}:{cur}" if cur else str(qtlib),
               _DSLC8_PLAYER_QT_REEXEC=str(os.getpid()))
    os.execve(sys.executable, [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]], env)


_ensure_qt_libs()

import numpy as np  # noqa: E402
from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

import session_audio_repair as SAR  # noqa: E402  (robot 音声の零挿入の検出/修復; 再生用ステレオ合成)
import session_quality as SQ  # noqa: E402  (完全な session の判定 / 探索)

MAIN_W, MAIN_H = 768, 432   # 主視点の既定サイズ (窓の空きに合わせて拡大縮小; 縦横比は ASPECT)
LEFT_W = 280                # 左欄 (session 一覧 + 小窓) の幅
THUMB_W = 272               # 小窓の幅 (左欄に収まる); 高さは来場者の画面比から
# 来場者 (user model の操作者) が現場で見ていた画面 = GALLERIA ノート PC (16:9)。別の画面比なら "16:10" 等を環境変数で
USER_SCREEN_ASPECT = os.environ.get("DSLC8_USER_SCREEN_ASPECT", "16:9")


def _aspect(spec: str) -> float:
    try:
        a, b = spec.replace("x", ":").split(":")
        return max(0.5, min(4.0, float(a) / float(b)))
    except Exception:  # noqa: BLE001
        return 16.0 / 9.0


ASPECT = _aspect(USER_SCREEN_ASPECT)
THUMB_H = int(round(THUMB_W / ASPECT)) // 2 * 2
MAX_RENDER_W, MAX_RENDER_H = 2560, 1440     # 主視点のオフスクリーン描画の上限 (4K 窓でもこれ以上は拡大表示)
# 部長の視界 = 実時間 sim の live viewer「部長の背後」カメラ (sim_viewer_ui._apply_strack gback) と同じ:
#   注視点 = 部長の前方 1.8 m・高さ 1.0 m, 方位 = 部長の向き, 俯角 24°, 距離 4.2 m, 1 フレーム (30 fps) あたり 15% のローパス追従
GBACK = dict(ahead=1.8, z=1.0, elev=-24.0, dist=4.2, alpha=0.15, hz=30.0)
TICK_MS = 33
BUF_FRAMES = 2048          # PortAudio コールバック 1 回分 (16kHz で 128 ms): GIL の詰まりで欠落しない余裕を持たせ、画面側で遅延を補正する
SPEECH_THR = 0.06          # 正規化包絡の発話判定
VEL_TTL = 0.4              # vel 指令 (ttl 0.3) を表示し続ける秒数
MOTION_SHOW_S = 4.0        # 動作名を表示し続ける秒数
GOTO_SHOW_S = 25.0

SHORT = {"left": "L", "right": "R", "hip": "hip", "shoulder": "sho", "elbow": "elb", "wrist": "wri",
         "ankle": "ank", "knee": "knee", "waist": "waist", "pitch": "P", "roll": "R", "yaw": "Y"}


def fmt_t(s: float) -> str:
    s = max(0.0, float(s))
    return f"{int(s // 60):02d}:{s % 60:04.1f}"


def quat_yaw(q) -> float:
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def short_joint(name: str) -> str:
    parts = name.replace("_joint", "").split("_")
    out = ""
    for p in parts:
        out += SHORT.get(p, p) + ("" if p in ("pitch", "roll", "yaw") else "_")
    return out.rstrip("_")


# ============================================================================ data
class Session:
    """1 session 分のログを全部メモリに載せる (時刻は manifest の t0_wall 基準の相対秒)。"""

    REQUIRED = ("manifest.json", "state.jsonl")

    @staticmethod
    def is_complete(d: str) -> bool:
        return SQ.has_logs(d)

    def __init__(self, d: str):
        self.dir = str(Path(d).resolve())
        self.name = Path(self.dir).name
        self.man = json.loads(Path(self.dir, "manifest.json").read_text(encoding="utf-8"))
        rows = SR.load_states(self.dir)
        self.t0 = float(self.man.get("t0_wall") or rows[0]["t"])
        for r in rows:
            r["rel"] = r["t"] - self.t0
        self.rows = rows
        self.st_t = np.array([r["rel"] for r in rows])
        self.duration = float(self.man.get("duration_s") or (rows[-1]["t"] - self.t0))
        self.length = max(self.duration, float(self.st_t[-1]))
        self.plan_s = float((self.man.get("meta") or {}).get("duration_s") or 300.0)
        rq = np.array([r["rq"][:7] for r in rows], dtype=float)
        self.r_xy = rq[:, 0:2]
        dt = np.maximum(np.gradient(self.st_t), 1e-3)
        self.r_speed = self._smooth(np.hypot(*np.gradient(self.r_xy, axis=0).T) / dt)
        gxy = np.array([(r["gq"][0], r["gq"][1]) if r.get("gq") else (np.nan, np.nan) for r in rows], dtype=float)
        self.g_speed = self._smooth(np.nan_to_num(np.hypot(*np.gradient(gxy, axis=0).T) / dt))
        self.tele_t, self.tele_pos, self.tele_rpy, self.tele_state = self._load_telemetry()
        self.events = self._load_jsonl("events.jsonl")
        self.inputs = self._load_jsonl("inputs.jsonl")
        self.api = self._load_jsonl("api_io.jsonl")
        self.ops = self._build_ops()
        self.op_t = np.array([o["t"] for o in self.ops]) if self.ops else np.zeros(0)
        self.pad_t, self.pad_axes = self._gamepad_series()
        self.rob_fix = {"runs": 0, "samples": 0}
        self.variants = self._audio_variants()
        self.variant = self.variants[0][0] if self.variants else None
        self.audio, self.rate = self.load_audio(self.variant) if self.variant else (None, 16000)
        self.env_t, self.env_mic, self.env_rob = self._envelopes()
        self.sync = None
        try:
            self.sync = json.loads(Path(self.dir, "video_sync.json").read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001
            pass
        self.counts = {k: sum(o["kind"] == k for o in self.ops) for k in ("goto", "motion", "stop", "vel", "say")}
        self.quality = assess(self.dir)

    # -- loaders
    def _load_jsonl(self, name):
        out = []
        p = Path(self.dir, name)
        if not p.is_file():
            return out
        with p.open(encoding="utf-8") as f:
            for line in f:
                try:
                    o = json.loads(line)
                except Exception:  # noqa: BLE001
                    continue
                o["rel"] = float(o.get("t_rel", o.get("t", self.t0) - self.t0))
                out.append(o)
        return out

    def _load_telemetry(self):
        tel = self._load_jsonl("telemetry.jsonl")
        if not tel:
            return np.zeros(0), np.zeros((0, 3)), np.zeros((0, 3)), []
        return (np.array([o["rel"] for o in tel]), np.array([o.get("pos", [0, 0, 0]) for o in tel], dtype=float),
                np.array([o.get("rpy", [0, 0, 0]) for o in tel], dtype=float), [o.get("session", "") for o in tel])

    def _audio_variants(self):
        d = Path(self.dir); v = []
        if (d / "robot_voice.wav").is_file() or (d / "mic.wav").is_file():
            v.append(("auto", "記録 (零挿入のみ修復; 切れ目はそのまま)"))
            if (d / "robot_voice.wav").is_file():
                v.append(("declick", "記録 + 切れ目のクリック除去 (両端 5ms フェード)"))
                v.append(("plcfill", "記録 + 穴埋め (直前の波形で補間; 人工音)"))
                v.append(("raw", "記録そのまま (修復なし)"))
            if (d / ("robot_voice" + SAR.ORIG_SUFFIX)).is_file():
                v.append(("orig", "修復前の元記録 (robot_voice" + SAR.ORIG_SUFFIX + ")"))
        if (d / "video_third.mp4").is_file():
            v.append(("video", "動画の音声トラック (video_third.mp4)"))
        return v

    def load_audio(self, variant):
        """再生用ステレオ (L=来場者 R=robot, t0 基準) を作る。auto は robot 音声の零挿入を検出し、あればメモリ上で修復。"""
        d = Path(self.dir)
        try:
            if variant == "video":
                import subprocess
                raw = subprocess.run(["ffmpeg", "-v", "error", "-i", str(d / "video_third.mp4"), "-vn", "-ac", "2", "-ar", "16000",
                                      "-f", "s16le", "pipe:1"], capture_output=True, check=True).stdout
                a = np.frombuffer(raw, "<i2").reshape(-1, 2)
                tf = float((self.sync or {}).get("t_first_wall") or self.t0) if hasattr(self, "sync") else self.t0
                try:
                    tf = float(json.loads((d / "video_sync.json").read_text(encoding="utf-8")).get("t_first_wall") or self.t0)
                except Exception:  # noqa: BLE001
                    pass
                pad = max(0, int(round((tf - self.t0) * 16000)))
                return np.concatenate([np.zeros((pad, 2), np.int16), a]), 16000
            robp = d / ("robot_voice" + SAR.ORIG_SUFFIX) if variant == "orig" else d / "robot_voice.wav"
            rob = None
            if robp.is_file():
                rate, rob = SAR.load_wav(robp)
                if rate != 16000:
                    from scipy.signal import resample_poly
                    g = math.gcd(16000, rate); rob = resample_poly(rob.astype(np.float32), 16000 // g, rate // g)
                mode = {"auto": "repair", "declick": "declick", "plcfill": "plcfill"}.get(variant, "raw")
                rob, info = SAR.process(rob, 16000, mode)
                if mode == "raw":                          # 無加工でも検出件数は表示したい
                    runs = SAR.inserted_zero_runs(rob, 16000); y, _, _ = SAR.repair(rob, 16000); holes = SAR.real_holes(y, 16000)
                    info.update(runs=len(runs), samples=int(sum(b - a for a, b in runs)), holes=len(holes), hard_edges=SAR.hard_edges(y, holes))
                self.rob_fix = info
            st = SAR.build_stereo(d, self.t0, mic=None, rob=rob)
            return st, 16000
        except Exception as exc:  # noqa: BLE001
            print(f"[player] 音声なし ({exc})", flush=True)
            return None, 16000

    def set_variant(self, variant):
        self.variant = variant
        self.audio, self.rate = self.load_audio(variant)
        self.env_t, self.env_mic, self.env_rob = self._envelopes()

    def _envelopes(self, hz=20):
        if self.audio is None or not len(self.audio):
            return np.zeros(0), np.zeros(0), np.zeros(0)
        win = self.rate // hz
        n = len(self.audio) // win
        a = self.audio[:n * win].astype(np.float32).reshape(n, win, 2)
        rms = np.sqrt((a ** 2).mean(axis=1))
        rms /= np.maximum(rms.max(axis=0), 1.0)
        return np.arange(n) / hz, rms[:, 0], rms[:, 1]

    @staticmethod
    def _smooth(x, k=9):
        return x if len(x) < k else np.convolve(x, np.ones(k) / k, mode="same")

    def _gamepad_series(self):
        ts, ax = [], []
        for o in self.inputs:
            if o.get("source") == "gamepad" and "axes" in o:
                a = list(o["axes"])[:3]
                ts.append(o["rel"]); ax.append(a + [0.0] * (3 - len(a)))
        return np.array(ts), np.array(ax, dtype=float).reshape(-1, 3)

    def _build_ops(self):
        """API 指令 + イベント + 手柄ボタン/十字 を時刻順の操作ログに。say / vel の連続は塊にまとめる。"""
        ops = []
        say_b, vel_b = None, None

        def flush_say():
            nonlocal say_b
            if say_b:
                ops.append({"t": say_b["t"], "end": say_b["end"], "kind": "say",
                            "text": f"音声送出 (robot 発話データ {say_b['n']} 塊, {say_b['end'] - say_b['t']:.1f}s)"})
                say_b = None

        def flush_vel():
            nonlocal vel_b
            if vel_b:
                v = vel_b["last"]
                ops.append({"t": vel_b["t"], "end": vel_b["end"], "kind": "vel", "v": v,
                            "text": f"vel 速度指令 ×{vel_b['n']} ({vel_b['end'] - vel_b['t']:.1f}s)  最後 vx {v[0]:+.2f} vy {v[1]:+.2f} wz {v[2]:+.2f}"})
                vel_b = None

        for o in self.api:
            c, t = o.get("cmd"), o["rel"]
            req, rep = o.get("req") or {}, o.get("rep") or {}
            if c == "ping":
                continue
            if c == "say":
                if say_b and t - say_b["end"] <= 0.6:
                    say_b["end"] = t; say_b["n"] += 1
                else:
                    flush_say(); say_b = {"t": t, "end": t, "n": 1}
                continue
            if c == "vel":
                v = (float(req.get("vx", 0) or 0), float(req.get("vy", 0) or 0), float(req.get("wz", 0) or 0))
                if vel_b and t - vel_b["end"] <= 1.0:
                    vel_b["end"] = t; vel_b["n"] += 1; vel_b["last"] = v
                else:
                    flush_vel(); vel_b = {"t": t, "end": t, "n": 1, "last": v}
                continue
            flush_say(); flush_vel()
            if c == "goto":
                x, y = float(req.get("x", 0) or 0), float(req.get("y", 0) or 0)
                fx = req.get("facing")
                txt = f"goto → ({x:.1f}, {y:.1f})" + (f" 向き {float(fx):.0f}°" if fx is not None else "")
                if rep:
                    txt += f"   [{rep.get('msg', rep.get('mode', ''))}]"
                ops.append({"t": t, "kind": "goto", "text": txt, "target": (x, y)})
            elif c == "motion":
                ops.append({"t": t, "kind": "motion", "text": f"動作 {req.get('name')}   [{rep.get('reply', '')}]", "name": req.get("name")})
            elif c == "stop":
                ops.append({"t": t, "kind": "stop", "text": "stop (移動停止)"})
            else:
                body = json.dumps({k: v for k, v in req.items() if k != "cmd"}, ensure_ascii=False)[:60]
                ops.append({"t": t, "kind": "api", "text": f"{c} {body}"})
        flush_say(); flush_vel()
        for o in self.inputs:
            s = o.get("source")
            if s == "gamepad" and "button" in o:
                ops.append({"t": o["rel"], "kind": "input", "text": f"手柄 ボタン{o['button']} {'押下' if o.get('pressed') else '離す'}"})
            elif s == "gamepad" and "hat" in o:
                ops.append({"t": o["rel"], "kind": "input", "text": f"手柄 十字 {tuple(o['hat'])} (視角切替)"})
            elif s != "gamepad":
                ops.append({"t": o["rel"], "kind": "input", "text": f"{s} {o.get('cmd', '')} {o.get('key', '')}".strip()})
        for e in self.events:
            ph = e.get("phase")
            txt = f"セッション #{e.get('seq')} {'開始' if ph == 'start' else '終了'}" + (f" ({e.get('reason')})" if e.get("reason") else "")
            ops.append({"t": e["rel"], "kind": "event", "text": txt})
        ops.sort(key=lambda o: o["t"])
        return ops

    # -- queries at time t
    def row_at(self, t: float):
        i = int(np.clip(np.searchsorted(self.st_t, t), 0, len(self.rows) - 1))
        return i, self.rows[i]

    def tele_at(self, t: float):
        if not len(self.tele_t):
            return None
        return int(np.clip(np.searchsorted(self.tele_t, t), 0, len(self.tele_t) - 1))

    def env_at(self, t: float):
        if not len(self.env_t):
            return 0.0, 0.0
        i = int(np.clip(t * 20, 0, len(self.env_t) - 1))
        return float(self.env_mic[i]), float(self.env_rob[i])

    def axes_at(self, t: float):
        if not len(self.pad_t):
            return None
        i = int(np.searchsorted(self.pad_t, t)) - 1
        if i < 0 or t - self.pad_t[i] > 0.6:
            return None
        return self.pad_axes[i]

    def session_state(self, t: float) -> str:
        start = next((e["rel"] for e in self.events if e.get("phase") == "start"), 0.0)
        end = next((e for e in self.events if e.get("phase") == "end"), None)
        if t < start:
            return "開始前"
        if end and t >= end["rel"]:
            return f"終了 ({end.get('reason', '')})"
        i = self.tele_at(t)
        st = self.tele_state[i] if i is not None and i < len(self.tele_state) else "active"
        return {"active": "対話中 (active)", "closing": "終了処理 (closing)", "resetting": "リセット中", "idle": "idle"}.get(st, st or "対話中")

    def active_ops(self, t: float):
        out = {"goto": None, "motion": None, "vel": None, "say": None}
        n = int(np.searchsorted(self.op_t, t, side="right"))
        for o in reversed(self.ops[:n]):
            k = o["kind"]
            if k == "goto" and out["goto"] is None and t - o["t"] <= GOTO_SHOW_S:
                out["goto"] = o
            elif k == "stop" and out["goto"] is None:
                out["goto"] = o
            elif k == "motion" and out["motion"] is None and t - o["t"] <= MOTION_SHOW_S:
                out["motion"] = o
            elif k == "vel" and out["vel"] is None and t <= o["end"] + VEL_TTL:
                out["vel"] = o
            elif k == "say" and out["say"] is None and t <= o["end"] + 0.5:
                out["say"] = o
            if t - o["t"] > GOTO_SHOW_S:
                break
        return out

    def next_op(self, t: float):
        n = int(np.searchsorted(self.op_t, t, side="right"))
        return self.ops[n] if n < len(self.ops) else None


assess = SQ.assess
find_sessions = SQ.find_sessions


# ============================================================================ clock + audio
class Clock:
    """再生時計。音声があれば PortAudio のコールバックが時計を進める (映像は時計を読むだけ = 完全同期)。無ければ壁時計。"""

    def __init__(self):
        self.t = 0.0
        self.playing = False
        self.speed = 1.0
        self.length = 0.0
        self.audio = None
        self.rate = 16000
        self.volume = 0.9
        self.mute = [False, False]          # [L=来場者, R=robot] を消音
        self._pa = self._stream = None
        self.latency = 0.0                  # 出力遅延 (PortAudio 申告) — 画面はこれだけ遅らせて音に合わせる
        self._cb_wall = None                # 直近コールバックの壁時計と、そのバッファ先頭の再生時刻
        self._cb_t = 0.0
        self._buf_s = BUF_FRAMES / 16000.0
        self._last_wall = None

    def set_audio(self, audio, rate, length):
        self.close()
        self.audio, self.rate, self.length = audio, rate, length
        if audio is None or not len(audio):
            return
        try:
            import pyaudio
            self._pa = pyaudio.PyAudio()
            self._stream = self._pa.open(format=pyaudio.paInt16, channels=2, rate=int(rate), output=True,
                                         frames_per_buffer=BUF_FRAMES, stream_callback=self._cb)
            try:
                self.latency = float(self._stream.get_output_latency())
            except Exception:  # noqa: BLE001
                self.latency = 0.0
            self._buf_s = BUF_FRAMES / float(rate)
            self._stream.start_stream()
        except Exception as exc:  # noqa: BLE001
            print(f"[player] 音声出力なし ({exc}) — 時計のみで再生", flush=True)
            self._stream = None

    def _cb(self, _in, n, _ti, _st):
        import pyaudio
        if not self.playing or self.audio is None:
            self._cb_wall = None
            return (bytes(n * 4), pyaudio.paContinue)
        self._cb_wall, self._cb_t = time.monotonic(), self.t
        # 丸めで位置を決める (切り捨てだと浮動小数の誤差で 1 サンプルの重複/欠落が稀に出る)
        idx = np.rint(self.t * self.rate + np.arange(n) * self.speed).astype(np.int64)
        valid = idx < len(self.audio)
        out = np.zeros((n, 2), dtype=np.int16)
        if valid.any():
            out[valid] = (self.audio[idx[valid]] * self.volume).astype(np.int16)
        for ch in (0, 1):
            if self.mute[ch]:
                out[:, ch] = 0
        self.t += n * self.speed / self.rate
        if self.t >= self.length:
            self.t = self.length
            self.playing = False
        return (out.tobytes(), pyaudio.paContinue)

    def display_t(self) -> float:
        """いま耳に届いている音の時刻 (= 画面に出す時刻)。コールバックが作った音は latency 後に鳴り始めるので、
        最新バッファ先頭の時刻 + (経過壁時計 − 出力遅延) を返す。音声が無い/停止中は時計そのまま。"""
        if self._stream is None or not self.playing or self._cb_wall is None:
            return self.t
        el = time.monotonic() - self._cb_wall - self.latency
        return float(np.clip(self._cb_t + el * self.speed, max(0.0, self._cb_t - self._buf_s * self.speed), self.t))

    @property
    def has_audio(self) -> bool:
        return self._stream is not None

    def tick(self):
        now = time.monotonic()
        if self._stream is None and self.playing and self._last_wall is not None:
            self.t = min(self.length, self.t + (now - self._last_wall) * self.speed)
            if self.t >= self.length:
                self.playing = False
        self._last_wall = now

    def seek(self, t: float):
        self.t = float(np.clip(t, 0.0, self.length))
        self._cb_wall = None                # 次のコールバックまで画面が古い位置に留まらないよう、補正の基準を捨てる

    def close(self):
        try:
            if self._stream is not None:
                self._stream.stop_stream(); self._stream.close()
            if self._pa is not None:
                self._pa.terminate()
        except Exception:  # noqa: BLE001
            pass
        self._stream = self._pa = None


# ============================================================================ renderer
class Scene:
    def __init__(self):
        import mujoco
        self.mj = mujoco
        self.m, self.d, self.gb, self.gjadr = SR.build_scene()
        # 主視点は窓に合わせて作り直すので、オフスクリーン描画の上限を先に広げておく (Renderer はこの値までしか作れない)
        self.m.vis.global_.offwidth = max(int(self.m.vis.global_.offwidth), MAX_RENDER_W)
        self.m.vis.global_.offheight = max(int(self.m.vis.global_.offheight), MAX_RENDER_H)
        self.main_size = (MAIN_W, MAIN_H)
        self.r_main = mujoco.Renderer(self.m, MAIN_H, MAIN_W)
        self.r_thumb = mujoco.Renderer(self.m, THUMB_H, THUMB_W)
        self.joint_names = []
        for j in range(self.m.njnt):
            adr = int(self.m.jnt_qposadr[j])
            if 7 <= adr < 36:
                self.joint_names.append((adr, short_joint(self.m.joint(j).name)))
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.view = "user_back"
        self.overview = dict(azimuth=90.0, elevation=-45.0, distance=9.5, lookat=[3.7, 0.6, 0.4])
        self.free = dict(azimuth=135.0, elevation=-25.0, distance=4.0)
        self.fixed = {"ego_view": mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_CAMERA, "ego_view")}
        self.track_init = False
        self.gb_la = None            # 部長の視界カメラの平滑状態 (注視点 / 方位) と直近の再生時刻
        self.gb_az = 0.0
        self.last_t = None

    def set_overview(self, sync):
        tc = (sync or {}).get("third_camera") or {}
        if tc.get("mode", "fixed") == "fixed":
            self.overview = dict(azimuth=tc.get("azimuth", 90.0), elevation=tc.get("elevation", -45.0),
                                 distance=tc.get("distance", 9.5), lookat=list(tc.get("lookat", [3.7, 0.6, 0.4])))

    def set_main_size(self, w: int, h: int):
        """主視点のオフスクリーン描画サイズを変える (大画面の切替 / 窓のサイズ変更)。"""
        w = int(max(64, min(MAX_RENDER_W, w))); h = int(max(36, min(MAX_RENDER_H, h)))
        if (w, h) == self.main_size:
            return
        try:
            self.r_main.close()
        except Exception:  # noqa: BLE001
            pass
        self.r_main = self.mj.Renderer(self.m, h, w)
        self.main_size = (w, h)

    def apply(self, row):
        SR.apply_row(self.m, self.d, self.gb, self.gjadr, row)

    def update_follow(self, t: float):
        """部長の視界カメラを 1 フレーム進める (apply の後、描画の前に毎 tick 1 回)。
        現場の live viewer と同じローパス (30 fps で 1 フレーム 15%)。時刻が飛んだとき (シーク/逆行) は即座に合わせる。"""
        if self.gb >= 0:
            x, y = float(self.d.qpos[self.gb]), float(self.d.qpos[self.gb + 1])
            w, qx, qy, qz = (float(v) for v in self.d.qpos[self.gb + 3:self.gb + 7])
            yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        else:                                   # 部長が居ない記録: robot を代わりに
            x, y = float(self.d.qpos[0]), float(self.d.qpos[1])
            yaw = math.radians(quat_yaw(self.d.qpos[3:7]))
        tgt = np.array([x + GBACK["ahead"] * math.cos(yaw), y + GBACK["ahead"] * math.sin(yaw), GBACK["z"]])
        az = math.degrees(yaw)
        dt = None if self.last_t is None else t - self.last_t
        self.last_t = t
        if self.gb_la is None or dt is None or dt < 0 or dt > 0.5:
            self.gb_la, self.gb_az = tgt, az
            return
        a = 1.0 - (1.0 - GBACK["alpha"]) ** (dt * GBACK["hz"])
        self.gb_la = self.gb_la + a * (tgt - self.gb_la)
        dd = ((az - self.gb_az + 180.0) % 360.0) - 180.0
        self.gb_az = (self.gb_az + a * dd) % 360.0

    def _gback_cam(self, c):
        c.type = self.mj.mjtCamera.mjCAMERA_FREE
        if self.gb_la is not None:
            c.lookat[:] = self.gb_la
            c.azimuth, c.elevation, c.distance = self.gb_az, GBACK["elev"], GBACK["dist"]
        return c

    def _setup_cam(self):
        c = self.cam
        if self.view == "ego_view" and self.fixed.get("ego_view", -1) >= 0:
            c.type = self.mj.mjtCamera.mjCAMERA_FIXED; c.fixedcamid = self.fixed["ego_view"]
            return c
        c.type = self.mj.mjtCamera.mjCAMERA_FREE
        if self.view == "overview":
            o = self.overview
            c.azimuth, c.elevation, c.distance = o["azimuth"], o["elevation"], o["distance"]
            c.lookat[:] = o["lookat"]
        elif self.view == "track":
            if not self.track_init:
                c.azimuth, c.elevation, c.distance = 135.0, -28.0, 5.0
                c.lookat[:] = self.d.qpos[0:3]
                self.track_init = True
            SR.track_third(c, self.d, self.gb)
        elif self.view == "user_back":
            self._gback_cam(c)
        else:
            c.azimuth, c.elevation, c.distance = self.free["azimuth"], self.free["elevation"], self.free["distance"]
            c.lookat[:] = [self.d.qpos[0], self.d.qpos[1], 0.8]
        return c

    def _render(self, rend, cam):
        rend.update_scene(self.d, camera=cam)
        rend.scene.flags[self.mj.mjtRndFlag.mjRND_SHADOW] = False
        rend.scene.flags[self.mj.mjtRndFlag.mjRND_REFLECTION] = False
        return rend.render()

    def render_main(self):
        return self._render(self.r_main, self._setup_cam())

    def render_thumb(self, name):
        if name == "user_back":
            if self.gb_la is None:
                return None
            return self._render(self.r_thumb, self._gback_cam(self.mj.MjvCamera()))
        if name == "overview":
            c = self.mj.MjvCamera(); c.type = self.mj.mjtCamera.mjCAMERA_FREE; o = self.overview
            c.azimuth, c.elevation, c.distance = o["azimuth"], o["elevation"], o["distance"]; c.lookat[:] = o["lookat"]
            return self._render(self.r_thumb, c)
        cid = self.fixed.get(name, -1)
        if cid < 0:
            return None
        c = self.mj.MjvCamera(); c.type = self.mj.mjtCamera.mjCAMERA_FIXED; c.fixedcamid = cid
        return self._render(self.r_thumb, c)

    def orbit(self, daz, delv):
        if self.view != "free":
            self.free = dict(azimuth=float(self.cam.azimuth), elevation=float(self.cam.elevation), distance=float(self.cam.distance))
            self.view = "free"
        self.free["azimuth"] = (self.free["azimuth"] + daz) % 360
        self.free["elevation"] = float(np.clip(self.free["elevation"] + delv, -89, 10))

    def zoom(self, factor):
        if self.view != "free":
            self.orbit(0, 0)
        self.free["distance"] = float(np.clip(self.free["distance"] * factor, 0.8, 30))


def to_pixmap(rgb: np.ndarray) -> QtGui.QPixmap:
    a = np.ascontiguousarray(rgb)
    h, w = a.shape[:2]
    img = QtGui.QImage(a.data, w, h, w * 3, QtGui.QImage.Format.Format_RGB888)
    return QtGui.QPixmap.fromImage(img)       # fromImage はコピーするので a の寿命は気にしなくてよい


# ============================================================================ widgets
class ViewLabel(QtWidgets.QLabel):
    """主視点: ドラッグで回転 / ホイールで距離 / 小窓はクリックで主視点へ。"""
    orbit = QtCore.Signal(float, float)
    zoom = QtCore.Signal(float)
    clicked = QtCore.Signal()

    def __init__(self, w, h, parent=None):
        super().__init__(parent)
        self.setFixedSize(w, h)
        self.setStyleSheet("background:#202020;")
        self._last = None

    def mousePressEvent(self, e):
        self._last = e.position(); self.clicked.emit()

    def mouseMoveEvent(self, e):
        if self._last is not None and e.buttons() & QtCore.Qt.MouseButton.LeftButton:
            d = e.position() - self._last; self._last = e.position()
            self.orbit.emit(-d.x() * 0.4, d.y() * 0.3)

    def wheelEvent(self, e):
        self.zoom.emit(0.9 if e.angleDelta().y() > 0 else 1.1)


class ResizeBox(QtWidgets.QWidget):
    """主視点を入れる箱: サイズが変わったら知らせる (主視点はこの箱に収まる最大の ASPECT 矩形に合わせる)。
    高さは幅から決まる (heightForWidth) ので、通常は主視点のすぐ下に小窓が並び、大画面では空きいっぱいまで広がる。"""
    resized = QtCore.Signal()

    def __init__(self):
        super().__init__()
        sp = QtWidgets.QSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding, QtWidgets.QSizePolicy.Policy.Preferred)
        sp.setHeightForWidth(True); self.setSizePolicy(sp)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, w):
        return int(w / ASPECT)

    def resizeEvent(self, e):
        super().resizeEvent(e); self.resized.emit()


class Timeline(QtWidgets.QWidget):
    """音声包絡 + マーカー + 再生位置。クリック/ドラッグでシーク。"""
    seek = QtCore.Signal(float)
    COLORS = {"goto": "#2fbf4a", "motion": "#f28c28", "stop": "#e03030", "say": "#3b7dd8", "vel": "#9ad0a0",
              "input": "#b48ad6", "event": "#ff40c0", "api": "#999999"}

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(150)
        self.setMaximumHeight(150)
        self.sess = None
        self.t = 0.0
        self._bg = None

    def set_session(self, sess):
        self.sess = sess; self._bg = None; self.update()

    def set_time(self, t):
        self.t = t; self.update()

    def resizeEvent(self, e):
        self._bg = None

    def _x(self, t):
        return t / max(self.sess.length, 1e-3) * self.width()

    def _paint_bg(self):
        W, H = self.width(), self.height()
        pm = QtGui.QPixmap(W, H); pm.fill(QtGui.QColor("#141414"))
        p = QtGui.QPainter(pm)
        s = self.sess
        if s is None:
            p.setPen(QtGui.QColor("#888")); p.drawText(10, 20, "タイムライン (session 未読込)"); p.end()
            return pm
        # レーン配置 (H=160): 指令マーカー 4-18 / vel 帯 20-25 / マイク包絡 28-86 (上向き) / 時間軸 88-104 /
        #                     robot 包絡 106-146 (下向き) / 音声送出帯 148-153
        Y_MARK, Y_VEL, Y_MIC0, Y_AXIS, Y_ROB0, Y_SAY = 4, 20, 86, 96, 106, 148
        if len(s.env_t):
            step = max(1, len(s.env_t) // max(W, 1))
            p.setPen(QtGui.QColor("#9a9a9a"))
            for i in range(0, len(s.env_t), step):
                x = self._x(s.env_t[i]); p.drawLine(QtCore.QPointF(x, Y_MIC0), QtCore.QPointF(x, Y_MIC0 - s.env_mic[i] * 56))
            p.setPen(QtGui.QColor("#3b7dd8"))
            for i in range(0, len(s.env_t), step):
                x = self._x(s.env_t[i]); p.drawLine(QtCore.QPointF(x, Y_ROB0), QtCore.QPointF(x, Y_ROB0 + s.env_rob[i] * 40))
        for o in s.ops:
            k = o["kind"]; x = self._x(o["t"]); col = QtGui.QColor(self.COLORS.get(k, "#888"))
            p.setPen(col); p.setBrush(col)
            if k == "vel":
                p.drawRect(QtCore.QRectF(x, Y_VEL, max(1.0, self._x(o["end"]) - x), 5))
            elif k == "say":
                p.drawRect(QtCore.QRectF(x, Y_SAY, max(1.0, self._x(o["end"]) - x), 5))
            elif k == "event":
                pen = QtGui.QPen(col); pen.setStyle(QtCore.Qt.PenStyle.DashLine); p.setPen(pen); p.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, H))
            elif k == "goto":
                p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(x - 6, Y_MARK), QtCore.QPointF(x + 6, Y_MARK), QtCore.QPointF(x, Y_MARK + 13)]))
            elif k == "motion":
                p.drawRect(QtCore.QRectF(x - 3, Y_MARK, 6, 13))
            elif k == "stop":
                pen = QtGui.QPen(col); pen.setWidth(2); p.setPen(pen); p.drawLine(QtCore.QPointF(x, Y_MARK), QtCore.QPointF(x, Y_MARK + 13))
            elif k == "input":
                p.drawLine(QtCore.QPointF(x, Y_AXIS - 6), QtCore.QPointF(x, Y_AXIS + 6))
        p.setPen(QtGui.QColor("#777"))
        p.drawLine(QtCore.QPointF(0, Y_AXIS), QtCore.QPointF(W, Y_AXIS))
        for t in range(0, int(s.length) + 1, 30):
            x = self._x(t); p.setPen(QtGui.QColor("#777")); p.drawLine(QtCore.QPointF(x, Y_AXIS - 4), QtCore.QPointF(x, Y_AXIS + 4))
            p.setPen(QtGui.QColor("#aaa")); p.drawText(QtCore.QPointF(x + 3, Y_AXIS + 15), fmt_t(t)[:5])

        def tag(text, y, color):
            fm = p.fontMetrics(); r = QtCore.QRectF(4, y - fm.ascent() - 2, fm.horizontalAdvance(text) + 8, fm.height() + 3)
            p.fillRect(r, QtGui.QColor(0, 0, 0, 150)); p.setPen(QtGui.QColor(color)); p.drawText(QtCore.QPointF(8, y), text)
        tag("来場者 (マイク音量)", 44, "#dddddd")
        tag("robot 音声", Y_ROB0 + 30, "#8fbaff")
        p.end()
        return pm

    def paintEvent(self, e):
        if self._bg is None or self._bg.size() != self.size():
            self._bg = self._paint_bg()
        p = QtGui.QPainter(self)
        p.drawPixmap(0, 0, self._bg)
        if self.sess is not None:
            x = self._x(self.t)
            pen = QtGui.QPen(QtGui.QColor("#ffffff")); pen.setWidth(2); p.setPen(pen)
            p.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, self.height()))
        p.end()

    def mousePressEvent(self, e):
        self._seek(e)

    def mouseMoveEvent(self, e):
        if e.buttons() & QtCore.Qt.MouseButton.LeftButton:
            self._seek(e)

    def _seek(self, e):
        if self.sess is not None:
            self.seek.emit(float(np.clip(e.position().x() / max(self.width(), 1), 0, 1)) * self.sess.length)


class Meters(QtWidgets.QWidget):
    """音量 (来場者/robot) と手柄スティック。小窓の行の右端に入る (幅 ~210 px でも収まるよう、円の下に転向バー)。"""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(200, THUMB_H)
        self.mic = self.rob = 0.0
        self.axes = None

    def set_values(self, mic, rob, axes):
        self.mic, self.rob, self.axes = mic, rob, axes; self.update()

    def paintEvent(self, e):
        p = QtGui.QPainter(self); W, H = self.width(), self.height()
        p.fillRect(self.rect(), QtGui.QColor("#181818"))
        w1 = max(90, int(W * 0.5))                           # 左: 音量バー 2 本 + 手柄の数値
        p.setPen(QtGui.QColor("#ddd")); p.drawText(6, 16, "音量 来場者 (L)")
        p.fillRect(QtCore.QRectF(6, 22, (w1 - 12) * self.mic, 14), QtGui.QColor("#bbbbbb" if self.mic < SPEECH_THR else "#ffffff"))
        p.setPen(QtGui.QColor("#ddd")); p.drawText(6, 58, "音量 robot (R)")
        p.fillRect(QtCore.QRectF(6, 64, (w1 - 12) * self.rob, 14), QtGui.QColor("#3b7dd8" if self.rob < SPEECH_THR else "#79b0ff"))
        p.drawText(6, 104, "手柄 (部長操作)")
        r = max(16, min(40, (W - w1 - 16) // 2, H // 2 - 22))   # 右: スティック円、下に転向バー
        cx, cy = w1 + 8 + r, r + 8
        p.setPen(QtGui.QColor("#666")); p.setBrush(QtCore.Qt.BrushStyle.NoBrush); p.drawEllipse(QtCore.QPointF(cx, cy), r, r)
        by = cy + r + 14; p.drawLine(cx, by - 7, cx, by + 7); half = max(10, min(60, W - cx - 8, cx - w1 - 6))
        p.drawLine(cx - half, by, cx + half, by)
        if self.axes is not None:
            ax = self.axes
            p.setBrush(QtGui.QColor("#b48ad6")); p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.drawEllipse(QtCore.QPointF(cx + ax[0] * r, cy + ax[1] * r), 6, 6)
            p.fillRect(QtCore.QRectF(cx, by - 5, ax[2] * half, 10), QtGui.QColor("#b48ad6"))
            p.setPen(QtGui.QColor("#ccc")); p.drawText(6, 122, f"x {ax[0]:+.2f} y {ax[1]:+.2f}"); p.drawText(6, 140, f"転向 {ax[2]:+.2f}")
        else:
            p.setPen(QtGui.QColor("#777")); p.drawText(6, 122, "(入力なし)")
        p.end()


# ============================================================================ main window
class Player(QtWidgets.QMainWindow):
    VIEWS = [("部長の視界 (来場者の画面)", "user_back"), ("俯瞰固定 (録画と同じ)", "overview"), ("追跡", "track"),
             ("robot 一人称", "ego_view"), ("自由 (マウス)", "free")]
    PRIMARY = ("user_back", "overview", "ego_view")      # 小窓 = このうち主視点でない 2 つ
    THUMB_LABEL = {"user_back": "部長の視界 (来場者の画面)", "overview": "俯瞰固定 (録画と同じ)", "ego_view": "robot 一人称"}

    def __init__(self, start_path=None):
        super().__init__()
        self.setWindowTitle("DSLC8 Session Player — 対話セッション再現")
        self.resize(1720, 1000)
        self.setAcceptDrops(True)
        self.scene = None
        self.sess = None
        self.clock = Clock()
        self.dragging = False
        self._op_index = -1
        self._found = []
        self._fit_pending = None            # 主視点の描画サイズ変更の保留 (窓のサイズ変更中に毎回作り直さない)
        self._view = "user_back"            # 主視点 (scene 生成前に選ばれても覚えておく)
        self.thumb_views = []
        self._fit_at = 0.0
        self._build_ui()
        self.timer = QtCore.QTimer(self); self.timer.timeout.connect(self._tick); self.timer.start(TICK_MS)
        self.status("フォルダ (session または logs-X) をこの窓へドロップ、または「開く…」。完全なログがあれば自動で再現します。")
        if start_path:
            QtCore.QTimer.singleShot(100, lambda: self.open_path(start_path))

    # -- UI
    def _build_ui(self):
        cw = QtWidgets.QWidget(); self.setCentralWidget(cw)
        root = QtWidgets.QVBoxLayout(cw); root.setContentsMargins(6, 2, 6, 2); root.setSpacing(3)
        top = QtWidgets.QHBoxLayout(); root.addLayout(top)
        b = QtWidgets.QPushButton("開く…"); b.clicked.connect(self._open_dialog); top.addWidget(b)
        self.lbl_title = QtWidgets.QLabel("(session 未読込)"); f = self.lbl_title.font(); f.setBold(True); f.setPointSize(12); self.lbl_title.setFont(f)
        top.addWidget(self.lbl_title); self.lbl_info = QtWidgets.QLabel(""); top.addWidget(self.lbl_info, 1)
        # 長い文字列 (パス等) が窓の最小幅を押し広げないように: 空きに合わせて切れる
        self.lbl_info.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        self.btn_big = QtWidgets.QPushButton("⛶ 大画面 (右パネルを隠す)  F"); self.btn_big.setCheckable(True)
        self.btn_big.setToolTip("右側のパネルを全部隠し、主視点を空きいっぱいに拡大する。もう一度押す (またはキー F) と戻る")
        self.btn_big.toggled.connect(self._set_big); top.addWidget(self.btn_big)

        body = QtWidgets.QHBoxLayout(); root.addLayout(body, 1)
        # left: sessions (縦いっぱいに一覧)
        left = QtWidgets.QVBoxLayout(); body.addLayout(left)
        self.lbl_list = QtWidgets.QLabel("完全な session (ドロップしたフォルダ内)"); left.addWidget(self.lbl_list)
        self.lst = QtWidgets.QListWidget(); self.lst.setFixedWidth(LEFT_W); self.lst.currentRowChanged.connect(self._on_select_session)
        left.addWidget(self.lst, 1)
        self.chk_all = QtWidgets.QCheckBox("不完全な session も表示"); self.chk_all.setToolTip(
            "既定では 予定時間を完走 (time_over) し、来場者と robot の両方が十分に話した session だけを並べる。\n"
            "チェックすると途中終了・無応答・テストの session も (理由つきで) 並ぶ。")
        self.chk_all.toggled.connect(self._refill_list); left.addWidget(self.chk_all)
        # center: 主視点 (箱の空きに合わせて拡大縮小。縦横比は来場者の画面と同じ ASPECT) + その下に小窓
        center = QtWidgets.QVBoxLayout(); body.addLayout(center, 1)
        vb = QtWidgets.QHBoxLayout(); center.addLayout(vb)
        self.view_group = QtWidgets.QButtonGroup(self)
        for i, (label, v) in enumerate(self.VIEWS):
            rb = QtWidgets.QRadioButton(f"{i + 1}: {label}"); rb.setProperty("view", v)
            self.view_group.addButton(rb, i); vb.addWidget(rb)
            if v == "user_back":
                rb.setChecked(True)
        vb.addStretch(1)
        self.view_group.idClicked.connect(lambda i: self.set_view(self.VIEWS[i][1]))
        self.main_box = ResizeBox(); self.main_box.setMinimumSize(320, int(320 / ASPECT))
        center.addWidget(self.main_box, 1)
        # 主視点はレイアウトに入れず箱の中に手で置く (固定サイズをレイアウトに伝えると窓の最小幅が膨らみ、元に戻せなくなる)
        self.main_view = ViewLabel(MAIN_W, MAIN_H, parent=self.main_box); self.main_view.setScaledContents(True)
        self.main_box.resized.connect(self._fit_main)
        self.main_view.orbit.connect(self._orbit); self.main_view.zoom.connect(self._zoom)
        self.overlay = QtWidgets.QLabel(self.main_view); self.overlay.move(8, 6)
        self.overlay.setStyleSheet("color:#ffff80; background:rgba(0,0,0,110); padding:2px 6px; font-weight:bold;")
        # 小窓: 主視点以外の 2 つ (部長の視界 / 俯瞰固定 / robot 一人称, 来場者の画面比) + 音量・手柄。「大画面」では隠れる
        self.thumb_row = QtWidgets.QWidget(); th = QtWidgets.QHBoxLayout(self.thumb_row); th.setContentsMargins(0, 0, 0, 0)
        self.thumb_slots = []
        for k in range(2):
            col = QtWidgets.QVBoxLayout(); lb = QtWidgets.QLabel(""); col.addWidget(lb)
            lab = ViewLabel(THUMB_W, THUMB_H); lab.clicked.connect(lambda k=k: self._thumb_clicked(k)); col.addWidget(lab)
            th.addLayout(col); self.thumb_slots.append((lb, lab))
        self.meters = Meters(); th.addWidget(self.meters, 1)
        center.addWidget(self.thumb_row, 0); center.addStretch(1)
        self._update_thumbs()
        # right: panels (「大画面」でまとめて隠せるように 1 つの widget に入れる)
        self.right_panel = QtWidgets.QWidget(); right = QtWidgets.QVBoxLayout(self.right_panel)
        right.setContentsMargins(0, 0, 0, 0); body.addWidget(self.right_panel)
        self.txt_session = self._panel(right, "セッション", 6)
        self.txt_robot = self._panel(right, "robot", 8)
        self.txt_user = self._panel(right, "部長 (user model = 来場者)", 6)
        jf = QtWidgets.QGroupBox("robot 関節 (deg)"); jg = QtWidgets.QGridLayout(jf); jg.setSpacing(1); jg.setContentsMargins(6, 2, 6, 2); right.addWidget(jf)
        self.joint_labels = []
        mono = QtGui.QFont("Monospace"); mono.setStyleHint(QtGui.QFont.StyleHint.TypeWriter); mono.setPointSize(8)
        for i in range(29):
            lb = QtWidgets.QLabel(""); lb.setFont(mono); jg.addWidget(lb, i // 4, i % 4); self.joint_labels.append(lb)
        lf = QtWidgets.QGroupBox("操作ログ (API 指令 / イベント / 手柄 — 行クリックでその時刻へ)"); lv = QtWidgets.QVBoxLayout(lf); lv.setContentsMargins(4, 2, 4, 2)
        self.oplist = QtWidgets.QListWidget(); self.oplist.setFont(mono); self.oplist.itemClicked.connect(self._on_op_click)
        lv.addWidget(self.oplist); right.addWidget(lf, 1)
        for w in (self.txt_session, self.txt_robot, self.txt_user, jf, lf):
            w.setMinimumWidth(640)
        # bottom: timeline + transport
        self.tl = Timeline(); self.tl.seek.connect(self.seek); root.addWidget(self.tl)
        legend = QtWidgets.QLabel(
            "<b>タイムライン</b>&nbsp; 上段 = 来場者マイク音量 (灰) ／ 下段 = robot 音声 (青) ／ クリック・ドラッグで移動 &nbsp;&nbsp;│&nbsp;&nbsp; "
            "<span style='color:#2fbf4a'><b>▲</b> goto (移動指令)</span>&nbsp;&nbsp; <span style='color:#f28c28'><b>■</b> 動作 (手振り)</span>&nbsp;&nbsp; "
            "<span style='color:#e03030'><b>│</b> stop</span>&nbsp;&nbsp; <span style='color:#5fa868'><b>▬</b> vel 速度指令 (上の帯)</span>&nbsp;&nbsp; "
            "<span style='color:#3b7dd8'><b>▬</b> 音声送出 (下の帯)</span>&nbsp;&nbsp; <span style='color:#9a6ccf'><b>│</b> 手柄ボタン / 十字</span>&nbsp;&nbsp; "
            "<span style='color:#e03aa8'><b>┆</b> セッション開始 / 終了</span>")
        legend.setTextFormat(QtCore.Qt.TextFormat.RichText); legend.setWordWrap(True); root.addWidget(legend)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal); self.slider.setRange(0, 1000)
        self.slider.sliderPressed.connect(lambda: setattr(self, "dragging", True))
        self.slider.sliderReleased.connect(self._slider_released)
        self.slider.sliderMoved.connect(lambda v: self.seek(v / 1000 * (self.sess.length if self.sess else 0)))
        root.addWidget(self.slider)
        tr = QtWidgets.QHBoxLayout(); root.addLayout(tr)
        for text, fn in (("⏮ 先頭", lambda: self.seek(0.0)), ("−5s", lambda: self.step(-5))):
            b = QtWidgets.QPushButton(text); b.clicked.connect(fn); tr.addWidget(b)
        self.btn_play = QtWidgets.QPushButton("▶ 再生"); self.btn_play.setFixedWidth(110); self.btn_play.clicked.connect(self.toggle_play); tr.addWidget(self.btn_play)
        b = QtWidgets.QPushButton("+5s"); b.clicked.connect(lambda: self.step(+5)); tr.addWidget(b)
        tr.addWidget(QtWidgets.QLabel("  速度"))
        self.speed_group = QtWidgets.QButtonGroup(self)
        for i, s in enumerate(("0.5", "1", "2")):
            rb = QtWidgets.QRadioButton(f"{s}×"); rb.setChecked(s == "1"); self.speed_group.addButton(rb, i); tr.addWidget(rb)
        self.speed_group.idClicked.connect(lambda i: setattr(self.clock, "speed", (0.5, 1.0, 2.0)[i]))
        self.lbl_time = QtWidgets.QLabel("00:00.0 / 00:00.0"); f = QtGui.QFont("Monospace"); f.setPointSize(12); self.lbl_time.setFont(f)
        tr.addWidget(self.lbl_time); tr.addStretch(1)
        tr.addWidget(QtWidgets.QLabel("音声:"))
        self.cmb_audio = QtWidgets.QComboBox(); self.cmb_audio.setMinimumWidth(330); tr.addWidget(self.cmb_audio)
        self.cmb_audio.currentIndexChanged.connect(self._change_audio)
        self.cmb_ch = QtWidgets.QComboBox(); self.cmb_ch.addItems(["両方 (L=来場者 R=robot)", "来場者のみ", "robot のみ"]); tr.addWidget(self.cmb_ch)
        self.cmb_ch.currentIndexChanged.connect(lambda i: setattr(self.clock, "mute", [i == 2, i == 1]))
        self.lbl_audio = QtWidgets.QLabel(""); tr.addWidget(self.lbl_audio, 1)
        self.lbl_audio.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        # shortcuts
        for key, fn in (("Space", self.toggle_play), ("Left", lambda: self.step(-5)), ("Right", lambda: self.step(+5)),
                        ("Home", lambda: self.seek(0.0)), ("F", self.btn_big.toggle)):
            QtGui.QShortcut(QtGui.QKeySequence(key), self, activated=fn)
        for i, (_, v) in enumerate(self.VIEWS):
            QtGui.QShortcut(QtGui.QKeySequence(str(i + 1)), self, activated=lambda v=v: self.set_view(v))

    def _set_big(self, on: bool):
        """右側のパネルを全部隠す ⇄ 戻す。主視点は空きに合わせて次のフィットで拡大/縮小される。"""
        self.right_panel.setVisible(not on); self.thumb_row.setVisible(not on)
        self.btn_big.setText(("⊡ 元に戻す (右パネルを表示)  F" if on else "⛶ 大画面 (右パネルを隠す)  F"))
        QtCore.QTimer.singleShot(0, self._fit_main)

    def _fit_main(self):
        """主視点の表示サイズ = 箱に収まる最大の ASPECT 矩形。描画サイズの変更は少し待ってから (tick で) 反映する。"""
        box = self.main_box.size()
        aw, ah = max(box.width(), 320), max(box.height(), int(320 / ASPECT))
        w = min(aw, int(ah * ASPECT)); h = int(w / ASPECT)
        w, h = (w // 2) * 2, (h // 2) * 2
        if (w, h) != (self.main_view.width(), self.main_view.height()):
            self.main_view.setFixedSize(w, h)
        self.main_view.move(max(0, (box.width() - w) // 2), 0)
        if self.scene and (w, h) != self.scene.main_size:
            self._fit_pending = (w, h); self._fit_at = time.monotonic()

    def _panel(self, layout, title, lines):
        g = QtWidgets.QGroupBox(title); v = QtWidgets.QVBoxLayout(g); v.setContentsMargins(4, 2, 4, 2)
        t = QtWidgets.QPlainTextEdit(); t.setReadOnly(True)
        f = QtGui.QFont("Monospace"); f.setStyleHint(QtGui.QFont.StyleHint.TypeWriter); f.setPointSizeF(8.5); t.setFont(f)
        # 日本語グリフ混在だと実際の行高が lineSpacing より数 px 大きくなるので余裕を持たせる
        t.setFixedHeight(int(lines * (QtGui.QFontMetrics(f).lineSpacing() + 2.5) + 16)); t.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        t.document().setDocumentMargin(3)
        t.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        t.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        v.addWidget(t); layout.addWidget(g)
        return t

    def status(self, s):
        self.statusBar().showMessage(s)

    # -- drag & drop
    def dragEnterEvent(self, e):
        if e.mimeData().hasUrls():
            e.acceptProposedAction()

    def dropEvent(self, e):
        urls = [u.toLocalFile() for u in e.mimeData().urls() if u.isLocalFile()]
        if urls:
            self.open_path(urls[0])

    # -- loading
    def _open_dialog(self):
        p = QtWidgets.QFileDialog.getExistingDirectory(self, "session フォルダ (または親フォルダ) を選択")
        if p:
            self.open_path(p)

    def open_path(self, path):
        found = find_sessions(path)
        if not found:
            self.status(f"完全なログが見つかりません (manifest.json + state.jsonl が必要): {path} — 何もしません")
            return
        self.status(f"判定中… {len(found)} 件"); QtWidgets.QApplication.processEvents()
        self._all = [(p, assess(p)) for p in found]
        self._direct = len(found) == 1 and Session.is_complete(str(Path(path) if Path(path).is_dir() else Path(path).parent)) \
            and Path(found[0]).resolve() == (Path(path) if Path(path).is_dir() else Path(path).parent).resolve()
        n_ok = sum(a["ok"] for _, a in self._all)
        if not self._direct and n_ok == 0 and not self.chk_all.isChecked():
            self._found = []
            self.lst.blockSignals(True); self.lst.clear(); self.lst.blockSignals(False)
            self.status(f"完全な対話 session がありません ({len(found)} 件は途中終了/無応答/テスト): {path} — 何もしません"
                        "  (「不完全な session も表示」で確認可)")
            return
        self._refill_list()
        if self._found:
            self.load_session(self._found[0])

    def _refill_list(self):
        """左欄を埋める: 既定は完全な session だけ、チェックで全部 (理由つき)。"""
        if not hasattr(self, "_all"):
            return
        show_all = self.chk_all.isChecked() or getattr(self, "_direct", False)
        items = [(p, a) for p, a in self._all if show_all or a["ok"]]
        self._found = [p for p, _ in items]
        n_ok = sum(a["ok"] for _, a in self._all)
        self.lbl_list.setText(f"完全な session {n_ok} / 全 {len(self._all)}")
        self.lst.blockSignals(True); self.lst.clear()
        self._rows = []                      # 行 → session パス (見出し行は None)
        groups = sorted({Path(p).parents[1].name for p, _ in items})
        last_group = None
        for p, a in items:
            grp = Path(p).parents[1].name
            if len(groups) > 1 and grp != last_group:   # 複数フォルダ分 → 見出し行で区切る (名前には何も付けない)
                hd = QtWidgets.QListWidgetItem(f"── {grp} ──")
                hd.setFlags(QtCore.Qt.ItemFlag.NoItemFlags); hd.setForeground(QtGui.QColor("#555"))
                f = hd.font(); f.setBold(True); hd.setFont(f)
                self.lst.addItem(hd); self._rows.append(None); last_group = grp
            # 1 行目 = 時間帯 (開始–終了) と所要時間、2 行目 = フォルダ名
            t0s = a["t0_iso"][11:19] if len(a["t0_iso"]) >= 19 else "--:--:--"
            t1s = a.get("t_end_iso", "")[11:19] if len(a.get("t_end_iso", "")) >= 19 else ""
            if not t1s and len(a["t0_iso"]) >= 19:
                try:
                    import datetime as _dt
                    t1s = (_dt.datetime.fromisoformat(a["t0_iso"][:23]) + _dt.timedelta(seconds=a["duration"])).strftime("%H:%M:%S")
                except Exception:  # noqa: BLE001
                    t1s = ""
            dur = f"{int(a['duration'] // 60)}:{int(a['duration'] % 60):02d}"
            txt = f"{t0s} – {t1s or '?'}   {dur}" + ("" if a["ok"] else "   ✗") + f"\n{Path(p).name}"
            it = QtWidgets.QListWidgetItem(txt)
            it.setToolTip(f"{a['t0_iso']}  {a['duration']:.1f}s  終了 {a['end_reason']}\n来場者 発話 {a['mic_s']:.0f}s / robot 発話 {a['robot_s']:.0f}s\n"
                          + ("完全な対話 session" if a["ok"] else "除外理由: " + "; ".join(a["reasons"])))
            if not a["ok"]:
                it.setForeground(QtGui.QColor("#888"))
            self.lst.addItem(it); self._rows.append(p)
        cur = next((i for i, p in enumerate(self._rows) if p is not None and self.sess and p == self.sess.dir),
                   next((i for i, p in enumerate(self._rows) if p is not None), -1))
        self.lst.setCurrentRow(cur); self.lst.blockSignals(False)
        self.status(f"完全な対話 session {n_ok} 件 / 見つかった session {len(self._all)} 件" + ("" if show_all else "  (完全なものだけ表示)"))

    def _on_select_session(self, row):
        rows = getattr(self, "_rows", [])
        if 0 <= row < len(rows) and rows[row] is not None:
            p = rows[row]
            if not self.sess or p != self.sess.dir:
                self.load_session(p)

    def load_session(self, d):
        self.clock.playing = False
        self.status(f"読み込み中… {d}")
        QtWidgets.QApplication.processEvents()
        try:
            if self.scene is None:
                self.scene = Scene(); self.scene.view = self._view
                self._fit_main()
                if self._fit_pending:
                    self.scene.set_main_size(*self._fit_pending); self._fit_pending = None
            sess = Session(d)
        except Exception as exc:  # noqa: BLE001
            self.status(f"読み込み失敗: {exc}")
            return
        self.sess = sess
        self.scene.set_overview(sess.sync); self.scene.track_init = False
        self.scene.gb_la = None; self.scene.last_t = None
        self.clock.set_audio(sess.audio, sess.rate, sess.length); self.clock.seek(0.0)
        self.cmb_audio.blockSignals(True); self.cmb_audio.clear()
        for _, label in sess.variants:
            self.cmb_audio.addItem(label)
        self.cmb_audio.setCurrentIndex(0); self.cmb_audio.blockSignals(False)
        self._audio_label()
        m = sess.man
        self.lbl_title.setText(sess.name)
        self.lbl_info.setText(f"{m.get('t0_iso', '')}   {sess.duration:.1f}s   終了: {m.get('end_reason', '?')}   host {m.get('host', '?')}   "
                              f"state {len(sess.rows)} 行   API {len(sess.api)}   入力 {len(sess.inputs)}   {sess.dir}")
        self.oplist.clear()
        for o in sess.ops:
            it = QtWidgets.QListWidgetItem(f"{fmt_t(o['t'])}  {o['text']}")
            it.setForeground(QtGui.QColor(Timeline.COLORS.get(o["kind"], "#000")))
            self.oplist.addItem(it)
        self._op_index = -1
        self.tl.set_session(sess)
        self.status(f"読み込み完了: {d}")
        self.clock.playing = True
        self._update_play_btn()

    # -- audio source
    def _audio_label(self):
        s = self.sess
        if s is None:
            self.lbl_audio.setText(""); return
        if s.audio is None:
            self.lbl_audio.setText("音声なし"); return
        fx = s.rob_fix
        zero = f"零挿入 {fx.get('runs', 0)} 箇所 ({fx.get('samples', 0) / 16:.0f} ms)" if fx.get("runs") else "零挿入なし"
        hole = f"切れ目 {fx.get('holes', 0)} 箇所 (硬い切り口 {fx.get('hard_edges', 0)})"
        if s.variant == "auto":
            txt = f"robot 音声: {zero} を修復 / {hole} はそのまま"
        elif s.variant == "declick":
            txt = f"robot 音声: {zero} を修復 / {hole} の両端を 5ms フェード"
        elif s.variant == "plcfill":
            txt = f"robot 音声: {zero} を修復 / {hole} を人工音で穴埋め"
        elif s.variant in ("raw", "orig"):
            txt = f"robot 音声: 無加工 ({zero}, {hole})"
        else:
            txt = "動画トラックの音声 (作成当時のまま)"
        if not self.clock.has_audio:
            txt += " / 出力装置なし→時計のみ"
        self.lbl_audio.setText(txt)

    def _change_audio(self, i):
        if not self.sess or not (0 <= i < len(self.sess.variants)):
            return
        was, t = self.clock.playing, self.clock.t
        self.clock.playing = False
        self.sess.set_variant(self.sess.variants[i][0])
        self.clock.set_audio(self.sess.audio, self.sess.rate, self.sess.length)
        self.clock.seek(t); self.clock.playing = was
        self.tl.set_session(self.sess)
        self._audio_label()

    # -- transport
    def toggle_play(self):
        if not self.sess:
            return
        if not self.clock.playing and self.clock.t >= self.clock.length - 0.05:
            self.clock.seek(0.0)
        self.clock.playing = not self.clock.playing
        self._update_play_btn()

    def _update_play_btn(self):
        self.btn_play.setText("⏸ 一時停止" if self.clock.playing else "▶ 再生")

    def seek(self, t):
        self.clock.seek(float(t))

    def step(self, dt):
        self.clock.seek(self.clock.t + dt)

    def _slider_released(self):
        self.seek(self.slider.value() / 1000 * (self.sess.length if self.sess else 0))
        self.dragging = False

    def set_view(self, v):
        self._view = v
        if self.scene:
            self.scene.view = v; self.scene.track_init = False
        for i, (_, vv) in enumerate(self.VIEWS):
            if vv == v:
                self.view_group.button(i).setChecked(True)
        self._update_thumbs()

    def _update_thumbs(self):
        """小窓 = 部長の視界 / 俯瞰固定 / robot 一人称 のうち主視点でない 2 つ。"""
        self.thumb_views = [v for v in self.PRIMARY if v != self._view][:2]
        for (lb, lab), v in zip(self.thumb_slots, self.thumb_views):
            lb.setText(self.THUMB_LABEL[v] + " (クリックで主視点)")

    def _thumb_clicked(self, k):
        if k < len(self.thumb_views):
            self.set_view(self.thumb_views[k])

    def _orbit(self, daz, delv):
        if self.scene:
            self.scene.orbit(daz, delv); self.set_view("free")

    def _zoom(self, f):
        if self.scene:
            self.scene.zoom(f); self.set_view("free")

    def _on_op_click(self, item):
        row = self.oplist.row(item)
        if self.sess and 0 <= row < len(self.sess.ops):
            self.seek(self.sess.ops[row]["t"])

    # -- per-tick
    def _tick(self):
        try:
            self._tick_inner()
        except Exception as exc:  # noqa: BLE001
            self.status(f"更新エラー: {exc}")

    def _tick_inner(self):
        self.clock.tick()
        if not self.sess or not self.scene:
            return
        s, t = self.sess, self.clock.display_t()     # 画面は「いま鳴っている音」の時刻に合わせる
        if not self.dragging:
            self.slider.blockSignals(True); self.slider.setValue(int(t / max(s.length, 1e-3) * 1000)); self.slider.blockSignals(False)
        self.lbl_time.setText(f"{fmt_t(t)} / {fmt_t(s.length)}    残り {fmt_t(max(0.0, s.plan_s - t))}")
        self.tl.set_time(t)
        if not self.clock.playing and self.btn_play.text().startswith("⏸"):
            self._update_play_btn()
        i, row = s.row_at(t)
        self.scene.apply(row)
        self.scene.update_follow(t)
        if self._fit_pending and time.monotonic() - self._fit_at > 0.15:
            self.scene.set_main_size(*self._fit_pending); self._fit_pending = None
        self.main_view.setPixmap(to_pixmap(self.scene.render_main()))
        label = next((lb for lb, v in self.VIEWS if v == self.scene.view), "")
        self.overlay.setText(f"{s.name}   {fmt_t(t)}   視点: {label}"); self.overlay.adjustSize()
        for (_, lab), name in zip(self.thumb_slots, self.thumb_views):
            im = self.scene.render_thumb(name)
            if im is not None:
                lab.setPixmap(to_pixmap(im))
        self._update_panels(t, i, row)

    def _update_panels(self, t, i, row):
        s = self.sess
        rq, gq = row["rq"], row.get("gq")
        mic, rob = s.env_at(t)
        act = s.active_ops(t)
        meta = s.man.get("meta") or {}
        self.txt_session.setPlainText(
            f"状態   : {s.session_state(t)}\n"
            f"経過   : {fmt_t(t)}   残り {fmt_t(max(0.0, s.plan_s - t))} / 予定 {s.plan_s:.0f}s   実長 {s.duration:.1f}s ({s.man.get('end_reason', '?')})\n"
            f"開始   : {s.man.get('t0_iso', '')}  #{s.man.get('seq', '?')}  table {meta.get('table')}  vol {meta.get('vol')}\n"
            f"発話   : 来場者 {'●' if mic > SPEECH_THR else '○'} {mic:4.2f}   robot {'●' if rob > SPEECH_THR else '○'} {rob:4.2f}\n"
            f"記録   : state {len(s.rows)} 行 ({len(s.rows) / max(float(s.st_t[-1]), 1e-3):.1f}Hz)  telemetry {len(s.tele_t)}  API {len(s.api)}  入力 {len(s.inputs)}  操作 {len(s.ops)}\n"
            f"判定   : {'完全な対話 session' if s.quality['ok'] else '不完全: ' + '; '.join(s.quality['reasons'])}"
            f"  (来場者 発話 {s.quality['mic_s']:.0f}s / robot 発話 {s.quality['robot_s']:.0f}s)")
        yaw = quat_yaw(rq[3:7])
        ti = s.tele_at(t)
        rpy = s.tele_rpy[ti] if ti is not None else (0.0, 0.0, 0.0)
        g, mo, ve, sa = act["goto"], act["motion"], act["vel"], act["say"]
        if g is None:
            goto_s = "—"
        elif g["kind"] == "stop":
            goto_s = "stop 済 (停止)"
        else:
            tx, ty = g["target"]
            goto_s = f"({tx:.1f}, {ty:.1f}) へ移動中  {t - g['t']:.1f}s 経過  残距離 {math.hypot(tx - rq[0], ty - rq[1]):.2f}m"
        motion_s = f"● {mo['name']}  ({t - mo['t']:.1f}s)" if mo else "—"
        vel_s = f"● vx {ve['v'][0]:+.2f}  vy {ve['v'][1]:+.2f}  wz {ve['v'][2]:+.2f}" if ve else "—"
        say_s = ("● " + sa["text"][:36]) if sa else "—"
        nxt = s.next_op(t)
        nxt_s = f"+{nxt['t'] - t:4.1f}s  {nxt['text'][:48]}" if nxt else "—"
        c = s.counts
        self.txt_robot.setPlainText(
            f"位置   : x {rq[0]:+6.2f}  y {rq[1]:+6.2f}  z {rq[2]:5.2f}   向き {yaw:+6.1f}°   速度 {s.r_speed[i]:4.2f} m/s\n"
            f"姿勢   : roll {math.degrees(rpy[0]):+5.1f}°  pitch {math.degrees(rpy[1]):+5.1f}°  (telemetry)\n"
            f"発話   : {'● 発話中' if rob > SPEECH_THR else '○'}   音声送出: {say_s}\n"
            f"goto   : {goto_s}\n"
            f"動作   : {motion_s}\n"
            f"vel    : {vel_s}\n"
            f"指令数 : goto {c['goto']}  動作 {c['motion']}  stop {c['stop']}  vel {c['vel']} 塊  音声送出 {c['say']} 塊\n"
            f"次     : {nxt_s}")
        for (adr, name), lb in zip(self.scene.joint_names, self.joint_labels):
            lb.setText(f"{name:<11s}{math.degrees(rq[adr]):+6.1f}")
        ax = s.axes_at(t)
        if gq and len(gq) >= 7:
            gyaw = quat_yaw(gq[3:7])
            neck_p, neck_y = (math.degrees(gq[7]), math.degrees(gq[8])) if len(gq) >= 9 else (0.0, 0.0)
            dist = math.hypot(gq[0] - rq[0], gq[1] - rq[1])
            limbs = " ".join(f"{math.degrees(v):+4.0f}" for v in gq[9:17]) if len(gq) >= 17 else "—"
            pad_s = "—" if ax is None else f"左スティック x {ax[0]:+.2f} y {ax[1]:+.2f}   転向 {ax[2]:+.2f}"
            n_pad = sum(o.get("source") == "gamepad" for o in s.inputs)
            self.txt_user.setPlainText(
                f"位置   : x {gq[0]:+6.2f}  y {gq[1]:+6.2f}   向き {gyaw:+6.1f}°   速度 {s.g_speed[i]:4.2f} m/s   距離(robot) {dist:4.2f}m\n"
                f"頭     : pitch {neck_p:+5.1f}°  yaw {neck_y:+5.1f}°\n"
                f"発話   : {'● 発話中 (マイク)' if mic > SPEECH_THR else '○'}\n"
                f"手柄   : {pad_s}\n"
                f"腕脚   : {limbs}  (hip/knee L,R  sho L,R  elb L,R)\n"
                f"入力数 : 手柄 {n_pad}  その他 {len(s.inputs) - n_pad}")
        else:
            self.txt_user.setPlainText("部長の状態がこの行に記録されていません")
        self.meters.set_values(mic, rob, ax)
        n = int(np.searchsorted(s.op_t, t, side="right")) - 1 if len(s.op_t) else -1
        if n != self._op_index:
            self._op_index = n
            self.oplist.blockSignals(True)
            self.oplist.setCurrentRow(n if n >= 0 else -1)
            if n >= 0:
                self.oplist.scrollToItem(self.oplist.item(n), QtWidgets.QAbstractItemView.ScrollHint.PositionAtCenter)
            self.oplist.blockSignals(False)

    def closeEvent(self, e):
        self.timer.stop(); self.clock.close(); e.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = Player(sys.argv[1] if len(sys.argv) > 1 else None)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
