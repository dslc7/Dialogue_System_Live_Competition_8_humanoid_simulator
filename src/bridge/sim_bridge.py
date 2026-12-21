#!/usr/bin/env python3
"""sim_bridge.py — **シミュレータを実機ブリッジと同じ顔にする** (新規・既存無改変)。

別 PC の参賽者プログラム (実機用と同一コード) がこの PC の sim を操れるように、
実機ブリッジ (real_bridge.py) と同じ UDP 協議で 5570 を待ち受け、中身は本機の
sim を公開 API (Robot) で代行操作する:

    goto / stop     → 本機で Robot.goto / stop_move (sim の経路計画ごと)
    motion / frames → 本機で play_motion / play_frames (DDS はこの PC 内で完結)
    say             → この PC のスピーカーで再生
    mic (ZMQ 5595) → この PC のマイクを配信 (実機ブリッジと同じ形式)
    テレメトリ 5571 → sim の状態に real:true を付けて転送 (tele_hello 対応)
    カメラ 5555     → sim が直接配信済み (ZMQ は跨機で届くので中継不要)

使い方 (この PC):
    bash scripts/core/run_sim_remote.sh      # sim(内部 6570) + 本ブリッジ(5570)
    bash scripts/core/run_deploy.sh          # 従来どおり
別 PC は実機とまったく同じ:  MJLAB_HOST=<この PC の IP> python your_program.py
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import queue
import signal
import socket
import subprocess
import sys
import threading
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "src"))
sys.path.insert(0, os.path.join(_REPO, "src", "mjlab_ctrl"))

import numpy as np              # noqa: E402
import mjlab_move               # noqa: E402
from mjlab_ctrl.api import Robot  # noqa: E402
sys.path.insert(0, _HERE)
from mjlab_ctrl.dialogue_session import RESET_QUIET_S, audio_seconds, load_announcements  # noqa: E402
from session_recorder import SessionRecorder   # セッション全記録
from voice_trigger import VOICE_RESET, VoiceTrigger  # noqa: E402

TELE_PORT = 5571


class SimBridge:
    def __init__(self, sim_port: int, port: int, sim_tele_port: int):
        print(f"[sim_bridge] 内部 sim (127.0.0.1:{sim_port}, tele {sim_tele_port}) へ接続中…", flush=True)
        mv = mjlab_move.MjlabMover(host="127.0.0.1", joy_port=sim_port, tele_port=sim_tele_port,
                                   verbose=False)
        try:
            mv.js.ping(retries=5)
        except Exception:  # noqa: BLE001
            pass
        if mv.state(timeout=8.0) is None:
            raise SystemExit("[sim_bridge] sim のテレメトリが来ません — 先に run_sim_remote.sh の sim 部を確認")
        self.r = Robot(mv)
        st0 = mv.state(timeout=2.0) or {}
        standing = (st0.get("pos", [0, 0, 0])[2] > 0.55
                    and abs(st0.get("rpy", [0, 0, 0])[0]) < 0.35
                    and abs(st0.get("rpy", [0, 0, 0])[1]) < 0.35
                    and not st0.get("paused", False))
        if standing:
            print("[sim_bridge] 既に直立中 — 起立シーケンスは省略", flush=True)
        # ★deploy (RL 平衡控制器) が居ない状態で起立すると必ず転倒する。
        #   run_deploy.sh の起動を待ってから、reset (転倒からの復帰も兼ねる) → 起立。
        import subprocess  # noqa: PLC0415
        waited = False
        while not standing:
            n = subprocess.run(["pgrep", "-fc", "unitree_rl_mjlab/deploy"],
                               capture_output=True, text=True)
            if int((n.stdout or "0").strip() or 0) > 0:
                break
            if not waited:
                print("[sim_bridge] run_deploy.sh の起動を待っています… (別ターミナルで起動を)",
                      flush=True)
                waited = True
            time.sleep(2)
        if not standing:
            time.sleep(3)
            try:
                mv.js.reset()           # 転倒していても原点で立て直す (sim 専用機能)
                time.sleep(0.8)
            except Exception:  # noqa: BLE001
                pass
            mv.startup(stand_settle=3.0, settle=2.5)
            self.r._T.ensure_idle_hold()
        print("[sim_bridge] sim 起立完了", flush=True)
        self.port = port
        self.peers: dict = {}          # ip -> t (テレメトリ配信先)
        self.tele_peers: dict = {}     # (ip,port) -> t (tele_hello 打洞先)
        self._goto_th: threading.Thread | None = None
        self._frames_buf: dict = {}
        import queue  # noqa: PLC0415
        self._say_q: queue.Queue = queue.Queue(maxsize=600)
        threading.Thread(target=self._say_writer, daemon=True).start()
        self.table = [5, 0]            # 実機と同じ既定 (窓の TABLE ボタンで変更可)
        self._vol = 80
        # 対話セッション (システムリセット → 5 分) の本体は sim にあり、テレメトリの
        # "session" をそのまま中継する。橋の役目は say/マイクの遮断と音声トリガ (opt-in)
        self._sess: dict | None = None
        self._spk_until = 0.0        # 送った robot 音声の再生が終わる見込み時刻
        self._last_say_t = 0.0       # 最後に受理した say の時刻 (closing 中の発話継続判定)
        self._ann = load_announcements(lambda m: print(f"[sim_bridge] {m}", flush=True))
        self.rec = SessionRecorder(tag="sim", log=lambda m: print(f"[sim_bridge] {m}", flush=True))
        self._voice_latency = 0.0     # pyaudio 出力遅延 (開いた時に実測)
        self._vid: subprocess.Popen | None = None   # 視点動画 (session_video.py; MuJoCo 直接描画 30fps)
        self._vid_armed: subprocess.Popen | None = None   # resetting で先に初期化して GO 待ちの子
        self._vid_go_file = ""
        # 橋の print を記録フォルダの bridge.log にも写す (real_bridge の self.log と同じ扱い)
        import builtins  # noqa: PLC0415
        _print = builtins.print
        def _tee(*a, **k):
            _print(*a, **k)
            try:
                if a and str(a[0]).startswith("[sim_bridge]"):
                    self.rec.logline(" ".join(str(x) for x in a))
            except Exception:  # noqa: BLE001
                pass
        builtins.print = _tee
        self.voice = None
        if VOICE_RESET:
            self.voice = VoiceTrigger(
                request_reset=lambda: self.r.mv.js.send({"cmd": "system_reset"}),
                is_idle=lambda: not self._active(), speak=self.say_enqueue,
                log=lambda m: print(f"[sim_bridge] voice: {m}", flush=True),
                guide_pcm=self._ann["guide"])
        else:
            print("[sim_bridge] 音声トリガ OFF (既定)。「システムリセット」の発話で始めるには "
                  "DSLC8_VOICE_RESET=1 (マイク音声を OpenAI transcription へ送り続けるため課金あり)",
                  flush=True)

    def _active(self) -> bool:
        return bool(self._sess) and self._sess.get("state") == "active"

    def _drain_then_notify(self, seq: int, phase: str) -> None:
        """resetting / closing: ロボット音声が止まったら sim へ session_drained を送る。
        closing では進行中の発話 (1 秒以内に続くチャンク) を最後まで流す。"""
        want = "resetting" if phase == "reset" else "closing"
        key = "reset_pending" if phase == "reset" else "reset_seq"
        while (self._sess or {}).get(key) == seq and (self._sess or {}).get("state") == want:
            now = time.time()
            quiet = self._say_q.empty() and now >= self._spk_until + 0.3
            if quiet and (phase == "reset" or now - self._last_say_t > 1.0):
                self.r.mv.js.send({"cmd": "session_drained"})
                print(f"[sim_bridge] ロボットの音声停止 ({phase}) → sim へ通知", flush=True)
                return
            time.sleep(0.2)

    # ------------------------------------------------------------ 視点動画 (MuJoCo 直接描画)
    def _video_arm(self) -> None:
        """resetting で先に起動して初期化 (モデル/描画器 ~0.7s) を済ませ、GO 待ちにする (sim のみ)。"""
        if os.environ.get("DSLC8_SESSION_VIDEO", "1") != "1":
            return
        self._video_stop(self._vid_armed)            # 前回の armed が残っていれば捨てる
        self._vid_armed = None
        try:
            env = dict(os.environ)
            env.setdefault("MUJOCO_GL", "glfw")
            if not os.path.exists("/dev/dxg"):
                env.setdefault("__NV_PRIME_RENDER_OFFLOAD", "1")
                env.setdefault("__GLX_VENDOR_LIBRARY_NAME", "nvidia")
            go_file = f"/tmp/dslc8_video_go_{os.getpid()}_{int(time.time() * 1000)}.json"
            self._vid_go_file = go_file
            self._vid_log = open(f"/tmp/dslc8_video_{os.path.basename(go_file)}.log", "ab")
            spool = os.path.join(self.rec.root, f".video_spool_{os.getpid()}_{int(time.time() * 1000)}")
            self._vid_armed = subprocess.Popen(
                [sys.executable, os.path.join(_REPO, "src", "mjlab_ctrl", "session_video.py"),
                 "--outdir", "/tmp", "--parent-pid", str(os.getpid()), "--armed", go_file, "--spool", spool],
                stdout=self._vid_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env)
            print(f"[sim_bridge] [video] 視点動画 待機 (armed, pid {self._vid_armed.pid})", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] [video] 起動失敗: {e}", flush=True)
            self._vid_armed = None

    def _video_start(self, outdir: str | None) -> None:
        """active: armed の子へ outdir を渡して GO (無ければその場で起動 = 従来どおり ~0.7s 遅れ)。"""
        if not outdir or os.environ.get("DSLC8_SESSION_VIDEO", "1") != "1":
            return
        proc = self._vid_armed
        self._vid_armed = None
        try:
            if proc is not None and proc.poll() is None:
                with open(self._vid_go_file, "w", encoding="utf-8") as f:
                    json.dump({"outdir": outdir}, f)
                proc.send_signal(signal.SIGUSR1)
                self._vid = proc
                print(f"[sim_bridge] [video] 視点動画 GO (pid {proc.pid}) → {outdir}", flush=True)
                return
            env = dict(os.environ)
            env.setdefault("MUJOCO_GL", "glfw")
            if not os.path.exists("/dev/dxg"):
                env.setdefault("__NV_PRIME_RENDER_OFFLOAD", "1")
                env.setdefault("__GLX_VENDOR_LIBRARY_NAME", "nvidia")
            logf = open(os.path.join(outdir, "video.log"), "ab")
            self._vid = subprocess.Popen(
                [sys.executable, os.path.join(_REPO, "src", "mjlab_ctrl", "session_video.py"),
                 "--outdir", outdir, "--parent-pid", str(os.getpid())],
                stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env)
            print(f"[sim_bridge] [video] 視点動画 開始 (pid {self._vid.pid}, armed 無し) → {outdir}", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] [video] 起動失敗: {e}", flush=True)
            self._vid = None

    def _video_stop(self, proc: subprocess.Popen | None) -> None:
        """SIGTERM → 子が音声合成して終わるのを別スレッドで待つ (橋は止めない)。"""
        if proc is None or proc.poll() is not None:
            return
        def _w():
            try:
                proc.terminate()
                proc.wait(timeout=120)
                print(f"[sim_bridge] [video] 視点動画 保存完了 (pid {proc.pid})", flush=True)
            except Exception:  # noqa: BLE001
                proc.kill()
                print(f"[sim_bridge] [video] 視点動画 強制終了 (pid {proc.pid}; *.video.mp4 は残る)", flush=True)
        threading.Thread(target=_w, daemon=True).start()

    def _on_session_change(self, announce: str, lead_s: float = 0.0) -> None:
        """sim のリセット / 時間切れを観測した: 参賽者の発話を打ち切り、sim のアナウンスが
        マイクに回り込む間 (lead_s 後に始まる) は音声トリガを黙らせ、転写セッションを張り直す。"""
        self._say_clear()
        if self.voice is not None:
            self.voice.mute(lead_s + audio_seconds(self._ann[announce]) + 1.5)
            self.voice.restart()

    # ------------------------------------------------------------ 音声
    def _say_writer(self):
        """robot 音声の再生 (2026-09-27 コールバック方式に変更)。

        以前は書き込みスレッドが st.write() で 100ms ずつ流していたが、PortAudio の出力バッファ
        (実測 200ms) より長くスレッドが止まる (GIL / データ到着の揺れ) と装置がアンダーランし、
        耳側で数十〜100ms が抜けた (parec 監視で 36 発話中 3 本に断絶を確認)。
        今は PortAudio が必要な瞬間にコールバックで取りに来る方式:
          - 参賽者の say → キュー → (音量) → 再生バッファ (deque)。
          - コールバックはバッファから 100ms ずつ渡す。発話の先頭は DSLC8_SAY_PREROLL (既定 0.25s)
            だけ溜めてから再生を始める (到着の揺れの吸収)。データが無い間は無音を返すので
            装置は止まらない (停止→再開で先頭が欠ける問題も無い)。
          - 記録 (robot_voice.wav) と旁路 (5597) は**コールバックが実際に渡した音**で行う
            (= 耳に届く時刻 − 出力遅延 に整列)。
          - 装置アンダーラン (paOutputUnderflow) と発話途中のデータ切れをそれぞれ数えてログに出す。
        """
        import collections  # noqa: PLC0415
        import pyaudio  # noqa: PLC0415
        spk_pub = None
        try:
            import zmq  # noqa: PLC0415
            spk_pub = zmq.Context.instance().socket(zmq.PUB)
            spk_pub.setsockopt(zmq.SNDHWM, 16)
            spk_pub.bind("tcp://*:5597")   # robot 声の旁路 (窓の波形/録音右声道)
        except Exception:  # noqa: BLE001
            spk_pub = None
        PREROLL = int(max(0.0, min(1.0, float(os.environ.get("DSLC8_SAY_PREROLL", "0.25")))) * 32000)
        S = self._spk = {"buf": collections.deque(), "avail": 0, "playing": False, "t_put": 0.0,
                         "t_dry": 0.0, "under_data": 0, "under_dev": 0, "n_cb": 0,
                         "lock": threading.Lock(), "gap_last": 0.0}

        def _cb(in_data, frame_count, time_info, status):
            need = frame_count * 2
            now = time.time()
            out = bytearray()
            try:
                if status & pyaudio.paOutputUnderflow:
                    S["under_dev"] += 1
                with S["lock"]:
                    S["n_cb"] += 1
                    if not S["playing"] and S["avail"] > 0:
                        # 先頭: PREROLL 分溜まったか、投入が途切れた (短い発話) なら開始
                        if S["avail"] >= PREROLL or now - S["t_put"] > 0.15:
                            S["playing"] = True
                    if S["playing"]:
                        buf = S["buf"]
                        while len(out) < need and buf:
                            c = buf[0]
                            take = min(len(c), need - len(out))
                            out += c[:take]
                            if take < len(c):
                                buf[0] = c[take:]
                            else:
                                buf.popleft()
                            S["avail"] -= take
                        if not buf:
                            S["playing"] = False
                            S["t_dry"] = now
                if out:
                    pcm = bytes(out)
                    self.rec.robot_voice(pcm, latency_s=self._voice_latency)
                    if spk_pub is not None:
                        try:
                            import zmq  # noqa: PLC0415
                            spk_pub.send_multipart([b"spk", pcm], zmq.NOBLOCK)
                        except Exception:  # noqa: BLE001
                            pass
            except Exception:  # noqa: BLE001
                pass
            if len(out) < need:
                out += bytes(need - len(out))
            return (bytes(out), pyaudio.paContinue)

        st = None
        rep = {"t": 0.0, "under_data": 0, "under_dev": 0}
        while True:
            pcm = self._say_q.get()
            if st is None:
                # PortAudio の初期化は最初の音声まで遅らせる。起動直後にマイク中継の
                # 初期化と並行すると abort (core dump) する (GCP 実測; 2026-09-27 に事前オープンで再発)
                st = pyaudio.PyAudio().open(format=pyaudio.paInt16, channels=1, rate=16000,
                                            output=True, frames_per_buffer=1600, stream_callback=_cb)
                try:
                    self._voice_latency = float(st.get_output_latency())
                    print(f"[sim_bridge] スピーカー出力遅延 {self._voice_latency*1000:.0f}ms (記録の整列に使用) "
                          f"/ 先頭プリロール {PREROLL/32000*1000:.0f}ms", flush=True)
                except Exception:  # noqa: BLE001
                    self._voice_latency = 0.1
                st.start_stream()
            g = max(0, min(100, getattr(self, "_vol", 80))) / 80.0   # 80 = 基準音量
            if abs(g - 1.0) > 0.01:
                x = np.frombuffer(pcm, dtype=np.int16).astype(np.float32) * g
                pcm = np.clip(x, -32767, 32767).astype(np.int16).tobytes()
            now = time.time()
            with S["lock"]:
                if not S["playing"] and S["t_dry"] > 0 and 0.0 < now - S["t_dry"] < 0.5 and S["avail"] == 0:
                    # 再生中にバッファが空になり、0.5s 以内に続きが来た = 発話途中のデータ切れ (耳には無音の穴)
                    S["under_data"] += 1
                    S["gap_last"] = now - S["t_dry"]
                S["buf"].append(pcm)
                S["avail"] += len(pcm)
                S["t_put"] = now
                ahead = S["avail"] / 32000 + (0.0 if S["playing"] else PREROLL / 32000)
            self._spk_until = now + ahead + self._voice_latency
            if (S["under_data"] != rep["under_data"] or S["under_dev"] != rep["under_dev"]) and now - rep["t"] > 2.0:
                rep.update(t=now, under_data=S["under_data"], under_dev=S["under_dev"])
                print(f"[sim_bridge] ⚠ 再生の途切れ: データ切れ {S['under_data']} 回 (直近 {S['gap_last']*1000:.0f}ms) / "
                      f"装置アンダーラン {S['under_dev']} 回 (cb {S['n_cb']})", flush=True)

    def say_enqueue(self, pcm: bytes) -> bool:
        try:
            self._say_q.put_nowait(pcm)
            return True
        except Exception:  # noqa: BLE001
            return False

    def _say_clear(self) -> None:
        """再生待ちの robot 音声を捨てる (セッションの開始/終了で発話を打ち切る)。"""
        with self._say_q.mutex:
            self._say_q.queue.clear()
        S = getattr(self, "_spk", None)
        if S is not None:
            with S["lock"]:
                S["buf"].clear(); S["avail"] = 0; S["playing"] = False; S["t_dry"] = 0.0
        self._spk_until = 0.0

    def mic_relay(self):
        """この PC のマイク → tcp://*:5595 (実機ブリッジと同一形式)。"""
        try:
            import pyaudio  # noqa: PLC0415
            import zmq      # noqa: PLC0415
            pa = pyaudio.PyAudio()
            idx = None
            for i in range(pa.get_device_count()):
                d = pa.get_device_info_by_index(i)
                if d["maxInputChannels"] > 0 and d["name"] in ("pulse", "default"):
                    idx = i
                    break
            st = pa.open(format=pyaudio.paInt16, channels=1, rate=16000, input=True,
                         input_device_index=idx, frames_per_buffer=1600)
            try:
                # ★ PortAudio (pulse プラグイン) が報告する入力遅延 200ms は過大 (2026-09-27 電気ループバック実測:
                #   出力+入力の実遅延 305ms に対し申告 400ms → マイク側が約 95ms 過大)。既定 0.12s は
                #   その実測値 + ADC/AEC 分の見積り。DSLC8_MIC_LATENCY で上書き可 (会場で要再計測)。
                _rep = float(st.get_input_latency())
                self._mic_latency = float(os.environ.get("DSLC8_MIC_LATENCY", "0.12"))
                print(f"[bridge] マイク入力遅延: 申告 {_rep*1000:.0f}ms → 記録には {self._mic_latency*1000:.0f}ms を使用 (DSLC8_MIC_LATENCY)", flush=True)
                print(f"[sim_bridge] マイク入力遅延 {self._mic_latency*1000:.0f}ms (記録の整列に使用)", flush=True)
            except Exception:  # noqa: BLE001
                self._mic_latency = 0.0
            pub = zmq.Context.instance().socket(zmq.PUB)
            pub.bind("tcp://*:5595")
            print("[sim_bridge] マイク中継 → tcp://*:5595 (b'mic')", flush=True)
        except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] マイク中継 無効 ({e})", flush=True)
            return
        _dbg = {"n": 0, "gap": 0, "t_rep": 0.0, "body_max": 0.0, "gap_max": 0.0}
        _t_prev = None
        while True:
            try:
                data = st.read(1600, exception_on_overflow=False)
                _t_r = time.perf_counter()
                if self.voice is not None:
                    self.voice.feed_mic(data)
                _t_v = time.perf_counter()
                # 対話時間外は無音を流す (配信は止めない = 参賽者側の受信警告を出さない)
                self.rec.mic(data, latency_s=getattr(self, "_mic_latency", 0.0))
                _t_m = time.perf_counter()
                pub.send_multipart([b"mic", data if self._active() else bytes(len(data))])
                _t_p = time.perf_counter()
                # 取りこぼし検知 (2026-09-27): 100ms チャンクなので read の間隔が 100ms を大きく超えたら
                # その間 PortAudio の入力バッファが溢れて音が欠けた可能性 (exception_on_overflow=False は黙って捨てる)
                _dbg["n"] += 1
                _body = _t_p - _t_r
                _dbg["body_max"] = max(_dbg["body_max"], _body)
                if _t_prev is not None:
                    _gap = _t_r - _t_prev
                    _dbg["gap_max"] = max(_dbg["gap_max"], _gap)
                    if _gap > 0.16 or _body > 0.03:
                        _dbg["gap"] += 1
                        if time.time() - _dbg["t_rep"] > 2.0:
                            _dbg["t_rep"] = time.time()
                            print(f"[sim_bridge] ⚠ マイク取込の遅れ: read 間隔 {_gap*1000:.0f}ms / 処理 {_body*1000:.1f}ms "
                                  f"(voice {(_t_v-_t_r)*1000:.1f} rec {(_t_m-_t_v)*1000:.1f} pub {(_t_p-_t_m)*1000:.1f}; "
                                  f"累計 {_dbg['gap']}/{_dbg['n']}, 最大間隔 {_dbg['gap_max']*1000:.0f}ms)", flush=True)
                _t_prev = _t_p
            except Exception:  # noqa: BLE001
                time.sleep(0.5)

    def cam_relay(self):
        """sim のカメラ (内部 6555, msgpack: ego_view + store_view[organizer]) を分配:
        - tcp://*:5555  : 参賽者向け msgpack (ego_view を 512x512 に統一 — 実機と同契約)
        - tcp://*:5598  : b"hd" = MuJoCo 俯瞰 store_view (960 高清; 録画の full 用)
                          b"pv" = ego 512 (録画の participant 用)
        """
        try:
            import base64 as _b64  # noqa: PLC0415
            import msgpack  # noqa: PLC0415
            import zmq  # noqa: PLC0415
            import cv2 as _cv2  # noqa: PLC0415
        except ImportError as e:
            print(f"[sim_bridge] カメラ中継 無効 ({e})", flush=True)
            return
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.setsockopt(zmq.RCVTIMEO, 1000)
        sub.connect("tcp://127.0.0.1:6555")
        pub55 = ctx.socket(zmq.PUB)
        pub55.setsockopt(zmq.SNDHWM, 4)
        pub98 = ctx.socket(zmq.PUB)
        pub98.setsockopt(zmq.SNDHWM, 4)
        try:
            pub55.bind("tcp://*:5555")
            pub98.bind("tcp://*:5598")
        except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] カメラ中継 bind 失敗 ({e})", flush=True)
            return
        print("[sim_bridge] カメラ中継: 6555 → 5555(ego512)/5598(hd=俯瞰, pv=ego)", flush=True)
        while True:
            try:
                d = msgpack.unpackb(sub.recv(), raw=False)
            except Exception:  # noqa: BLE001
                continue
            try:
                ego = _b64.b64decode(d["images"]["ego_view"])
                f = _cv2.imdecode(np.frombuffer(ego, np.uint8), _cv2.IMREAD_COLOR)
                if f is not None and f.shape[0] != 512:
                    f = _cv2.resize(f, (512, 512), interpolation=_cv2.INTER_AREA)
                    ok2, jb = _cv2.imencode(".jpg", f, [int(_cv2.IMWRITE_JPEG_QUALITY), 80])
                    ego = jb.tobytes() if ok2 else ego
                pub55.send(msgpack.packb({
                    "timestamps": {"ego_view": time.time()},
                    "images": {"ego_view": _b64.b64encode(ego).decode()},
                }, use_bin_type=True))
                pub98.send_multipart([b"pv", ego], zmq.NOBLOCK)
                sv = d["images"].get("store_view")
                pub98.send_multipart(
                    [b"hd", _b64.b64decode(sv) if sv else ego], zmq.NOBLOCK)
            except Exception:  # noqa: BLE001
                continue

    # ------------------------------------------------------------ テレメトリ転送    # ------------------------------------------------------------ テレメトリ転送
    def input_relay(self):
        """sim (mjlab_sim) が 5564 topic b"in" で流す操作者入力 (ビューアのキー / 操控窓 / user model API /
        手柄) をセッション記録 inputs.jsonl へ。"""
        try:
            import zmq  # noqa: PLC0415
            sub = zmq.Context.instance().socket(zmq.SUB)
            sub.setsockopt(zmq.SUBSCRIBE, b"in")
            sub.setsockopt(zmq.RCVTIMEO, 1000)
            sub.connect("tcp://127.0.0.1:5564")
        except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] 入力中継 無効 ({e})", flush=True)
            return
        while True:
            try:
                m = sub.recv()
            except Exception:  # noqa: BLE001
                continue
            try:
                ev = json.loads(m[2:].decode())
                self.rec.input(ev.pop("source", "sim"), **ev)
            except Exception:  # noqa: BLE001
                pass

    def tele_loop(self):
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        def _js(o):                        # numpy 型を JSON 化 (混入で thread が死んだ実績)
            return o.tolist() if hasattr(o, "tolist") else float(o)
        while True:
          try:
            st = self.r.mv.state(timeout=1.0)
            if st is not None:
                st = dict(st)
                st["real"] = True            # ← 遠隔客は実機ブリッジと同じ経路を使う
                sess = st.get("session")
                self.rec.telemetry(st)
                if sess is not None:
                    prev, self._sess = self._sess, sess     # 先に更新 (drain 監視は self._sess を見る)
                    if prev is not None:
                        if prev.get("state") != "resetting" and sess.get("state") == "resetting":
                            # 受理 (位置確定後): 移動停止・発話打ち切り・前セッションの記録を締める。
                            # 記録/動画の開始は active (reset_seq が進む) まで待つ
                            self.r.stop_move()
                            self._on_session_change("reset_ack", lead_s=RESET_QUIET_S)
                            if self.rec.dir:
                                self.rec.stop("reset")
                            self._video_stop(self._vid)          # wav が出来てから止める (音声合成用)
                            self._vid = None
                            self._video_arm()                    # 次の active で即 1 帧目を出せるよう先に初期化
                            threading.Thread(target=self._drain_then_notify,
                                             args=(sess.get("reset_pending"), "reset"), daemon=True).start()
                        if prev.get("state") != "active" and sess.get("state") == "active":
                            # 対話開始 (active): ここから計時・記録・視点動画
                            self.rec.start(sess.get("reset_seq"), meta={
                                "sim": True, "table": list(self.table), "vol": self._vol,
                                "duration_s": sess.get("duration_s")})
                            self._video_start(self.rec.dir)
                        elif prev.get("state") != "closing" and sess.get("state") == "closing":
                            threading.Thread(target=self._drain_then_notify,
                                             args=(sess.get("reset_seq"), "closing"), daemon=True).start()
                        elif prev.get("state") != "idle" and sess.get("state") == "idle":
                            self._on_session_change("end")
                            self.rec.stop("time_over")
                            self._video_stop(self._vid)
                            self._vid = None
                payload = json.dumps(st, default=_js).encode()
                now = time.time()
                for ip, t in list(self.peers.items()):
                    if now - t < 600:
                        try:
                            tx.sendto(payload, (ip, TELE_PORT))
                        except OSError:
                            pass
                for (ip, pt), t in list(self.tele_peers.items()):
                    if now - t < 600:
                        try:
                            tx.sendto(payload, (ip, pt))
                        except OSError:
                            pass
            time.sleep(0.05)
          except Exception as e:  # noqa: BLE001
            print(f"[sim_bridge] tele_loop 例外 (継続): {e}", flush=True)
            time.sleep(0.5)

    # ------------------------------------------------------------ 指令
    def handle(self, req: dict, peer=None) -> dict:
        cmd = req.get("cmd")
        if cmd == "ping":
            return {"ok": True, "pong": True, "real": True, "session": {**(self._sess or {}), "rec_dir": self.rec.dir},
                    "state": {"vx": 0.0, "vy": 0.0, "wz": 0.0, "keys": [], "seq": "",
                              "real": True, "vol": self._vol, "table": list(self.table),
                              "joints": None, "no_joints": True, "no_reanchor": True, "reanchor": ""},
                    "sim": {"t": time.time(), "paused": False, "cmd_seen": True,
                            "cmd_count": 0, "band": False, "base_z": 0.78}}
        if cmd == "goto":
            x, y = float(req["x"]), float(req["y"])
            facing = req.get("facing")
            self.r.stop_move()
            def run():
                try:
                    self.r.goto(x, y, facing=facing)
                except Exception as e:  # noqa: BLE001
                    print(f"[sim_bridge] goto 失敗: {e}", flush=True)
            self._goto_th = threading.Thread(target=run, daemon=True)
            self._goto_th.start()
            return {"ok": True, "mode": "go", "msg": "go 発行", "legs": 1}
        if cmd == "stop":
            self.r.stop_move()
            return {"ok": True, "sent": "s"}
        if cmd == "estop":
            self.r.stop_move()
            return {"ok": True, "estop": True}
        if cmd in ("fsm", "startup", "damp", "reset", "rehome", "pause", "resume",
                   "vel", "velocity"):
            return {"ok": True, "noop": True, "real": True}
        if cmd == "motion":
            name = str(req.get("name", ""))
            try:
                self.r.play_motion(name)
                return {"ok": True, "reply": f"ok {name}"}
            except KeyError:
                # 実機の手勢サーバと同じ文言 → 客は frames 転送へ切り替える
                return {"ok": True, "reply": f"ng '{name}' という動作はありません"}

        if cmd == "motions":
            return {"ok": True, "motions": self.r.list_motions()}
        if cmd == "frames":
            fid, seq = str(req.get("id")), int(req.get("seq", 0))
            total = int(req.get("total", 1))
            parts = self._frames_buf.setdefault(fid, {})
            parts[seq] = req.get("b64", "")
            if len(parts) < total:
                return {"ok": True, "partial": len(parts), "total": total}
            raw = base64.b64decode("".join(parts[i] for i in range(total)))
            del self._frames_buf[fid]
            jp = np.frombuffer(raw, dtype="<f4").reshape(-1, 29)
            name = str(req.get("name", "frames"))
            def run():
                try:
                    self.r.play_frames(jp.astype(np.float64))
                except Exception as e:  # noqa: BLE001
                    print(f"[sim_bridge] frames 失敗: {e}", flush=True)
            threading.Thread(target=run, daemon=True).start()
            return {"ok": True, "reply": f"ok __live_{name} ({len(jp)}f)"}
        if cmd == "say":
            state = (self._sess or {}).get("state")
            # closing 中は進行中の発話 (1 秒以内に続くチャンク) だけ通し、新しい発話は捨てる
            if state != "active" and not (state == "closing" and time.time() - self._last_say_t < 1.0):
                return {"ok": False, "reason": "session_closed",
                        "error": "対話時間外です (システムリセットで開始)"}
            self._last_say_t = time.time()
            pcm = base64.b64decode(req.get("pcm", ""))
            if not self.say_enqueue(pcm):
                return {"ok": False, "error": "speaker キュー満杯"}
            return {"ok": True, "queued": len(pcm)}
        if cmd == "session_drained":
            return {"ok": True, "noop": True}     # 会場では橋が再生完了を見て sim へ伝える
        if cmd == "system_reset":
            # 主催者操作 (status 窓 / 運営スクリプト) 専用。参賽者 PC からの再開始を防ぐ
            if peer is not None and peer[0] != "127.0.0.1":
                return {"ok": False, "error": "system_reset は橋と同じ PC からのみ"}
            rep = self.r.mv.js.send({"cmd": "system_reset"}) or {}
            return {"ok": bool(rep.get("ok")), "requested": True}
        if cmd == "volume":
            cur = self._vol
            v = int(req.get("v", cur + int(req.get("delta", 0))))
            self._vol = max(0, min(100, v))
            t = np.arange(int(16000 * 0.25)) / 16000.0
            env = np.minimum(t / 0.02, 1.0) * np.exp(-t * 7)
            self.say_enqueue((np.sin(2 * np.pi * 523 * t) * 7000 * env)
                             .astype(np.int16).tobytes())
            return {"ok": True, "vol": self._vol}
        if cmd == "ui_event":                 # status 窓の操作 (クリック/キー) の記録のみ
            self.rec.input("status_window", **{k: v for k, v in req.items() if k != "cmd"})
            return {"ok": True}
        if cmd == "wps":
            # 実機の窓と同一表示: x 0..7 × y -2..2 の全 40 格 − 机セル
            tx, ty = round(self.table[0]), round(self.table[1])
            wps = {f"{x},{y}": {"x": float(x), "y": float(y)}
                   for x in range(8) for y in range(-2, 3) if (x, y) != (tx, ty)}
            return {"ok": True, "real": True, "wps": wps}
        if cmd == "set_table":
            tx, ty = int(round(float(req["x"]))), int(round(float(req["y"])))
            self.table = [tx, ty]
            return {"ok": True, "table": list(self.table)}
        if cmd == "turn":
            deg = float(req.get("deg", 90.0))
            st = self.r.mv.state(timeout=2.0)
            if st is None:
                return {"ok": False, "error": "テレメトリなし"}
            import math  # noqa: PLC0415
            tgt = math.degrees(st["rpy"][2]) + deg
            gx, gy = round(st["pos"][0]), round(st["pos"][1])
            def run():
                try:
                    self.r.goto(gx, gy, facing=tgt)
                except Exception as e:  # noqa: BLE001
                    print(f"[sim_bridge] turn 失敗: {e}", flush=True)
            threading.Thread(target=run, daemon=True).start()
            return {"ok": True, "face": round(tgt, 1)}
        if cmd == "reanchor":
            return {"ok": True, "started": False, "noop": "sim に再アンカーは不要です"}
        return {"ok": False, "error": f"未知のコマンド {cmd!r}"}

    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        srv.bind(("0.0.0.0", self.port))
        print(f"[sim_bridge] 待受 udp://0.0.0.0:{self.port} — 別 PC は "
              f"MJLAB_HOST=<この PC の IP> で実機と同一コードのまま", flush=True)
        while True:
            try:
                data, addr = srv.recvfrom(65536)
                req = json.loads(data.decode())
            except (OSError, ValueError):
                continue
            if req.get("cmd") == "tele_hello":
                self.tele_peers[(addr[0], addr[1])] = time.time()
                try:
                    srv.sendto(b'{"ok": true, "tele_hello": true}', addr)
                except OSError:
                    pass
                continue
            self.peers[addr[0]] = time.time()
            _t_rq = time.time()
            try:
                rep = self.handle(req, addr)
            except Exception as e:  # noqa: BLE001
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            self.rec.api(addr, req, rep, (time.time() - _t_rq) * 1000.0)
            try:
                srv.sendto(json.dumps(rep).encode(), addr)
            except OSError:
                pass


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sim-port", type=int, default=6570, help="内部 sim の joystick 口")
    ap.add_argument("--sim-tele-port", type=int, default=6571,
                    help="内部 sim のテレメトリ口 (run_sim.sh --telemetry-port と合わせる)")
    ap.add_argument("--port", type=int, default=5570, help="対外の待受口 (実機と同じ)")
    a = ap.parse_args()
    b = SimBridge(a.sim_port, a.port, a.sim_tele_port)
    threading.Thread(target=b.tele_loop, daemon=True).start()
    threading.Thread(target=b.input_relay, daemon=True).start()
    threading.Thread(target=b.mic_relay, daemon=True).start()
    threading.Thread(target=b.cam_relay, daemon=True).start()
    b.serve()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
