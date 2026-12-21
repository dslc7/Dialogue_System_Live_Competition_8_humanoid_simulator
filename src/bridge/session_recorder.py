#!/usr/bin/env python3
"""session_recorder.py — 対話セッション 1 回 (システムリセット受理 → 5 分で自動終了) の
**全記録**を 1 つのフォルダに残す (主催者側・橋が持つ)。

    logs/sessions/<YYYYmmdd_HHMMSS>_s<seq>/
        manifest.json      開始/終了時刻・理由・同期情報・ファイル一覧
        api_io.jsonl       参賽者 API の全 I/O (UDP 5570: 要求 / 応答 / 送信元 / 処理時間)
        telemetry.jsonl    参賽者へ配った位置情報 (pos / yaw / セッション状態) ≈10Hz
        joints.jsonl       関節温度・使能・故障 (実機の g1_joint_monitor, 2Hz)
        events.jsonl       セッション相の遷移など
        bridge.log         橋のログ行
        mic.wav            会場マイク (16k mono, 開始からの連続)
        robot_voice.wav    say で機体へ送った音声 (16k mono; 無音で埋めて t0 基準に整列)
        rec_full.mp4 / rec_participant.mp4 / video_sync.json   status 窓の自動録画 (窓が書く)

同期: すべての時刻はこの PC の time.time() (壁時計)。各行に t (絶対) と t_rel (= t - t0)。
      音声は t0 からのサンプル位置で整列、映像は video_sync.json の t_first_wall で整列。
記録の失敗で橋・API・導航を止めないこと (すべて try/except・非ブロッキング)。
DSLC8_SESSION_LOG=0 で無効、DSLC8_SESSION_LOG_DIR で保存先変更。"""
from __future__ import annotations

import json
import os
import queue
import socket
import threading
import time
import wave
from datetime import datetime

_REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
RATE = 16000
VOICE_GAP_MIN_S = 0.02     # robot_voice: これ以上の間隔だけ無音で埋める (短い先行は前パケットに連結; 下の robot_voice 参照)
_BIG_KEYS = ("pcm", "b64", "frames", "jpg", "image")


def _compact(o, depth=0):
    """大きな base64 / バイナリはサイズだけに、長い文字列は切る (記録は読める大きさに)。"""
    if isinstance(o, dict):
        out = {}
        for k, v in o.items():
            if k in _BIG_KEYS and isinstance(v, (str, bytes)):
                out[k] = f"<{len(v)} {'bytes' if isinstance(v, bytes) else 'chars'}>"
            else:
                out[k] = _compact(v, depth + 1)
        return out
    if isinstance(o, list):
        return [_compact(v, depth + 1) for v in o[:64]] + (["…"] if len(o) > 64 else [])
    if isinstance(o, bytes):
        return f"<{len(o)} bytes>"
    if isinstance(o, str) and len(o) > 400:
        return o[:400] + f"…(+{len(o) - 400})"
    return o


class SessionRecorder:
    def __init__(self, tag: str = "real", root: str | None = None, log=None):
        self.enabled = os.environ.get("DSLC8_SESSION_LOG", "1") != "0"
        self.root = root or os.environ.get("DSLC8_SESSION_LOG_DIR") or os.path.join(_REPO, "logs", "sessions")
        self.tag = tag
        self._log = log or (lambda m: None)
        self._lock = threading.Lock()
        self.dir: str | None = None
        self.seq = None
        self.t0 = 0.0
        self._f: dict = {}
        self._mic_n = 0            # mic.pcm に書いたサンプル数
        self._mic_t_first = None
        self._voice_n = 0          # robot_voice.pcm の書き込み位置 (サンプル)
        self._manifest: dict = {}
        # ★ディスク書き込みは専用スレッド (2026-09-27)。呼び出し側 (マイク取込・スピーカー再生・
        #   telemetry・API serve = 実時間スレッド) はキューに積むだけで、ロック待ちも I/O もしない。
        #   同期書き込みだった時にマイクが 100ms 単位で欠ける実例が出た (09-27 の記録 4 本で
        #   各 0.14-0.18s 欠落) ための対策。時刻 (t / t_rel / 音声の位置) は呼び出し時点で確定する。
        self._q: "queue.Queue[tuple]" = queue.Queue(maxsize=50000)
        threading.Thread(target=self._writer_loop, daemon=True, name="rec-writer").start()

    # ------------------------------------------------------------ 開始 / 終了
    def start(self, seq, meta: dict | None = None) -> str | None:
        if not self.enabled:
            return None
        if self.dir is not None:
            self._drain()
        with self._lock:
            if self.dir is not None:
                self._stop_locked("reset")           # 進行中に仕切り直し → 前のを閉じる
            t0 = time.time()
            d = os.path.join(self.root, f"{datetime.fromtimestamp(t0).strftime('%Y%m%d_%H%M%S')}_s{seq}")
            try:
                os.makedirs(d, exist_ok=True)
                self._f = {n: open(os.path.join(d, n), "a", encoding="utf-8")
                           for n in ("api_io.jsonl", "telemetry.jsonl", "joints.jsonl", "events.jsonl",
                                     "inputs.jsonl", "bridge.log")}
                self._f["mic.pcm"] = open(os.path.join(d, "mic.pcm"), "ab")
                self._f["robot_voice.pcm"] = open(os.path.join(d, "robot_voice.pcm"), "ab")
            except OSError as e:
                self._log(f"[record] 開始失敗 ({e}) — この回は記録しません")
                self._f = {}
                return None
            self.dir, self.seq, self.t0 = d, seq, t0
            self._mic_n = self._voice_n = 0
            self._mic_t_first = None
            self._manifest = {
                "tag": self.tag, "seq": seq, "host": socket.gethostname(),
                "t0_wall": t0, "t0_iso": datetime.fromtimestamp(t0).isoformat(timespec="milliseconds"),
                "clock": "time.time() on the bridge PC; every row has t (absolute) and t_rel (= t - t0)",
                "meta": meta or {},
                "audio": {"rate": RATE, "format": "pcm_s16le mono",
                          "mic": "continuous from first chunk (mic_t_first_wall)",
                          "robot_voice": "aligned to t0 by zero padding at real gaps (>= 20 ms); within an utterance packets are contiguous"},
                "video": "rec_full.mp4 / rec_participant.mp4 + video_sync.json (written by status window)",
            }
            self._write_manifest_locked()
        self._log(f"[record] セッション #{seq} の記録開始 → {d}")
        self.event("session", phase="start", seq=seq)
        return d

    def stop(self, reason: str = "end") -> None:
        self._drain()
        with self._lock:
            self._stop_locked(reason)

    def _stop_locked(self, reason: str) -> None:
        if self.dir is None:
            return
        d, seq = self.dir, self.seq
        t1 = time.time()
        try:
            self._rec_locked("events.jsonl", {"kind": "session", "phase": "end", "seq": seq, "reason": reason})
        except Exception:  # noqa: BLE001
            pass
        while True:                                   # キューに残った分を同期で書き切る
            try:
                name, payload = self._q.get_nowait()
            except queue.Empty:
                break
            f = self._f.get(name)
            if f is not None:
                try:
                    f.write(payload)
                except Exception:  # noqa: BLE001
                    pass
        for f in self._f.values():
            try:
                f.close()
            except Exception:  # noqa: BLE001
                pass
        self._f = {}
        # 生 PCM → wav (ヘッダ付き)。生は残さない (壊れた wav より生の方が救えるので、失敗時は生を残す)
        for name in ("mic", "robot_voice"):
            src = os.path.join(d, name + ".pcm")
            try:
                if os.path.getsize(src) > 0:
                    with open(src, "rb") as fi, wave.open(os.path.join(d, name + ".wav"), "wb") as wf:
                        wf.setnchannels(1); wf.setsampwidth(2); wf.setframerate(RATE)
                        wf.writeframes(fi.read())
                os.remove(src)
            except Exception:  # noqa: BLE001
                pass
        self._manifest.update({
            "t_end_wall": t1, "t_end_iso": datetime.fromtimestamp(t1).isoformat(timespec="milliseconds"),
            "duration_s": round(t1 - self.t0, 3), "end_reason": reason,
            "mic_t_first_wall": self._mic_t_first, "mic_samples": self._mic_n,
            "robot_voice_samples": self._voice_n,
            "robot_voice_latency_s": getattr(self, "_voice_latency", 0.0),
        })
        try:
            self._manifest["files"] = sorted(os.listdir(d))
            self._write_manifest_locked()
        except Exception:  # noqa: BLE001
            pass
        self.dir = None
        self._log(f"[record] セッション #{seq} の記録終了 ({reason}, {t1 - self.t0:.0f}s) → {d}")

    # ------------------------------------------------------------ 書き込みスレッド
    def _writer_loop(self) -> None:
        last_flush = time.monotonic()
        while True:
            try:
                item = self._q.get(timeout=0.5)
            except queue.Empty:
                item = None
            if item is not None:
                name, payload = item
                try:
                    with self._lock:
                        f = self._f.get(name)
                        if f is not None:
                            f.write(payload)
                except Exception:  # noqa: BLE001
                    pass
            if time.monotonic() - last_flush > 0.5:
                last_flush = time.monotonic()
                try:
                    with self._lock:
                        for f in list(self._f.values()):
                            f.flush()
                except Exception:  # noqa: BLE001
                    pass

    def _enqueue(self, name: str, payload) -> None:
        try:
            self._q.put_nowait((name, payload))
        except queue.Full:
            pass

    def _drain(self, timeout: float = 5.0) -> None:
        """閉じる前にキューを掃く (書き込みスレッドが追いつくのを待つ)。"""
        t0 = time.monotonic()
        while not self._q.empty() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)

    def _write_manifest_locked(self) -> None:
        with open(os.path.join(self.dir, "manifest.json"), "w", encoding="utf-8") as f:
            json.dump(self._manifest, f, ensure_ascii=False, indent=1)

    # ------------------------------------------------------------ 記録
    @property
    def active(self) -> bool:
        return self.dir is not None

    def _rec_locked(self, name: str, obj: dict) -> None:
        f = self._f.get(name)
        if f is None:
            return
        t = time.time()
        row = {"t": round(t, 3), "t_rel": round(t - self.t0, 3), **obj}
        self._enqueue(name, json.dumps(row, ensure_ascii=False, default=str) + "\n")

    def _rec(self, name: str, obj: dict) -> None:
        if self.dir is None:
            return
        try:
            self._rec_locked(name, obj)      # ロック不要: enqueue のみ (名前解決は書き込み側)
        except Exception:  # noqa: BLE001
            pass

    def api(self, peer, req, rep, dt_ms: float | None = None) -> None:
        """参賽者 API の 1 往復。ping は数が多いので窓 (127.0.0.1) 発は落とす。"""
        if self.dir is None:
            return
        cmd = req.get("cmd") if isinstance(req, dict) else None
        if cmd == "ping" and peer and peer[0] == "127.0.0.1":
            return
        self._rec("api_io.jsonl", {"peer": f"{peer[0]}:{peer[1]}" if peer else None, "cmd": cmd,
                                   "req": _compact(req), "rep": _compact(rep),
                                   **({"dt_ms": round(dt_ms, 1)} if dt_ms is not None else {})})

    def telemetry(self, msg: dict) -> None:
        if self.dir is None:
            return
        self._rec("telemetry.jsonl", {"pos": msg.get("pos"), "rpy": msg.get("rpy"),
                                      "session": (msg.get("session") or {}).get("state")})

    def joints(self, d) -> None:
        self._rec("joints.jsonl", {"joints": d})

    def event(self, kind: str, **fields) -> None:
        self._rec("events.jsonl", {"kind": kind, **fields})

    def input(self, source: str, **fields) -> None:
        """操作者の入力 (status 窓のクリック / ビューアのキー / 操控窓・user model API / 手柄) を 1 行ずつ。"""
        self._rec("inputs.jsonl", {"source": source, **_compact(fields)})

    def logline(self, text: str) -> None:
        if self.dir is None:
            return
        try:
            if "bridge.log" in self._f:
                self._enqueue("bridge.log", f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] {text}\n")
        except Exception:  # noqa: BLE001
            pass

    def mic(self, data: bytes, latency_s: float = 0.0) -> None:
        """会場マイク。読み出したチャンクは latency_s (入力遅延) だけ前の音なので、
        先頭チャンクの壁時計をそのぶん戻して mic.wav の原点にする。"""
        if self.dir is None:
            return
        try:
            if "mic.pcm" not in self._f:
                return
            if self._mic_t_first is None:
                self._mic_t_first = time.time() - latency_s
                self._manifest["mic_t_first_wall"] = self._mic_t_first
                self._manifest["mic_input_latency_s"] = latency_s
            self._enqueue("mic.pcm", bytes(data))
            self._mic_n += len(data) // 2
        except Exception:  # noqa: BLE001
            pass

    def robot_voice(self, pcm: bytes, latency_s: float = 0.0) -> None:
        """say の PCM を **耳に届く時刻**の位置に置く (mic.wav と同じ時間軸)。
        呼び出しは橋がスピーカーへ渡す瞬間 (API 到着ではなく、キューから出した瞬間)。
        位置 = max(前チャンクの終わり, 今 + latency_s): スピーカーは FIFO で実時間再生するので
        速く届いたチャンクは前の続きに並び、間が空けば無音で埋まる。latency_s は再生装置の
        出力遅延 (sim: pyaudio の実測値 / 実機: DSLC8_VOICE_LATENCY) で、耳に届く時刻へ寄せる。"""
        if self.dir is None:
            return
        try:
            if "robot_voice.pcm" not in self._f:
                return
            self._voice_latency = latency_s
            pos = int((time.time() + latency_s - self.t0) * RATE)
            # ★ 無音で埋めるのは「本物の切れ目」(VOICE_GAP_MIN_S 以上) だけ。以前は 1 サンプルでも壁時計が
            #   先行していれば埋めていたため、20ms パケットごとに呼ばれる win_audio 経路では時計の揺れが
            #   発話の途中に 1〜16 サンプルの零を数百回挿入し、再生でブツブツ鳴った (2026-10-03 大会ログで判明;
            #   実際のスピーカー出力は連続していた)。短い先行は前パケットの続きに連結する。
            if pos - self._voice_n > int(VOICE_GAP_MIN_S * RATE):
                self._enqueue("robot_voice.pcm", bytes(2 * (pos - self._voice_n)))
                self._voice_n = pos
            self._enqueue("robot_voice.pcm", bytes(pcm))
            self._voice_n += len(pcm) // 2
        except Exception:  # noqa: BLE001
            pass
