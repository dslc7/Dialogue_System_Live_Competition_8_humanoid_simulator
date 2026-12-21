#!/usr/bin/env python3
"""dialogue_session.py — 予選の対話セッション (システムリセット → 5 分 → 強制終了)。

計時とリセットの本体 (DialogueSession) は **sim (mjlab_sim.py) が持つ**。ローカル開発でも
会場でも同じ Backspace のリセット関数から始まり、テレメトリの "session" で参賽者に伝わる
(api.Robot.session())。実機は sim が無いので real_bridge.py が同じクラスを持つ。
音声トリガ (会場の橋のみ) は src/bridge/voice_trigger.py (配布物には入らない)。

  トリガ (どれでも同じ経路):
    * キーボード   MuJoCo ビューア窓で Backspace / 操控窓 (user_control.py) で Backspace
    * マウス       status 窓の RESET ボタン
    * CLI          .venv/bin/python src/mjlab_ctrl/mjlab_joystick.py system-reset
    * Xbox 手柄    Start
    * 音声         「システムリセット」と発話 (会場の橋のみ。DSLC8_VOICE_RESET=1 の opt-in)
  受理: ロボットと部長を初期配置へ (sim は 2 秒後の再整列で確定) → resetting (say は捨てられる。
        reset_pending が進む) → ロボットの音声が止まってから (上限 DSLC8_RESET_QUIET_SEC=3 秒)
        アナウンス再生 (sim の PC / 実機は胸スピーカー) → 鳴り終わったら active (対話開始)。
        ★ reset_seq は受理の瞬間に進む (参賽者は進行中の対話を即打ち切る)。**計時・記録・対話開始の合図
        (state=active) はアナウンスが鳴り終わった瞬間から** (resetting 中は数えない)
  時間: active から DSLC8_DIALOGUE_SEC (既定 300 秒) で closing (新しい発話は受け付けない)。
        進行中のロボット発話が終わり次第 (上限 DSLC8_CLOSE_GRACE_SEC=30 秒) idle にして
        終了アナウンス。以後 参賽者の say は捨てられ、マイクは無音 (橋、ローカルは api.py)。
        「話し終えた」は会場では橋が再生完了を見て、ローカルでは api.py / 参賽者プログラムが
        {"cmd": "session_drained"} で sim に知らせる
  時間外に発話があれば案内アナウンスだけ流す (音声トリガ有効時)

アナウンス音声は data/session_audio/*.wav (16k mono int16)。作り直しは主催者側で
    OPENAI_API_KEY=... .venv/bin/python src/bridge/gen_session_audio.py
"""
from __future__ import annotations

import os
import queue
import shutil
import subprocess
import threading
import time
import wave

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
AUDIO_DIR = os.path.join(_REPO, "data", "session_audio")
SR = 16000
KEYWORD = "システムリセット"
# 語頭が VAD に削られて「ステムリセット」と聞き取られることがある (GCP 実測 2/5 回)
KEYWORD_FORMS = (KEYWORD, "ステムリセット")
MESSAGES = {
    "reset_ack": "システムをリセットしました。対話を開始してください。",
    "end": "対話が終了しました。評価をお願いします。",
    "guide": "システムリセットと発話、またはコントローラーを操作し、対話を開始してください。",
}
DEFAULT_DURATION_S = float(os.environ.get("DSLC8_DIALOGUE_SEC", "300"))
CLOSE_GRACE_S = float(os.environ.get("DSLC8_CLOSE_GRACE_SEC", "30"))
RESET_QUIET_S = float(os.environ.get("DSLC8_RESET_QUIET_SEC", "3"))


def normalize_ja(text: str) -> str:
    """認識結果の表記ゆれ (空白/句読点/ひらがな) を吸収してキーワード照合できる形にする。"""
    out = []
    for ch in text:
        if ch.isspace() or ch in "、。,.!?！？「」『』()（）…・-":
            continue
        if "ぁ" <= ch <= "ゖ":
            ch = chr(ord(ch) + 0x60)
        out.append(ch)
    return "".join(out)


def is_reset_keyword(text: str) -> bool:
    t = normalize_ja(text or "")
    return any(k in t for k in KEYWORD_FORMS)


def resolve_openai_key() -> str:
    """configs/config.local.yaml → config.yaml → 環境変数 (gen_tour12 と同じ順)。"""
    key = ""
    try:
        import yaml  # noqa: PLC0415
        for c in ("config.local.yaml", "config.yaml"):
            try:
                key = yaml.safe_load(open(os.path.join(_REPO, "configs", c)))["openai"].get("api_key") or ""
            except Exception:  # noqa: BLE001
                key = ""
            if key:
                break
    except ImportError:
        pass
    key = key or os.environ.get("OPENAI_API_KEY", "")
    return "" if key == "your-api-key-here" else key


def _beep(count: int) -> bytes:
    import array  # noqa: PLC0415
    import math  # noqa: PLC0415
    n = int(SR * 0.15)
    tone = array.array("h", (int(6000 * math.sin(2 * math.pi * 880 * i / SR)
                                 * min(1.0, (n - i) / (SR * 0.05))) for i in range(n)))
    return (tone.tobytes() + bytes(int(SR * 0.08) * 2)) * count


def load_announcements(log=print) -> dict:
    """data/session_audio/<name>.wav を読む。無ければ警告してビープで代替する。"""
    out, missing = {}, []
    for i, name in enumerate(MESSAGES, 1):
        p = os.path.join(AUDIO_DIR, f"{name}.wav")
        try:
            with wave.open(p, "rb") as w:
                if (w.getframerate(), w.getnchannels(), w.getsampwidth()) != (SR, 1, 2):
                    raise ValueError("16kHz mono int16 ではありません")
                out[name] = w.readframes(w.getnframes())
        except (OSError, wave.Error, ValueError) as e:
            missing.append(f"{name} ({e})")
            out[name] = _beep(i)
    if missing:
        log("⚠ アナウンス音声が無い/不正 → ビープで代替: " + "; ".join(missing)
            + "\n   作り直し: OPENAI_API_KEY=... .venv/bin/python src/bridge/gen_session_audio.py")
    return out


def audio_seconds(pcm: bytes) -> float:
    return len(pcm) / (SR * 2)


class LocalSpeaker:
    """この PC のスピーカーで 16k mono PCM を鳴らす (sim のアナウンス用)。
    音声デバイスが無い環境では 1 回だけ告げて捨てる (sim を落とさない)。"""

    def __init__(self, log=print):
        self.log = log
        self._q: queue.Queue = queue.Queue(maxsize=16)
        threading.Thread(target=self._writer, daemon=True).start()

    def enqueue(self, pcm: bytes) -> None:
        try:
            self._q.put_nowait(pcm)
        except queue.Full:
            pass

    def _writer(self):
        st, up = None, 1
        while True:
            pcm = self._q.get()
            if st is None:
                st, up = self._open()
            if st:
                try:
                    if up > 1:
                        import numpy as np  # noqa: PLC0415
                        pcm = np.repeat(np.frombuffer(pcm, dtype=np.int16), up).tobytes()
                    st.write(pcm)
                except Exception as e:  # noqa: BLE001
                    self.log(f"⚠ アナウンス再生失敗: {e}")

    def _open(self):
        try:
            import pyaudio  # noqa: PLC0415
            pa = pyaudio.PyAudio()
            try:
                st, up = pa.open(format=pyaudio.paInt16, channels=1, rate=SR, output=True,
                                 frames_per_buffer=1600), 1
            except OSError:
                # 16kHz を受けない出力デバイス (裸 ALSA 等) は 48kHz で開いて 3 倍に伸ばす
                st, up = pa.open(format=pyaudio.paInt16, channels=1, rate=SR * 3,
                                 output=True, frames_per_buffer=4800), 3
            self.log(f"スピーカー: {pa.get_default_output_device_info().get('name', '?')} ({SR * up}Hz)")
            return st, up
        except Exception as e:  # noqa: BLE001
            err = f"{type(e).__name__}: {e}"
        # 配布 requirements は pyaudio を任意にしているので、無い環境でも README 前提の
        # alsa-utils (dialogue_demo.py と同じ aplay) で鳴らす
        if shutil.which("aplay"):
            self.log("スピーカー: aplay (pyaudio 無し)")
            return _Aplay(), 1
        self.log(f"⚠ スピーカーを開けません ({err}; aplay も無し) — アナウンスはログのみ")
        return False, 1


class _Aplay:
    def write(self, pcm: bytes) -> None:
        subprocess.run(["aplay", "-q", "-t", "raw", "-f", "S16_LE", "-r", str(SR), "-c", "1"],
                       input=pcm, check=True, stderr=subprocess.DEVNULL)


class DialogueSession:
    """状態: idle → resetting (受理。音声が止まるのを待ってアナウンス) → active (対話。受理から
    duration_s) → closing (時間切れ。話し終わりを待ってアナウンス) → idle。スレッド安全。

    sim (mjlab_sim.py) が持ち、Backspace 経路のリセット実行時に reset() を呼ぶ。
    実機では real_bridge.py が持つ。speak = アナウンスの再生先 (16k mono PCM)。
    resetting / closing の待ちは drained() (ロボットの音声が止まった) か上限秒数で終わる。
    どちらも参賽者のアナウンスと音声が重ならないための同じ仕組み (_await_quiet)。"""

    def __init__(self, speak, clear_speech=None, on_start=None, on_end=None, on_await_quiet=None,
                 duration_s: float = DEFAULT_DURATION_S, close_grace_s: float = CLOSE_GRACE_S,
                 reset_quiet_s: float = RESET_QUIET_S, log=None, on_active=None):
        self._speak = speak
        self._clear_speech = clear_speech or (lambda: None)
        self._on_start = on_start or (lambda: None)       # 受理 (resetting へ) の直後
        self._on_active = on_active or (lambda: None)     # 対話開始 (active へ) の直後 = 計時・記録・合図の起点
        self._on_end = on_end or (lambda: None)
        # 待ち始めに呼ぶ (phase = "reset" | "closing")。橋は再生完了を見て drained() を返す
        self._on_await_quiet = on_await_quiet or (lambda phase: None)
        self.duration_s = float(duration_s)
        self.close_grace_s = float(close_grace_s)
        self.reset_quiet_s = float(reset_quiet_s)
        self._drained = threading.Event()
        self._awaiting: str | None = None
        self.log = log or (lambda m: print(f"[session] {m}", flush=True))
        self.state = "idle"
        self.reset_seq = 0        # 受理 (resetting) で進む = 参賽者は「進行中の対話を止めろ」の合図に使う
        self.reset_pending = 0    # (= reset_seq。互換のため残す)
        self.t_reset = 0.0
        self.t_end = 0.0
        self._lock = threading.Lock()
        self.audio = load_announcements(self.log)
        self.voice = None     # 同じプロセスに音声トリガ (voice_trigger.VoiceTrigger) があれば結線 (実機)
        self.log(f"待機中 (対話時間 {self.duration_s:.0f}s)。トリガ: Backspace / status 窓 RESET / "
                 "mjlab_joystick.py system-reset / 手柄 Start")

    # ------------------------------------------------------------ 遷移
    def reset(self, source: str) -> None:
        """受理: resetting へ (進行中なら仕切り直し)。**計時と reset_seq はまだ進めない** —
        音声停止待ち → 受理アナウンスが鳴り終わって active になった時点 (_run_reset) から
        (2026-09-26 利用者要望: 合図・録画・カウントダウンは対話が実際に始まる瞬間から)。"""
        with self._lock:
            self.reset_seq += 1            # ★ 受理で進める: 参賽者プログラムはこれで進行中の対話を即座に打ち切る
            self.reset_pending = self.reset_seq
            token = self.reset_seq
            self.state = "resetting"
        self.log(f"★ システムリセット受理 ({source}) #{token} — 音声が止まるのを待ってアナウンス、"
                 f"鳴り終わり (active) から {self.duration_s:.0f}s の対話")
        self._clear_speech()
        try:
            self._on_start()
        except Exception as e:  # noqa: BLE001
            self.log(f"on_start 失敗: {e}")
        if self.voice is not None:
            self.voice.restart()
        threading.Thread(target=self._run_reset, args=(token,), daemon=True).start()

    def _run_reset(self, token: int) -> None:
        self._await_quiet(token, "reset", self.reset_quiet_s)
        if not self._is_pending(token):
            return
        self.announce("reset_ack")
        # 鳴り終わってから対話開始 (参賽者はここで挨拶を始めてよい)
        self._sleep_unless_changed(token, audio_seconds(self.audio["reset_ack"]))
        with self._lock:
            if token != self.reset_pending or self.state != "resetting":
                return
            seq = self.reset_seq
            self.t_reset = time.time()
            self.t_end = self.t_reset + self.duration_s
            self.state = "active"
        self.log(f"対話開始 #{seq} (ここから {self.duration_s:.0f}s: 計時・記録・参賽者への合図)")
        try:
            self._on_active()
        except Exception as e:  # noqa: BLE001
            self.log(f"on_active 失敗: {e}")
        threading.Thread(target=self._deadline, args=(seq,), daemon=True).start()

    def _deadline(self, seq: int) -> None:
        while True:
            with self._lock:
                if seq != self.reset_seq:
                    return                      # 仕切り直された古いタイマ
                left = self.t_end - time.time()
            if left <= 0:
                break
            time.sleep(min(left, 0.5))
        with self._lock:
            if seq != self.reset_seq or self.state not in ("active", "resetting"):
                return
            self.state = "closing"
        self.log(f"■ 対話時間終了 #{seq} — 新しい発話は受け付けず、ロボットが話し終えてから"
                 f"終了アナウンス (最長 {self.close_grace_s:.0f}s)")
        self._await_quiet(seq, "closing", self.close_grace_s)
        with self._lock:
            if seq != self.reset_seq or self.state != "closing":
                return
            self.state = "idle"
        self.log(f"■ 対話終了 #{seq} — 以後 say は捨てられ、マイクは無音")
        self._clear_speech()
        try:
            self._on_end()
        except Exception as e:  # noqa: BLE001
            self.log(f"on_end 失敗: {e}")
        self.announce("end")
        if self.voice is not None:
            self.voice.restart()

    def _await_quiet(self, key: int, phase: str, cap: float) -> None:
        """ロボットの音声が止まるまで待つ (drained() か上限)。resetting (key=reset_pending) /
        closing (key=reset_seq) 共通。"""
        with self._lock:
            if key != (self.reset_pending if phase == "reset" else self.reset_seq):
                return
            self._awaiting = phase
            self._drained.clear()
        try:
            self._on_await_quiet(phase)
        except Exception as e:  # noqa: BLE001
            self.log(f"on_await_quiet 失敗: {e}")
        if not self._drained.wait(timeout=cap):
            self.log(f"音声停止の通知が無いまま上限 {cap:.0f}s に達した → 進める")
        with self._lock:
            self._awaiting = None

    def _sleep_unless_changed(self, token: int, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end:
            if not self._is_pending(token):
                return
            time.sleep(0.1)

    def _is_pending(self, token: int) -> bool:
        with self._lock:
            return token == self.reset_pending and self.state == "resetting"

    def _is(self, seq: int, state: str) -> bool:
        with self._lock:
            return seq == self.reset_seq and self.state == state

    def drained(self) -> None:
        """ロボットの音声が止まった (橋 / api.py / 参賽者プログラムから)。待ちを即座に終える。"""
        with self._lock:
            phase = self._awaiting
            if phase is None:
                return
            self._drained.set()
        self.log("ロボットの音声停止 → " + ("受理アナウンスへ" if phase == "reset" else "終了アナウンスへ"))

    # ------------------------------------------------------------ 参照
    def active(self) -> bool:
        return self.state == "active"

    def snapshot(self) -> dict:
        if self.state == "active":
            left = self.t_end - time.time()
        elif self.state == "resetting":
            left = self.duration_s               # まだ数えていない (active から)
        else:
            left = 0.0
        return {"state": self.state, "reset_seq": self.reset_seq, "reset_pending": self.reset_pending,
                "reset_t": self.t_reset, "remaining_s": round(max(0.0, left), 1), "duration_s": self.duration_s}

    def announce(self, name: str) -> None:
        pcm = self.audio[name]
        if self.voice is not None:
            self.voice.mute(audio_seconds(pcm) + 1.5)
        self.log(f"🔊 {MESSAGES[name]}")
        self._speak(pcm)
