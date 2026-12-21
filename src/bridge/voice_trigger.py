#!/usr/bin/env python3
"""voice_trigger.py — 「システムリセット」の音声トリガ (会場の橋だけが持つ。配布物には入らない)。

DSLC8_VOICE_RESET=1 の opt-in。橋のマイクを OpenAI realtime transcription へ送り続ける
(課金あり) ので既定 OFF。計時とリセットの本体は mjlab_ctrl/dialogue_session.py。
"""
from __future__ import annotations

import asyncio
import base64
import json
import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
from mjlab_ctrl.dialogue_session import (  # noqa: E402
    KEYWORD, MESSAGES, SR, audio_seconds, is_reset_keyword, load_announcements, resolve_openai_key)

VOICE_RESET = os.environ.get("DSLC8_VOICE_RESET", "0") == "1"
GUIDE_COOLDOWN_S = 8.0


class VoiceTrigger:
    """「システムリセット」の音声トリガ (橋が持つ。DSLC8_VOICE_RESET=1 の opt-in)。

    橋のマイク (16k) を OpenAI realtime transcription へ流し、確定した認識文で
    request_reset() を呼ぶ。時間外 (is_idle()) の発話には案内アナウンスを speak() で流す。
    自分や sim のアナウンスがマイクに回り込む間は mute() で認識結果を無視する。
    API キーが無ければ無効。切断時は 3 秒後に再接続する。"""

    URL = "wss://api.openai.com/v1/realtime?intent=transcription"
    MODEL = os.environ.get("DSLC8_ASR_MODEL", "gpt-4o-mini-transcribe")

    def __init__(self, request_reset, is_idle, speak, log=None, guide_pcm: bytes | None = None):
        self._request_reset = request_reset
        self._is_idle = is_idle
        self._speak = speak
        self.log = log or (lambda m: print(f"[voice] {m}", flush=True))
        self._guide = guide_pcm if guide_pcm is not None else load_announcements(self.log)["guide"]
        self.key = resolve_openai_key()
        self.enabled = bool(self.key)
        self._q: queue.Queue = queue.Queue(maxsize=100)     # 100ms × 100 = 10 秒分
        self._ws = None
        self._loop = None
        self._mute_until = 0.0
        self._last_guide = 0.0
        if self.enabled:
            threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True).start()
        else:
            self.log("⚠ OpenAI API キー未設定 → 音声トリガ「システムリセット」は無効")

    # ---- 外部から ----
    def feed_mic(self, pcm: bytes) -> None:
        if not self.enabled:
            return
        try:
            self._q.put_nowait(pcm)
        except queue.Full:
            pass                      # 接続断の間は捨てる (再接続後に古い音声を流さない)

    def mute(self, seconds: float) -> None:
        self._mute_until = max(self._mute_until, time.time() + seconds)

    def restart(self) -> None:
        """転写セッションを閉じる (_run が即座に新しいセッションを張る) = 認識履歴を跨がせない。"""
        ws, loop = self._ws, self._loop
        if ws is not None and loop is not None:
            asyncio.run_coroutine_threadsafe(ws.close(), loop)

    def on_transcript(self, text: str) -> None:
        text = (text or "").strip()
        if not text:
            return
        if time.time() < self._mute_until:
            self.log(f"(アナウンス中の認識を無視: {text})")
            return
        hit = is_reset_keyword(text)
        idle = self._is_idle()
        # 認識結果は全て残す (運営が「何と聞き取られたか」を確認できるように)
        self.log(f"🎤 「{text}」" + (" → リセット" if hit else " (時間外)" if idle else ""))
        if hit:
            self._request_reset()
        elif idle and time.time() - self._last_guide >= GUIDE_COOLDOWN_S:
            self._last_guide = time.time()
            self.mute(audio_seconds(self._guide) + 1.5)
            self.log(f"🔊 {MESSAGES['guide']}")
            self._speak(self._guide)

    # ---- OpenAI realtime transcription ----
    async def _run(self):
        import websockets  # noqa: PLC0415
        cfg = {"type": "session.update", "session": {
            "type": "transcription",
            "audio": {"input": {
                "format": {"type": "audio/pcm", "rate": 24000},
                # prompt = 語彙バイアス。無いと語頭が落ちて「捨て無リセット」等になる (GCP 実測)
                "transcription": {"model": self.MODEL, "language": "ja",
                                  "prompt": f"合図の言葉: {KEYWORD}"},
                "turn_detection": {"type": "server_vad", "threshold": 0.5,
                                   "prefix_padding_ms": 500, "silence_duration_ms": 500}}}}}
        self._loop = asyncio.get_running_loop()
        while True:
            try:
                async with websockets.connect(
                        self.URL, additional_headers={"Authorization": f"Bearer {self.key}"},
                        open_timeout=15, max_size=4 * 1024 * 1024) as ws:
                    self._ws = ws
                    await ws.send(json.dumps(cfg))
                    while not self._q.empty():
                        self._q.get_nowait()
                    pump = asyncio.create_task(self._pump(ws))
                    try:
                        async for raw in ws:
                            ev = json.loads(raw)
                            t = ev.get("type", "")
                            if t == "conversation.item.input_audio_transcription.completed":
                                self.on_transcript(ev.get("transcript", ""))
                            elif t == "error":
                                self.log(f"ASR エラー: {ev.get('error')}")
                            elif t.endswith("session.updated"):
                                self.log(f"音声トリガ 準備完了 ({self.MODEL})")
                    finally:
                        self._ws = None
                        pump.cancel()
                self.log("転写セッションを張り直します")
            except Exception as e:  # noqa: BLE001
                self.log(f"ASR 接続断 ({type(e).__name__}: {e}) — 3 秒後に再接続")
                await asyncio.sleep(3)

    async def _pump(self, ws):
        import numpy as np  # noqa: PLC0415
        while True:
            # run_in_executor(self._q.get) は cancel 不能で、再接続のたびに get() で固まった
            # 執行スレッドが残り音声を横取りする → 非同期ポーリングで取り出す
            try:
                pcm = self._q.get_nowait()
            except queue.Empty:
                await asyncio.sleep(0.02)
                continue
            x = np.frombuffer(pcm, dtype=np.int16).astype(np.float32)
            m = int(len(x) * 24000 / SR)
            up = np.interp(np.linspace(0, len(x) - 1, m), np.arange(len(x)), x).astype(np.int16)
            await ws.send(json.dumps({"type": "input_audio_buffer.append",
                                      "audio": base64.b64encode(up.tobytes()).decode()}))
