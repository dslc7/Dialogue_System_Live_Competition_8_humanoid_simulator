#!/usr/bin/env python3
"""主催者アナウンス音声 (data/session_audio/*.wav, 16k mono int16) を OpenAI TTS で生成する。

    OPENAI_API_KEY=... .venv/bin/python src/bridge/gen_session_audio.py

文言の出典は dialogue_session.MESSAGES (ここを直したら再生成する)。"""
import json
import os
import sys
import urllib.request
import wave

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from mjlab_ctrl.dialogue_session import AUDIO_DIR, MESSAGES, SR, resolve_openai_key  # noqa: E402

KEY = resolve_openai_key()
if not KEY:
    raise SystemExit("OpenAI API キー未設定 (configs/config.local.yaml か環境変数 OPENAI_API_KEY)")
os.makedirs(AUDIO_DIR, exist_ok=True)
for name, text in MESSAGES.items():
    body = json.dumps({"model": "gpt-4o-mini-tts", "voice": "alloy", "input": text,
                       "response_format": "pcm",
                       "instructions": "会場アナウンスとして、はっきりと落ち着いた声で。"}).encode()
    req = urllib.request.Request("https://api.openai.com/v1/audio/speech", data=body,
                                 headers={"Authorization": f"Bearer {KEY}",
                                          "Content-Type": "application/json"})
    x = np.frombuffer(urllib.request.urlopen(req, timeout=60).read(), dtype=np.int16)
    m = int(len(x) * SR / 24000)
    y = np.interp(np.linspace(0, len(x) - 1, m), np.arange(len(x)),
                  x.astype(np.float32)).astype(np.int16)
    p = os.path.join(AUDIO_DIR, f"{name}.wav")
    with wave.open(p, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes(y.tobytes())
    print(f"{p}  {len(y) / SR:.1f}s  「{text}」")
