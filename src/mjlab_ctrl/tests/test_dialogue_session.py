#!/usr/bin/env python3
"""dialogue_session / voice_trigger の単体テスト (外部依存なし):
    python3 src/mjlab_ctrl/tests/test_dialogue_session.py"""
import os
import sys
import time

_SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, _SRC)
sys.path.insert(0, os.path.join(_SRC, "bridge"))
os.environ.pop("OPENAI_API_KEY", None)          # VoiceTrigger は接続せず、判定ロジックだけ試す
from mjlab_ctrl import dialogue_session as ds  # noqa: E402
import voice_trigger as vt  # noqa: E402


class Rec:
    def __init__(self):
        self.audio = None
        self.spoken, self.logs, self.quiet = [], [], []
        self.cleared = self.started = self.ended = 0

    def on_await_quiet(self, phase):
        self.quiet.append(phase)

    def speak(self, pcm):
        self.spoken.append(next(n for n, a in self.audio.items() if a == pcm))

    def clear(self):
        self.cleared += 1

    def start(self):
        self.started += 1

    def end(self):
        self.ended += 1

    def log(self, m):
        self.logs.append(m)


def make(duration=0.6, grace=0.3, quiet=0.2):
    r = Rec()
    s = ds.DialogueSession(speak=r.speak, clear_speech=r.clear, on_start=r.start, on_end=r.end,
                           on_await_quiet=r.on_await_quiet, duration_s=duration,
                           close_grace_s=grace, reset_quiet_s=quiet, log=r.log)
    # 実 wav (数秒) の代わりに短いビープ。個数を変えて区別できるようにする (reset_ack=0.23s)
    s.audio = {k: ds._beep(i) for i, k in enumerate(ds.MESSAGES, 1)}
    r.audio = s.audio
    return r, s


def make_voice(idle=True):
    r = Rec()
    calls = []
    st = {"idle": idle}
    v = vt.VoiceTrigger(request_reset=lambda: calls.append(1), is_idle=lambda: st["idle"],
                        speak=r.speak, log=r.log, guide_pcm=b"guide")
    r.audio = {"guide": b"guide"}
    return r, v, calls, st


def test_keyword():
    for t in ("システムリセット", "システム リセット。", "えー、システム、リセット！", "しすてむりせっと",
              "システム・リセットです", "ステムリセット。"):
        assert ds.is_reset_keyword(t), t
    for t in ("リセットして", "システムを止めて", ""):
        assert not ds.is_reset_keyword(t), t


ACK = 0.23      # ビープ 1 個ぶんのアナウンス長


def test_reset_resetting_active_closing_idle():
    r, s = make(1.0, grace=0.5, quiet=5.0)
    assert s.snapshot()["state"] == "idle" and not s.active() and s.snapshot()["remaining_s"] == 0.0
    assert set(s.audio) == set(ds.MESSAGES) and all(s.audio.values())
    s.reset("test"); time.sleep(0.05)
    assert s.state == "resetting" and s.reset_seq == 1 and r.started == 1 and r.quiet == ["reset"]
    assert r.spoken == [] and 0 < s.snapshot()["remaining_s"] <= 1.0   # 計時は受理から
    s.drained()                                      # 音声が止まった → アナウンス → 鳴り終わって active
    time.sleep(0.05)
    assert r.spoken == ["reset_ack"] and s.state == "resetting"
    time.sleep(ACK + 0.1)
    assert s.active()
    time.sleep(1.0 - ACK)                            # 受理から 1.0s で closing
    assert s.state == "closing" and r.quiet == ["reset", "closing"] and r.ended == 0
    assert s.snapshot()["remaining_s"] == 0.0 and r.spoken == ["reset_ack"]
    time.sleep(0.6)                                  # 話し終わりの通知なし → 上限 0.5s で終了
    assert s.state == "idle" and r.spoken == ["reset_ack", "end"] and r.ended == 1 and r.cleared == 2


def test_reset_quiet_cap():
    r, s = make(5.0, quiet=0.2)
    s.reset("a")                                     # drained が来なくても上限 0.2s でアナウンス
    time.sleep(0.2 + ACK + 0.15)
    assert s.active() and r.spoken == ["reset_ack"]


def test_drained_ends_closing_early():
    r, s = make(0.3, grace=5.0, quiet=0.0)
    s.reset("a"); time.sleep(0.5)
    assert s.state == "closing"
    s.drained()                                      # ロボットが話し終えた → 上限を待たず終了
    time.sleep(0.2)
    assert s.state == "idle" and r.spoken == ["reset_ack", "end"]
    s.drained()                                      # 待っていない時の通知は無視
    assert s.state == "idle"


def test_reset_during_resetting_and_closing():
    r, s = make(1.0, grace=5.0, quiet=5.0)
    s.reset("a"); time.sleep(0.05)
    s.reset("b"); time.sleep(0.05)                   # resetting 中の再リセット: 古い待ちは捨てる
    assert s.state == "resetting" and s.reset_seq == 2
    s.drained(); time.sleep(ACK + 0.2)
    assert s.active() and r.spoken == ["reset_ack"]  # 古い #1 のアナウンスは鳴らない
    time.sleep(0.8)                                  # b の受理から 1.0s で closing
    assert s.state == "closing"
    s.reset("c"); time.sleep(0.05)                   # closing 中の仕切り直し: 古いタイマは終了させない
    assert s.state == "resetting" and s.reset_seq == 3 and r.ended == 0


def test_reset_restarts_window():
    r, s = make(0.6, quiet=0.0)
    s.reset("a"); time.sleep(0.4)
    s.reset("b"); time.sleep(0.4)
    assert s.active() and s.reset_seq == 2 and r.ended == 0      # 古いタイマは終了させない
    time.sleep(0.9)                                              # 0.6s + closing 上限 0.3s の後
    assert s.state == "idle" and r.ended == 1 and r.spoken == ["reset_ack", "reset_ack", "end"]


def test_voice_transcript_paths():
    r, v, calls, st = make_voice(idle=True)
    v.on_transcript("こんにちは")
    assert r.spoken == ["guide"] and calls == []
    v.on_transcript("こんにちは")                        # 案内の再生中は無視
    assert r.spoken == ["guide"]
    v._mute_until = 0.0
    v.on_transcript("こんにちは")                        # 冷却時間内は案内を繰り返さない
    assert r.spoken == ["guide"]
    v._last_guide = 0.0
    v.on_transcript("こんにちは")
    assert r.spoken == ["guide", "guide"]
    v.mute(5.0)
    v.on_transcript("システムリセット")                  # アナウンス中の回り込みは無視
    assert calls == []
    v._mute_until = 0.0
    v.on_transcript("システムリセット")
    assert calls == [1]
    st["idle"] = False
    v._mute_until = 0.0
    v.on_transcript("奥に置きたい")                      # 対話中は案内しない
    assert r.spoken == ["guide", "guide"]


def test_session_wires_voice():
    class FakeVoice:
        muted, restarted = 0.0, 0
        def mute(self, sec): self.muted += sec
        def restart(self): self.restarted += 1
    r, s = make(0.5, grace=0.1, quiet=0.0)
    s.voice = FakeVoice()
    s.reset("a"); time.sleep(0.1)
    assert s.voice.restarted == 1 and s.voice.muted > 1.5       # 受理: 張り直し + アナウンス中は黙る
    time.sleep(0.9)
    assert s.state == "idle" and s.voice.restarted == 2         # 終了でも張り直し


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn(); print(f"PASS {name}")
    print("ALL PASS")
