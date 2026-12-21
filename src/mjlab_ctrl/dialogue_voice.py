#!/usr/bin/env python3
"""dialogue_voice.py — **音声対話デモ (公式スタック)**。マイクで話すと店長(robot)が
gpt-realtime で応答し、会話に応じて移動 (waypoint/座標) と身振りを実行する。

dialogue_demo.py (テキスト対話) の音声版。robot 制御は同じく api.Robot だけを使う
ので、sim でも実機でも同じ経路 (仮想リモコン=公式 wireless_remote / rt/arm_sdk)。
旧 src/dialogue_system/g1_realtime_dialogue.py は gear-sonic 専用 (ZMQ 5556) で、
公式スタックでは robot が一切動かない — 本ファイルがその置き換え。

起動 (3 端末):
    端末1: bash scripts/core/run_sim.sh
    端末2: bash scripts/core/run_deploy.sh
    端末3: bash scripts/test/test_dialogue.sh      (= 本ファイル)

会話モードは 2 つ:
  * **half (既定)**: 店長は必ず言い切る。発話終了で「🎤 >>> あなたの番です」と
    表示されてから話す。発話中はマイク遮断 = 自声誤認ゼロで確実。
  * **full (全二重)**: `test_dialogue.sh full`。部長はいつでも割り込んで話せる。
    PipeWire のエコー消去 (module-echo-cancel, webrtc) を自動有効化し、
    発話中は VAD 閾値を上げて残余エコーの誤検知を抑える。

対話は「システムリセット」(ビューアの Backspace / status 窓の RESET / 会場では対話者の発話) で
始まり (店長が挨拶)、5 分の時間切れで打ち切られて次のリセットを待つ
(api.Robot.session() を 1 秒ごとに見る)。ローカル開発でも会場でも同じ。

環境変数:
    DIALOGUE_MODE=half|full       会話モード (既定 half。test_dialogue.sh full で full)
    DIALOGUE_MIC / DIALOGUE_SPK   pyaudio デバイス番号 or 名前の部分一致 (既定: default。
                                  指定するとエコー消去を経由しなくなるので注意)
    DIALOGUE_AEC=0                エコー消去を使わない (full は half へ落ちる)
    DIALOGUE_IDLE_SEC             無言でも店長が続けるまでの秒数 (既定 10)
    DIALOGUE_PROMPT               システムプロンプトのファイルパス
"""
from __future__ import annotations

import asyncio
import base64
import json
import math
import os
import sys
import threading
import time
import traceback

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", ".."))
sys.path.insert(0, _HERE)

from api import Robot  # noqa: E402
from live_dialogue import STORE_LAYOUT, _selectable_motions  # noqa: E402

SR = 24000            # gpt-realtime の PCM レート
DEV_RATE = 48000      # 一般的なデバイス既定 (48k↔24k は 2 倍の整数比で変換)


class _SessionEnded(Exception):
    """主催者側で対話時間が終わった / 仕切り直された (1 回の対話を抜ける合図)。"""


# ---------------------------------------------------------------- 設定
class _quiet_stderr:
    """PyAudio 初期化中だけ stderr を捨てる。ALSA/JACK が存在しない音声後端を
    探るたびに出す無害な警告 (Invalid card / jack server is not running 等) を
    黙らせる。実際の失敗は Python 例外で伝わるので情報は失われない。"""

    def __enter__(self):
        self._fd = os.dup(2)
        self._null = os.open(os.devnull, os.O_WRONLY)
        os.dup2(self._null, 2)

    def __exit__(self, *exc):
        os.dup2(self._fd, 2)
        os.close(self._fd)
        os.close(self._null)
        return False


class _AECManager:
    """PipeWire/PulseAudio の module-echo-cancel (webrtc) を起動中だけ有効化する。

    有効になると仮想デバイス g1_aec_src / g1_aec_sink が既定になり、スピーカーへ
    流した robot の声がマイク入力から差し引かれる = robot 発話中も部長の声だけを
    認識できる (barge-in 可)。終了時に既定デバイスとモジュールを必ず元へ戻す。"""

    SRC, SINK = "g1_aec_src", "g1_aec_sink"

    def __init__(self):
        self._mid: str | None = None
        self._prev: tuple[str, str] | None = None

    def _run(self, *args):
        import subprocess  # noqa: PLC0415
        return subprocess.run(["pactl", *args], capture_output=True,
                              text=True, timeout=5)

    def start(self) -> bool:
        try:
            if self._run("info").returncode != 0:
                return False
            # 前回異常終了の残骸があれば掃除
            for line in self._run("list", "modules", "short").stdout.splitlines():
                if "module-echo-cancel" in line and self.SRC in line:
                    self._run("unload-module", line.split()[0])
            prev_src = self._run("get-default-source").stdout.strip()
            prev_sink = self._run("get-default-sink").stdout.strip()
            r = self._run("load-module", "module-echo-cancel",
                          f"aec_method=webrtc source_name={self.SRC} "
                          f"sink_name={self.SINK}")
            if r.returncode != 0 or not r.stdout.strip().isdigit():
                return False
            self._mid = r.stdout.strip()
            self._prev = (prev_src, prev_sink)
            if (self._run("set-default-source", self.SRC).returncode != 0
                    or self._run("set-default-sink", self.SINK).returncode != 0):
                self.stop()
                return False
            return True
        except Exception:  # noqa: BLE001  (pactl 不在など)
            return False

    def stop(self) -> None:
        try:
            if self._prev:
                self._run("set-default-source", self._prev[0])
                self._run("set-default-sink", self._prev[1])
            if self._mid:
                self._run("unload-module", self._mid)
        except Exception:  # noqa: BLE001
            pass
        self._mid = None
        self._prev = None


def _load_openai_cfg() -> dict:
    """API キー解決順: configs/config.local.yaml → config.yaml → 環境変数。"""
    import yaml  # noqa: PLC0415
    cfg = {}
    for c in ("config.local.yaml", "config.yaml"):
        try:
            cfg = yaml.safe_load(open(os.path.join(_REPO, "configs", c)))["openai"]
            if cfg.get("api_key"):
                break
        except Exception:  # noqa: BLE001
            continue
    key = cfg.get("api_key") or os.environ.get("OPENAI_API_KEY", "")
    if not key or key == "your-api-key-here":
        raise RuntimeError("OpenAI API キーが未設定 (configs/config.local.yaml か "
                           "環境変数 OPENAI_API_KEY)")
    return {"key": key, "model": cfg.get("realtime_model", "gpt-realtime")}


def _resolve_device(pa, spec: str | None, is_input: bool, purpose: str) -> int | None:
    """spec=None → 既定デバイス / 数字 → その番号 / 文字列 → 名前の部分一致。"""
    if spec and spec.isdigit():
        i = int(spec)
        if i < pa.get_device_count():
            d = pa.get_device_info_by_index(i)
            ch = d["maxInputChannels"] if is_input else d["maxOutputChannels"]
            if ch > 0:
                return i
        print(f"[{purpose}] device={spec} は存在しない/方向が違う → 既定デバイスを使用",
              flush=True)
        spec = None
    if spec:
        for i in range(pa.get_device_count()):
            d = pa.get_device_info_by_index(i)
            ch = d["maxInputChannels"] if is_input else d["maxOutputChannels"]
            if ch > 0 and spec.lower() in d["name"].lower():
                return i
        print(f"[{purpose}] '{spec}' に一致なし → 既定デバイスを使用", flush=True)
    try:
        d = (pa.get_default_input_device_info() if is_input
             else pa.get_default_output_device_info())
        return int(d["index"])
    except OSError:
        return None


# ---------------------------------------------------------------- 本体
class VoiceDialogue:
    def __init__(self, robot: Robot, mode: str = "half"):
        self.r = robot
        cfg = _load_openai_cfg()
        self.key, self.model = cfg["key"], cfg["model"]
        # mode: "half" = 店長は必ず言い切り、終わってから部長が話す (確実)
        #       "full" = 全二重。部長はいつでも割り込める (要エコー消去)
        self.mode = mode
        self.barge_in = (mode == "full")
        self.ws = None
        self.loop: asyncio.AbstractEventLoop | None = None
        self._abuf = bytearray()          # 再生待ち PCM (24kHz)
        self._gate_until = 0.0            # この時刻まではマイク入力を遮断 (エコー防止)
        self._resp_active = False
        self._resp_audio = False          # 現在の response が音声を出したか
        self._need_more = False           # tool だけで終わった → 発話を追加要求
        self._user_speaking = False
        self._last_activity = time.monotonic()  # 無言検知 (silence_watchdog) の基準
        self._stop_flag = False            # stop_moving の念押し用
        self._resp_pending_t = 0.0         # response.create 送信済み・created 未着の窓
        self._nav_thread: threading.Thread | None = None
        self._trial_id = 0                 # 何回目の対話か (古いマイク中継スレッドの退出判定)
        self._closing = False              # 時間切れ: 話し終えるまで待ち、新しい発話はしない
        self._drained_sent = False
        self._motions = set(_selectable_motions()) & set(robot.list_motions())
        self._resp_text = ""               # 現在の response の書き起こし (記録用)
        from dialogue_log import DialogueLog  # noqa: PLC0415
        # 旧 (08-28) システムと同じく、店長が自分から案内を進め、返答ごとに身振りを添える (既定 ON)。
        # 会場で「部長に求められてから動く」にしたいときだけ DIALOGUE_PROACTIVE=0。
        self.proactive = os.environ.get("DIALOGUE_PROACTIVE", "1") == "1"
        self._resp_gestured = False        # この response で select_motion が呼ばれたか (無ければ自動で 1 つ)
        self._auto_gest_i = 0
        self.log = DialogueLog("dialogue", echo=lambda m: print(m, flush=True))
        self.log.event("meta", mode=mode, real=bool(getattr(robot, "_real", False)),
                       model=self.model, motions=len(self._motions), proactive=self.proactive)
        if self.proactive:
            print("[voice] 店長が自分から案内を進めます (DIALOGUE_PROACTIVE=0 で部長主導に)", flush=True)

    # ---------------------------------------------------------- セッション
    async def _connect(self):
        import websockets  # noqa: PLC0415
        url = f"wss://api.openai.com/v1/realtime?model={self.model}"
        for attempt in range(3):          # リセット直後の接続失敗で対話プログラムを落とさない
            try:
                self.ws = await websockets.connect(
                    url, additional_headers={"Authorization": f"Bearer {self.key}"},
                    open_timeout=15, max_size=16 * 1024 * 1024)
                break
            except Exception as e:  # noqa: BLE001
                if attempt == 2:
                    raise
                print(f"[voice] gpt-realtime 接続失敗 ({type(e).__name__}) — 再試行", flush=True)
                await asyncio.sleep(2.0)
        await asyncio.wait_for(self.ws.recv(), 10)      # session.created
        await self._send({"type": "session.update", "session": self._session_cfg()})
        print("[voice] gpt-realtime セッション確立", flush=True)

    REAL_LAYOUT = """

【実会場の間取り (競技ステージ)】
- waypoint は整数格子のみ: x 0〜7 (1 目盛 ≈ 0.95m) × y -2〜+2 (1 目盛 ≈ 0.51m)。
- go_to には整数座標だけを渡す (例 go_to(3, 1))。
- ({tx}, {ty}) には机があり進入禁止 (経路は自動で迂回される)。
- (0, 0) が入口 (ホーム)。facing 0 度 = 会場の奥 (+x) 向き。
- ★移動 (go_to) は、部長に求められたか合意が取れたときだけ。
  自分から売り場を歩き回らないこと。
"""

    def _session_cfg(self) -> dict:
        # 既定は configs/prompt_dslc8.txt。配布物には**入っていない**ので
        # (対話の中身は競技課題そのもの)、無ければ見本にフォールバックする。
        # 自分のプロンプトは DIALOGUE_PROMPT で指定する。
        prompt_path = os.environ.get("DIALOGUE_PROMPT") or next(
            (q for q in (os.path.join(_REPO, "configs", "prompt_dslc8.txt"),
                         os.path.join(_REPO, "configs", "prompt_sample.txt"))
             if os.path.exists(q)),
            os.path.join(_REPO, "configs", "prompt_sample.txt"))
        if getattr(self.r, "_real", False):
            try:
                _tb = (self.r.mv.js.send({"cmd": "ping"}) or {}).get("state", {}).get("table") or [5, 0]
            except Exception:  # noqa: BLE001
                _tb = [5, 0]
            layout = self.REAL_LAYOUT.replace("{tx}", str(_tb[0])).replace("{ty}", str(_tb[1]))
        else:
            layout = STORE_LAYOUT
        self.log.event("meta", prompt=os.path.relpath(prompt_path, _REPO),
                       layout="real" if getattr(self.r, "_real", False) else "sim")
        instr = open(prompt_path, encoding="utf-8").read() + layout + f"""
【音声対話の技術的な約束ごと】
- 相手はマイク越しに話します。返答は音声で読み上げられるので短く。
- 移動は go_to (座標)、身振りは select_motion、停止は stop_moving を呼びます。
- **移動と身振りは同時に使えません**。着いてから身振りをします。
- 「(システム通知: …) 」はあなたにだけ見える進行情報です。内容を復唱しないでください。

※ ロボットの人格・状況設定・案内の筋書き・どこをどの順で回るかは、
   **プロンプト側 (DIALOGUE_PROMPT) で指定してください**。ここには持たせていません
   — それらは競技課題そのものだからです。
"""
        if self.proactive:
            instr += """
【デモ用: 主体的な案内 (DIALOGUE_PROACTIVE=1)】
この指示は、上にある「移動は部長に求められたときだけ」「自分から歩き回らない」より**優先**する。
- 挨拶したらすぐ案内を申し出て、「次は◯◯へご案内します」と一言添えて go_to を呼び、店内を
  一巡させる (目安の順路: 中央通路 (2,0) → 奥棚 (4,2) → 突き当たり棚 (7,1) → 丸テーブル前 (4,0))。
  部長の返事や許可を待って立ち止まらない。
- 部長が黙っていても自分から場を進行する。到着したら目の前の売り場を紹介し、次へ誘う。
- 部長の指示は常に最優先 (別の行き先を言われたら go_to を呼び直す)。
- 話すたびに合う身振りを 1 つ添える (移動中を除く)。
"""
        tools = [
            {"type": "function", "name": "select_motion",
             "description": "会話に合った身振りを 1 つ再生する。",
             "parameters": {"type": "object", "properties": {
                 "motion": {"type": "string", "enum": sorted(self._motions)}},
                 "required": ["motion"]}},
            {"type": "function", "name": "go_to",
             "description": "店内の world 座標 (x, y) [m] へ移動する。facing は到着後に"
                            "向く方位 [度] (90=奥棚側)。床の青い円はどこでも指定可。",
             "parameters": {"type": "object", "properties": {
                 "x": {"type": "number"}, "y": {"type": "number"},
                 "facing": {"type": "number"}},
                 "required": ["x", "y"]}},
            {"type": "function", "name": "stop_moving",
             "description": "進行中の移動を直ちに止める。",
             "parameters": {"type": "object", "properties": {}}},
        ]
        return {
            "type": "realtime",
            "instructions": instr,
            "output_modalities": ["audio"],
            "audio": {
                "input": {"format": {"type": "audio/pcm", "rate": SR},
                          "transcription": {"model": "whisper-1"},
                          "turn_detection": {"type": "server_vad", "threshold": 0.5,
                                             "prefix_padding_ms": 300,
                                             "silence_duration_ms": 800}},
                "output": {"voice": "shimmer",
                           "format": {"type": "audio/pcm", "rate": SR}},
            },
            "tools": tools,
            "tool_choice": "auto",
        }

    async def _send(self, msg: dict):
        if self.ws is not None:
            await self.ws.send(json.dumps(msg))

    def _resp_busy(self) -> bool:
        """応答が進行中か、response.create を送って created 待ちの間 True。"""
        return self._resp_active or (time.monotonic() - self._resp_pending_t < 3.0)

    async def _set_vad(self, threshold: float, silence_ms: int):
        """server VAD の感度を動的に変更する。

        robot の発話中は AEC の残余エコーが VAD を誤発火させ、自声を部長の
        発言として拾ってしまう (実測: 韓国語の意味不明な転写)。再生中だけ
        閾値を上げ、部長がはっきり話した時だけ割込みが通るようにする。"""
        await self._send({"type": "session.update", "session": {
            "type": "realtime", "audio": {"input": {
                "turn_detection": {"type": "server_vad", "threshold": threshold,
                                   "prefix_padding_ms": 300,
                                   "silence_duration_ms": silence_ms}}}}})

    async def _create_response(self):
        if self._closing:
            return                     # 時間切れ後は新しい発話を始めない
        self._resp_pending_t = time.monotonic()
        await self._send({"type": "response.create"})

    # ---------------------------------------------------------- マイク → WS
    async def stream_mic(self):
        if getattr(self.r, "_real", False):
            return await self._stream_mic_real()
        import pyaudio  # noqa: PLC0415
        loop = asyncio.get_event_loop()
        q: asyncio.Queue = asyncio.Queue()
        with _quiet_stderr():
            pa = pyaudio.PyAudio()
        idx = _resolve_device(pa, os.environ.get("DIALOGUE_MIC"), True, "マイク")
        if idx is None:
            pa.terminate()
            raise RuntimeError("[マイク] 入力デバイスが見つかりません")
        info = pa.get_device_info_by_index(idx)
        print(f"[マイク] {info['name']} device={idx}, {DEV_RATE}Hz → {SR}Hz"
              + ("" if self.barge_in else "  (再生中は遮断=エコー防止)"), flush=True)

        def cb(in_data, frame_count, time_info, status):
            pcm = np.frombuffer(in_data, dtype=np.int16)[::2]       # 48k→24k
            if self._closing or (not self.barge_in and time.monotonic() < self._gate_until):
                pcm = np.zeros_like(pcm)   # 遮断中も無音を送り、入力流を途切れさせない
            loop.call_soon_threadsafe(q.put_nowait, pcm.tobytes())
            return (None, pyaudio.paContinue)

        stream = pa.open(format=pyaudio.paInt16, channels=1, rate=DEV_RATE,
                         input=True, input_device_index=idx,
                         frames_per_buffer=2048, stream_callback=cb)
        stream.start_stream()
        try:
            while True:
                pcm = await q.get()
                await self._send({"type": "input_audio_buffer.append",
                                  "audio": base64.b64encode(pcm).decode()})
        finally:
            stream.stop_stream(); stream.close(); pa.terminate()

    # ------------------------------------------------- 実機 (会場マイク/G1喇叭)
    async def _stream_mic_real(self):
        """会場マイク (api.mic_chunks, 16k) → 24k へ補間して model へ。"""
        print("[マイク] 会場マイク (橋 5595, 16k→24k)"
              + ("" if self.barge_in else "  (再生中は遮断=エコー防止)"), flush=True)
        loop = asyncio.get_event_loop()
        q: asyncio.Queue = asyncio.Queue()

        def worker():
            my = self._trial_id
            for chunk in self.r.mic_chunks(chunk_ms=100):
                if self._trial_id != my:
                    break              # 前の対話の中継: 次の対話へ二重に流さない
                x = np.frombuffer(chunk, dtype=np.int16).astype(np.float32)
                m = int(len(x) * SR / 16000)
                xi = np.interp(np.linspace(0, len(x) - 1, m),
                               np.arange(len(x)), x).astype(np.int16)
                if self._closing or (not self.barge_in and time.monotonic() < self._gate_until):
                    xi = np.zeros_like(xi)      # 遮断中も無音を送り続ける
                loop.call_soon_threadsafe(q.put_nowait, xi.tobytes())

        threading.Thread(target=worker, daemon=True).start()
        while True:
            pcm = await q.get()
            await self._send({"type": "input_audio_buffer.append",
                              "audio": base64.b64encode(pcm).decode()})

    async def _play_audio_real(self):
        """model の 24k PCM → 16k へ落として G1 の胸のスピーカーへ (api.speaker)。"""
        print("[スピーカー] G1 の胸 (橋経由, 24k→16k)", flush=True)
        spk = self.r.speaker()
        was_talking = False
        # ★ 送出は「実時間より LEAD 秒先行」を保つ (2026-09-27)。旧: 0.9 倍実時間で送る = 先行量が
        #   100ms ごとに 10ms しか増えず、句首は先行ゼロ。橋のスピーカー緩衝は ~100ms しか無いので、
        #   到着の揺れや自プロセスの一瞬の停止でそのまま欠けた。先頭 LEAD 秒ぶんは一気に送り、
        #   以後は実時間 + LEAD を超えないよう待つ (送り過ぎると割込み時に橋側で切れない音が残る)。
        LEAD = max(0.0, min(2.0, float(os.environ.get("DIALOGUE_SEND_LEAD", "0.3"))))
        t_start = 0.0; sent = 0.0
        while True:
            if not self._abuf and was_talking and not self._resp_active:
                was_talking = False
                if self.barge_in:
                    await self._set_vad(0.5, 800)
                self._last_activity = time.monotonic()
                print("\n🎤 >>> あなたの番です。どうぞお話しください "
                      "(黙っていれば店長が続けます)", flush=True)
            if self._abuf:
                if not was_talking and self.barge_in:
                    await self._set_vad(0.85, 700)
                if not was_talking:
                    t_start = time.monotonic(); sent = 0.0     # 発話の先頭: 先行量の基準を張り直す
                was_talking = True
                chunk = bytes(self._abuf[:4800])          # 100ms@24k
                del self._abuf[:4800]
                x = np.frombuffer(chunk, dtype=np.int16).astype(np.float32)
                m = int(len(x) * 16000 / SR)
                xi = np.interp(np.linspace(0, len(x) - 1, m),
                               np.arange(len(x)), x).astype(np.int16)
                sent += len(x) / SR
                # 再生が終わる見込み (= 先頭からの実時間 + 送った尺) までマイクを塞ぐ (エコー防止)
                self._gate_until = t_start + sent + 0.8
                await asyncio.get_event_loop().run_in_executor(
                    None, spk.write, xi.tobytes())
                ahead = sent - (time.monotonic() - t_start)   # 実時間に対する先行量
                if ahead > LEAD:
                    await asyncio.sleep(ahead - LEAD)
            else:
                await asyncio.sleep(0.02)

    # ---------------------------------------------------------- WS → スピーカー
    async def play_audio(self):
        if getattr(self.r, "_real", False):
            return await self._play_audio_real()
        import pyaudio  # noqa: PLC0415
        with _quiet_stderr():
            pa = pyaudio.PyAudio()
        idx = _resolve_device(pa, os.environ.get("DIALOGUE_SPK"), False, "スピーカー")
        if idx is None:
            pa.terminate()
            raise RuntimeError("[スピーカー] 出力デバイスが見つかりません")
        info = pa.get_device_info_by_index(idx)
        print(f"[スピーカー] {info['name']} device={idx}, {DEV_RATE}Hz", flush=True)
        stream = pa.open(format=pyaudio.paInt16, channels=1, rate=DEV_RATE,
                         output=True, output_device_index=idx, frames_per_buffer=4096)
        stream.start_stream()
        was_talking = False
        # stream.write 中に stop/close すると PortAudio がヒープを壊して対話プログラムごと落ちる
        # (対話中のリセットで再現: "PaAlsaStream_EndProcessing failed" → malloc_consolidate)。
        # cancel された await では executor の write を待てない (future だけが cancelled になる) ので、
        # write と close を同じロックで直列化する
        spk_lock = threading.Lock()

        def _write(data: bytes) -> None:
            with spk_lock:
                stream.write(data)
        try:
            while True:
                if not self._abuf and was_talking and not self._resp_active:
                    was_talking = False
                    if self.barge_in:
                        await self._set_vad(0.5, 800)   # 発話終了 → 感度を通常へ
                    # 店長の発話終了 = 部長の番。待機中であることを明確に示す。
                    # 無言タイマ (silence_watchdog) は**この瞬間から**起算する
                    # (response.done 起算だと再生時間ぶん待ちが目減りする)。
                    self._last_activity = time.monotonic()
                    print("\n🎤 >>> あなたの番です。どうぞお話しください "
                          "(黙っていれば店長が続けます)", flush=True)
                if self._abuf:
                    if not was_talking and self.barge_in:
                        # 全二重: AEC の残余エコーで自声を拾わないよう
                        # 発話中だけ割込み閾値を上げる
                        await self._set_vad(0.85, 700)
                    was_talking = True
                    chunk = bytes(self._abuf[:4096])
                    del self._abuf[:4096]
                    up = np.repeat(np.frombuffer(chunk, dtype=np.int16), 2)  # 24k→48k
                    # write はデバイスバッファが空くまでブロックする = ほぼ実時間で
                    # 消化される。この塊の尺 + 余韻 0.6s だけマイクを塞ぐ (エコー防止)。
                    # ブロックはイベントループを止めないよう executor へ逃がす。
                    self._gate_until = time.monotonic() + len(chunk) / 2 / SR + 0.6
                    await asyncio.get_event_loop().run_in_executor(None, _write, up.tobytes())
                else:
                    await asyncio.sleep(0.01)
        finally:
            await asyncio.get_event_loop().run_in_executor(None, spk_lock.acquire)
            try:
                stream.stop_stream(); stream.close(); pa.terminate()
            finally:
                spk_lock.release()

    # ---------------------------------------------------------- WS 受信
    async def recv_loop(self):
        async for raw in self.ws:
            try:
                ev = json.loads(raw)
            except Exception:  # noqa: BLE001
                continue
            t = ev.get("type", "")
            if t == "response.created":
                self._resp_active, self._resp_audio = True, False
                self._resp_pending_t = 0.0
                self._resp_text = ""
                self._resp_gestured = False
                print("🤖 店長: ", end="", flush=True)
            elif t == "response.output_audio.delta":
                b64 = ev.get("delta", "")
                if b64:
                    self._abuf.extend(base64.b64decode(b64))
                    self._resp_audio = True
            elif t == "response.output_audio_transcript.delta":
                self._resp_text += ev.get("delta", "")
                print(ev.get("delta", ""), end="", flush=True)
            elif t == "response.function_call_arguments.done":
                await self._on_function_call(ev)
            elif t == "response.done":
                self._resp_active = False
                self._last_activity = time.monotonic()
                print(flush=True)
                if self._resp_text.strip():
                    self.log.event("robot_speech", text=self._resp_text.strip(), audio=self._resp_audio)
                    self._resp_text = ""
                    if self.proactive and not self._resp_gestured:
                        # 旧システム同様、返答には必ず身振りを添える (executor で = 音声送出を止めない)
                        asyncio.get_event_loop().run_in_executor(None, self._auto_gesture)
                if self._need_more and not self._resp_audio:
                    # tool 呼び出しだけで音声が無い → 発話を生成させる
                    self._need_more = False
                    await self._create_response()
                else:
                    self._need_more = False
            elif t == "input_audio_buffer.speech_started":
                self._user_speaking = True
                self._last_activity = time.monotonic()
                print("\n🎤 [話し中...]", flush=True)
                if self.barge_in and (self._abuf or self._resp_active):
                    self._abuf.clear()                 # 再生を打ち切る
                    self.log.event("notice", source="barge_in", text="部長の割込みで再生/生成を打ち切り")
                    if self._resp_active:              # 生成も止める (割込み)
                        await self._send({"type": "response.cancel"})
            elif t == "input_audio_buffer.speech_stopped":
                self._user_speaking = False
                self._last_activity = time.monotonic()
                print("✅ [認識中...]", flush=True)
            elif t == "conversation.item.input_audio_transcription.completed":
                self._last_activity = time.monotonic()
                tr = (ev.get("transcript") or "").strip()
                if tr:
                    print(f"👤 部長: {tr}", flush=True)
                    self.log.event("user_speech", text=tr)
            elif t == "error":
                err = ev.get("error", {}) or {}
                if err.get("code") == "response_cancel_not_active":
                    pass    # 割込みと response 完了の競合 — 無害なので黙る
                else:
                    print(f"\n[エラー] {err or ev}", flush=True)
                    self.log.event("error", text=str(err or ev)[:500])

    # ---------------------------------------------------------- tool 実行
    async def _on_function_call(self, ev: dict):
        name = ev.get("name", "")
        call_id = ev.get("call_id", "")
        try:
            args = json.loads(ev.get("arguments", "{}") or "{}")
        except Exception:  # noqa: BLE001
            args = {}
        # ★ 工具の実行 (橋への UDP 往復 / 移動の停止待ち) は必ず executor へ。event loop で同期に呼ぶと、
        #   同じ loop で回っている音声送出 (_play_audio_real) が止まり、橋のスピーカーが枯れて耳側で
        #   0.1s 欠ける (2026-09-27 に「一句に一度」の欠落として顕在化。旧 08-28 版は整句を溜めてから
        #   送っていたので露呈しなかった)。
        out = await asyncio.get_event_loop().run_in_executor(None, self._exec_tool, name, args)
        if name == "select_motion" and out.startswith("OK"):
            self._resp_gestured = True
        print(f"\n[{name}] {args} → {out}", flush=True)
        self.log.event("tool_call", name=name, args=args, result=out)
        await self._send({"type": "conversation.item.create",
                          "item": {"type": "function_call_output",
                                   "call_id": call_id, "output": out}})
        self._need_more = True

    def _play_after_current(self, m: str) -> None:
        def run():
            try:
                self.r.wait_motion(timeout=15.0)
                if not (self._nav_thread is not None and self._nav_thread.is_alive()):
                    self.r.play_motion(m)
            except Exception as e:  # noqa: BLE001
                self.log.event("tool_call", name="select_motion", args={"motion": m}, result=f"後追い再生 失敗: {e}")
        threading.Thread(target=run, daemon=True).start()

    _AUTO_GESTURES = ("hand_on_chest", "offer_turn_palm", "arms_open", "present_with_both_hands",
                      "welcome_arms", "underline_air_emphasis")

    def _auto_gesture(self) -> None:
        """LLM が身振りを選ばなかった返答に、控えめな身振りを輪番で添える (移動中は付けない)。"""
        navigating = self._nav_thread is not None and self._nav_thread.is_alive()
        if navigating:
            return
        cand = [m for m in self._AUTO_GESTURES if m in self._motions] or sorted(self._motions)[:1]
        if not cand:
            return
        m = cand[self._auto_gest_i % len(cand)]; self._auto_gest_i += 1
        try:
            try:
                self.r.play_motion(m)
            except RuntimeError:
                self._play_after_current(m)
            self.log.event("tool_call", name="select_motion", args={"motion": m}, result="OK 自動 (返答に身振りなし)")
            print(f"[auto-gesture] {m}", flush=True)
        except Exception as e:  # noqa: BLE001
            self.log.event("tool_call", name="select_motion", args={"motion": m}, result=f"自動 失敗: {e}")

    def _cancel_current_nav(self, timeout: float = 3.0) -> bool:
        """進行中の移動を止め、nav スレッドの終了まで待つ (行き先変更・停止用)。"""
        t = self._nav_thread
        if t is None or not t.is_alive():
            return True
        self._stop_flag = True
        deadline = time.monotonic() + timeout
        while t.is_alive() and time.monotonic() < deadline:
            self.r.stop_move()      # route 入口のクリアに負けないよう念押し
            t.join(0.1)
        return not t.is_alive()

    def _exec_tool(self, name: str, args: dict) -> str:
        navigating = self._nav_thread is not None and self._nav_thread.is_alive()
        if name == "select_motion":
            m = args.get("motion", "")
            if m not in self._motions:
                return f"不明な動作 {m}"
            if navigating:
                return "移動中は身振り不可"
            try:
                self.r.play_motion(m)
                return "OK 再生開始"
            except RuntimeError:
                # 橋/機体は再生中の動作を捨てる規則 (運営側) → 参賽者側で終わりを待ってから再生
                self._play_after_current(m)
                return "OK 前の身振りの後に再生"
        if name == "go_to":
            try:
                # 可動範囲 = 床の青い円 (1m 格子) の外接 (ライブコンペ8間取り)。
                # 進入不可な玄関・丸テーブルは goto 側の回避が処理する。
                x = max(0.0, min(7.0, float(args["x"])))
                y = max(-2.0, min(2.0, float(args["y"])))
            except (KeyError, TypeError, ValueError):
                return "x, y が不正"
            facing = args.get("facing")
            facing = float(facing) if facing is not None else None
            # 移動中の新しい行き先 = 行き先変更 (旧: 「すでに移動中」で拒否して
            # いたため、歩行中の指示が黙殺されていた — 2026-08-19 利用者報告)
            if navigating and not self._cancel_current_nav():
                return "進行中の移動を停止できませんでした"
            self._start_nav(x, y, facing, label=f"({x:+.1f},{y:+.1f})")
            return (f"OK 行き先を ({x:+.1f},{y:+.1f}) に変更" if navigating
                    else f"OK ({x:+.1f},{y:+.1f}) へ移動開始")
        if name == "stop_moving":
            # go_to 直後の stop は、nav スレッドの route 入口が停止旗を
            # クリアする前に届くと消えてしまう。1 秒間念押しして確実に通す。
            self._stop_flag = True
            self.r.stop_move()
            threading.Thread(target=self._reassert_stop, daemon=True).start()
            return "OK 停止"
        return f"未知の tool {name}"

    def _reassert_stop(self):
        for _ in range(20):
            t = self._nav_thread
            if not self._stop_flag or t is None or not t.is_alive():
                return
            self.r.stop_move()
            time.sleep(0.05)

    def _start_nav(self, x, y, facing, label: str):
        self._stop_flag = False            # 新しい移動意図 = 前回の停止を破棄

        def run():
            my = self._trial_id
            print(f"\n[案内] → {label} 開始", flush=True)
            try:
                # 身振り再生中の歩き出しはポリシーが腕偏差に弱く不安定 → 待つ
                self.r.wait_motion(timeout=12.0)
                res = self.r.goto(x, y, facing=facing)
            except Exception as e:  # noqa: BLE001
                res = {"ok": False, "error": str(e)}
            legs = res.get("legs") or []
            if any(l.get("canceled") for l in legs):
                print(f"[案内] {label} 停止要求で中断", flush=True)
                return
            failed = bool(res.get("error")) or any(l.get("fallen") for l in legs)
            try:
                p = self.r.position()
                where = f"実位置=({p['x']:+.2f},{p['y']:+.2f})"
            except Exception:  # noqa: BLE001
                where = "実位置=不明"
            state = "失敗" if failed else "到着"
            print(f"[案内] {label} {state} {where}"
                  + (f"  ({res.get('error')})" if res.get("error") else ""), flush=True)
            if self.loop is not None and self._trial_id == my:   # 前の対話の到着を次へ混ぜない
                asyncio.run_coroutine_threadsafe(
                    self._notify_arrival(label, res.get("ok", False), failed=failed),
                    self.loop)
        self._nav_thread = threading.Thread(target=run, daemon=True)
        self._nav_thread.start()

    async def _notify_arrival(self, label: str, ok: bool, failed: bool = False):
        for _ in range(150):               # 進行中の応答と衝突させない (最大 15s)
            if not self._resp_busy():
                break
            await asyncio.sleep(0.1)
        if failed:
            text = (f"（システム通知: {label} への移動に失敗しました。部長に一言"
                    f"詫びて、その場で会話を続けてください。）")
        else:
            text = (f"（システム通知: {label} に到着{'' if ok else ' (誤差大)'}。"
                    f"この通知文や地名の括弧書きを読み上げず、目の前の売り場を"
                    f"自然に 1〜2 文で紹介してください。直前に部長から別の指示が"
                    f"あった場合はそちらを優先してください。）")
        self.log.event("nav", label=label, result=("failed" if failed else ("arrived" if ok else "arrived (誤差大)")))
        self.log.event("notice", source="arrival", text=text)
        await self._send({"type": "conversation.item.create", "item": {
            "type": "message", "role": "user", "content": [{
                "type": "input_text", "text": text}]}})
        await self._create_response()
        self._last_activity = time.monotonic()

    # ---------------------------------------------------------- 無言検知
    async def silence_watchdog(self):
        """部長が黙っても店長が自分から会話・案内を進める (既定 10s)。"""
        default_idle = "0" if (getattr(self.r, "_real", False) and not self.proactive) else "10"
        idle = float(os.environ.get("DIALOGUE_IDLE_SEC", default_idle))
        if idle <= 0:
            print("[voice] 無言ウォッチドッグ OFF (部長主導。DIALOGUE_IDLE_SEC で変更可)",
                  flush=True)
            return
        while True:
            await asyncio.sleep(0.5)
            if (self._closing or self._resp_busy() or self._user_speaking or self._abuf
                    or time.monotonic() < self._gate_until
                    or time.monotonic() - self._last_activity < idle):
                continue
            navigating = self._nav_thread is not None and self._nav_thread.is_alive()
            if navigating:
                txt = ("（システム通知: 移動中です。歩きながら、向かっている売り場の"
                       "見どころを 1 文だけ話してください。部長から新しい行き先の"
                       "指示が無い限り、移動 tool は呼ばないこと。）")
            else:
                txt = (f"（システム通知: 部長が {idle:.0f} 秒ほど無言です。あなたから"
                       "会話を進めてください。まだ案内していない売り場があれば一言"
                       "添えて go_to で次へ案内し、一巡済みなら感想を聞くか"
                       "締めくくってください。）")
            self._last_activity = time.monotonic()
            print("\n⏱  [無言 → 店長が続ける]", flush=True)
            self.log.event("notice", source="watchdog", text=txt, navigating=navigating)
            await self._send({"type": "conversation.item.create", "item": {
                "type": "message", "role": "user",
                "content": [{"type": "input_text", "text": txt}]}})
            await self._create_response()

    # ---------------------------------------------------------- 実行
    async def run(self):
        self.loop = asyncio.get_event_loop()
        sess = self.r.session()
        if sess is None:
            await self._trial(None)        # session を持たない古い sim: 従来どおり即開始
            return
        # 「システムリセット」(Backspace / RESET / 発話 / 手柄) ごとに 1 回の対話 (予選 5 分) を回す。
        # 時間切れは gpt-realtime のセッションごと閉じ、次のリセットで文脈を新規にする
        seen = -1 if sess.get("state") == "active" else sess.get("reset_seq", 0)
        while True:
            print("\n⏳ システムリセット待ち (ビューアで Backspace / status 窓の RESET / 会場では発話)",
                  flush=True)
            quiet_told = None
            while True:
                sess = await self.loop.run_in_executor(None, self.r.session) or {}
                if sess.get("state") == "active" and sess.get("reset_seq", 0) != seen:
                    seen = sess["reset_seq"]
                    break
                _pend = sess.get("reset_pending", sess.get("reset_seq"))
                if (sess.get("state") == "resetting" and quiet_told != _pend
                        and not getattr(self.r, "_real", False)):
                    # 待機中 (何も話していない) のリセット: 上限 3 秒を待たせず即アナウンスへ
                    quiet_told = _pend
                    await self.loop.run_in_executor(
                        None, lambda: self.r.mv.js.send({"cmd": "session_drained"}, expect_reply=False))
                await asyncio.sleep(0.5)
            print(f"\n★ 対話開始 #{seen} (残り {sess.get('remaining_s', 0):.0f}s)", flush=True)
            try:
                await self._trial(seen)
                self.log.event("session", phase="end", seq=seen, reason="対話ループ終了")
            except _SessionEnded as e:
                print(f"\n■ {e}", flush=True)
                self.log.event("session", phase="end", seq=seen, reason=str(e))
            except Exception as e:  # noqa: BLE001  1 回の対話の失敗で対話プログラムを落とさない
                traceback.print_exc()
                self.log.event("error", text=f"{type(e).__name__}: {e}", seq=seen)
                print("\n■ この対話は中断しました (上の例外)。次のシステムリセットを待ちます", flush=True)
            self._abuf.clear()
            self._cancel_current_nav()
            self.r.stop_move()
            if not getattr(self.r, "_real", False):
                # ローカル: 音声を止めた → sim に知らせる (アナウンスが重ならない)
                await self.loop.run_in_executor(
                    None, lambda: self.r.mv.js.send({"cmd": "session_drained"}, expect_reply=False))

    async def _session_watch(self, seq: int):
        """時間切れ (closing → 話し終えてから idle) / 仕切り直しを検知して対話を打ち切る。"""
        while True:
            await asyncio.sleep(1.0)
            sess = await self.loop.run_in_executor(None, self.r.session) or {}
            if sess.get("reset_seq", 0) != seq:
                raise _SessionEnded("システムリセットで仕切り直し")
            state = sess.get("state")
            if state == "idle":
                raise _SessionEnded("対話時間が終了しました (主催者側の 5 分)")
            if state == "closing":
                if not self._closing:
                    self._closing = True
                    print("\n■ 対話時間終了 — 話し終えてから終了します (新しい発話はしません)", flush=True)
                    self.log.event("session", phase="closing", seq=seq)
                if not self._drained_sent and not self._abuf and not self._resp_busy():
                    self._drained_sent = True
                    if not getattr(self.r, "_real", False):     # 会場では橋が再生完了を見る
                        await self.loop.run_in_executor(
                            None, lambda: self.r.mv.js.send({"cmd": "session_drained"}))

    async def _trial(self, seq: int | None):
        self._trial_id += 1
        self._abuf.clear()
        self._closing = self._drained_sent = False
        self._resp_active = self._need_more = self._user_speaking = False
        self._resp_pending_t = 0.0
        await self._connect()
        self.log.event("session", phase="start", seq=seq, trial=self._trial_id)
        print("\n🎤 マイクに向かって話してください (部長役)。Ctrl+C で終了。\n"
              "   例:「奥の展示物まで案内して」「右の棚に行って」「手を振って」「止まって」\n"
              "   黙っていると店長が自分から案内を進めます。\n", flush=True)
        tasks = [asyncio.create_task(self.recv_loop()),
                 asyncio.create_task(self.stream_mic()),
                 asyncio.create_task(self.play_audio()),
                 asyncio.create_task(self.silence_watchdog())]
        if seq is not None:
            tasks.append(asyncio.create_task(self._session_watch(seq)))
        # 店長から口火を切る (実機: 挨拶だけして部長の言葉を待つ)
        if getattr(self.r, "_real", False) and not self.proactive:
            kick = ("（システム通知: 部長が入口に現れました。短く挨拶だけして、"
                    "部長が話し出すのを待ってください。案内の申し出や移動は"
                    "部長に求められてから。）")
        else:
            kick = ("（システム通知: 部長が入口から来店しました。挨拶し、身振りを添えて売り場の"
                    "ご案内を申し出て、そのまま go_to で中央通路 (2, 0) へ案内を始めてください。"
                    "部長の返事を待たなくてよいです。）") if self.proactive else (
                    "（システム通知: 部長が入口から来店しました。挨拶し、身振りを"
                    "添えて売り場のご案内を申し出てください。）")
        self.log.event("notice", source="kickoff", text=kick)
        await self._send({"type": "conversation.item.create", "item": {
            "type": "message", "role": "user", "content": [{
                "type": "input_text", "text": kick}]}})
        await self._create_response()
        self._last_activity = time.monotonic()
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_EXCEPTION)
            errs = [d.exception() for d in done if not d.cancelled() and d.exception() is not None]
            for e in errs:                 # 同時に落ちた場合はセッション終了を優先して扱う
                if isinstance(e, _SessionEnded):
                    raise e
            if errs:
                raise errs[0]
        finally:
            for tk in tasks:
                tk.cancel()
            if self.ws is not None:
                try:
                    await self.ws.close()
                except Exception:  # noqa: BLE001
                    pass


def main() -> int:
    print("[voice] 公式スタックへ接続中… (sim + deploy を先に起動)", flush=True)
    r = Robot.attach()
    p = r.position()
    print(f"[voice] 接続 OK: 位置=({p['x']},{p['y']}) 動作 {len(r.list_motions())} 本",
          flush=True)
    mode = os.environ.get("DIALOGUE_MODE", "").lower()
    if mode not in ("half", "full"):
        mode = "full" if os.environ.get("DIALOGUE_BARGE_IN") == "1" else "half"
    aec = _AECManager()
    real = bool(getattr(r, "_real", False))
    if real:
        print("[voice] 実機モード: 会場マイク → gpt-realtime → G1 の胸のスピーカー", flush=True)
    aec_on = (not real) and os.environ.get("DIALOGUE_AEC", "1") != "0" and aec.start()
    if mode == "full" and not aec_on:
        print("[voice] ⚠ エコー消去が使えないため全二重は不可 → half モードへ", flush=True)
        mode = "half"
    if mode == "full":
        print("🎙 全二重モード: いつでも割り込んで話してよい (エコー消去 有効)", flush=True)
    else:
        print("🔇 半二重モード (既定): 店長は言い切る。🎤 >>> の合図の後に話す\n"
              "   (随時割込みしたい場合: bash scripts/test/test_dialogue.sh full)",
              flush=True)
    vd = VoiceDialogue(r, mode=mode)
    try:
        asyncio.run(vd.run())
    except KeyboardInterrupt:
        print("\n[voice] 終了します", flush=True)
        r.stop_move()
    finally:
        vd.log.event("session", phase="exit")
        vd.log.close()
        aec.stop()                 # 既定デバイスとモジュールを必ず元へ戻す
    return 0


if __name__ == "__main__":
    sys.exit(main())
