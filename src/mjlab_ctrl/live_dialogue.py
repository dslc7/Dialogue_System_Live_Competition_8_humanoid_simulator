#!/usr/bin/env python3
"""live_dialogue.py — gpt-realtime で **ロボットの返答を実時間生成**するセッション。

対話の中身 (人格・状況・案内の筋書き) はここには無い。**プロンプトで与える**:
    DIALOGUE_PROMPT=/path/to/your_prompt.txt
既定は configs/prompt_dslc8.txt → 無ければ configs/prompt_sample.txt (書式の見本)。

使い方は 3 段階。生成と再生を並行させて沈黙を詰めるための分割:
  * prime(text)        … 相手が話し始めた瞬間に、文脈+相手の台詞を会話へ投入 (生成はまだ)
  * start_response()   … 生成を開始 (turn ハンドルを返す)
  * wait_first(turn)   … 最初の音声チャンク到達まで待つ (= 発話を始めてよい時刻)
  * wait_done(turn)    … 全文と尺の確定を待つ → (txt, has_audio, dur)
  say_now(text) は prime+start を一括で行う簡便版。

相手の台詞が発話開始時点で全文分かっている場合は、発話の終わり際に
start_response() を先行発行しておくと、話し終わりと同時に音声を出せる。

失敗時 (WS 落ち / タイムアウト) は wait_done() が fallback 文を返して止まらない。
API 消費は openai_ledger へ記帳する。
"""
import os, sys, json, base64, wave, asyncio, threading, time
# NOTE: yaml/websockets は **server 側(LiveDialogue)でのみ遅延 import**。tour_perform は .venv_sim
# (websockets 導入済) から in-process で使うが、LiveDialogueClient(zmq のみ)の互換も残す。

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
SR = 24000

# 店内レイアウト・案内ルート・話し方の方針は **競技課題そのもの** なので、
# コードには持たせない。必要なら自分のプロンプト (DIALOGUE_PROMPT) に書く。
# instructions へ追記したい定型文があればここに入れられる (既定は空)。
STORE_LAYOUT = ""


def _selectable_motions():
    """LLM が選べる動作名。configs/motions_selectable.json から読む。"""
    import json as _json
    import os as _os
    _repo = _os.path.dirname(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
    try:
        return _json.load(open(_os.path.join(_repo, "configs", "motions_selectable.json")))["motions"]
    except Exception:  # noqa: BLE001  設定が無い環境でも動くよう最小限で継続
        return ["hand_on_chest", "arms_open", "shrug", "welcome_arms", "point_forward",
                "thumbs_up", "namaste", "halt"]


class CameraVision:
    """一人称カメラの最新フレームを、gpt-realtime の会話へ画像として添える。

    同僚が旧スタックで作った PoC (6e43beb) の機構をそのまま移した。
    購読するのは ego_camera.py が流している ZMQ 5555 (msgpack + base64 JPEG) で、
    形式は新旧で同一なので手直し無しで動く。

        v = CameraVision()          # 既定: tcp://127.0.0.1:5555 の ego_view
        v.start()
        item = v.image_item()       # None なら「まだ来ていない/古すぎる」
        if item:
            ws.send({"type": "conversation.item.create",
                     "item": {"type": "message", "role": "user",
                              "content": [item, {"type": "input_text", "text": "..."}]}})

    **何を見て何を判断するかは競技課題**。ここがやるのは「最新の 1 枚を
    realtime API が受け取れる形にする」ところまで。
    """

    def __init__(self, zmq_url=None, camera="ego_view", max_staleness_sec=2.0,
                 detail="low"):
        self.zmq_url = zmq_url or f"tcp://{os.environ.get('MJLAB_HOST', '127.0.0.1')}:5555"
        self.camera = camera
        self.max_staleness_sec = float(max_staleness_sec)
        self.detail = detail if detail in {"low", "auto", "high"} else "low"
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._latest = None

    def start(self):
        if self._thread is not None:
            return self
        self._thread = threading.Thread(target=self._run, name="camera-vision", daemon=True)
        self._thread.start()
        print(f"[Vision] カメラ購読: {self.zmq_url} camera={self.camera}", flush=True)
        return self

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def image_item(self):
        """realtime API の content に入れる dict。無ければ None。"""
        with self._lock:
            latest = self._latest
        if latest is None:
            return None
        if time.time() - latest["t"] > self.max_staleness_sec:
            return None                      # 古い絵で判断させない
        return {"type": "input_image", "image_url": latest["url"], "detail": self.detail}

    def _run(self):
        try:
            import msgpack
            import zmq
        except ImportError as exc:
            print(f"[Vision] 依存が足りません ({exc}) — 画像添付は無効", flush=True)
            return
        ctx = zmq.Context()
        sock = ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.setsockopt(zmq.CONFLATE, 1)     # 最新の 1 枚だけ (古い絵を溜めない)
        sock.setsockopt(zmq.RCVTIMEO, 200)
        sock.setsockopt(zmq.LINGER, 0)
        sock.connect(self.zmq_url)
        try:
            while not self._stop.is_set():
                try:
                    raw = sock.recv()
                except Exception:            # noqa: BLE001  (タイムアウト含む)
                    continue
                try:
                    payload = msgpack.unpackb(raw, raw=False)
                    enc = payload.get("images", {}).get(self.camera)
                except Exception:            # noqa: BLE001
                    continue
                if not enc:
                    continue
                with self._lock:
                    self._latest = {"url": f"data:image/jpeg;base64,{enc}",
                                    "t": time.time()}
        finally:
            sock.close(0)
            ctx.term()


class LiveDialogue:
    def __init__(self, connect_timeout=20.0):
        import yaml, websockets                              # server 側でのみ遅延 import
        self._ws = websockets
        # API キーの解決順: ①configs/config.local.yaml (主催者ローカル)
        #   ②configs/config.yaml ③環境変数 OPENAI_API_KEY (参賽者は通常これ)
        cfg = {}
        for _c in ("config.local.yaml", "config.yaml"):
            try:
                cfg = yaml.safe_load(open(f"{REPO}/configs/{_c}"))["openai"]
                if cfg.get("api_key"):
                    break
            except Exception:  # noqa: BLE001
                continue
        self.KEY = cfg.get("api_key") or os.environ.get("OPENAI_API_KEY", "")
        if not self.KEY:
            raise RuntimeError("OpenAI API キーが未設定 (環境変数 OPENAI_API_KEY を設定)")
        self.MODEL = cfg.get("realtime_model", "gpt-realtime")
        # 既定は configs/prompt_dslc8.txt、無ければ見本 (配布物には見本しか無い)。
        # 状況設定はプロンプト側に書く — ここに書くとコードが答えを持つことになる。
        _pp = os.environ.get("DIALOGUE_PROMPT") or next(
            (q for q in (f"{REPO}/configs/prompt_dslc8.txt",
                         f"{REPO}/configs/prompt_sample.txt") if os.path.exists(q)),
            f"{REPO}/configs/prompt_sample.txt")
        self.INSTR = open(_pp, encoding="utf-8").read() + STORE_LAYOUT
        # 一人称画像を会話へ添える機能。**既定は OFF** (費用も挙動も変わるため)。
        #   使うとき: ld.vision = CameraVision().start()
        #   あるいは LIVE_VISION=1 で自動的に有効化する。
        self.vision = CameraVision().start() if os.environ.get("LIVE_VISION") == "1" else None
        self.loop = asyncio.new_event_loop()
        self.ws = None; self._turns = 0; self._rt_sec = 0.0; self._rt_txt = 0; self._txt_in = 0
        self._cur = None                     # 進行中 turn の状態 dict
        self.thread = threading.Thread(target=self._run_loop, daemon=True); self.thread.start()
        fut = asyncio.run_coroutine_threadsafe(self._connect(), self.loop)
        fut.result(connect_timeout)
        print("[live-dialogue] gpt-realtime セッション接続(店長=実時間生成, streaming v2)", flush=True)

    def _run_loop(self):
        asyncio.set_event_loop(self.loop); self.loop.run_forever()

    async def _connect(self):
        url = f"wss://api.openai.com/v1/realtime?model={self.MODEL}"
        self.ws = await self._ws.connect(url, additional_headers={"Authorization": f"Bearer {self.KEY}"},
                                         open_timeout=15, max_size=16 * 1024 * 1024)
        await asyncio.wait_for(self.ws.recv(), 10)
        # ★ select_motion を実時間側にも登録する。従来 live には tools が無かったので、
        #   プロンプトが「必ず select_motion を選べ」と指示しているのに関数が存在せず、
        #   モデルが困って無言のまま終わるターンがあった。
        # ★ 選択肢は configs/motions_selectable.json (単一の出典)。以前は 22 本が
        #   ここと gen_tour12.py に別々にハードコードされていて、動作を増やしても
        #   実時間対話だけ古い一覧のままになっていた。
        _MOT = _selectable_motions()
        await self.ws.send(json.dumps({"type": "session.update", "session": {
            "type": "realtime", "instructions": self.INSTR,
            "output_modalities": ["audio"],
            "tools": [{"type": "function", "name": "select_motion",
                       "description": "会話に合った身振りを1つ再生する(実機で成立する動作のみ)。",
                       "parameters": {"type": "object", "properties": {
                           "motion": {"type": "string", "enum": _MOT}},
                           "required": ["motion"]}}],
            "tool_choice": "auto",
            "audio": {"input": {"format": {"type": "audio/pcm", "rate": SR},
                                "transcription": {"model": "whisper-1"}, "turn_detection": None},
                      "output": {"voice": "shimmer", "format": {"type": "audio/pcm", "rate": SR}}}}}))

    # ── streaming turn API ───────────────────────────────────────
    async def _prime(self, text):
        content = [{"type": "input_text", "text": text}]
        # ★ カメラを繋いであれば、その時点の一人称画像も一緒に見せる。
        #   ここは手動ターン (turn_detection=None) なので、画像を差し込む隙間が
        #   構造的に存在する。server VAD で駆動する実装に足す場合は、
        #   turn_detection.create_response=False にして自分で response.create を
        #   撃たないと、サーバが先に応答を作り始めてしまい画像が間に合わない。
        if self.vision is not None:
            item = self.vision.image_item()
            if item is not None:
                content.append(item)
        await self.ws.send(json.dumps({"type": "conversation.item.create", "item": {
            "type": "message", "role": "user", "content": content}}))

    def prime(self, text):
        """相手が話し始めた瞬間に呼ぶ: 文脈+台詞を会話へ投入 (生成はまだ)。"""
        self._txt_in += len(text)
        try:
            asyncio.run_coroutine_threadsafe(self._prime(text), self.loop).result(10)
            return True
        except Exception as e:
            print(f"[live-dialogue] prime 失敗({e})", flush=True); return False

    async def _collect(self, turn):
        try:
            await self.ws.send(json.dumps({"type": "response.create"}))
            need_more = False
            t0 = asyncio.get_event_loop().time()
            while asyncio.get_event_loop().time() - t0 < 60:
                m = json.loads(await asyncio.wait_for(self.ws.recv(), 40)); tp = m.get("type", "")
                if tp == "error":
                    print("  [live-dialogue] ERR:", str(m.get("error", m))[:160], flush=True); break
                elif tp == "response.output_audio.delta":
                    turn["pcm"] += base64.b64decode(m.get("delta", ""))
                    if turn["t_first"] is None:
                        turn["t_first"] = time.time(); turn["ev_first"].set()
                elif tp == "response.output_audio_transcript.delta":
                    turn["txt"] += m.get("delta", "")
                elif tp == "response.function_call_arguments.done":
                    # ★ select_motion の呼び出し。**ここで response.create を送ってはいけない**
                    #   (まだ response が進行中なので conversation_already_has_active_response)。
                    #   出力だけ返し、response.done を待ってから次の生成を要求する。
                    try:
                        turn["motion"] = json.loads(m.get("arguments", "{}")).get("motion", "")
                    except Exception:  # noqa: BLE001
                        pass
                    await self.ws.send(json.dumps({"type": "conversation.item.create", "item": {
                        "type": "function_call_output", "call_id": m.get("call_id", ""),
                        "output": "OK"}}))
                    need_more = True
                elif tp == "response.done":
                    # 工具だけ返って音声が無い場合は、ここで改めて発話を生成させる。
                    # これを入れないと『動作は選んだが何も喋らない』ターンになり、
                    # 呼び出し側は毎回タイムアウトして台本へフォールバックしていた。
                    if need_more and not turn["pcm"]:
                        need_more = False
                        await self.ws.send(json.dumps({"type": "response.create"}))
                        continue
                    break
        except Exception as e:
            print(f"[live-dialogue] collect 失敗({e})", flush=True)
        turn["dur"] = len(turn["pcm"]) / 2 / SR
        if turn.get("out_wav") and turn["pcm"]:
            try:
                w = wave.open(turn["out_wav"], "wb"); w.setnchannels(1); w.setsampwidth(2)
                w.setframerate(SR); w.writeframes(bytes(turn["pcm"])); w.close()
            except Exception as e:
                print(f"[live-dialogue] wav 書込失敗({e})", flush=True)
        self._turns += 1; self._rt_sec += turn["dur"]; self._rt_txt += len(turn["txt"])
        turn["ev_first"].set(); turn["ev_done"].set()

    def start_response(self, out_wav=None):
        """生成開始(非同期)。eager 先行発行にも gend 直後にも使える。turn ハンドルを返す。"""
        turn = {"pcm": bytearray(), "txt": "", "t_first": None, "dur": 0.0, "out_wav": out_wav,
                "motion": "",
                "ev_first": threading.Event(), "ev_done": threading.Event()}
        self._cur = turn
        asyncio.run_coroutine_threadsafe(self._collect(turn), self.loop)
        return turn

    @staticmethod
    def wait_first(turn, timeout=10.0):
        """最初の音声チャンク到達(=発話開始可能)まで待つ。到達済みなら即返る。"""
        turn["ev_first"].wait(timeout)
        return turn["t_first"]

    @staticmethod
    def wait_done(turn, timeout=60.0, fallback="承知しました、部長。"):
        """全文/尺の確定を待つ。(txt, has_audio, dur)。失敗時は fallback 文+無音。"""
        ok = turn["ev_done"].wait(timeout)
        txt = turn["txt"].strip()
        if not ok or (not turn["pcm"] and not txt):
            return fallback, False, 0.0
        return (txt or fallback), bool(turn["pcm"]), turn["dur"]

    def say_now(self, text, out_wav=None):
        """prime+start を一括(移動アナウンス等、即生成でよい場合)。turn ハンドルを返す。"""
        self.prime(text)
        return self.start_response(out_wav=out_wav)

    # ── 旧 API 互換(prime→start→done を同期で回す)──────────────
    def reply(self, bucho_text, out_wav=None):
        self.prime(bucho_text)
        turn = self.start_response(out_wav=out_wav)
        txt, has_audio, dur = self.wait_done(turn, timeout=70)
        pcm = bytes(turn["pcm"]) if has_audio else b""
        return txt, pcm, [], [], dur

    def close(self):
        try:
            fut = asyncio.run_coroutine_threadsafe(self.ws.close(), self.loop); fut.result(5)
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)

    def log_usage(self, label="tour live 店長返答"):
        """openai_ledger へ実測消費(実時間音声出力秒/文字)を記帳。"""
        try:
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            import openai_ledger
            # 入力トークン: 会話履歴は response 毎に再課金される。instructions(~1.2k) + 蓄積履歴を
            # ターン平均 ~2600tok と見積り(旧 1600; v2 は【現況】注入で増えるため実測文字数も加算)。
            cost = openai_ledger.est_realtime_cost(text_in_tok=self._turns * 2600 + self._txt_in,
                                                   text_out_tok=int(self._rt_txt * 1.5),
                                                   audio_out_sec=self._rt_sec)
            openai_ledger.append({"task": f"{label} ({self._turns}輪)", "est_cost_usd": round(cost, 3),
                                  "measured": {"rt_audio_out_sec": round(self._rt_sec, 1), "rt_turns": self._turns,
                                               "txt_in_chars": self._txt_in}})
            print(f"[live-dialogue] OpenAI 消費: 本次 ~${cost:.3f} / 累計 ${openai_ledger.total():.2f} "
                  f"/ 残り ${openai_ledger.remaining():.2f}", flush=True)
            return cost
        except Exception as e:
            print("[live-dialogue] ledger 記帳失敗:", e, flush=True); return 0.0


# ── サーバ/クライアント(互換維持: 旧 reply() 同期 API のみ)──────────────────────
def serve(addr="tcp://127.0.0.1:5567"):
    import zmq
    ld = LiveDialogue()
    ctx = zmq.Context.instance(); rep = ctx.socket(zmq.REP); rep.bind(addr)
    print(f"[live-dialogue] REP bound {addr}; 店長返答を実時間生成", flush=True)
    while True:
        try:
            req = rep.recv_json()
        except KeyboardInterrupt:
            break
        cmd = req.get("cmd")
        if cmd == "reply":
            txt, pcm, gestures, gprompts, dur = ld.reply(req["bucho"], out_wav=req.get("out_wav"))
            rep.send_json({"text": txt, "has_audio": bool(pcm), "gestures": gestures,
                           "motion_prompts": gprompts, "dur": dur})
        elif cmd == "close":
            ld.log_usage(req.get("label", "tour live 店長返答"))
            rep.send_json({"ok": True}); break
        else:
            rep.send_json({"error": "unknown cmd"})
    ld.close()


class LiveDialogueClient:
    """tour_perform(.venv_sim)側: サーバへ同期 reply する薄いクライアント。API は LiveDialogue と同形。"""
    def __init__(self, addr="tcp://127.0.0.1:5567", timeout_ms=90000):
        import zmq
        self.ctx = zmq.Context.instance(); self.sock = self.ctx.socket(zmq.REQ)
        self.sock.connect(addr); self.sock.setsockopt(zmq.RCVTIMEO, timeout_ms); self.sock.setsockopt(zmq.LINGER, 0)

    def reply(self, bucho_text, out_wav=None):
        self.sock.send_json({"cmd": "reply", "bucho": bucho_text, "out_wav": out_wav})
        r = self.sock.recv_json()
        return r.get("text", "承知しました、部長。"), (b"x" if r.get("has_audio") else b""), r.get("gestures", []), r.get("dur", 0.0)

    def close(self, label="tour live 店長返答"):
        try:
            self.sock.send_json({"cmd": "close", "label": label}); self.sock.recv_json()
        except Exception:
            pass

    def log_usage(self, label="tour live 店長返答"):
        pass   # サーバ側が close 時に記帳する


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", action="store_true")
    ap.add_argument("--addr", default="tcp://127.0.0.1:5567")
    a = ap.parse_args()
    if a.server:
        serve(a.addr)
