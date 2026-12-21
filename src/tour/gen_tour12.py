#!/usr/bin/env python3
"""Stage 1(tour版): 店長が部長を閉店後の店内を案内しながら対話する 8 ターンを生成。
店長=gpt-realtime(shimmer音声+字幕+身振り), 部長=TTS(alloy=中性声, pcm→WAV)。dialogue.json に保存。"""
import os, sys, json, base64, wave, asyncio, subprocess, yaml, websockets, urllib.request

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
OUT = sys.argv[1] if len(sys.argv) > 1 else "/tmp/tour_content"
os.makedirs(OUT, exist_ok=True)
c = {}
for _cf in ("config.local.yaml", "config.yaml"):
    try:
        c = yaml.safe_load(open(f"{REPO}/configs/{_cf}"))["openai"]
        if c.get("api_key"):
            break
    except Exception:  # noqa: BLE001
        continue
KEY = c.get("api_key") or os.environ.get("OPENAI_API_KEY", "")
if not KEY:
    raise SystemExit("OpenAI API キー未設定 (環境変数 OPENAI_API_KEY を設定)")
MODEL = c.get("realtime_model", "gpt-realtime")
INSTR = open(os.environ.get("DIALOGUE_PROMPT", f"{REPO}/configs/prompt_dslc8.txt")).read() + \
    "\n【重要】会話は店内の巡回に沿って進む。**まだ案内していない/その場から見えない場所の詳細には触れない**こと。" + \
    "\n\n【この対話の状況】閉店後、湯川部長が売り場に来て、新製品の陳列場所について指示してくる。返答は簡潔に1〜2文。"
TOOL = {"type": "function", "name": "select_motion",
        "description": "会話に合った身振りを1つ再生する。**実機で成立する動作のみ**。",
        "parameters": {"type": "object", "properties": {"motion": {
            "type": "string",
            # ★ configs/motions_selectable.json が唯一の出典 (live_dialogue.py と共通)
            "enum": json.load(open(f"{REPO}/configs/motions_selectable.json"))["motions"]}},
                       "required": ["motion"]}}
# 部長の台詞（DSLC8 タスク: 部長案=奥の丸テーブルに新製品を山積み → 店長が
# 現場知識(外からは入口正面しか見えない)を理由に入口正面への設置を説得して通す）
# ★ 台詞は巡回ルート (S1入口→奥棚→突き当たり棚→観客側→丸テーブル→見送り) に沿って
#   **その場で見える物だけ**に言及する。湯川部長は着任したてで店は図面でしか知らない。
BUCHO = [
    "あ、君が清水店長だね。",
    "いや、顔は知っているよ。早速本題だが、今度の新製品の置き場所を決めたくてね。店内を見せてもらえるか。",
    "本社の研修では、新商品は一番奥の通路に置けと教わったんだ。奥はどうなっている。",
    "この奥の棚に沿って進めば、客も自然と奥まで来るだろう。",
    "ふむ。図面で見るより通路は広いな。君は毎日ここに立っているんだったな。",
    "突き当たりのこの棚もいいな。ここに新製品をまとめるのはどうだ。",
    "見えない、か。では君の考えを聞かせてくれ。",
    "外から、か。なるほど、通りの客にどう見えるかは図面では分からんからな。",
    "確かに、ここから見えるのは入口の正面だけだな。奥はまるで目に入らん。",
    "これが例の丸いテーブルか。ここに新製品を山積みにするつもりだったんだが。",
    "入口の正面、か。君がそこまで言うなら、その方がよさそうだ。",
    "よし、分かった。新製品は入口正面で進めてくれ。今日はありがとう。",
]
SR = 24000
# ★ 話速。実会話に比べて間延びして聞こえるので既定を 1.2 倍にする。
#   gpt-4o-mini-tts は speed パラメータを持たないので、生成後に ffmpeg atempo で
#   **音高を保ったまま**縮める(atempo は 0.5〜2.0 の範囲で音高不変)。
SPEECH_RATE = float(os.environ.get("TOUR_SPEECH_RATE", "1.2"))


def speed_up(path, rate=None):
    """wav をその場で rate 倍速へ(音高は変えない)。失敗したら元のまま。"""
    rate = SPEECH_RATE if rate is None else rate
    if abs(rate - 1.0) < 1e-3:
        return
    tmp = path + ".fast.wav"
    r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", path,
                        "-filter:a", f"atempo={rate:.3f}", tmp],
                       capture_output=True)
    if r.returncode == 0 and os.path.exists(tmp) and os.path.getsize(tmp) > 1000:
        os.replace(tmp, path)
    else:
        if os.path.exists(tmp):
            os.remove(tmp)

def wav_dur(path):
    w = wave.open(path, "rb"); d = w.getnframes() / w.getframerate(); w.close(); return d


def save_wav(path, pcm):
    w = wave.open(path, "wb"); w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR); w.writeframes(pcm); w.close()

def tts_bucho(text, path):
    body = json.dumps({"model": "gpt-4o-mini-tts", "voice": "alloy", "input": text,
                       "response_format": "pcm", "instructions": "落ち着いた、貫禄のある年配男性の上司の声で。ゆっくり。"}).encode()
    req = urllib.request.Request("https://api.openai.com/v1/audio/speech", data=body,
                                 headers={"Authorization": f"Bearer {KEY}", "Content-Type": "application/json"})
    pcm = urllib.request.urlopen(req, timeout=60).read()   # raw pcm16 24k mono
    save_wav(path, pcm)
    speed_up(path)                       # 1.2倍速(音高そのまま)
    return wav_dur(path)

async def run():
    url = f"wss://api.openai.com/v1/realtime?model={MODEL}"
    turns = []
    async with websockets.connect(url, additional_headers={"Authorization": f"Bearer {KEY}"},
                                  open_timeout=15, max_size=16*1024*1024) as ws:
        await asyncio.wait_for(ws.recv(), 10)
        await ws.send(json.dumps({"type": "session.update", "session": {
            "type": "realtime", "instructions": INSTR,
            "output_modalities": ["audio"], "tools": [TOOL], "tool_choice": "auto",
            "audio": {"input": {"format": {"type": "audio/pcm", "rate": SR}, "transcription": {"model": "whisper-1"}, "turn_detection": None},
                      "output": {"voice": "shimmer", "format": {"type": "audio/pcm", "rate": SR}}}}}))
        for i, line in enumerate(BUCHO, 1):
            print(f"\n👔 部長{i}> {line}", flush=True)
            bwav = f"{OUT}/bucho_{i}.wav"; bdur = tts_bucho(line, bwav)
            await ws.send(json.dumps({"type": "conversation.item.create", "item": {
                "type": "message", "role": "user", "content": [{"type": "input_text", "text": line}]}}))
            await ws.send(json.dumps({"type": "response.create"}))
            pcm = bytearray(); txt = ""; gestures = []
            need_more = False
            t0 = asyncio.get_event_loop().time()
            while asyncio.get_event_loop().time() - t0 < 60:
                m = json.loads(await asyncio.wait_for(ws.recv(), 40)); tp = m.get("type", "")
                if tp == "error": print("  ERR:", str(m.get("error", m))[:200]); break
                elif tp == "response.output_audio.delta": pcm += base64.b64decode(m.get("delta", ""))
                elif tp == "response.output_audio_transcript.delta": txt += m.get("delta", "")
                elif tp == "response.function_call_arguments.done":
                    try: mo = json.loads(m.get("arguments", "{}")).get("motion", "")
                    except Exception: mo = ""
                    if mo: gestures.append(mo)
                    await ws.send(json.dumps({"type": "conversation.item.create", "item": {
                        "type": "function_call_output", "call_id": m.get("call_id", ""), "output": "OK"}}))
                    need_more = True          # ★ response 進行中なので create はまだ送らない
                elif tp == "response.done":
                    if pcm or txt: break
                    if need_more:             # 工具だけで音声が無い → ここで改めて生成
                        need_more = False
                        await ws.send(json.dumps({"type": "response.create"}))
            twav = f"{OUT}/turn_{i}.wav"; save_wav(twav, bytes(pcm))
            speed_up(twav)                     # 店長側も同じ話速に
            dur = wav_dur(twav)
            print(f"🤖 店長{i}> {txt.strip()}   [{gestures}] ({dur:.1f}s / 部長{bdur:.1f}s)", flush=True)
            turns.append({"i": i, "bucho": line, "tencho": txt.strip(), "gestures": gestures,
                          "wav": twav, "dur": round(dur, 2), "bucho_dur": round(bdur, 2)})
    json.dump(turns, open(f"{OUT}/dialogue.json", "w"), ensure_ascii=False, indent=1)
    print(f"\n=== 保存 {OUT}/dialogue.json ({len(turns)} turns) ===", flush=True)
    # ── OpenAI 消費を台账へ記録(実測量ベース: configs/openai_usage_log.jsonl)──
    tts_sec = sum(t["bucho_dur"] for t in turns); tts_chars = sum(len(t["bucho"]) for t in turns)
    rt_sec = sum(t["dur"] for t in turns); rt_txt = sum(len(t["tencho"]) for t in turns)
    cost = (openai_ledger.est_tts_cost(tts_sec, tts_chars)
            + openai_ledger.est_realtime_cost(text_in_tok=len(turns)*1600, text_out_tok=int(rt_txt*1.5),
                                              audio_out_sec=rt_sec))
    openai_ledger.append({"task": f"gen_tour12 ({len(turns)}輪)", "est_cost_usd": round(cost, 3),
                          "measured": {"tts_audio_sec": round(tts_sec, 1), "tts_chars": tts_chars,
                                       "rt_audio_out_sec": round(rt_sec, 1), "rt_turns": len(turns)}})
    print(f"=== OpenAI 消費: 本次 ~${cost:.3f} / 累計 ${openai_ledger.total():.2f} / 預算 ${openai_ledger.BUDGET_USD:.0f} ===", flush=True)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import openai_ledger
openai_ledger.guard()      # 累計 ≥ $50 なら API を叩かず中止(預算閘門)

if os.environ.get("GEN_BUCHO_ONLY"):
    # 部長(user model)の固定質問だけ TTS(店長の返答はツアー中に live_dialogue で実時間生成する)。
    turns = []
    for i, line in enumerate(BUCHO, 1):
        bwav = f"{OUT}/bucho_{i}.wav"; bdur = tts_bucho(line, bwav)
        turns.append({"i": i, "bucho": line, "bucho_dur": round(bdur, 2)})
        print(f"👔 部長{i}> {line} ({bdur:.1f}s)", flush=True)
    json.dump(turns, open(f"{OUT}/dialogue.json", "w"), ensure_ascii=False, indent=1)
    tts_sec = sum(t["bucho_dur"] for t in turns); tts_chars = sum(len(t["bucho"]) for t in turns)
    cost = openai_ledger.est_tts_cost(tts_sec, tts_chars)
    openai_ledger.append({"task": f"prep_bucho TTS ({len(turns)}台詞; 店長はlive生成)", "est_cost_usd": round(cost, 3),
                          "measured": {"tts_audio_sec": round(tts_sec, 1), "tts_chars": tts_chars}})
    print(f"=== 部長台詞 TTS 保存 {OUT}/dialogue.json ({len(turns)}); 消費~${cost:.3f}/累計${openai_ledger.total():.2f} ===", flush=True)
    sys.exit(0)

asyncio.run(run())
