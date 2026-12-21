#!/usr/bin/env python3
"""openai_ledger.py — OpenAI API 消費の**仓库内台账**(configs/openai_usage_log.jsonl)。

背景: このプロジェクトの key は通常の project key で、公式 usage/costs API は 403(admin key 専用)、
支出上限もダッシュボード(Settings→Limits)でしか設定できない。→ ローカル台账で記録+閘門する。

- append(entry): 1回の実行分を追記(JSONL)。呼び出し側が実測量(音声秒/文字/トークン)を渡す。
- total(): 累計推定コスト USD。
- guard(budget=50): 累計が budget 超なら SystemExit(API を叩く前に呼ぶ)。
- CLI:  python3 openai_ledger.py          → 台账サマリを表示
        python3 openai_ledger.py --check  → $50 閘門チェック(超過なら exit 1)

価格表(PRICES)は 2026-07 時点の公開価格の想定値。変わったらここを直す(台账には量も
記録してあるので後から再計算可能)。
"""
import json, os, sys, time

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
LEDGER = os.path.join(REPO, "configs", "openai_usage_log.jsonl")
BUDGET_USD = 50.0

# 想定価格(USD)。audio_out_per_min は「出力音声1分あたり」換算。
PRICES = {
    "gpt-4o-mini-tts":  {"audio_out_per_min": 0.015, "text_in_per_1m_tok": 0.60},
    "gpt-realtime":     {"text_in_per_1m_tok": 4.0, "text_out_per_1m_tok": 16.0,
                          "audio_in_per_1m_tok": 32.0, "audio_out_per_1m_tok": 64.0,
                          "audio_tok_per_sec": 20.0},   # 実測トークンが無い場合の换算
    "gpt-4o-mini":      {"text_in_per_1m_tok": 0.15, "text_out_per_1m_tok": 0.60},  # gesture director
}


def append(entry: dict):
    entry = dict(entry)
    entry.setdefault("ts", time.strftime("%Y-%m-%d %H:%M:%S"))
    os.makedirs(os.path.dirname(LEDGER), exist_ok=True)
    with open(LEDGER, "a") as f:
        f.write(json.dumps(entry, ensure_ascii=False) + "\n")
    return entry


def entries():
    if not os.path.exists(LEDGER):
        return []
    return [json.loads(l) for l in open(LEDGER) if l.strip()]


def total():
    return sum(float(e.get("est_cost_usd", 0.0)) for e in entries())


def guard(budget: float = BUDGET_USD):
    t = total()
    if t >= budget:
        print(f"[ledger] ✗ OpenAI 累計推定 ${t:.2f} ≥ 預算 ${budget:.2f} — API 呼び出しを中止。"
              f"({LEDGER} を確認/預算を見直してから再実行)", flush=True)
        raise SystemExit(1)
    return t


def remaining(budget: float = BUDGET_USD):
    return max(0.0, budget - total())


def est_mini_cost(tok_in: int, tok_out: int) -> float:
    p = PRICES["gpt-4o-mini"]
    return (tok_in * p["text_in_per_1m_tok"] + tok_out * p["text_out_per_1m_tok"]) / 1e6


def est_tts_cost(audio_sec: float, chars: int) -> float:
    p = PRICES["gpt-4o-mini-tts"]
    return audio_sec / 60.0 * p["audio_out_per_min"] + chars * 1.2 / 1e6 * p["text_in_per_1m_tok"]


def est_realtime_cost(text_in_tok=0, text_out_tok=0, audio_in_tok=0, audio_out_tok=0,
                      audio_out_sec=None) -> float:
    p = PRICES["gpt-realtime"]
    if audio_out_tok == 0 and audio_out_sec:
        audio_out_tok = audio_out_sec * p["audio_tok_per_sec"]
    return (text_in_tok * p["text_in_per_1m_tok"] + text_out_tok * p["text_out_per_1m_tok"]
            + audio_in_tok * p["audio_in_per_1m_tok"] + audio_out_tok * p["audio_out_per_1m_tok"]) / 1e6


if __name__ == "__main__":
    es = entries()
    t = total()
    if "--check" in sys.argv:
        guard()
        print(f"[ledger] OK 累計 ${t:.2f} / ${BUDGET_USD:.0f}")
    else:
        print(f"=== OpenAI 消費台账 ({LEDGER}) ===")
        for e in es:
            print(f"  {e.get('ts','?')}  {e.get('task','?'):28s} ${float(e.get('est_cost_usd',0)):.3f}  {e.get('note','')}")
        print(f"  合計(推定): ${t:.2f} / 預算 ${BUDGET_USD:.0f}")
