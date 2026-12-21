#!/usr/bin/env python3
"""session_quality.py — 記録フォルダが「本当に完全な対話 session」かを判定する (GUI と revise_sessions.py で共用)。

判定 = 予定時間を完走 (time_over, 予定の 95% 以上) + state.jsonl が最後まで記録 + 来場者の発話 10 s 以上 + robot の発話 15 s 以上。
音声の判定は wav を memmap で間引き読みするので 1 session 数 ms。
"""
from __future__ import annotations

import json
import wave
from pathlib import Path

import numpy as np

REQUIRED = ("manifest.json", "state.jsonl")
MIN_DUR_RATIO = 0.95        # 予定時間 (meta.duration_s, 既定 300s) の 95% 以上
MIN_MIC_S = 10.0            # 来場者の発話 (マイク包絡 > 閾値) が合計 10s 以上
MIN_ROBOT_S = 15.0          # robot の発話が合計 15s 以上 (無応答 = テスト/失敗)
MIN_STATE_BPS = 10_000      # state.jsonl のおおよその密度 (30Hz なら ~33KB/s) — 途中で止まった記録を弾く
RMS_THR = 300.0             # int16 スケールの 100ms RMS 閾値


def has_logs(d) -> bool:
    """最低限のログ (manifest.json + state.jsonl) があるか。"""
    try:
        p = Path(d)
        return all((p / f).is_file() for f in REQUIRED) and (p / "state.jsonl").stat().st_size > 2000
    except OSError:
        return False


def wav_active_s(path, thr: float = RMS_THR) -> float:
    """16bit mono wav の発話秒数 (100ms 窓の RMS > thr の合計)。"""
    try:
        with wave.open(str(path), "rb") as wf:
            rate, n, ch, sw = wf.getframerate(), wf.getnframes(), wf.getnchannels(), wf.getsampwidth()
        if sw != 2 or n < rate // 10:
            return 0.0
        data = np.memmap(str(path), dtype="<i2", mode="r", offset=44, shape=(n * ch,))
        x = data[::ch][::4].astype(np.float32)
        win = rate // 40
        m = len(x) // win
        if m == 0:
            return 0.0
        rms = np.sqrt((x[:m * win].reshape(m, win) ** 2).mean(axis=1))
        return float((rms > thr).sum()) * 0.1
    except Exception:  # noqa: BLE001
        return 0.0


def assess(d) -> dict:
    """session フォルダの品質判定。ok=True が「完全な対話 session」。reasons に除外理由。"""
    p = Path(d)
    out = {"ok": False, "reasons": [], "duration": 0.0, "end_reason": "?", "mic_s": 0.0, "robot_s": 0.0, "t0_iso": "", "t_end_iso": ""}
    try:
        man = json.loads((p / "manifest.json").read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        out["reasons"].append("manifest 無し")
        return out
    dur = float(man.get("duration_s") or 0.0)
    plan = float((man.get("meta") or {}).get("duration_s") or 300.0)
    out.update(duration=dur, end_reason=str(man.get("end_reason") or "?"), t0_iso=str(man.get("t0_iso") or ""),
               t_end_iso=str(man.get("t_end_iso") or ""))
    if man.get("end_reason") != "time_over":
        out["reasons"].append(f"途中終了 ({man.get('end_reason')}, {dur:.0f}s)")
    elif dur < plan * MIN_DUR_RATIO:
        out["reasons"].append(f"短い ({dur:.0f}s < {plan:.0f}s)")
    try:
        if (p / "state.jsonl").stat().st_size < MIN_STATE_BPS * max(dur, 1.0):
            out["reasons"].append("state.jsonl が疎/途中で停止")
    except OSError:
        out["reasons"].append("state.jsonl 無し")
    out["mic_s"] = wav_active_s(p / "mic.wav") if (p / "mic.wav").is_file() else 0.0
    out["robot_s"] = wav_active_s(p / "robot_voice.wav") if (p / "robot_voice.wav").is_file() else 0.0
    if out["mic_s"] < MIN_MIC_S:
        out["reasons"].append(f"来場者の発話が少ない ({out['mic_s']:.0f}s)")
    if out["robot_s"] < MIN_ROBOT_S:
        out["reasons"].append("robot 無応答" if out["robot_s"] < 1.0 else f"robot の発話が少ない ({out['robot_s']:.0f}s)")
    out["ok"] = not out["reasons"]
    return out


def find_sessions(path, max_dirs: int = 3000, budget_s: float = 2.0):
    """path が session なら [それ]、親フォルダなら 3 階層まで (件数・時間を制限して) ログのある session を探す。"""
    import os
    import time
    p = Path(path)
    if p.is_file():
        p = p.parent
    if has_logs(p):
        return [str(p)]
    found, seen, t0 = set(), 0, time.monotonic()
    frontier = [(p, 0)]
    while frontier:
        cur, depth = frontier.pop(0)
        try:
            with os.scandir(cur) as it:
                for ent in it:
                    try:
                        if not ent.is_dir(follow_symlinks=False) or ent.name.startswith("."):
                            continue
                    except OSError:
                        continue
                    seen += 1
                    if has_logs(ent.path):
                        found.add(ent.path)
                    elif depth < 2:
                        frontier.append((Path(ent.path), depth + 1))
                    if seen >= max_dirs or time.monotonic() - t0 > budget_s:
                        return sorted(found)
        except OSError:
            continue
    return sorted(found)
