#!/usr/bin/env python3
"""session_audio_repair.py — 記録された robot 音声 (robot_voice.wav) の「記録器が挿入した零」を検出・修復する。

症状 (2026-10-03 の大会ログで判明): SessionRecorder.robot_voice() は 20ms の再生パケットごとに壁時計へ位置合わせ
するため、再生装置の時計が壁時計より 0.03〜0.07% 遅いと、発話の途中に 1〜16 サンプルの零が数百回挿入される
(再生すると「ブツブツ」という雑音)。実際のスピーカー出力は連続していたので、この零は記録だけの産物。

修復 = 発話の内部にある 1〜16 サンプルの零区間を両端の値で線形補間する。長さ・時刻は一切変えない
(零の総量は装置時計の遅れそのものなので、位置を保つことが映像・state.jsonl との同期を保つ)。
元のサンプルは一つも変更・削除しない。何度かけても同じ結果 (冪等)。

    python session_audio_repair.py <session_dir> --check          # 検出だけ (件数を表示)
    python session_audio_repair.py <session_dir>                  # robot_voice.wav を修復 (元は robot_voice.orig_recorded.wav に保存)

GUI (session_player_gui.py) は読み込み時に同じ関数で自動検出し、見つかればメモリ上で修復して再生する。
scripts/tools/revise_sessions.py は保存用 (log-revised) にファイルを修復して動画の音声も作り直す。
"""
from __future__ import annotations

import json
import math
import os
import shutil
import sys
import time
import wave
from pathlib import Path

import numpy as np

RATE = 16000
MAX_RUN = 16          # 挿入される零は 1〜16 サンプル (0.06〜1 ms)。本物の無音 (データ切れ/句読点) は 20 ms 以上
ACT = 300.0           # 前後 50 ms の平均 |x| がこれ以上なら「発話の内部」
ORIG_SUFFIX = ".orig_recorded.wav"


def load_wav(path) -> tuple[int, np.ndarray]:
    with wave.open(str(path), "rb") as w:
        rate, ch = w.getframerate(), w.getnchannels()
        x = np.frombuffer(w.readframes(w.getnframes()), "<i2").copy()
    return rate, (x.reshape(-1, ch)[:, 0] if ch > 1 else x)


def save_wav(path, rate: int, x: np.ndarray) -> None:
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(int(rate)); w.writeframes(np.asarray(x, dtype="<i2").tobytes())


def inserted_zero_runs(x: np.ndarray, rate: int = RATE):
    """記録器が挿入したとみなせる零区間 [(start, end), ...] (end は排他的)。"""
    x = np.asarray(x)
    z = (x == 0).astype(np.int8)
    dz = np.diff(np.concatenate([[0], z, [0]]))
    starts, ends = np.where(dz == 1)[0], np.where(dz == -1)[0]
    k = max(1, rate // 20)
    xf = x.astype(np.float32)
    out = []
    for a, b in zip(starts, ends):
        ln = b - a
        if ln > MAX_RUN or a < 2 or b > len(x) - 2:
            continue
        if np.abs(xf[max(0, a - k):a]).mean() < ACT or np.abs(xf[b:b + k]).mean() < ACT:
            continue                              # 発話の外 (本物の無音の縁) は触らない
        p, q = int(x[a - 1]), int(x[b])
        if ln == 1:
            # 自然な零交差は両隣が逆符号 (または小さい)。挿入された零は同符号の大きな値の間に座る
            if not (abs(p) > 400 and abs(q) > 400 and (p > 0) == (q > 0)):
                continue
        elif (p > 0) != (q > 0) and abs(p) < 64 and abs(q) < 64:
            continue                              # 小振幅のなだらかな零交差 (修復後の補間直線にも現れる) は自然なもの
        out.append((int(a), int(b)))
    return out


def repair(x: np.ndarray, rate: int = RATE):
    """挿入零を線形補間で埋めた配列と (区間数, サンプル数) を返す。長さ不変・冪等。"""
    runs = inserted_zero_runs(x, rate)
    y = np.asarray(x).astype(np.float32).copy()
    n_smp = 0
    for a, b in runs:
        p, q = float(x[a - 1]), float(x[b])
        ln = b - a
        y[a:b] = p + (q - p) * (np.arange(1, ln + 1) / (ln + 1))
        n_smp += ln
    return np.clip(np.rint(y), -32768, 32767).astype(np.int16), len(runs), n_smp


def repair_file(session_dir, keep_original: bool = True) -> dict:
    """robot_voice.wav を所定の方法で修復 (元を robot_voice.orig_recorded.wav に保存)。結果の辞書を返す。"""
    d = Path(session_dir)
    p = d / "robot_voice.wav"
    if not p.is_file():
        return {"ok": False, "reason": "robot_voice.wav 無し"}
    rate, x = load_wav(p)
    y, n_runs, n_smp = repair(x, rate)
    if n_runs == 0:
        return {"ok": True, "runs": 0, "samples": 0, "changed": False}
    if keep_original:
        orig = d / ("robot_voice" + ORIG_SUFFIX)
        if not orig.exists():
            shutil.copy2(p, orig)
    save_wav(p, rate, y)
    note = d / "AUDIO_REPAIRED.txt"
    with note.open("a", encoding="utf-8") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M')} robot_voice.wav: 記録器が挿入した零 {n_runs} 区間 ({n_smp} サンプル, "
                f"{n_smp / rate * 1000:.0f} ms) を線形補間で修復 (session_audio_repair.py; 長さ・時刻は不変; "
                f"元は robot_voice{ORIG_SUFFIX})\n")
    return {"ok": True, "runs": n_runs, "samples": n_smp, "changed": True}


# ----------------------------------------------------------------------------- 本物の切れ目 (データ切れ) の扱い (任意)
HOLE_MIN_S, HOLE_MAX_S = 0.02, 0.5   # 発話の途中にある 20 ms〜0.5 s の無音 = 再生バッファのデータ切れ (現場でも途切れていた)
HARD_EDGE = 800                      # 切れ目の両端の振幅がこれ以上 = 「カチッ」と鳴る硬い切り口


def real_holes(x: np.ndarray, rate: int = RATE):
    """発話の内部にある HOLE_MIN_S〜HOLE_MAX_S の零区間 [(start, end), ...]。前後 100 ms の平均 |x| が ACT 以上のものだけ。"""
    xf = np.asarray(x, dtype=np.float32)
    z = (xf == 0).astype(np.int8); dz = np.diff(np.concatenate([[0], z, [0]]))
    s, e = np.where(dz == 1)[0], np.where(dz == -1)[0]; k = rate // 10
    out = []
    for a, b in zip(s, e):
        ln = b - a
        if rate * HOLE_MIN_S <= ln <= rate * HOLE_MAX_S and a > k and b + k < len(xf) \
                and np.abs(xf[a - k:a]).mean() > ACT and np.abs(xf[b:b + k]).mean() > ACT:
            out.append((int(a), int(b)))
    return out


def hard_edges(x: np.ndarray, holes) -> int:
    xf = np.asarray(x, dtype=np.float32)
    return sum(1 for a, b in holes if abs(xf[a - 1]) > HARD_EDGE or abs(xf[b]) > HARD_EDGE)


def declick(x: np.ndarray, rate: int = RATE, holes=None, fade_ms: float = 5.0) -> np.ndarray:
    """切れ目の両端に 5 ms の淡出/淡入を掛ける。穴の長さ・位置は不変 (= 現場の途切れはそのまま)、切り口の瞬間音だけ消す。"""
    xf = np.asarray(x, dtype=np.float32).copy()
    holes = real_holes(xf, rate) if holes is None else holes
    n = max(2, int(rate * fade_ms / 1000)); w = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
    for a, b in holes:
        if a - n >= 0: xf[a - n:a] *= w[::-1]
        if b + n <= len(xf): xf[b:b + n] *= w
    return np.rint(xf).astype(np.int16)


def plc_fill(x: np.ndarray, rate: int = RATE, holes=None) -> np.ndarray:
    """穴埋め (人工音): 穴の直前 20 ms の波形を往復で繰り返して埋め、穴の後半へ向けて 0.3 倍まで減衰させる。
    聞きやすさ優先の表示用。現場には無かった音なので、既定では使わない。"""
    xf = np.asarray(x, dtype=np.float32).copy()
    holes = real_holes(xf, rate) if holes is None else holes
    seg = int(0.02 * rate); n = max(2, int(0.005 * rate)); w = np.linspace(0, 1, n)
    for a, b in holes:
        if a - seg < 0: continue
        src = xf[a - seg:a]; fill = np.resize(np.concatenate([src, src[::-1]]), b - a) * np.linspace(1.0, 0.3, b - a)
        xf[a:b] = fill
        if b + n <= len(xf): xf[b:b + n] = xf[b:b + n] * w + fill[-1] * (1 - w)
    return np.rint(np.clip(xf, -32768, 32767)).astype(np.int16)


def process(x: np.ndarray, rate: int = RATE, mode: str = "repair"):
    """mode: raw (無加工) / repair (零挿入の補間; 既定) / declick (repair + 切れ目の淡入淡出) / plcfill (repair + 穴埋め)。
    戻り値 (配列, 情報辞書)。"""
    info = {"runs": 0, "samples": 0, "holes": 0, "hard_edges": 0, "mode": mode}
    y = np.asarray(x, dtype=np.int16)
    if mode == "raw":
        return y, info
    y, info["runs"], info["samples"] = repair(y, rate)
    holes = real_holes(y, rate); info["holes"] = len(holes); info["hard_edges"] = hard_edges(y, holes)
    if mode == "declick":
        y = declick(y, rate, holes)
    elif mode == "plcfill":
        y = plc_fill(y, rate, holes)
    return y, info


# ----------------------------------------------------------------------------- 再生用ステレオ (L=来場者, R=robot)
def build_stereo(session_dir, t_ref: float, mic: np.ndarray | None = None, rob: np.ndarray | None = None,
                 rate: int = RATE) -> np.ndarray | None:
    """session_audio.build_session_audio と同じ整列・ゲインで、配列から直接ステレオ int16 を作る
    (ファイルを書かずに済むので GUI のメモリ上修復に使う)。t_ref 基準: サンプル i = t_ref + i/rate。"""
    d = Path(session_dir)
    try:
        man = json.loads((d / "manifest.json").read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        man = {}
    t0 = float(man.get("t0_wall") or t_ref)
    mic_start = float(man.get("mic_t_first_wall") or t0)
    tracks = []
    for ch, (arr, name, start) in enumerate(((mic, "mic.wav", mic_start), (rob, "robot_voice.wav", t0))):
        if arr is None:
            if not (d / name).is_file():
                continue
            r, arr = load_wav(d / name)
            if r != rate:
                from scipy.signal import resample_poly
                g = math.gcd(rate, r)
                arr = resample_poly(arr.astype(np.float32), rate // g, r // g)
        tracks.append((ch, start, np.asarray(arr, dtype=np.float32)))
    if not tracks:
        return None
    aligned = []
    for ch, start, samples in tracks:
        off = int(round((start - t_ref) * rate))
        if off < 0:
            samples = samples[-off:]; off = 0
        aligned.append((ch, off, samples))
    length = max(off + len(s) for _, off, s in aligned)
    if not length:
        return None
    st = np.zeros((length, 2), dtype=np.float32)
    for ch, off, s in aligned:
        if not len(s):
            continue
        rms = float(np.sqrt(np.mean(s ** 2))); peak = float(np.max(np.abs(s)))
        gain = min(6000.0 / rms, 8.0) if rms > 50 else 1.0
        if peak:
            gain = min(gain, (32767 * 10 ** (-1 / 20)) / peak)
        st[off:off + len(s), ch] = s * gain
    return np.rint(st).astype(np.int16)


def main() -> int:
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session_dir")
    ap.add_argument("--check", action="store_true", help="検出だけ (ファイルは変更しない)")
    ap.add_argument("--export", choices=("declick", "plcfill"), default=None,
                    help="修復に加えて切れ目処理を施した wav を robot_voice.<mode>.wav として書き出す (元ファイルは変更しない)")
    a = ap.parse_args()
    p = Path(a.session_dir) / "robot_voice.wav"
    if not p.is_file():
        print("robot_voice.wav がありません"); return 2
    rate, x = load_wav(p)
    runs = inserted_zero_runs(x, rate)
    n_smp = sum(b - a for a, b in runs)
    y, _, _ = repair(x, rate); holes = real_holes(y, rate)
    print(f"{p}: 挿入零 {len(runs)} 区間 / {n_smp} サンプル ({n_smp / rate * 1000:.0f} ms); 本物の切れ目 {len(holes)} 箇所 (硬い切り口 {hard_edges(y, holes)})")
    if a.export:
        out = p.with_name(f"robot_voice.{a.export}.wav")
        z, info = process(x, rate, a.export); save_wav(out, rate, z)
        print(f"書き出し: {out} ({info})")
    if a.check or not runs:
        return 0
    r = repair_file(a.session_dir)
    print("修復:", r)
    return 0


if __name__ == "__main__":
    sys.exit(main())
