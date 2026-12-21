#!/usr/bin/env python3
"""dialogue_log.py — 対話プログラムの**記録** (1 回の起動 = 1 組のファイル)。

    logs/dialogue_YYYYmmdd_HHMMSS.jsonl   機械可読 (1 行 1 イベント)
    logs/dialogue_YYYYmmdd_HHMMSS.txt     人が読む書き起こし (同じ内容)

記録するもの: 部長の発話 (音声認識結果) / 店長の発話 (返答の書き起こし) / tool 呼び出し
(select_motion, go_to, stop_moving とその結果) / 到着・失敗 / システム通知 / セッションの
開始・終了 / エラー。競技後の振り返り・協力者との確認・不具合報告に使う。

環境変数:
    DIALOGUE_LOG=0          記録しない
    DIALOGUE_LOG_DIR=<dir>  保存先 (既定: リポジトリ直下の logs/)

各 JSONL 行: {"t": ISO時刻, "t_rel": 起動からの秒, "kind": 種別, ...種別ごとの項目}
    kind = meta | session | user_speech | robot_speech | tool_call | nav | notice | error
"""
from __future__ import annotations

import json
import os
import threading
import time
from datetime import datetime

_REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))


class DialogueLog:
    def __init__(self, tag: str = "dialogue", log_dir: str | None = None, echo=None):
        self.enabled = os.environ.get("DIALOGUE_LOG", "1") != "0"
        self._lock = threading.Lock()
        self._t0 = time.monotonic()
        self._jf = self._tf = None
        self.path_jsonl = self.path_txt = None
        self._echo = echo                    # 起動時の案内表示に使う print 相当
        if not self.enabled:
            return
        d = log_dir or os.environ.get("DIALOGUE_LOG_DIR") or os.path.join(_REPO, "logs")
        try:
            os.makedirs(d, exist_ok=True)
            stem = os.path.join(d, f"{tag}_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
            self.path_jsonl, self.path_txt = stem + ".jsonl", stem + ".txt"
            self._jf = open(self.path_jsonl, "a", encoding="utf-8")
            self._tf = open(self.path_txt, "a", encoding="utf-8")
        except OSError as e:                 # 記録できなくても対話は止めない
            self.enabled = False
            if echo:
                echo(f"[log] 記録を無効化 ({e})")
            return
        if echo:
            echo(f"[log] 記録: {self.path_txt}  (JSONL: {os.path.basename(self.path_jsonl)})")

    # ------------------------------------------------------------------ 書式
    @staticmethod
    def _line(kind: str, f: dict) -> str:
        if kind == "user_speech":
            return f"👤 部長: {f.get('text', '')}"
        if kind == "robot_speech":
            return f"🤖 店長: {f.get('text', '')}"
        if kind == "tool_call":
            return f"   [{f.get('name')}] {json.dumps(f.get('args', {}), ensure_ascii=False)} → {f.get('result', '')}"
        if kind == "nav":
            return f"   ↳ 移動 {f.get('label', '')}: {f.get('result', '')}"
        if kind == "notice":
            return f"   (通知/{f.get('source', '')}) {f.get('text', '')}"
        if kind == "session":
            return f"★ セッション {f.get('phase', '')}" + (f" — {f['reason']}" if f.get("reason") else "") \
                + (f" (#{f['seq']})" if f.get("seq") is not None else "")
        if kind == "error":
            return f"[エラー] {f.get('text', '')}"
        if kind == "meta":
            return "# " + " ".join(f"{k}={v}" for k, v in f.items())
        return f"{kind}: {json.dumps(f, ensure_ascii=False)}"

    # ------------------------------------------------------------------ 記録
    def event(self, kind: str, **fields) -> None:
        if not self.enabled:
            return
        rec = {"t": datetime.now().isoformat(timespec="milliseconds"),
               "t_rel": round(time.monotonic() - self._t0, 3), "kind": kind, **fields}
        with self._lock:
            try:
                self._jf.write(json.dumps(rec, ensure_ascii=False) + "\n"); self._jf.flush()
                self._tf.write(f"[{rec['t'][11:23]}] {self._line(kind, fields)}\n"); self._tf.flush()
            except Exception:  # noqa: BLE001  記録の失敗で対話を落とさない
                pass

    def close(self) -> None:
        with self._lock:
            for f in (self._jf, self._tf):
                try:
                    if f:
                        f.close()
                except Exception:  # noqa: BLE001
                    pass
            self._jf = self._tf = None
        self.enabled = False
