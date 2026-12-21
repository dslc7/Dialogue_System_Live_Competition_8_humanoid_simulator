#!/usr/bin/env python3
"""session_compare.py — 録画した 3 視点動画と、state.jsonl からの再描画を **逐帧で突き合わせる**。

    .venv/bin/python src/mjlab_ctrl/session_compare.py logs/sessions/<日時>_s<seq> [--every 1] [--views robot,user,third]

動画の帧 k は state.jsonl の行 f=k と同じ瞬間 (session_video.py が同じループで書く)。行の rq/gq を
録画時と同じシーン・同じカメラ・同じ解像度で描き直し、帧ごとに
    MAE   … 画素差の平均 (0-255)        PSNR … dB (高いほど一致)
    frac  … 差が 24 を超える画素の割合   (位置ズレ・姿勢ズレがあると跳ね上がる)
を出す。h264 の圧縮だけなら MAE 数、frac ≈ 0。ズレていれば worst 帧の対比図で目視できる。
出力: <dir>/compare_report.json, compare_<view>_worst.jpg。
第三人称のカメラは video_sync.json の third_camera (fixed / follow) に従う (無ければ follow = 旧記録)。
併せて api_io / telemetry から「話した・動いた・身振りした」の実績も報告する。"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("MUJOCO_GL", "glfw")


def activity(d: str) -> dict:
    """記録から baseline の実績 (発話 / 移動 / 身振り) を数える。"""
    out = {"say_chunks": 0, "goto": 0, "motion": 0, "turn": 0, "first_goto_s": None, "first_motion_s": None,
           "path_m": 0.0, "robot_voice_s": None}
    p = os.path.join(d, "api_io.jsonl")
    if os.path.exists(p):
        for line in open(p, encoding="utf-8"):
            r = json.loads(line); c = r.get("cmd")
            if c == "say":
                out["say_chunks"] += 1
            elif c in ("goto", "motion", "turn"):
                out[c] += 1
                k = f"first_{c}_s"
                if k in out and out[k] is None:
                    out[k] = r["t_rel"]
    p = os.path.join(d, "telemetry.jsonl")
    if os.path.exists(p):
        prev = None
        for line in open(p, encoding="utf-8"):
            pos = json.loads(line).get("pos")
            if pos and prev:
                out["path_m"] += math.hypot(pos[0] - prev[0], pos[1] - prev[1])
            prev = pos
        out["path_m"] = round(out["path_m"], 2)
    p = os.path.join(d, "robot_voice.wav")
    if os.path.exists(p):
        import wave
        import numpy as np
        with wave.open(p, "rb") as w:
            x = np.frombuffer(w.readframes(w.getnframes()), np.int16)
        out["robot_voice_s"] = round(float((np.abs(x) > 500).sum()) / w.getframerate(), 1)   # 有音の秒数
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dir")
    ap.add_argument("--every", type=int, default=1, help="N 帧おきに比較 (カメラ追従の内部状態は全帧更新)")
    ap.add_argument("--views", default="robot,user,third")
    ap.add_argument("--thr", type=int, default=24, help="frac の画素差しきい値")
    ap.add_argument("--third-camera", choices=("auto", "fixed", "follow"), default="auto",
                    help="第三人称のカメラ (auto=video_sync.json の third_camera, 無ければ follow)")
    a = ap.parse_args()
    d = a.dir
    import cv2
    import mujoco
    import numpy as np
    import session_replay as SR

    rows = SR.load_states(d)
    by_f = {int(r["f"]): r for r in rows if "f" in r}
    sync = json.load(open(os.path.join(d, "video_sync.json"))) if os.path.exists(os.path.join(d, "video_sync.json")) else {}
    third_spec = sync.get("third_camera") or {"mode": "follow"}
    if a.third_camera == "fixed":
        third_spec = {"mode": "fixed", "azimuth": 90.0, "elevation": -45.0, "distance": 9.5, "lookat": [3.7, 0.6, 0.4]}
    elif a.third_camera == "follow":
        third_spec = {"mode": "follow"}
    m, dd, gb, gjadr = SR.build_scene()
    caps, rends, cams = {}, {}, {}
    for v in a.views.split(","):
        p = os.path.join(d, f"video_{v}.mp4")
        if not os.path.exists(p):
            print(f"[compare] {v}: 動画なし ({p}) — 飛ばす"); continue
        cap = cv2.VideoCapture(p)
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), w)
        m.vis.global_.offheight = max(int(m.vis.global_.offheight), h)
        caps[v] = cap
        rends[v] = mujoco.Renderer(m, h, w)
        if v == "third":
            cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            if third_spec.get("mode") == "fixed":
                cam.azimuth, cam.elevation, cam.distance = third_spec["azimuth"], third_spec["elevation"], third_spec["distance"]
                cam.lookat[:] = third_spec["lookat"]
            else:
                cam.azimuth, cam.elevation, cam.distance = 135.0, -28.0, 5.0
                cam.lookat[:] = [0.6, 0.6, 0.7]
            cams[v] = cam
        else:
            cams[v] = SR.make_camera(m, {"robot": "ego_view", "user": "user_eye"}[v])
    if not caps:
        print("[compare] 比較できる動画が無い"); return 1
    print(f"[compare] {d}: state {len(rows)} 行, third camera = {third_spec.get('mode')}", flush=True)

    stats = {v: [] for v in caps}          # (k, mae, psnr, frac)
    worst = {v: [] for v in caps}          # (frac, k, rec, ren)
    nframes = min(int(c.get(cv2.CAP_PROP_FRAME_COUNT)) for c in caps.values())
    k = 0
    while True:
        frames = {}
        for v, cap in caps.items():
            ok, fr = cap.read()
            if not ok:
                frames = None; break
            frames[v] = fr
        if frames is None or k not in by_f:
            break
        SR.apply_row(m, dd, gb, gjadr, by_f[k])
        if "third" in cams and third_spec.get("mode") != "fixed":
            SR.track_third(cams["third"], dd, gb)      # 録画時と同じ追従 IIR を全帧回す
        if k % a.every == 0:
            for v in caps:
                rends[v].update_scene(dd, camera=cams[v])
                ren = cv2.cvtColor(rends[v].render(), cv2.COLOR_RGB2BGR)
                rec = frames[v]
                diff = cv2.absdiff(rec, ren).astype(np.float32)
                mae = float(diff.mean())
                mse = float((diff ** 2).mean())
                psnr = 99.0 if mse < 1e-6 else 10 * math.log10(255.0 ** 2 / mse)
                frac = float((diff.max(axis=2) > a.thr).mean())
                stats[v].append((k, mae, psnr, frac))
                worst[v].append((frac, k, rec, ren))
                worst[v].sort(key=lambda x: -x[0]); del worst[v][3:]
        k += 1
        if k % 1500 == 0:
            print(f"[compare] {k}/{nframes} 帧", flush=True)
    report = {"frames_compared": {v: len(s) for v, s in stats.items()}, "third_camera": third_spec, "views": {}}
    for v, s in stats.items():
        if not s:
            continue
        arr = np.array([(x[1], x[2], x[3]) for x in s])
        report["views"][v] = {
            "mae_mean": round(float(arr[:, 0].mean()), 2), "mae_p95": round(float(np.percentile(arr[:, 0], 95)), 2),
            "mae_max": round(float(arr[:, 0].max()), 2),
            "psnr_mean_db": round(float(arr[:, 1].mean()), 1), "psnr_min_db": round(float(arr[:, 1].min()), 1),
            "frac_mean": round(float(arr[:, 2].mean()), 4), "frac_p95": round(float(np.percentile(arr[:, 2], 95)), 4),
            "frac_max": round(float(arr[:, 2].max()), 4),
            "worst_frames": [{"k": int(x[1]), "t_s": round(x[1] / 30.0, 2), "frac": round(x[0], 4)} for x in worst[v]],
        }
        tiles = []
        for frac, kk, rec, ren in worst[v]:
            dif = cv2.absdiff(rec, ren); dif = np.clip(dif.astype(np.int32) * 4, 0, 255).astype(np.uint8)
            row = np.hstack([rec, ren, dif])
            cv2.putText(row, f"frame {kk} t={kk/30:.1f}s frac={frac:.3f}  [recorded | re-render | diff x4]", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            tiles.append(cv2.resize(row, (1920, int(1920 * row.shape[0] / row.shape[1]))))
        if tiles:
            cv2.imwrite(os.path.join(d, f"compare_{v}_worst.jpg"), np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 80])
    report["activity"] = activity(d)
    json.dump(report, open(os.path.join(d, "compare_report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


# ─────────────────────────────────────────────────────────────────────────────
# 記録どうしの突き合わせ (再演 vs 原本): 同じ帧番号の動画・状態を比べる
# ─────────────────────────────────────────────────────────────────────────────
def diff_sessions(orig: str, new: str, every: int = 5, thr: int = 24) -> dict:
    """orig と new (どちらも記録フォルダ) を帧番号で揃えて比較。
    - 動画 (robot/user/third): MAE / PSNR / frac (session と同じ指標)
    - 状態 (state.jsonl): robot の位置差 [m] と向き差 [deg]、部長の位置差 [m] を帧ごとに
    結果は new/reenact_report.json と new/reenact_<view>_worst.jpg。"""
    import cv2
    import numpy as np
    import session_replay as SR
    rep = {"orig": orig, "new": new, "views": {}, "state": {}}
    for v in ("robot", "user", "third"):
        po, pn = os.path.join(orig, f"video_{v}.mp4"), os.path.join(new, f"video_{v}.mp4")
        if not (os.path.exists(po) and os.path.exists(pn)):
            continue
        co, cn = cv2.VideoCapture(po), cv2.VideoCapture(pn)
        st, worst, k = [], [], 0
        while True:
            oko, fo = co.read(); okn, fn = cn.read()
            if not (oko and okn):
                break
            if k % every == 0 and fo.shape == fn.shape:
                diff = cv2.absdiff(fo, fn).astype(np.float32)
                mae = float(diff.mean()); mse = float((diff ** 2).mean())
                psnr = 99.0 if mse < 1e-6 else 10 * math.log10(255.0 ** 2 / mse)
                frac = float((diff.max(axis=2) > thr).mean())
                st.append((mae, psnr, frac)); worst.append((frac, k, fo, fn)); worst.sort(key=lambda x: -x[0]); del worst[3:]
            k += 1
        if st:
            arr = np.array(st)
            rep["views"][v] = {"frames": k, "compared": len(st),
                               "mae_mean": round(float(arr[:, 0].mean()), 2), "mae_p95": round(float(np.percentile(arr[:, 0], 95)), 2),
                               "psnr_mean_db": round(float(arr[:, 1].mean()), 1), "frac_mean": round(float(arr[:, 2].mean()), 4),
                               "frac_p95": round(float(np.percentile(arr[:, 2], 95)), 4),
                               "worst_frames": [{"k": int(x[1]), "t_s": round(x[1] / 30.0, 2), "frac": round(x[0], 4)} for x in worst]}
            tiles = []
            for frac, kk, fo, fn in worst:
                dif = np.clip(cv2.absdiff(fo, fn).astype(np.int32) * 4, 0, 255).astype(np.uint8)
                row = np.hstack([fo, fn, dif])
                cv2.putText(row, f"frame {kk} t={kk/30:.1f}s frac={frac:.3f}  [original | re-enacted | diff x4]", (10, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                tiles.append(cv2.resize(row, (1920, int(1920 * row.shape[0] / row.shape[1]))))
            cv2.imwrite(os.path.join(new, f"reenact_{v}_worst.jpg"), np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 80])
    # 状態の差
    try:
        ro = {int(r["f"]): r for r in SR.load_states(orig)}; rn = {int(r["f"]): r for r in SR.load_states(new)}
        ks = sorted(set(ro) & set(rn))
        dpos, dyaw, dg = [], [], []
        for k in ks:
            a, b = ro[k]["rq"], rn[k]["rq"]
            dpos.append(math.hypot(a[0] - b[0], a[1] - b[1]))
            ya = math.atan2(2 * (a[3] * a[6] + a[4] * a[5]), 1 - 2 * (a[5] ** 2 + a[6] ** 2))
            yb = math.atan2(2 * (b[3] * b[6] + b[4] * b[5]), 1 - 2 * (b[5] ** 2 + b[6] ** 2))
            dyaw.append(abs(math.degrees((ya - yb + math.pi) % (2 * math.pi) - math.pi)))
            ga, gb_ = ro[k].get("gq"), rn[k].get("gq")
            if ga and gb_:
                dg.append(math.hypot(ga[0] - gb_[0], ga[1] - gb_[1]))
        if ks:
            import numpy as np
            rep["state"] = {"frames": len(ks),
                            "robot_pos_diff_m": {"mean": round(float(np.mean(dpos)), 3), "p95": round(float(np.percentile(dpos, 95)), 3), "max": round(float(np.max(dpos)), 3)},
                            "robot_yaw_diff_deg": {"mean": round(float(np.mean(dyaw)), 1), "p95": round(float(np.percentile(dyaw, 95)), 1), "max": round(float(np.max(dyaw)), 1)},
                            "guest_pos_diff_m": ({"mean": round(float(np.mean(dg)), 3), "p95": round(float(np.percentile(dg, 95)), 3), "max": round(float(np.max(dg)), 3)} if dg else None)}
    except Exception as e:  # noqa: BLE001
        rep["state"] = {"error": str(e)}
    json.dump(rep, open(os.path.join(new, "reenact_report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    return rep
