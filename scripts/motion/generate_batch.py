#!/usr/bin/env python3
"""generate_batch.py — JSON 定義から新規動作を一括生成する運営側スクリプト。

src/motion/generate_motions.py の生成機械（セグメント包装・50fps リサンプル・境界
ブレンド）をそのまま import して再利用する。Kimodo↔G1 の実機適合（境界の両腕下垂
アンカー + 可動域クランプ）は patches/kimodo の MujocoQposConverter パッチが
**変換器の出口で自動適用**するため、本スクリプトにも src にも適合コードは無い。

Usage:
  TEXT_ENCODER_MODE=api TEXT_ENCODER_URL=http://127.0.0.1:9550/ \
  PYTHONPATH=$REPO/extern/kimodo \
    python scripts/motion/generate_batch.py configs/motions.json [--steps 60]

JSON 形式: {"motions": [{"name":.., "desc":.., "prompt":..}, ...]} または
            [{"name":.., "desc":.., "prompt":..}, ...] (旧形式)
"""
import argparse
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "src", "motion"))

import generate_motions as gm  # noqa: E402  (既存の生成機械を再利用)


def _load_defs(path):
    """configs/motions.json (統合版) と旧 3 分割形式のどちらでも読めるようにする。"""
    d = json.load(open(path))
    return d["motions"] if isinstance(d, dict) and "motions" in d else d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("defs", help="動作定義 JSON ([{name, desc, prompt}, ...])")
    ap.add_argument("--steps", type=int, default=gm.DIFFUSION_STEPS)
    ap.add_argument("--samples", type=int, default=1)
    ap.add_argument("--duration", type=float, default=gm.DURATION)
    ap.add_argument("--no-skip", dest="skip_existing", action="store_false", default=True)
    args = ap.parse_args()

    defs = _load_defs(args.defs)
    print(f"[batch] {len(defs)} 動作を生成 (steps={args.steps})")

    import torch
    from kimodo import load_model
    from kimodo.exports.mujoco import MujocoQposConverter

    device = "cuda:0" if torch.cuda.is_available() else "cpu"
    model, resolved = load_model(gm.MODEL_NAME, device=device, return_resolved_name=True)
    print(f"[batch] model={resolved} fps={model.fps} device={device}")
    converter = MujocoQposConverter(model.skeleton)

    ok, fail = 0, 0
    for i, m in enumerate(defs, 1):
        name = m["name"]
        print(f"\n[{i}/{len(defs)}] {name} — {m.get('desc', '')}", flush=True)
        try:
            gm.generate_and_save(
                model=model, converter=converter, device=device, name=name,
                motion_info={"prompt": m["prompt"], "desc": m.get("desc", name)},
                duration=args.duration, n_samples=args.samples,
                diffusion_steps=args.steps, skip_existing=args.skip_existing,
            )
            ok += 1
        except Exception as e:  # 1本の失敗でバッチを止めない
            fail += 1
            print(f"  [batch] FAILED {name}: {e}", flush=True)
    print(f"\n[batch] 完了: ok={ok} fail={fail} → {gm.OUTPUT_DIR}")


if __name__ == "__main__":
    main()
