#!/usr/bin/env python3
"""会場ラベル格子から waypoint を生成し、機体の航点ファイルへ書く。

  会場ラベル: x 0..7 × y -2..2 の整数のみ (x 1目盛≈0.95m, y 1目盛≈0.51m)。
  ホーム(建図アンカー) = ラベル (0,0)、朝向 = (6,0) [+x]。 ※固定運用
  地図座標 = A · ラベル  (A は実測アフィン: ラベル1目盛の実距離)。
  既定 A = 0.9492,0.0175,0.0025,0.5075 (2026-08-28 会場実測;
  x 1目盛 ≈ 0.95m, y 1目盛 ≈ 0.51m)。禁止点の既定は REAL_TABLE (既定 "4,0" = 机)。

  python3 gen_wps.py --map <地図名> [--cal a,b,c,d] [--forbid "5,0"] [--push]

  --push で機体へ:
    configs/official_nav_wps_slam.yaml           (nav tag=slam 用)
    configs/official_nav_wps_slam_<地図名>.yaml  (slam_web 用)
"""
import argparse, os, subprocess, sys

XS = [float(i) for i in range(0, 8)]                 # 0..7 @1.0 (2026-08-31 x=7 開放)
YS = [float(i) for i in range(-2, 3)]                # -2..2 @1 (整数のみ; 1目盛=実0.51m)
DEF_CAL = "0.9492,0.0175,0.0025,0.5075"
DEF_FORBID = ""    # 机の除外は橋 (real_bridge) が担う。航点ファイルは全 35 点。
G1 = os.environ.get("G1", "10.78.67.234")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", required=True, help="地図名 (slam_web 用ファイル名に使う)")
    ap.add_argument("--cal", default=DEF_CAL, help=f"アフィン a,b,c,d (既定 {DEF_CAL})")
    ap.add_argument("--forbid", default=DEF_FORBID,
                    help=f'禁止点 "x,y;x,y;…" 会場ラベル (既定 {DEF_FORBID} = 机)')
    ap.add_argument("--push", action="store_true", help="機体へ書き込む (無ければ表示のみ)")
    a = ap.parse_args()

    ca, cb, cc, cd = (float(t) for t in a.cal.split(","))
    forbid = set()
    for tok in a.forbid.split(";"):
        tok = tok.strip()
        if tok:
            fx, fy = map(float, tok.split(","))
            forbid.add((round(fx, 3), round(fy, 3)))

    wps, dropped = {}, []
    for lx in XS:
        for ly in YS:
            if (round(lx, 3), round(ly, 3)) in forbid:
                dropped.append((lx, ly)); continue
            # ホーム(0,0) が地図原点なのでラベルをそのまま A で写す
            wps[f"{lx:g},{ly:g}"] = {"x": round(ca * lx + cb * ly, 3),
                                     "y": round(cc * lx + cd * ly, 3)}

    print(f"格子: x 0..7 × y -2..2 整数 → {len(wps)} 点 (禁止 {len(dropped)}: {dropped})")
    yaml_txt = "\n".join(f'"{k}": {{x: {v["x"]}, y: {v["y"]}}}'
                         for k, v in sorted(wps.items())) + "\n"
    if not a.push:
        print(yaml_txt)
        return
    tmp = "/tmp/gen_wps_out.yaml"
    with open(tmp, "w") as f:
        f.write(yaml_txt)
    for dst in ("official_nav_wps_slam.yaml",
                f"official_nav_wps_slam_{a.map}.yaml"):
        subprocess.run(["scp", "-o", "BatchMode=yes", "-q", tmp,
                        f"unitree@{G1}:/home/unitree/g1_onboard/configs/{dst}"],
                       check=True)
        print(f"→ 機体 configs/{dst}")

if __name__ == "__main__":
    main()
