#!/usr/bin/env python3
"""公式(mjlab)シーンに **店舗レイアウト + 実写アバター(部長)** を移植した
`scene_g1_store.xml` を生成する。

なぜ必要か: 公式 sim は 29dof の `scene_g1.xml`(何もない平地) を使う。
一方 店舗シーン `scene_43dof.xml` のロボットは 43dof(手つき)で、mjlab の
29dof 方策はそのままでは載らない。そこで **ロボットは mjlab のまま**にして、
店舗の什器(静的 geom)と部長(mocap body)だけを持ち込む。
→ 方策の入出力は一切変わらないので挙動は従来どおり。実時間ビューアに
   店内と部長が映るようになる。

  PY=extern/GR00T-WholeBodyControl/.venv_sim/bin/python
  $PY src/mjlab_ctrl/make_store_scene.py
"""
from __future__ import annotations

import argparse
import os
import xml.etree.ElementTree as ET

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MJLAB = os.path.join(REPO, "extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1.xml")
# 店舗什器の**唯一の定義元** = repo 内の store_layout.xml。
# ★ 2026-08-21: 以前は GR00T checkout の scene_43dof_avatar.xml (旧間取り) を
#   優先し、GR00T が無い環境だけ store_layout.xml へ落ちていた。ライブコンペ8
#   間取りへの移行後、GR00T を持つ主催者環境だけ**旧間取りのシーンが生成され**、
#   コード/格子/プロンプトは新座標という不整合になった (robot が旧 wall_left
#   (x≈2) に突っ込んで停止 — 実測で goto が軒並み timeout)。
#   間取りは repo 側を正とし、旧 avatar XML は MJLAB_STORE_XML で明示した時のみ。
_STORE_PLAIN = os.path.join(REPO, "src/mjlab_ctrl/assets/store_layout.xml")
STORE = os.environ.get("MJLAB_STORE_XML") or _STORE_PLAIN
OUT = os.path.join(REPO, "extern/unitree_rl_mjlab/src/assets/robots/unitree_g1/xmls/scene_g1_store.xml")

SKIP_GEOM = {"floor"}          # mjlab 側に既にある
SKIP_PREFIX = ("grid_",)       # 床の校正格子(点が多く紛らわしい)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mjlab", default=MJLAB)
    ap.add_argument("--store", default=STORE)
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--keep-grid", action="store_true",
                    help="(既定で含むため指定不要。後方互換の残置)")
    ap.add_argument("--no-grid", action="store_true",
                    help="床の waypoint 格子円を含めない")
    args = ap.parse_args()

    dst = ET.parse(args.mjlab)
    droot = dst.getroot()
    src = ET.parse(args.store).getroot()

    # --- asset: 店舗側の mesh/texture/material を移植 (file は絶対パス化済) ---
    # mjlab 側は <asset> ブロックが複数ある(ロボット mesh 用と地面 texture 用)。
    # 全ブロックを走査しないと groundplane などの名前衝突を見逃す。
    dassets = droot.findall("asset")
    dasset = dassets[-1]
    have, names = set(), set()
    for blk in dassets:
        for e in blk:
            have.add((e.tag, e.get("name")))
            if e.get("name"):
                names.add(e.get("name"))
    sasset = src.find("asset")
    # ★ mjlab 側は「真っ黒 flat skybox」を持っている。店舗側の青グラデ skybox を
    #   併記しても先勝ちで黒が使われ、描画の空が黒くなる (参賽者環境で顕在化)。
    #   店舗側にも skybox がある場合は mjlab 側の skybox を先に取り除く。
    if any(e.get("type") == "skybox" for e in sasset):
        for blk in dassets:
            for e in list(blk):
                if e.get("type") == "skybox":
                    blk.remove(e)
    n_asset = 0
    ren = {}                       # 名前衝突したものは store_ 接頭辞で改名して持ち込む
    for e in sasset:
        a = dict(e.attrib)
        nm = a.get("name")
        if nm and nm in names:
            a["name"] = f"store_{nm}"
            ren[nm] = a["name"]
        for k in ("texture", "material"):      # 参照も改名に追従
            if a.get(k) in ren:
                a[k] = ren[a[k]]
        ET.SubElement(dasset, e.tag, a)
        if a.get("name"):
            names.add(a["name"])
        n_asset += 1

    # --- worldbody: 什器 geom / camera / 部長(mocap body) を移植 ---
    #     ロボット(pelvis 以下)と床は移さない。
    dwb = droot.findall("worldbody")[-1]        # 床/ライトのある方へ足す
    swb = src.find("worldbody")
    n_geom = n_body = 0
    for e in swb:
        if e.tag == "geom":
            nm = e.get("name") or ""
            if nm in SKIP_GEOM:
                continue
            # waypoint 格子円 (青) は GR00T 版 mujoco と同じく**既定で表示**する
            # (2026-08-18 利用者要望: 床に敷き詰められた circle が waypoint の目印)。
            if args.no_grid and nm.startswith(SKIP_PREFIX):
                continue
            if nm.startswith(SKIP_PREFIX):
                # 円は控えめに拡大 (0.10→0.18m)。到着判定はこれより緩い
                # (api.goto pos_tol=0.25) — 見た目は小さく、容錯は大きく。
                e.set("size", "0.18 0.003")
            if e.get("material") in ren:
                e.set("material", ren[e.get("material")])
            dwb.append(e); n_geom += 1
        elif e.tag == "camera":
            dwb.append(e); n_body += 0
        elif e.tag == "body":
            if e.get("name") == "user":          # 部長のみ (43dof ロボットは移さない)
                # 初期位置: robot spawn (0,0,+x向き) の**正対面** (正面軸 y=0 上) に
                # 距離 1.8m で置く (2026-08-19 利用者指定: 正対面のまま、近すぎない)。
                # 向きは mjlab_sim の GuestDrive 初期同期が robot (原点) へ自動で向ける。
                e.set("pos", "1.8 0 0.65")
                dwb.append(e); n_body += 1

    # ── ロボットの一人称カメラ (ego_view) を torso_link に足す ──────────────
    # mjlab のロボット XML にはカメラが無い。gear-sonic 側は g1_29dof_with_hand.xml の
    # torso_link に `ego_view` を持っており、参加者はその映像を前提に組む。
    # 既定スタックを公式へ移したので、**同じ名前・同じ取り付け**でこちらにも用意する。
    _torso = None
    for b in droot.iter("body"):
        if b.get("name") == "torso_link":
            _torso = b
    if _torso is not None and not any(c.get("name") == "ego_view" for c in _torso.findall("camera")):
        ET.SubElement(_torso, "camera", {
            # ★ 高さは **G1 の頭部相当 (torso から +0.35m ≒ world 1.19m)**。
            #   従来の +0.08 (world 0.92m) は胸の高さで、1.2m 先の画角上端が 1.61m
            #   にしかならず **対話相手の頭が切れて写らなかった**。人と向き合う映像に
            #   ならないと、参加者が視線・表情を扱えない。
            "name": "ego_view", "pos": "0.15 0 0.35",
            "xyaxes": "0 -1 0 0 0 1", "fovy": "75"})
        print("ego_view カメラを torso_link に追加")

    # ── user_eye (user model 一人称) の再調整 ─────────────────────────────
    # avatar 0.9 倍化 (2026-08-17) に合わせ目線を下げ、近距離のロボットが画角に
    # 入るよう 12° の俯角を付ける (旧: 水平 1.57m で足元のロボットが切れていた)。
    for _c in droot.iter("camera"):
        if _c.get("name") == "user_eye":
            _p = (_c.get("pos") or "0 0 1.5").split()
            _c.set("pos", f"0.14 {_p[1]} 1.40")
            _c.set("xyaxes", "0 -1 0 0.423 0 0.906")   # 25° 俯角
    # 床は店舗の木目に差し替える (mjlab の青チェッカーだと店内に見えない)
    for g in dwb.findall("geom"):
        if g.get("name") == "floor" and "store_groundplane" in names:
            g.set("material", "store_groundplane")
    vis = droot.find("visual")
    # ── 照明を店舗向けに合わせる ────────────────────────────────────────
    # mjlab の既定は ambient 0.1 と暗く、目線の高さの一人称カメラでは壁が真っ黒に
    # 潰れて何も見えない(実測)。店舗シーン(gear-sonic 版)と同じ 0.3 に上げ、
    # 平行光も店の中央上へ移す。俯瞰視点では違いが出にくいので気付きにくい。
    if vis is None:
        vis = droot.find("visual")
    _hl = droot.find("visual/headlight")
    if _hl is not None:
        _hl.set("ambient", "0.45 0.45 0.45")     # 0.1 では一人称カメラで壁が黒く潰れる
        _hl.set("specular", "0 0 0")
    for _lt in dwb.findall("light"):
        _lt.set("pos", "0 4 4"); _lt.set("dir", "0 0 -1")
    # 天井灯 3 灯 (店の通路に沿って)。平行光だけだと什器の側面が暗い。
    for _y in (1.0, 4.0, 7.0):
        ET.SubElement(dwb, "light", {"pos": f"0 {_y} 2.4", "dir": "0 0 -1",
                                     "diffuse": "0.45 0.45 0.42", "specular": "0 0 0"})
    print("照明: ambient 0.1→0.45 / 天井灯 3 灯を追加 (一人称カメラ用)")

    # オフスクリーン描画上限を上げる (既定 640x480 だと 1280x720 が描けない)
    if vis is not None:
        g = vis.find("global")
        if g is None:
            g = ET.SubElement(vis, "global")
        g.set("offwidth", "1920"); g.set("offheight", "1080")
    ET.indent(dst, space="  ")
    dst.write(args.out, encoding="unicode")
    print(f"asset {n_asset} / 什器 geom {n_geom} / body {n_body} を移植 -> {args.out}")

    import mujoco
    m = mujoco.MjModel.from_xml_path(args.out)
    uid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "user")
    print(f"検証OK: nq={m.nq} nu={m.nu} (29dof のまま) / user mocapid="
          f"{m.body_mocapid[uid] if uid >= 0 else 'なし'}")


if __name__ == "__main__":
    main()
