#!/usr/bin/env python3
"""wireless_remote.py の単体テスト + C++ 公式ヘッダとのクロスチェック。

1) Python 内での pack/unpack 往復
2) 速度指令 (vx,vy,wz) → スティック → 公式 observation の逆写像が一致するか
3) g++ で verify_wireless_remote.cpp をビルドし、公式 unitree_sdk2 の
   UnitreeJoystick::extract() が同じ値を読み出せるか（バイトレイアウトの固定）

使い方:
    python src/mjlab_ctrl/tests/test_wireless_remote.py
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import joystick_link as jl  # noqa: E402
import wireless_remote as wr  # noqa: E402

SDK2_PREFIX = os.environ.get("UNITREE_SDK2_PREFIX", "/opt/unitree_robotics")
FAILURES: list[str] = []


def check(cond: bool, label: str, detail: str = "") -> None:
    if cond:
        print(f"  [ok]   {label}")
    else:
        print(f"  [FAIL] {label} {detail}")
        FAILURES.append(label)


def approx(a: float, b: float, tol: float = 1e-4) -> bool:
    return abs(a - b) <= tol


def test_python_roundtrip() -> None:
    print("[1] Python pack/unpack 往復")
    payload = wr.pack(lx=0.25, ly=-0.5, rx=0.75, ry=-0.125,
                      keys=wr.keys_to_mask(["L2", "up"]))
    check(len(payload) == wr.PAYLOAD_SIZE, "payload は 40 バイト", f"got {len(payload)}")
    got = wr.unpack(payload)
    check(approx(got["lx"], 0.25), "lx", got)
    check(approx(got["ly"], -0.5), "ly", got)
    check(approx(got["rx"], 0.75), "rx", got)
    check(approx(got["ry"], -0.125), "ry", got)
    check(set(got["buttons"]) == {"L2", "up"}, "buttons", got["buttons"])
    check(approx(got["L2"], 1.0), "L2 アナログはデジタルと整合", got["L2"])
    check(got["head"] == wr.HEAD, "head バイト", got["head"])

    print("[2] 速度指令の写像 (vx=ly, vy=-lx, wz=-rx)")
    vel = wr.unpack(wr.pack_velocity(vx=0.4, vy=-0.2, wz=0.6))
    check(approx(vel["vx"], 0.4), "vx", vel)
    check(approx(vel["vy"], -0.2), "vy", vel)
    check(approx(vel["wz"], 0.6), "wz", vel)

    print("[3] ボタンビット位置 (unitree_joystick.hpp の宣言順)")
    for name, bit in [("R1", 0), ("L1", 1), ("start", 2), ("select", 3),
                      ("R2", 4), ("L2", 5), ("A", 8), ("B", 9), ("X", 10),
                      ("Y", 11), ("up", 12), ("right", 13), ("down", 14),
                      ("left", 15)]:
        check(wr.BUTTON_BITS[name] == bit, f"bit {name}={bit}")
    check(wr.normalize_button("LT") == "L2", "別名 LT -> L2")
    check(wr.normalize_button("RB") == "R1", "別名 RB -> R1")


def test_fsm_sequence() -> None:
    print("[4] FSM 押下シーケンス（修飾キー先行 → タップ → 解放）")
    st = jl.JoystickState()
    t = 100.0
    dur = st.press_fsm("fixstand", now=t)
    check(dur > 0.5, "シーケンス長 > 0.5s", dur)
    # 修飾キーだけの区間
    keys_hold = wr.mask_to_keys(st.keys_mask(now=t + 0.1))
    check(keys_hold == ["L2"], "先行区間は L2 のみ", keys_hold)
    # タップ区間
    keys_tap = set(wr.mask_to_keys(st.keys_mask(now=t + 0.35)))
    check(keys_tap == {"L2", "up"}, "タップ区間は L2+up", keys_tap)
    # 解放後
    keys_end = wr.mask_to_keys(st.keys_mask(now=t + dur + 0.01))
    check(keys_end == [], "シーケンス後は全解放", keys_end)

    print("[5] 速度 TTL")
    st2 = jl.JoystickState(default_ttl=0.5)
    st2.set_velocity(0.3, 0.0, 0.0, now=t)
    check(approx(wr.unpack(st2.payload(now=t + 0.1))["vx"], 0.3), "TTL 内は保持")
    check(approx(wr.unpack(st2.payload(now=t + 0.9))["vx"], 0.0), "TTL 超過で中立")


def test_cpp_crosscheck() -> None:
    print("[6] C++ 公式ヘッダとのクロスチェック")
    gpp = shutil.which("g++")
    inc = Path(SDK2_PREFIX) / "include"
    if gpp is None or not (inc / "unitree/dds_wrapper/common/unitree_joystick.hpp").is_file():
        print(f"  [skip] g++ もしくは {inc} が無いためスキップ")
        return
    src = HERE / "verify_wireless_remote.cpp"
    with tempfile.TemporaryDirectory() as td:
        exe = Path(td) / "verify"
        build = subprocess.run(
            [gpp, "-std=c++17", f"-I{inc}", str(src), "-o", str(exe)],
            capture_output=True, text=True,
        )
        if build.returncode != 0:
            print(f"  [FAIL] verify_wireless_remote.cpp のビルド失敗\n{build.stderr[-800:]}")
            FAILURES.append("cpp build")
            return

        payload = wr.pack(lx=0.25, ly=-0.5, rx=0.75, ry=-0.125,
                          keys=wr.keys_to_mask(["L2", "up", "A"]))
        pf = Path(td) / "payload.bin"
        pf.write_bytes(payload)
        run = subprocess.run([str(exe), str(pf)], capture_output=True, text=True)
        if run.returncode != 0:
            print(f"  [FAIL] verify 実行失敗: {run.stderr.strip()}")
            FAILURES.append("cpp run")
            return
        got = json.loads(run.stdout)
        print(f"       C++ 読み出し: {run.stdout.strip()}")
        check(got["sizeof_remote"] == 40, "C++ 側 REMOTE_DATA_RX は 40 バイト", got)
        check(approx(got["lx"], 0.25, 1e-3), "C++ lx", got["lx"])
        check(approx(got["ly"], -0.5, 1e-3), "C++ ly", got["ly"])
        check(approx(got["rx"], 0.75, 1e-3), "C++ rx", got["rx"])
        check(approx(got["ry"], -0.125, 1e-3), "C++ ry", got["ry"])
        check(got["up"] == 1 and got["A"] == 1, "C++ ボタン up/A", got)
        check(got["B"] == 0 and got["X"] == 0 and got["Y"] == 0,
              "押していないボタンは 0", got)
        check(got["LT"] > 0.9, "C++ LT (=L2 アナログ) がしきい値超え", got["LT"])
        check(got["RT"] < 0.1, "C++ RT は 0", got["RT"])


def main() -> int:
    test_python_roundtrip()
    test_fsm_sequence()
    test_cpp_crosscheck()
    print()
    if FAILURES:
        print(f"=== FAIL: {len(FAILURES)} 件 ===")
        for f in FAILURES:
            print(f"  - {f}")
        return 1
    print("=== PASS: すべてのチェックに合格 ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
