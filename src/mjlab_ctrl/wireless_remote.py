"""Unitree ワイヤレスリモコン (REMOTE_DATA_RX) の 40 バイトペイロード生成／解析。

公式コントローラ (`extern/unitree_rl_mjlab/deploy/robots/g1/build/g1_ctrl`) は
FSM 遷移も速度指令もすべて **LowState.wireless_remote (40 byte)** から読み取る:

    unitree_sdk2/dds_wrapper/common/unitree_joystick.hpp
      typedef struct { uint8_t head[2]; BtnUnion btn; float lx, rx, ry, L2, ly; } BtnDataStruct;
      typedef union  { BtnDataStruct RF_RX; uint8_t buff[40]; } REMOTE_DATA_RX;

つまり「実機のリモコンを握る」代わりにこのバイト列を作って LowState に載せれば、
プログラムから公式 FSM をそのまま駆動できる。本モジュールは標準ライブラリのみ
(struct) に依存するので、どの Python 環境からでも import できる。

速度指令のマッピング（deploy/include/isaaclab/envs/mdp/observations/observations.h
`velocity_commands` より）:

    vx =  joystick.ly
    vy = -joystick.lx
    wz = -joystick.rx

したがって ly=vx, lx=-vy, rx=-wz を入れる。
"""

from __future__ import annotations

import struct
from typing import Iterable, Mapping

# REMOTE_DATA_RX のバイトオフセット（C 構造体のアライメントに一致）
OFF_HEAD = 0   # uint8[2]
OFF_BTN = 2    # uint16 (BtnUnion)
OFF_LX = 4     # float
OFF_RX = 8     # float
OFF_RY = 12    # float
OFF_L2 = 16    # float
OFF_LY = 20    # float
PAYLOAD_SIZE = 40

# 実機リモコンと同じヘッダ。非ゼロにしておくことで dds_wrapper 側の
# 「全バイト 0 ならジョイスティック未接続」判定を回避できる。
HEAD = (0xFE, 0xEF)

# BtnUnion.components のビット位置（unitree_joystick.hpp の宣言順 = LSB から）
BUTTON_BITS: Mapping[str, int] = {
    "R1": 0,
    "L1": 1,
    "start": 2,
    "select": 3,
    "R2": 4,
    "L2": 5,
    "F1": 6,
    "F2": 7,
    "A": 8,
    "B": 9,
    "X": 10,
    "Y": 11,
    "up": 12,
    "right": 13,
    "down": 14,
    "left": 15,
}

# config.yaml の遷移条件 DSL で使われる別名（LT==L2, RT==R2, LB==L1, RB==R1）
BUTTON_ALIASES: Mapping[str, str] = {
    "LT": "L2",
    "RT": "R2",
    "LB": "L1",
    "RB": "R1",
    "back": "select",
    "SELECT": "select",
    "START": "start",
}


def normalize_button(name: str) -> str:
    """`LT` / `RB` などの別名を BUTTON_BITS のキーに正規化する。"""
    key = BUTTON_ALIASES.get(name, name)
    if key not in BUTTON_BITS:
        key = BUTTON_ALIASES.get(name.upper(), name)
    if key not in BUTTON_BITS:
        raise KeyError(f"unknown button: {name!r} (known: {sorted(BUTTON_BITS)})")
    return key


def keys_to_mask(buttons: Iterable[str]) -> int:
    """ボタン名の集合を BtnUnion.value (uint16) に変換する。"""
    mask = 0
    for name in buttons:
        mask |= 1 << BUTTON_BITS[normalize_button(name)]
    return mask


def mask_to_keys(mask: int) -> list[str]:
    """BtnUnion.value から押されているボタン名を復元する（デバッグ用）。"""
    return [name for name, bit in BUTTON_BITS.items() if mask & (1 << bit)]


def pack(
    *,
    lx: float = 0.0,
    ly: float = 0.0,
    rx: float = 0.0,
    ry: float = 0.0,
    keys: int = 0,
    with_head: bool = True,
) -> bytes:
    """スティック値とボタンマスクから 40 バイトの REMOTE_DATA_RX を組み立てる。

    `L2` フィールド（アナログトリガ）はデジタル L2 ビットと整合させておく
    （公式 `combine()` も btn.L2 と Axis LT の両方を使うため）。
    """
    buf = bytearray(PAYLOAD_SIZE)
    if with_head:
        buf[OFF_HEAD] = HEAD[0]
        buf[OFF_HEAD + 1] = HEAD[1]
    struct.pack_into("<H", buf, OFF_BTN, keys & 0xFFFF)
    struct.pack_into("<f", buf, OFF_LX, float(lx))
    struct.pack_into("<f", buf, OFF_RX, float(rx))
    struct.pack_into("<f", buf, OFF_RY, float(ry))
    l2_analog = 1.0 if keys & (1 << BUTTON_BITS["L2"]) else 0.0
    struct.pack_into("<f", buf, OFF_L2, l2_analog)
    struct.pack_into("<f", buf, OFF_LY, float(ly))
    return bytes(buf)


def pack_velocity(vx: float = 0.0, vy: float = 0.0, wz: float = 0.0, keys: int = 0) -> bytes:
    """速度指令 (vx[m/s], vy[m/s], wz[rad/s]) を REMOTE_DATA_RX に変換する。"""
    return pack(ly=vx, lx=-vy, rx=-wz, keys=keys)


def unpack(payload: bytes) -> dict:
    """40 バイトペイロードを辞書に戻す（テスト・デバッグ用）。"""
    if len(payload) < PAYLOAD_SIZE:
        raise ValueError(f"payload must be >= {PAYLOAD_SIZE} bytes, got {len(payload)}")
    mask = struct.unpack_from("<H", payload, OFF_BTN)[0]
    lx = struct.unpack_from("<f", payload, OFF_LX)[0]
    rx = struct.unpack_from("<f", payload, OFF_RX)[0]
    ry = struct.unpack_from("<f", payload, OFF_RY)[0]
    ly = struct.unpack_from("<f", payload, OFF_LY)[0]
    return {
        "head": (payload[OFF_HEAD], payload[OFF_HEAD + 1]),
        "keys": mask,
        "buttons": mask_to_keys(mask),
        "lx": lx,
        "rx": rx,
        "ry": ry,
        "ly": ly,
        "L2": struct.unpack_from("<f", payload, OFF_L2)[0],
        # 速度指令としての解釈
        "vx": ly,
        "vy": -lx,
        "wz": -rx,
    }


NEUTRAL = pack()
