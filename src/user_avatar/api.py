#!/usr/bin/env python3
"""api.py — **参加者向けの user model(部長) 操作 API**。

競技では「主催者が用意した user model(来店客/部長)」に対して、参加者が作った
ロボット側プログラムが対話・案内を行う。user model を動かす部分は本 API に
まとめてあるので、参加者は内部実装(MuJoCo の関節名や mocap の扱い)を知らなくても

    from user_avatar.api import UserModel
    u = UserModel.attach()          # 動いている sim に接続
    u.move_to(0.0, 3.0)             # 売り場の中央へ歩かせる
    u.look_at(robot_x, robot_y)     # ロボットの方を見る
    u.gesture("open")               # 双手を開く

**注意**: 部長の位置を返す `pose()` は競技では使えません (下記)。ロボットは
一人称カメラ `UserModel.camera()` で部長を感知します。

だけで扱える。

2 つの使い方がある:

* **live**  … 実時間 sim (`scripts/core/run_sim.sh`) の部長を
  ZMQ 経由で操作する。キーボード/手柄と同じ経路。
* **offline** … 収録済みの perf_dir に対して部長の軌跡を組み立てる(描画用)。

本ファイルは薄いラッパで、実体は
  `src/user_avatar/user_avatar.py` (随伴フォロワ Follower)
  `src/user_avatar/guest_expr.py` (視線・所作)
  `src/mjlab_ctrl/mjlab_sim.py` (実時間 sim 側の GuestDrive)
にある。
"""
from __future__ import annotations

import json
import math
import os
import socket
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "src", "user_avatar"))

import guest_expr  # noqa: E402
import user_avatar as _ua  # noqa: E402

#: 所作の名前 → 実時間 sim のキー番号(ビューアで 1..4 を押すのと同じ)
# 単発所作 (数秒再生して自動で中立へ)。キー 1-4 / 手柄 A,B,X,Y と同じ。
#   wave=手振り(左右ランダム) open=双手を開く think=思案(左右ランダム) agree=うなずき
GESTURES = {"wave": 1, "open": 2, "think": 3, "agree": 4}
#: 旧名の別名 (互換用)。gesture("point") は「双手を開く」に読み替える。
GEST_ALIAS = {"point": "open"}

#: 店内の代表点 (world 座標 [m])。move_to / look_at の目安に使う。
#: キー名は旧レイアウト由来の互換 API (shelf_east/west, counter) — 座標のみ
#: ライブコンペ8間取りの対応する場所に付け替えてある。
PLACES = {
    "entrance": (0.0, 0.0),      # 入口 (玄関前)
    "aisle": (2.0, 0.0),         # 中央通路 (入口側)
    "shelf_east": (4.0, 2.0),    # 奥棚 (商品陳列) の前
    "shelf_west": (7.0, 1.0),    # 突き当たり棚の前
    "counter": (4.0, 0.0),       # 丸テーブル (展示・商談スペース) の前
}

import os as _os_env
# 実時間 sim の user 操作ポート。別 PC から使う場合は MJLAB_HOST か
# UserModel.attach(host="<sim の PC の IP>") を指定する。
_DEFAULT_CTL = (_os_env.environ.get("MJLAB_HOST") or "127.0.0.1", 5572)


class UserModel:
    """user model(部長) を操作するハンドル。

    `attach()` で実時間 sim に、`offline()` で収録データに繋ぐ。
    どちらも同じメソッド名で扱えるので、参加者コードは書き換え不要。
    """

    def __init__(self, addr=None, follower=None):
        self._addr = addr
        self._sock = None
        self._f = follower
        self._expr = guest_expr.GuestExpr()
        self._mode = "talk"
        self._gaze = (0.0, 0.0)
        if addr is not None:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.settimeout(0.5)

    # ------------------------------------------------------------------ 接続
    @classmethod
    def attach(cls, host=None, port=None, check=True):
        """動いている実時間 sim の部長に接続する。

        host: sim が動いている PC の IP (別 PC から使う場合)。
            省略時は ``MJLAB_HOST`` → ``USER_CTL_HOST`` → 127.0.0.1。

        **部長のモデルは sim にしか居ません。** 実機ブリッジ相手に呼ぶと
        RuntimeError になります (以前は成功したように見えて move_to が
        黙って何も起こさなかったため、check=True で必ず確かめる)。
        """
        h = host or os.environ.get("USER_CTL_HOST", _DEFAULT_CTL[0])
        p = int(port or os.environ.get("USER_CTL_PORT", _DEFAULT_CTL[1]))
        u = cls(addr=(h, p))
        if check:
            # 応答が返るかだけを見る (中身は問わない。pose は競技では拒否される)。
            try:
                u._sock.settimeout(1.5)
                u._sock.sendto(json.dumps({"cmd": "pose"}).encode(), u._addr)
                u._sock.recvfrom(4096)
            except OSError as exc:
                raise RuntimeError(
                    f"user model (部長) に繋がりません: {h}:{p} — "
                    "sim が起動していますか。別の PC から使う場合は "
                    'UserModel.attach(host="<sim の PC の IP>") か MJLAB_HOST を指定します。\n'
                    "  ※ 部長のモデルは **sim にしか居ません**。実機では主催者が\n"
                    "     人間として動かすので、この API は使えません。") from exc
            finally:
                try:
                    u._sock.settimeout(0.5)
                except OSError:
                    pass
        return u

    @classmethod
    def offline(cls, lag=1.2, stride=0.62):
        """収録/計画用。`step(robot_x, robot_y, dt)` で随伴軌跡を生成する。"""
        return cls(follower=_ua.Follower(D=lag, stride=stride))

    # ------------------------------------------------------------------ 操作
    def _send(self, **kw):
        if self._sock is None:
            return None
        try:
            self._sock.sendto(json.dumps(kw).encode(), self._addr)
            return True
        except OSError:
            return None

    def move_to(self, x, y):
        """(x, y) [m] へ歩かせる。什器・壁は自動で避ける。"""
        return self._send(cmd="goto", x=float(x), y=float(y))

    def move_to_place(self, name):
        """`PLACES` の名前で移動する。例: move_to_place("counter")"""
        if name not in PLACES:
            raise KeyError(f"未知の場所 {name!r} — {sorted(PLACES)}")
        return self.move_to(*PLACES[name])

    def face(self, yaw_deg):
        """体の向き(world yaw [deg])を指定する。"""
        return self._send(cmd="face", yaw=math.radians(float(yaw_deg)))

    def look_at(self, x, y):
        """(x, y) を見る。まず首が回り、足りない分だけ体が向く(人と同じ)。"""
        self._gaze = (float(x), float(y))
        return self._send(cmd="look", x=float(x), y=float(y))

    def gesture(self, name):
        """所作を切り替える。name は `GESTURES` のキー。"""
        name = GEST_ALIAS.get(name, name)
        if name not in GESTURES:
            raise KeyError(f"未知の所作 {name!r} — {sorted(GESTURES)}")
        self._mode = name
        return self._send(cmd="gesture", mode=name, key=GESTURES[name])

    def say(self, text):
        """台詞に応じて所作を自動選択する(キーワード規則)。所作名を返す。"""
        m = guest_expr.mode_for(text)
        self.gesture({"talk": "wave", "listen": "agree", "arms": "open",
                      "doubt": "think", "point": "open"}.get(m, m if m in GESTURES else "wave"))
        return self._mode

    def stop(self):
        return self._send(cmd="stop")

    # ------------------------------------------------------------------ 取得
    def pose(self):
        """**競技では使えません** — 部長の位置は robot からは見えない設計です。

        ロボットは一人称カメラ (`UserModel.camera()`) で部長を感知してください。
        本メソッドは主催者が収録・検証に使うもので、配布物では
        `RuntimeError` になります (主催者環境は `DSLC8_ORGANIZER=1` で従来どおり)。
        """
        if os.environ.get("DSLC8_ORGANIZER", "0") != "1":
            raise RuntimeError(
                "UserModel.pose() は競技では使えません — 部長の位置は API では取れません。\n"
                "  ロボットは一人称カメラで感知してください:\n"
                "    from user_avatar.api import UserModel\n"
                "    for img in UserModel.camera(): ...   # BGR 512x512")
        return self._pose_raw()

    def _pose_raw(self):
        """{"x","y","yaw_deg","gaze_deg"} を返す(取得できなければ None)。"""
        if self._sock is None:
            if self._f is None or self._f.gx is None:
                return None
            return {"x": self._f.gx, "y": self._f.gy,
                    "yaw_deg": 0.0, "gaze_deg": math.degrees(self._expr.gaze_yaw)}
        try:
            self._sock.sendto(json.dumps({"cmd": "pose"}).encode(), self._addr)
            data, _ = self._sock.recvfrom(4096)
            r = json.loads(data.decode())
        except OSError:
            return None
        # ★ 門は **シミュレータ側** にある。参加者が自分の環境変数をいじっても
        #   破れない (これが本来の位置)。断られたことに気付けるよう例外にする —
        #   error 辞書を黙って返すと x/y が無い dict として使われてしまう。
        if isinstance(r, dict) and "error" in r:
            raise RuntimeError(
                f"{r['error']}\n"
                "  主催者環境では sim 側で DSLC8_ORGANIZER=1 を立てて起動してください。")
        return r

    # ------------------------------------------------------------ カメラ
    @staticmethod
    def camera(port=5555, timeout_ms=3000, key="ego_view", host=None):
        """ロボット一人称カメラを購読するイテレータ (BGR ndarray 512x512)。

            for img in UserModel.camera():      # 一人称のみが順に届く
                ...

        公式 sim (`run_sim.sh`) が tcp://*:5555 へ ZMQ PUB で流している。
        形式は msgpack + base64 JPEG。

        **競技で使えるのは一人称 (ego_view) だけ**。店舗俯瞰 (store_view) は
        主催者の手動操作窓のためのもので、主催者環境 (sim を DSLC8_ORGANIZER=1 で
        起動) でしか配信されない。上から見れば部長の位置が分かってしまうため。"""
        import base64
        import os
        import cv2
        import msgpack
        import numpy as np
        import zmq
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        # ★ CONFLATE = 最新の 1 枚だけ保持する (connect より前に設定が必要)。
        #   これが無いと受信キューに古いフレームが溜まり、重い画像処理を
        #   書くほど「数秒前の景色」を見ることになる (実測: ロボットを 180°
        #   回しても部長がまだ正面に見え続けた)。
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.setsockopt(zmq.RCVTIMEO, timeout_ms)
        # host: sim が動いている PC の IP (別 PC から使う場合)。既定は
        # 環境変数 MJLAB_HOST、無ければ 127.0.0.1。
        _h = host or os.environ.get("MJLAB_HOST") or "127.0.0.1"
        sub.connect(f"tcp://{_h}:{port}")
        miss = 0
        while True:
            try:
                m = msgpack.unpackb(sub.recv(), raw=False)
            except Exception:  # noqa: BLE001
                return
            imgs = m.get("images", {})
            v = imgs.get(key)
            if v:
                miss = 0
                buf = np.frombuffer(base64.b64decode(v), np.uint8)
                yield cv2.imdecode(buf, cv2.IMREAD_COLOR)
                continue
            # ★ 配信は来ているのに要求されたキーだけ無い場合。黙って回り続けると
            #   永久にハングする (RCVTIMEO は「何も来ない」ときしか効かない)。
            miss += 1
            if miss >= 30:      # 15fps で約 2 秒ぶん
                raise RuntimeError(
                    f"カメラ '{key}' は配信されていません "
                    f"(届いているのは: {sorted(imgs) or 'なし'})。\n"
                    "  競技で使えるのは一人称 'ego_view' だけです。")

    # ------------------------------------------------- offline(随伴軌跡の生成)
    def step(self, robot_x, robot_y, dt):
        """offline 用: robot 位置から部長の次の姿勢を進める。

        戻り値 (x, y, yaw[rad], amp[0..1], phase[rad])。
        amp は **実際に動いた量** から決まるので、壁に阻まれれば脚も止まる。"""
        if self._f is None:
            raise RuntimeError("offline() で作ったハンドルでのみ使えます")
        return self._f.step(robot_x, robot_y, dt)


def example():
    """最小の対話例。sim と g1_ctrl が動いている前提。"""
    u = UserModel.attach()
    script = [
        ("counter", "この新商品なんだが、奥の棚にまとめて置いたらどうかな。"),
        ("aisle", "通路が狭くなる、か。君は毎日ここに立っているものな。"),
        ("shelf_east", "奥の棚の前か。ふむ、入ってすぐ目に入るわけだな。"),
    ]
    for place, line in script:
        u.move_to_place(place)          # 部長がその場所へ歩く
        u.say(line)                     # 台詞に合った所作へ
        p = u._pose_raw()   # 主催者用 (競技では pose() は使えません)
        print(f"{place:12s} {line}")
        print(f"    → 所作={u._mode}  位置={p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(example())
