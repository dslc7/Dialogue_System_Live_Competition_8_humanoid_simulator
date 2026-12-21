"""user_avatar パッケージ。

**中身は user_avatar/user_avatar.py にある。** ここが空のままだと、
`from user_avatar.api import UserModel` を先に書いた参加者のプロセスでは
sys.modules["user_avatar"] が**この空パッケージ**で埋まってしまい、後から
`import user_avatar` する側 (mjlab_ctrl.mjlab_move.obstacles) が中身を
取り出せなくなる。結果として **什器回避が無言で全滅**していた
(実測: 什器 4 個 → 0 個、丸テーブルを直進で突き抜ける)。
そのためモジュール側の公開名をここで再輸出する。
"""
from .user_avatar import (  # noqa: F401
    _CYLS,
    _RECTS,
    Follower,
    GUEST_R,
    avoid_obstacles,
    compute_follow,
    from_perf,
)
