"""mjlab_ctrl — ロボット制御 API。

    from mjlab_ctrl.api import Robot     # sys.path に src を入れた場合
    from api import Robot                # sys.path に src/mjlab_ctrl を入れた場合 (従来)

`src/user_avatar/api.py` (UserModel) と**モジュール名が同じ** `api` なので、
両方を 1 つのプログラムで使うときは前者の書き方にしてください
(`sys.path` に両方のディレクトリを入れると先勝ちで ImportError になります)。
"""
