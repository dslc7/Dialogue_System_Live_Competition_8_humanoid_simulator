# examples — そのまま動く短い例

```bash
bash scripts/core/run_sim.sh                       # 端末1: シミュレータ
bash scripts/core/run_deploy.sh                    # 端末2: 運動制御 (起立まで待つ)
.venv/bin/python src/examples/01_hello_robot.py    # 端末3: この例
```

> **`python` ではなく `.venv/bin/python` と打ってください。** conda や他の venv が
> activate されていると、ただの `python` はそちらを使ってしまい
> `ModuleNotFoundError: unitree_sdk2py` で落ちます (フルパスなら影響を受けません)。

| ファイル | 内容 |
|---|---|
| `01_hello_robot.py` | 接続 → 歩く → 手を振る (19 行) |
| `02_tour.py` | 店内を巡回して各地点で身振り |
| `03_camera.py` | 一人称カメラで部長を探し、見つけたら向き直る (位置 API は使わない) |
| `04_user_model.py` | 部長を配置して自分のプログラムを試す |
| `05_dialogue_min.py` | 「言われたこと → 行き先と身振り」の骨組み |

API の説明と注意点は [../CHANGES_FOR_DEVELOPERS.md](../CHANGES_FOR_DEVELOPERS.md)。
対話の作り込みは `src/mjlab_ctrl/dialogue_demo.py` (テキスト対話の最小結線) が
参考実装です。
