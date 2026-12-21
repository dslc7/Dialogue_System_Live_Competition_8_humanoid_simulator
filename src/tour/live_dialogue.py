"""互換シム — 実体は src/mjlab_ctrl/live_dialogue.py へ移動 (2026-08-17)。
参賽者配布物 (mjlab_ctrl) を tour(主催者デモ)非依存にするための移動。"""
import importlib.util as _ilu
_spec = _ilu.spec_from_file_location("_real_" + __name__,
                                    __file__.replace("/tour/", "/mjlab_ctrl/"))
_m = _ilu.module_from_spec(_spec); _spec.loader.exec_module(_m)
globals().update({k: v for k, v in vars(_m).items() if not k.startswith("__")})
