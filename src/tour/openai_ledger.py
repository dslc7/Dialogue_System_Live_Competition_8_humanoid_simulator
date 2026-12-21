"""互換シム — 実体は src/mjlab_ctrl/openai_ledger.py へ移動 (2026-08-17)。"""
import importlib.util as _ilu
_spec = _ilu.spec_from_file_location("_real_" + __name__,
                                    __file__.replace("/tour/", "/mjlab_ctrl/"))
_m = _ilu.module_from_spec(_spec); _spec.loader.exec_module(_m)
globals().update({k: v for k, v in vars(_m).items() if not k.startswith("__")})
