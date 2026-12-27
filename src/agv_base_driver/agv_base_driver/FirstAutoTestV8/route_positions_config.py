"""兼容入口。参数请到 configs/experimental.py 修改。"""
import sys as _sys
from .configs import experimental as _config

_sys.modules[__name__] = _config
