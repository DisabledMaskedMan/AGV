"""兼容入口。请从 configs/README.md 查找要修改的文件。"""
import sys as _sys
from .configs import _assemble as _config

_sys.modules[__name__] = _config
