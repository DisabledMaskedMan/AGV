"""兼容入口。参数请到 configs/rotation.py 修改。"""
import sys as _sys
from ..configs import rotation as _config

_sys.modules[__name__] = _config
