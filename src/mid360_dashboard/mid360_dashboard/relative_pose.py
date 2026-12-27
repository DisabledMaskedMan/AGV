"""Relative translation from lidar .110 to the .143 local frame, in metres."""
import json
import math
import os
import tempfile
from pathlib import Path

class RelativePoseStore:
    def __init__(self, path): self.path = Path(path)

    @staticmethod
    def validate(value):
        if not isinstance(value, dict) or set(value) != {'x','y','z'}:
            raise ValueError('请填写 .110 相对 .143 的 X、Y、Z')
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in value.values()):
            raise ValueError('位移必须是有限数字')
        return {k: float(value[k]) for k in ('x','y','z')}

    def read(self):
        try:
            return self.validate(json.loads(self.path.read_text(encoding='utf-8')))
        except FileNotFoundError:
            return None

    def write(self, value):
        value = self.validate(value)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        name = None
        try:
            with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=self.path.parent, delete=False) as out:
                name = out.name
                json.dump(value, out, ensure_ascii=False)
                out.flush(); os.fsync(out.fileno())
            os.replace(name, self.path)
        finally:
            if name and os.path.exists(name): os.unlink(name)
        return value
