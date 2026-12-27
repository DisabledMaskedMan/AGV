"""Persist optional installation metadata; coordinates never transform detections."""
import json
import math
import os
import tempfile
from pathlib import Path

NAMES = ('suspended143', 'suspended110', '2d')
FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


class MountStore:
    def __init__(self, path):
        self.path = Path(path)

    def read(self):
        try:
            value = json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return {}
        if not isinstance(value, dict):
            raise ValueError('安装位姿文件格式无效')
        return value

    def write(self, name, fields):
        if name not in NAMES or not isinstance(fields, dict) or set(fields) != set(FIELDS):
            raise ValueError('安装位姿必须包含 XYZ 和 roll/pitch/yaw')
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in fields.values()):
            raise ValueError('安装位姿必须是有效的有限数字')
        values = self.read()
        values[name] = {key: float(fields[key]) for key in FIELDS}
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = None
        try:
            with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=self.path.parent, delete=False) as out:
                tmp = out.name
                json.dump(values, out, ensure_ascii=False, indent=2)
                out.flush()
                os.fsync(out.fileno())
            os.replace(tmp, self.path)
        finally:
            if tmp and os.path.exists(tmp):
                os.unlink(tmp)
        return values[name]
