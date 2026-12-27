#!/usr/bin/env python3
"""Build a portable rotation package from the canonical workspace sources."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
from zipfile import ZipFile, ZIP_DEFLATED

MODULES = [
    '__init__.py', 'config.py', 'lidar.py', 'table_api.py',
    'profiles/__init__.py', 'profiles/rotation.py',
    'fixed_config.py', 'route_positions_config.py',
    'configs/__init__.py', 'configs/_assemble.py', 'configs/README.md',
    'configs/operation.py', 'configs/safety.py', 'configs/scan.py', 'configs/layout.py',
    'configs/motion.py', 'configs/rotation.py', 'configs/fixed.py', 'configs/experimental.py',
    'core/__init__.py', 'core/models.py', 'core/geometry.py', 'core/route_encoding.py',
    'transport/__init__.py', 'transport/table_client.py', 'transport/map_client.py',
    'transport/status_client.py', 'transport/drive_client.py',
    'control/__init__.py', 'control/motion.py', 'control/route_builder.py',
    'control/route_executor.py', 'control/rotation.py',
    'api/__init__.py', 'api/rotation.py', 'app/__init__.py', 'app/rotation_cli.py',
]


def build(source, output, readme):
    source = source.resolve()
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='agv_rotation_build_') as tmp:
        root = Path(tmp)/'agv_turn_interface'
        manifest = {}
        for relative in MODULES:
            original = source/relative
            target = root/'FirstAutoTestV8'/relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(original, target)
            manifest['FirstAutoTestV8/'+relative] = hashlib.sha256(original.read_bytes()).hexdigest()
        (root/'agv_turn.py').write_text('''#!/usr/bin/env python3
"""Public import and command-line compatibility entry."""
from FirstAutoTestV8.api.rotation import rotate
from FirstAutoTestV8.app.rotation_cli import main

if __name__ == "__main__":
    raise SystemExit(main())
''', encoding='utf8', newline='\n')
        (root/'requirements.txt').write_text('numpy==1.26.4\nshapely==2.0.3\nwebsocket-client==1.7.0\n', encoding='utf8', newline='\n')
        if readme:
            shutil.copy2(readme, root/'README.md')
        examples = root/'examples';examples.mkdir()
        for name, call in [('relative_turn.py','rotate(angle=90)'),('target_yaw.py','rotate(target_yaw=0)')]:
            (examples/name).write_text('''"""Run deliberately: this example drives the vehicle."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agv_turn import rotate

if __name__ == "__main__":
    result = '''+call+'''
    print("航向误差：", result["yaw_error_deg"], "度；用时：", result["elapsed"], "秒")
''', encoding='utf8', newline='\n')
        (root/'SOURCE_MANIFEST.json').write_text(json.dumps(manifest, indent=2), encoding='utf8', newline='\n')
        with ZipFile(output, 'w', ZIP_DEFLATED) as z:
            for f in sorted(root.rglob('*')):
                if f.is_file():
                    z.write(f, Path('agv_turn_interface')/f.relative_to(root))
    print(output)


if __name__ == '__main__':
    workspace = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=workspace/'src/agv_base_driver/agv_base_driver/FirstAutoTestV8')
    parser.add_argument('--output', type=Path, default=workspace/'releases/agv_turn_interface.zip')
    parser.add_argument('--readme', type=Path, default=workspace/'docs/原地调头函数说明.md')
    args = parser.parse_args()
    build(args.source, args.output, args.readme)
