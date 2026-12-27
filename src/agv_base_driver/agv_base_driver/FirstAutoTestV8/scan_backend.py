"""Backend selection for the shared carriage scan (no vehicle commands)."""
import os
import threading
from contextlib import contextmanager

_scan_lock = threading.RLock()


def preflight(config, override=None):
    corner = config.get('carriage_corner_source', 'three_wall')
    if corner not in ('three_wall', 'two_wall'):
        raise ValueError('carriage_corner_source must be three_wall or two_wall')
    if corner == 'two_wall' and (config.get('carriage_detection_mode') != 'fixed_model'
            or config.get('carriage_yaw_source', 'left_wall') != 'left_wall'):
        raise ValueError('two_wall requires fixed_model and left_wall yaw')
    mode = str(config.get('carriage_detection_mode', 'legacy_corners'))
    if mode == 'legacy_corners':
        return {'backend': 'python', 'build_version': 'legacy_corners'}
    if mode not in ('fixed_model', 'fixed_model_slope'):
        raise ValueError('未知车厢扫描模式: ' + mode)
    backend = override or os.environ.get('AGV_SCAN_BACKEND') or config.get('scan_compute_backend', 'cpp')
    if backend not in ('cpp', 'python'):
        raise ValueError('车厢扫描后端必须是 cpp 或 python')
    if mode == 'fixed_model_slope' and backend == 'cpp':
        raise RuntimeError('坡面扫描C++后端尚未完成等价验证；显式选择python')
    if backend == 'python':
        return {'backend': 'python', 'build_version': 'python-reference'}
    from DynamicMapping3D.head_lidar import compute
    return compute.preflight(backend)


@contextmanager
def scan_scope(config, main_module, override=None):
    info = preflight(config, override)
    with _scan_lock:
        restore = lambda: None
        try:
            if info['backend'] == 'cpp':
                from DynamicMapping3D.head_lidar.compute import install_startup
                restore = install_startup('cpp', main_module=main_module)
            yield info
        finally:
            restore()
