"""Console detail policy scoped to the formal six-box command."""
from contextlib import contextmanager
from contextvars import ContextVar

_state = ContextVar('six_box_console', default=None)
_quiet_scan = ContextVar('quiet_scan', default=False)


@contextmanager
def six_box_console(enabled, level, *, quiet_scan=False):
    token = _state.set((str(level).strip().lower() != 'debug', set()) if enabled else None)
    scan_token = _quiet_scan.set(quiet_scan)
    try:
        yield
    finally:
        _quiet_scan.reset(scan_token)
        _state.reset(token)


def active():
    return _state.get() is not None


def concise():
    state = _state.get()
    return state is not None and state[0]


def detail(*args, **kwargs):
    if not concise():
        print(*args, **kwargs)


def scan_detail(*args, **kwargs):
    if (active() and not concise()) or (not active() and not _quiet_scan.get()):
        print(*args, **kwargs)


def reset_warnings():
    state = _state.get()
    if state is not None:
        state[1].clear()


def warning(message, *, flush=True):
    state = _state.get()
    if state is not None and state[0]:
        seen = state[1]
        if message in seen:
            return
        seen.add(message)
    print(message, flush=flush)


def pose_xy(pose):
    return f'x={pose[0]:.3f}, y={pose[1]:.3f}' if pose is not None else '位置未记录'


def log_switch(box, channels, enabled, *, confirmed=False, pose=None, elapsed=None,
               trigger_node=None, direction=None):
    names = []
    if 'cargo' in channels:
        kind = '动态框' if box in (2, 4, 6) else '固定框'
        names.append('货箱·'+kind)
    if 'suspended143' in channels or 'suspended110' in channels:
        radar = '／'.join(name.removeprefix('suspended') for name in channels
                         if name.startswith('suspended'))
        names.append('悬空 '+radar)
    point = f'{trigger_node}点附近，' if trigger_node is not None else ''
    timing = f'｜回执 {elapsed:.3f} 秒' if elapsed is not None else ''
    print(f"[第{box}箱][{'＋'.join(names)}]{direction or ''} "
          f"{'已确认' if confirmed else '已请求'}{'开启' if enabled else '关闭'}"
          f"｜{point}{pose_xy(pose)}{timing}", flush=True)
