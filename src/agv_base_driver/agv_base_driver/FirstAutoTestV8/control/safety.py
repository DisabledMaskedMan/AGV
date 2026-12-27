"""安全控制适配边界。"""


def check_laser_edges(*args, **kwargs):
    from ..safety import check_agv_edges_with_laser_lines
    return check_agv_edges_with_laser_lines(*args, **kwargs)


def read_wall_distances(*args, **kwargs):
    from ..safety import calc_LR_Distance
    return calc_LR_Distance(*args, **kwargs)


def emergency_stop(ws, *args, **kwargs):
    from ..table_api import send_emergency_stop
    return send_emergency_stop(ws, *args, **kwargs)


def clear_emergency_stop(ws, *args, **kwargs):
    from ..table_api import clear_emergency_stop as legacy_clear
    return legacy_clear(ws, *args, **kwargs)


__all__ = ["check_laser_edges", "read_wall_distances", "emergency_stop", "clear_emergency_stop"]
