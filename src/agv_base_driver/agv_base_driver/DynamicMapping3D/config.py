"""Configuration owned by the independent module; legacy CONFIG is never edited."""
import copy
import json
import math
from pathlib import Path

DEFAULTS = {
    "websocket_url": "ws://192.168.31.7:6060",
    "session": "/tmp/dynamic_mapping_3d/session.json",
    "log_dir": "/tmp/dynamic_mapping_3d/logs",
    "expected_global_map": None,
    "via_global_map": None,
    "via_global_pose": None,
    "pre_align": True,
    "pickup_mode": "manual",
    "delete_after_stationary": True,
    "stationary_hold_s": 5.0,
    "return_speed_m_s": 0.2,
    "position_tolerance_m": 0.05,
    "yaw_tolerance_deg": 2.0,
    "stable_samples": 3,
    "sample_interval_s": 0.2,
    "confirmation_timeout_s": 5.0,
    "anchor_timeout_s": 15.0,
    "anchor_position_span_m": 0.02,
    "anchor_yaw_span_deg": 0.5,
    "route_timeout_s": 360.0,
    "mapping": {},
    "coordinate_sync": {"enabled": False, "points": {}, "routes": {}, "evidence_file": None},
}


def load(path=None):
    cfg = copy.deepcopy(DEFAULTS)
    if path:
        values = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        if not isinstance(values, dict) or set(values) - set(cfg):
            raise ValueError("独立配置包含未知字段，或不是JSON对象")
        cfg.update(values)
    for key in ("return_speed_m_s", "position_tolerance_m", "yaw_tolerance_deg",
                "sample_interval_s", "confirmation_timeout_s", "anchor_timeout_s",
                "anchor_position_span_m", "anchor_yaw_span_deg", "route_timeout_s"):
        if isinstance(cfg[key], bool) or not math.isfinite(float(cfg[key])) or float(cfg[key]) <= 0:
            raise ValueError("配置必须为有限正数：" + key)
        cfg[key] = float(cfg[key])
    if not 0 < float(cfg["return_speed_m_s"]) <= .2:
        raise ValueError("首次验证的返程速度必须在0到0.2 m/s之间")
    if isinstance(cfg["stationary_hold_s"],bool) or not 1 <= float(cfg["stationary_hold_s"]) <= 30:
        raise ValueError("原地采集时间必须在1到30秒之间")
    cfg["stationary_hold_s"] = float(cfg["stationary_hold_s"])
    if isinstance(cfg["stable_samples"], bool) or int(cfg["stable_samples"]) < 3:
        raise ValueError("稳定确认至少需要三帧")
    if int(cfg["stable_samples"]) != float(cfg["stable_samples"]):
        raise ValueError("稳定帧数必须为整数")
    cfg["stable_samples"] = int(cfg["stable_samples"])
    if cfg["confirmation_timeout_s"] < cfg["stable_samples"]*cfg["sample_interval_s"]:
        raise ValueError("确认超时不足以完成要求的稳定帧数")
    if cfg["pickup_mode"] not in ("manual", "camera", "ok_only"):
        raise ValueError("pickup_mode只能为manual、camera或ok_only")
    if not isinstance(cfg["pre_align"], bool) or not isinstance(cfg["delete_after_stationary"], bool):
        raise ValueError("开关必须为JSON布尔值")
    if not isinstance(cfg["mapping"], dict):
        raise ValueError("mapping必须是对象")
    allowed_mapping = {"wheel_mapping", "wall_distance_control", "wall_distance_targets_m",
                       "mapping_start_timeout_s", "map_save_timeout_s", "map_save_poll_s",
                       "map_switch_timeout_s", "localization_timeout_s", "localization_stable_samples"}
    if set(cfg["mapping"]) - allowed_mapping:
        raise ValueError("mapping只允许运动及地图等待参数，不允许更换地图维度或归属")
    for name in ("wheel_mapping","wall_distance_control","wall_distance_targets_m"):
        if name in cfg["mapping"] and not isinstance(cfg["mapping"][name],dict):
            raise ValueError("mapping中的"+name+"必须是对象")
    for key in ("websocket_url","session","log_dir"):
        if not isinstance(cfg[key],str) or not cfg[key].strip():
            raise ValueError(key+"必须是非空字符串")
    for key in ("expected_global_map","via_global_map"):
        if cfg[key] is not None and (not isinstance(cfg[key],str) or not cfg[key].strip()):
            raise ValueError(key+"必须是地图名称或null")
    from .coordinate_sync import validate_config
    cfg["coordinate_sync"] = validate_config(cfg["coordinate_sync"])
    if cfg["coordinate_sync"]["enabled"] and cfg["pickup_mode"] not in ("manual", "ok_only"):
        raise ValueError("坐标同步支持manual或ok_only交接")
    return cfg
