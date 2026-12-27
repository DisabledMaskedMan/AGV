# Standalone real S -> A -> S motion test (does not create or switch maps):
# cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
# /usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar --config DynamicMapping3D/head_lidar/config.example.json --mode control --real --stage motion-test
# At A, press Enter to exit; Ctrl+C requests stop.
# S/A/C distance settings: FirstAutoTestV8/route_positions_config.py
# This command moves the vehicle. Run only when the route is clear.

"""Own configuration; no extrinsic settings and no legacy file writes."""
import copy
import json
import math
from pathlib import Path
from .bootstrap import ROOT, legacy_path
from .front_fusion import FRONT_DEFAULTS
from FirstAutoTestV8 import route_positions_config as route_positions


def _apply_route_positions(mapping, route="SAS"):
    if route not in ("SAS", "SASC"):
        raise ValueError("unknown head-lidar route")
    positions = getattr(route_positions, route)
    expected = {"a_front_wall_distance_m", "entry_distance_limit_enabled", "entry_max_distance_m"}
    if route == "SASC": expected.add("c_map_x_m")
    if not isinstance(positions, dict) or set(positions) != expected:
        raise ValueError("invalid route_positions_config fields for " + route)
    for key in expected - {"entry_distance_limit_enabled"}:
        value = positions[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or (key != 'c_map_x_m' and value <= 0):
            raise ValueError("invalid route position " + key)
    if not isinstance(positions["entry_distance_limit_enabled"], bool):
        raise ValueError("entry_distance_limit_enabled must be boolean")
    mapping.setdefault("wall_distance_targets_m", {})["A"] = positions["a_front_wall_distance_m"]
    wheel = mapping.setdefault("wheel_mapping", {})
    wheel["entry_max_distance_m"] = positions["entry_max_distance_m"]
    wheel["entry_distance_limits_enabled"] = positions["entry_distance_limit_enabled"]
    mapping['head_route'] = route
    if route == "SASC": mapping['head_c_map_x_m'] = positions['c_map_x_m']
    return mapping

SIDE_DEFAULTS = {
    'side_exclusion_half_width_m': 0.15, 'max_lateral_distance_m': 2.2,
    'nominal_width_m': 2.1, 'width_tolerance_m': 0.1,
    'center_tolerance_m': 0.01, 'stable_frames': 3, 'stable_duration_s': 0.5,
    'blend_s': 1.0, 'speed_m_s': 0.2, 'max_scan_age_s': 1.0,
    'distance_kp': 0.5, 'heading_kp': 0.8, 'max_heading_offset_deg': 10.0,
    'max_steering_rad': 0.157, 'steering_rate_rad_s': 0.35,
    'steering_polarity': 1, 'parallel_tolerance_deg': 7.0,
    'axis_tolerance_deg': 20.0, 'fit_threshold_m': 0.04,
    'min_inliers': 12, 'min_coverage_m': 0.5, 'max_rms_m': 0.04,
    'max_points': 1200, 'iterations': 150, 'max_wall_jump_m': 0.3,
    'max_yaw_jump_deg': 10.0, 'scan_topic': '/scan',
    'scan_name': 'scan', 'scan_frame': 'scan_link',
}
DEFAULTS = {
    'mode': 'observe', 'entry_direction': 1, 'workflow_config': None, 'route': 'SAS',
    'compute_backend': 'cpp',
    'websocket_url': 'ws://192.168.31.7:6060',
    'session': str(ROOT / 'DynamicMapping3D/runs/head_lidar/session.json'),
    'log_dir': str(ROOT / 'DynamicMapping3D/runs/head_lidar/logs'),
    'viewer_port': 8766, 'record_queue_size': 512,
    'bridge_front_dropout_enabled': False,
    'pre_entry_centering_enabled': True,
    'standstill_wait_timeout_s': 180.0,
    'front_wall': FRONT_DEFAULTS,
    'side_wall': SIDE_DEFAULTS,
}

def validate(cfg):
    if cfg.get('route') == 'SASCS':
        cfg['route'] = 'SASC'
    if cfg['route'] not in ('SAS', 'SASC'):
        raise ValueError('route must be SAS or SASC')
    if cfg.get('compute_backend','python') not in ('python','cpp'):
        raise ValueError('compute_backend must be python or cpp')
    front = cfg['front_wall']
    if not isinstance(front,dict) or set(front)-set(FRONT_DEFAULTS):
        raise ValueError('unknown front_wall settings')
    for key,default in FRONT_DEFAULTS.items():
        value=front.setdefault(key,default)
        if key=='mode':
            if value not in ('side_guided','legacy'): raise ValueError('invalid front_wall.mode')
        elif isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
            raise ValueError('invalid front_wall.'+key)
    for key in ('max_points','max_seed_points','min_points'):
        if int(front[key])!=front[key]: raise ValueError('invalid front_wall.'+key)
        front[key]=int(front[key])
    if (front['min_points']<10 or not front['min_points']<=front['max_points']<=1200
            or not 2<=front['max_seed_points']<=32
            or not 0<front['ambiguity_support_ratio']<=1
            or not 0<front['angle_tolerance_deg']<=20
            or front['reference_max_age_s']>1 or front['reference_max_travel_m']>.20):
        raise ValueError('front_wall limits exceed bounded fusion budget')
    timeout=cfg['standstill_wait_timeout_s']
    if isinstance(timeout,bool) or not isinstance(timeout,(int,float)) or not math.isfinite(timeout) or timeout<=0:
        raise ValueError('standstill_wait_timeout_s must be positive and finite')
    if not isinstance(cfg['pre_entry_centering_enabled'],bool):
        raise ValueError('pre_entry_centering_enabled must be boolean')
    if not isinstance(cfg['bridge_front_dropout_enabled'],bool):
        raise ValueError('bridge_front_dropout_enabled must be boolean')
    if cfg['mode'] not in ('observe', 'control'):
        raise ValueError('mode must be observe or control')
    if isinstance(cfg['entry_direction'], bool) or cfg['entry_direction'] not in (-1, 1):
        raise ValueError('entry_direction must be +1 or -1')
    for key in ('websocket_url', 'session', 'log_dir'):
        if not isinstance(cfg[key], str) or not cfg[key].strip():
            raise ValueError('invalid ' + key)
    for key,low,high in (('viewer_port',1,65535),('record_queue_size',8,65536)):
        if isinstance(cfg[key],bool) or not isinstance(cfg[key],int) or not low<=cfg[key]<=high:
            raise ValueError('invalid '+key)
    side = cfg['side_wall']
    if not isinstance(side, dict) or set(side)-set(SIDE_DEFAULTS):
        raise ValueError('unknown side_wall settings; external extrinsics are not configured here')
    for key, default in SIDE_DEFAULTS.items():
        value = side.setdefault(key, default)
        if isinstance(default, str):
            if not isinstance(value, str) or not value.strip():
                raise ValueError('invalid side_wall.' + key)
        elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('side_wall.' + key + ' must be finite numeric')
        elif key == 'steering_polarity':
            if value not in (-1, 1): raise ValueError('invalid steering_polarity')
        elif value <= 0:
            raise ValueError('side_wall.' + key + ' must be positive')
    for key in ('stable_frames', 'min_inliers', 'max_points', 'iterations'):
        if int(side[key]) != side[key]: raise ValueError(key + ' must be an integer')
        side[key] = int(side[key])
    if side['stable_frames'] < 3 or side['min_inliers'] < 2 or side['max_points'] < 2*side['min_inliers']:
        raise ValueError('insufficient samples')
    if not 0 < side['width_tolerance_m'] < side['nominal_width_m']:
        raise ValueError('invalid width tolerance')
    if side['center_tolerance_m'] >= (side['nominal_width_m']-side['width_tolerance_m'])/2:
        raise ValueError('center tolerance is too large')
    if side['max_lateral_distance_m'] <= side['side_exclusion_half_width_m']:
        raise ValueError('side wall lateral range is empty')
    if not 0 < side['max_heading_offset_deg'] < 45 or not 0 < side['axis_tolerance_deg'] < 45:
        raise ValueError('invalid heading limit')
    if not 0 < side['parallel_tolerance_deg'] < 45 or not 0 < side['max_yaw_jump_deg'] < 45:
        raise ValueError('invalid wall angle limit')
    if side['max_steering_rad'] >= math.pi/2:
        raise ValueError('invalid steering limit')
    if not 0 < side['speed_m_s'] <= .2:
        raise ValueError('experimental speed must be <= 0.2 m/s')
    return cfg

def load(path=None):
    cfg = copy.deepcopy(DEFAULTS)
    if path:
        path = Path(path).resolve()
        data = json.loads(path.read_text(encoding='utf-8-sig'))
        if not isinstance(data, dict) or set(data)-set(DEFAULTS):
            raise ValueError('unknown independent configuration fields')
        side = data.pop('side_wall', {})
        front = data.pop('front_wall', {})
        if not isinstance(front,dict) or set(front)-set(FRONT_DEFAULTS):
            raise ValueError('unknown front_wall fields')
        if not isinstance(side, dict) or set(side)-set(SIDE_DEFAULTS):
            raise ValueError('unknown side_wall fields; extrinsics remain externally managed')
        cfg.update(data)
        cfg['side_wall'].update(side)
        cfg['front_wall'].update(front)
        if cfg['workflow_config'] and not Path(cfg['workflow_config']).is_absolute():
            cfg['workflow_config'] = str(path.parent / cfg['workflow_config'])
    return validate(cfg)

def workflow_config(cfg):
    legacy_path()
    from DynamicMapping3D.config import load as legacy_load
    result = legacy_load(cfg['workflow_config'])
    if result['coordinate_sync']['enabled']:
        raise ValueError('head-lidar requires legacy coordinate_sync disabled')
    result['delete_after_stationary'] = False
    result.update({k: cfg[k] for k in ('websocket_url', 'session', 'log_dir')})
    result['mapping']['head_compute_backend']=cfg['compute_backend']
    result['mapping']['head_front_fusion']=copy.deepcopy(cfg['front_wall'])
    _apply_route_positions(result['mapping'], cfg['route'])
    if Path(result['session']).resolve() == Path('/tmp/dynamic_mapping_3d/session.json'):
        raise ValueError('use a head_lidar_mapping session, not the legacy default')
    # Workflow records global S only after pre_align. Scanning and optional
    # existing pre-alignment must happen there, never after recording S.
    if not result['pre_align']:
        raise ValueError('head lidar mapping requires workflow pre_align=true for the starting scan')
    return result

def motion_config(cfg):
    """Load only existing motion parameters, without a map/session adapter."""
    legacy_path()
    from DynamicMapping3D.config import load as legacy_load
    from FirstAutoTestV8.config import CONFIG
    from FirstAutoTestV8.core.configuration import validate_config
    from FirstAutoTestV8.main import _mapping_drive_url
    supplied=legacy_load(cfg['workflow_config'])
    if not supplied['pre_align']:
        raise ValueError('motion-test requires pre_align=true for startup scanning and alignment')
    validate_config(copy.deepcopy(CONFIG))
    result=copy.deepcopy(CONFIG['dynamic_single_box'])
    for key,value in supplied['mapping'].items():
        if isinstance(value,dict): result.setdefault(key,{}).update(copy.deepcopy(value))
        else: result[key]=value
    _apply_route_positions(result, cfg['route'])
    result['drive_url']=_mapping_drive_url(None,result,cfg['websocket_url'])
    result['ros_scan_websocket_url']=cfg['websocket_url']
    result['head_compute_backend']=cfg['compute_backend']
    result['head_front_fusion']=copy.deepcopy(cfg['front_wall'])
    return result
