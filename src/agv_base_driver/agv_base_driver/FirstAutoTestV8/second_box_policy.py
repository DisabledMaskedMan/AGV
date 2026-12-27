"""Validation shared by the second-box test and its offline tests."""
import math


def without_route_clear_notice(status):
    """Classify only 60001 as a notice for this test; retain raw input unchanged."""
    from .speed_test import error_info
    codes, unknown = error_info(status)
    if 60001 not in codes or unknown:
        return status
    # Include both protocol error fields so a second fault cannot be hidden.
    return dict(status, errorcode=sorted(codes - {60001}), errcode=0)


def validated_telemetry(pose, dynamic, *, now, expected_map, expected_session, expected_version, start_pose, direct_pose=False):
    """Reject stale or differently bound data before extending the guard lease."""
    if not pose or not dynamic:
        raise ValueError('缺少定位或动态范围状态')
    if not direct_pose and (now - pose['received'] < 0 or now - pose['received'] + pose['acquisition'] > .5):
        raise ValueError('车辆位姿超时')
    if now - dynamic['received'] < 0 or now - dynamic['received'] > .5:
        raise ValueError('动态范围状态超时')
    if (not pose['valid'] or pose['binding_invalidated'] or pose['map_id'] != expected_map or
            pose['reference_point'] != 'controller_table_0x100'):
        detail = str(pose.get('reason') or '未提供原因')[:200]
        raise ValueError('车辆位姿、地图或参考点无效：原因={}; 定位状态={}; 地图={}; 绑定失效={}'.format(
            detail, pose.get('localization_state'), pose.get('map_id'), pose.get('binding_invalidated')))
    if (not dynamic['enabled'] or dynamic['fault'] or not dynamic['evaluation_valid'] or
            dynamic['mode'] not in ('dynamic', 'conservative') or dynamic['map_id'] != expected_map or
            dynamic['session_id'] != expected_session or dynamic['box_index'] != 2 or
            dynamic['target_version'] != expected_version or
            dynamic['phase'] != 'loading'):
        raise ValueError('第二箱动态检测状态无效或不匹配：mode={}; reason={}; session={}; map={}'.format(
            dynamic.get('mode'), dynamic.get('reason') or '未提供原因',
            dynamic.get('session_id'), dynamic.get('map_id')))
    values = [pose['x'], pose['y'], pose['acquisition'], dynamic['remaining_distance'],
              dynamic['effective_max_x'], dynamic['target_x'], dynamic['target_y']]
    if any(type(v) not in (float, int) or not math.isfinite(v) for v in values) or pose['acquisition'] < 0:
        raise ValueError('位姿或边界包含无效数值')
    return dict(valid=True, map_id=expected_map, x=pose['x'], y=pose['y'],
                target_x=dynamic['target_x'], target_y=dynamic['target_y'],
                remaining=dynamic['remaining_distance'], effective_max_x=dynamic['effective_max_x'],
                remaining_valid=dynamic.get('remaining_valid', dynamic['mode'] == 'dynamic'),
                motion_health=dynamic.get('motion_health', 'normal'),
                start_pose=list(start_pose), phase='loading', direct_pose=direct_pose,
                holding_pose=dynamic.get('holding_pose', False),
                detection_snapshot=dynamic.get('detection_snapshot'))
