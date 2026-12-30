"""TABLE laser state and per-node doorway speed for formal six-box routes."""
import math
import time
from ..core.loading_safety import LoadingSafetyError
from . import fork_motion
from .route_builder import build_route, decode_route_writes


class LaserProtection:
    def __init__(self, ws, recorder, *, config, frame):
        distances = config.get('laser_switch_distances')
        values = distances.get(frame) if isinstance(distances, dict) else None
        for key in ('entry_m', 'exit_m'):
            value = values.get(key) if isinstance(values, dict) else None
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f'laser_switch_distances.{frame}.{key} 必须是有限正数（米）')
        self.entry_m = values['entry_m']
        self.exit_m = values['exit_m']
        area = config.get('laser_carriage_area', 2)
        if type(area) is not int or area < 0:
            raise ValueError('laser_carriage_area 必须是非负整数')
        self.carriage_area = area
        self.ws, self.recorder = ws, recorder
        self.box = None
        self.selection = 0
        self.last_check = None

    def log(self, action, value=None, reason=None):
        print(f"[第{self.box or '-'}箱][激光防撞区域] {action}"
              + (f"｜0x480={value}" if value is not None else "")
              + (f"｜{reason}" if reason else ""), flush=True)
        if self.recorder is not None:
            self.recorder.record_event('laser_protection', phase='loading_safety',
                                       box_index=self.box, action=action, value=value, reason=reason)

    def verify(self, expected, *, announce=False, ws=None):
        from ..transport.table_client import TableClient, read_table_u8
        connection = self.ws if ws is None else ws
        try:
            mask = read_table_u8(connection, '162', timeout=.5, retries=1)
            if mask != 0:
                raise ValueError(f'激光防撞未开启，0x162={mask}')
            result = TableClient(connection, timeout=.5).read('480', 2, 'uint16')
            actual = result[0] if isinstance(result, (list, tuple)) and len(result) == 1 else result
            if type(actual) is not int or actual != expected:
                raise ValueError(f'0x480 期望 {expected}，实际 {actual!r}')
            if ws is None:
                self.last_check = time.monotonic()
            if announce:
                self.log('回读确认', actual)
        except Exception as exc:
            self.log('回读失败', expected, str(exc))
            raise LoadingSafetyError(f'激光防撞区域核对失败：{exc}') from exc

    def reset_at_start(self):
        from ..table_api import table_set

        self.log("初始化写入请求", 0)
        try:
            table_set(self.ws, [{'address': '480', 'len': 2, 'type': 'uint16', 'data': [0]}])
        except Exception as exc:
            self.log("初始化写入未确认", 0, str(exc))
            raise LoadingSafetyError(f'0x480 initialization write not confirmed: {exc}') from exc
        self.ensure_restored_at_start()
        self.selection = 0

    def ensure_restored_at_start(self):
        from ..table_api import table_set
        from ..transport.table_client import read_table_u8

        try:
            mask = read_table_u8(self.ws, '162', timeout=.5, retries=1)
            if mask == 1:
                fork_motion.confirm_parked(self.ws)
                self.log('开局检测到激光防撞已屏蔽，恢复请求', reason='0x162 从 1 写为 0')
                table_set(self.ws, [
                    {'address': '162', 'len': 1, 'type': 'int8', 'cmd': 'write', 'data': [0]},
                ])
            elif mask != 0:
                raise ValueError(f'0x162 状态无法识别：{mask!r}')
        except Exception as exc:
            self.log('开局激光防撞初始化失败', reason=str(exc))
            raise LoadingSafetyError(f'开局激光防撞初始化失败：{exc}') from exc

        self.verify(0, announce=True)
        if mask == 1:
            self.log('开局激光防撞已恢复', reason='回读 0x162=0')

    def switch_to(self, target, *, reason=None):
        target = int(target)
        if self.selection == target:
            self.verify(target)
            return
        from ..table_api import table_set
        self.log('切换请求', target, reason)
        try:
            table_set(self.ws, [{'address': '480', 'len': 2, 'type': 'uint16', 'data': [target]}])
            self.verify(target, announce=True)
        except Exception as exc:
            self.log('切换未确认', target, str(exc))
            raise LoadingSafetyError(f'激光防撞区域写入未确认：{exc}') from exc
        self.selection = target

    def switch_at_boundary(self, pose, zone, *, returning):
        target = 0 if returning else self.carriage_area
        if self.selection == target:
            return
        depth, _ = zone.project(pose)
        if returning and depth < self.exit_m:
            return
        if not returning and depth > self.entry_m:
            return
        from ..table_api import table_set
        direction = '退库' if returning else '进库'
        self.log(f'{direction}切换请求', target, f'门槛外向投影 {depth:.3f} m')
        try:
            table_set(self.ws, [{'address': '480', 'len': 2, 'type': 'uint16', 'data': [target]}])
            self.verify(target, announce=True)
        except Exception as exc:
            self.log(f'{direction}切换未确认', target, str(exc))
            raise LoadingSafetyError(f'激光防撞区域写入未确认：{exc}') from exc
        self.selection = target

    def wrap(self, callback, zone, *, returning):
        def poll(ws):
            if callback is not None:
                callback(ws)
            target = 0 if returning else self.carriage_area
            if self.selection != target:
                self.switch_at_boundary(fork_motion.read_pose(ws), zone, returning=returning)
            if time.monotonic() - (self.last_check or 0.) >= .25:
                self.verify(self.selection)
        pause = getattr(callback, 'wait_if_paused', None)
        if pause is not None:
            poll.wait_if_paused = pause
        return poll


def switch_laser_area_if_enabled(ws, target, *, reason=None, box=None):
    """When chassis laser anti-collision is enabled (0x162=0), switch 0x480 to target and verify."""
    if not (hasattr(ws, 'send') and hasattr(ws, 'recv')):
        return False
    from ..table_api import table_set
    from ..transport.table_client import TableClient, read_table_u8
    target = int(target)
    mask = read_table_u8(ws, '162', timeout=.5, retries=1)
    if mask == 1:
        return False
    if mask != 0:
        raise RuntimeError(f'读取底盘激光防撞状态 0x162 无法识别：{mask!r}')
    result = TableClient(ws, timeout=.5).read('480', 2, 'uint16')
    current = result[0] if isinstance(result, (list, tuple)) and len(result) == 1 else result
    if type(current) is int and current == target:
        return True
    table_set(ws, [{'address': '480', 'len': 2, 'type': 'uint16', 'data': [target]}])
    confirm = TableClient(ws, timeout=.5).read('480', 2, 'uint16')
    actual = confirm[0] if isinstance(confirm, (list, tuple)) and len(confirm) == 1 else confirm
    if type(actual) is not int or actual != target:
        raise RuntimeError(f'激光防撞区域切换未确认：0x480 期望 {target}，实际 {actual!r}')
    print(f"[第{box or '-'}箱][激光防撞区域] {reason or '切换确认'}｜0x480={target}", flush=True)
    return True


def wrap_return_laser_restore(callback, zone, exit_m, *, box=None):
    """During return route (when LaserProtection is off), restore 0x480=0 once exited >= exit_m."""
    if zone is None:
        return callback
    restored = [False]

    def poll(ws):
        if callback is not None:
            callback(ws)
        if restored[0] or not (hasattr(ws, 'send') and hasattr(ws, 'recv')):
            return
        depth, _ = zone.project(fork_motion.read_pose(ws))
        if depth >= float(exit_m):
            switch_laser_area_if_enabled(
                ws, 0, reason=f'退库出门 >= {float(exit_m):.2f}m，恢复区域 0', box=box,
            )
            restored[0] = True

    pause = getattr(callback, 'wait_if_paused', None)
    if pause is not None:
        poll.wait_if_paused = pause
    return poll


def speed_settings(raw):
    cfg = raw.get('door_speed', {})
    enabled = cfg.get('enabled', False)
    if type(enabled) is not bool:
        raise ValueError('门口限速开关必须是布尔值')
    if not enabled:
        return None
    slow = cfg.get('speed_m_s', .4)
    outside = cfg.get('outside_m', 2.1)
    if any(type(value) not in (float, int) or not math.isfinite(value) or value <= 0
           for value in (slow, outside)):
        raise ValueError('门口限速值及门外距离必须为有限正数')
    return_inside = cfg.get('return_inside_m_s')
    return_outside = cfg.get('return_outside_m_s')
    forward_inside = cfg.get('forward_inside_m_s')
    forward_before = cfg.get('forward_slow_before_door_m', 0.0)
    if any(value is not None and (type(value) not in (float, int)
           or not math.isfinite(value) or value <= 0) for value in (return_inside, return_outside, forward_inside)):
        raise ValueError('进退库车厢内和门外的节点速度必须为有限正数')
    if type(forward_before) not in (float, int) or not math.isfinite(forward_before) or forward_before < 0:
        raise ValueError('进库提前降速距离 forward_slow_before_door_m 必须为有限非负数')
    return slow, outside, return_inside, return_outside, forward_inside, float(forward_before)


def speed_route(writes, zone, settings, normal, *, returning, continuation=False):
    """Insert boundary points only within straight segments, preserving fork commands."""
    from ..core.models import RouteNode
    if len(settings) == 6:
        slow, outside, return_inside, return_outside, forward_inside, forward_before = settings
    elif len(settings) == 5:
        slow, outside, return_inside, return_outside, forward_inside = settings
        forward_before = 0.0
    else:
        slow, outside, return_inside, return_outside = settings
        forward_inside = None
        forward_before = 0.0
    outside_speed = normal
    if returning:
        outside_speed = normal if return_outside is None else return_outside
        normal = normal if return_inside is None else return_inside
    nodes = decode_route_writes(writes)
    if len(nodes) < 2:
        raise LoadingSafetyError('门口限速路线缺少有效节点')
    # Use the slower value if the existing profile is already below the limit.
    if not returning and forward_inside is not None:
        door_approach_speed = min(slow, normal)
        inside_forward_speed = min(forward_inside, normal)
    else:
        slow = min(slow, normal, outside_speed)
    boundaries = (0., outside) if returning else ((forward_before,) if forward_inside is not None else (0.,))
    first_depth = zone.project(nodes[0].pose.as_tuple())[0]
    last_depth = zone.project(nodes[-1].pose.as_tuple())[0]
    if not continuation and not ((first_depth < 0 < last_depth) if returning
                                 else (last_depth < 0 < first_depth)):
        raise LoadingSafetyError('门口限速路线未贯穿门槛')
    points = [nodes[0]]
    used = {n.node_id for n in nodes}
    marker_ids = iter(i for i in range(200, 250) if i not in used)
    for a,b in zip(nodes,nodes[1:]):
        p,q = a.pose.as_tuple(),b.pose.as_tuple()
        x,y = zone.project(p)[0],zone.project(q)[0]
        if abs(y-x) < 1e-9:
            cuts = []
        else:
            cuts = sorted((value-x)/(y-x) for value in boundaries
                          if min(x,y)+1e-6 < value < max(x,y)-1e-6)
        if cuts and a.route_type != 0:
            raise LoadingSafetyError('门口限速不能在曲线段插入直线切换点')
        for u in cuts:
            turn = math.remainder(q[2]-p[2],2*math.pi)
            pose = (p[0]+u*(q[0]-p[0]),p[1]+u*(q[1]-p[1]),p[2]+u*turn)
            points.append(RouteNode(next(marker_ids), pose, a.route_type, 1, a.fork_height))
        points.append(b)
    def speed_at(node):
        depth, _ = zone.project(node.pose.as_tuple())
        # The outside marker sets the speed for the segment leaving the doorway.
        if returning and depth >= outside - 1e-6:
            return outside_speed
        if not returning and forward_inside is not None:
            # 进库：门外超过 forward_before 用 door_approach_speed(0.8)，距门槛 <= forward_before 起用 inside_forward_speed(0.4)。
            return door_approach_speed if depth > forward_before + 1e-6 else inside_forward_speed
        return slow if depth >= -1e-6 else normal

    node_speeds = [speed_at(node) for node in points]
    encoded = build_route(points, verbose=False)
    result = []
    index = 0
    for entry in encoded:
        if int(entry['address'],16) == 0x251:
            result.append({'address':'2f0', 'len':4, 'type':'float', 'data':[float(node_speeds[index])]})
            index += 1
        result.append(entry)
    if index != len(points): raise LoadingSafetyError('门口限速节点未完整提交')
    return result, [(n.node_id, n.pose.as_tuple(), value) for n,value in zip(points,node_speeds)]
