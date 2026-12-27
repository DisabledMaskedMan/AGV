"""Read-only preview of the second-box route; this entry never starts motion."""
import argparse
from contextlib import closing
import json
import math


def plan_route(scan, current_pose):
    from .control.route_builder import add_node_speed, decode_route_writes
    from .workflows.turnaround import prepare_placement_tasks, build_forward_route

    pose = tuple(float(current_pose[k]) for k in ('x', 'y', 'yaw'))
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('当前位姿无效')
    tasks = prepare_placement_tasks(scan)
    if len(tasks) != 6 or tasks[1].box_index != 2:
        raise ValueError('扫描结果未生成有效第二箱目标')
    route = add_node_speed(build_forward_route(tasks[1], pose), .10)
    nodes = decode_route_writes(route)
    if [n.node_id for n in nodes] != [2, 16, 17, 18, 20]:
        raise ValueError('第二箱路线节点不符合预期')
    return tasks[1], route, nodes


def prepare(ws, controller_url, reporter=None):
    from .dynamic_roi_telemetry import read_map_identity
    from .main import scan_carriage
    from .speed_test import error_info
    from .table_api import (get_agv_status, read_car_pose_from_ws,
                            get_control_state, control_state_is_idle)
    before_map = read_map_identity(controller_url)
    status = get_agv_status(ws)
    codes, unknown = error_info(status)
    if (status.get('movement') != 0 or status.get('issoftpause') is not False or
            status.get('emgstop') is not False or status.get('collisionwarning') is not False or
            codes or unknown or not control_state_is_idle(get_control_state(ws))):
        raise RuntimeError('底盘未停稳、路线控制器非空闲或存在急停/故障，拒绝扫描预览')
    scan = scan_carriage(ws)
    if reporter: reporter.finish_scan()
    pose = read_car_pose_from_ws(ws, context='第二箱预览起点2')
    if read_map_identity(controller_url) != before_map:
        raise RuntimeError('扫描前后地图或定位状态变化，拒绝使用扫描结果')
    task, route, nodes = plan_route(scan, pose)
    result = {'mode': 'preview_only', 'map_id': before_map,
              'start_pose': [pose[k] for k in ('x', 'y', 'yaw')],
              'target_point20': list(task.point_20), 'max_speed_m_s': .1,
              'nodes': [{'id': n.node_id, 'pose': list(n.pose.as_tuple()),
                         'route_type': n.route_type} for n in nodes],
              'note': '仅供查看，未写入速度或路线；未执行进库'}
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    return result, task, route


def main(argv=None):
    import websocket
    parser = argparse.ArgumentParser(description='只读扫描并预览第二箱2→16→17→18→20路线')
    parser.add_argument('controller_url', nargs='?', default='ws://192.168.31.7:6060')
    args = parser.parse_args(argv)
    with closing(websocket.create_connection(args.controller_url, timeout=5)) as ws:
        result, _, _ = prepare(ws, args.controller_url)
    return result


if __name__ == '__main__':
    main()
