"""纯路线构建器。

本模块只生成 ``RoutePlan`` 和 TABLE write-list，不连接设备、不等待路线。
``workflow.py`` 中的旧 tuple 接口由兼容层继续提供。
"""

import math

from ..config import FORK_HEIGHT, POINT_END, POINT_MIDDLE, POINT_START
from ..core.models import RouteNode, RoutePlan, Pose
from ..core.route_encoding import encode_route_node


def _as_node(value, fork_height=FORK_HEIGHT):
    if isinstance(value, RouteNode):
        return value
    node_id, pose, route_type = value
    return RouteNode(node_id, Pose.from_value(pose).as_tuple(), route_type,
                     fork_height=float(fork_height))


def make_plan(nodes, *, name="", phase="", fork_height=FORK_HEIGHT,
              wait_policy="route", motion_profile=None):
    return RoutePlan(
        name=name, phase=phase,
        nodes=tuple(_as_node(node, fork_height) for node in nodes),
        wait_policy=wait_policy, motion_profile=motion_profile,
        fork_height=float(fork_height),
    ).validate()


def node_writes(node, index, *, fork_height=None):
    """把单个 ``RouteNode`` 编码为七条 TABLE 写入。"""
    node = _as_node(node, FORK_HEIGHT if fork_height is None else fork_height)
    point_type = node.point_type
    if point_type is None:
        point_type = POINT_START if index == 0 else POINT_MIDDLE
    height = node.fork_height if fork_height is None else float(fork_height)
    x, y, yaw = node.pose.as_tuple()
    return encode_route_node(node.node_id, (x, y, yaw), node.route_type,
                             point_type, index, height, action_none=6)


def build_route(nodes, *, fork_height=FORK_HEIGHT, name="", phase="",
                wait_policy="route", motion_profile=None, verbose=False):
    plan = make_plan(nodes, name=name, phase=phase, fork_height=fork_height,
                     wait_policy=wait_policy, motion_profile=motion_profile)
    if verbose:
        print("路线节点:")
        for index, node in enumerate(plan.nodes):
            point_type = node.point_type
            if point_type is None:
                point_type = POINT_END if index == len(plan.nodes) - 1 else (
                    POINT_START if index == 0 else POINT_MIDDLE
                )
            print(
                f"node={node.node_id}, (x={node.pose.x:.4f}, "
                f"y={node.pose.y:.4f}, yaw_rad={node.pose.yaw:.6f}), "
                f"route_type={node.route_type}, point_type={point_type}"
            )
    writes = []
    for index, node in enumerate(plan.nodes):
        point_type = node.point_type
        if point_type is None:
            point_type = POINT_END if index == len(plan.nodes) - 1 else (
                POINT_START if index == 0 else POINT_MIDDLE
            )
        typed = RouteNode(node.node_id, node.pose, node.route_type,
                          point_type,
                          node.fork_height)
        writes.extend(node_writes(typed, index))
    return writes


def add_node_speed(route, speed):
    """为已编码路线的每个节点插入2F0，不修改输入或默认节点编码。"""
    if isinstance(speed, bool) or not math.isfinite(speed) or speed <= 0:
        raise ValueError("节点速度必须为有限正数")
    writes = []
    commits = 0
    for row in route:
        address = int(row["address"], 16)
        if address == 0x2F0:
            raise ValueError("原路线已包含2F0，不能重复插入")
        if address == 0x251:
            writes.append({"address": "2f0", "len": 4, "type": "float", "data": [float(speed)]})
            commits += 1
        writes.append(row)
    if not commits or int(route[-1]["address"], 16) != 0x251:
        raise ValueError("路线缺少完整的251节点提交")
    return writes


def decode_route_writes(route_writes):
    """按251提交边界解析，兼容有/无2F0及其他可选节点属性。"""
    rows = []
    block = {}
    for row in route_writes or []:
        try:
            address = int(row["address"], 16)
        except (KeyError, TypeError, ValueError):
            continue
        block[address] = row.get("data", [])
        if address != 0x251:
            continue
        try:
            rows.append(RouteNode(
                int(block[0x24C][0]), tuple(float(v) for v in block[0x260][:3]),
                int(block[0x253][0]), int(block[0x256][0]), float(block[0x260][3]),
            ))
        except (KeyError, IndexError, TypeError, ValueError):
            pass
        block = {}
    return tuple(rows)


__all__ = ["make_plan", "build_route", "node_writes", "decode_route_writes", "add_node_speed"]
