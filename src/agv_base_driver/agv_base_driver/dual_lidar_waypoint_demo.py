#!/usr/bin/env python3
"""双雷达、双目标点 demo；默认模拟，只有 --real 才会连接真实底盘。

板卡运行（先修改下方两个点，并在网页启动选用的检测）：
    source /opt/ros/jazzy/setup.bash
    source ~/ws_livox/install/setup.bash
    /usr/bin/python3 -u dual_lidar_waypoint_demo.py

实车：完成定位、隔离现场、设置低速并确认两路雷达后，显式加 --real。
实车模式要求网站的全局避障监控已开启并正常；本程序不直接解除软急停。

不依赖 ROS 的逻辑自测：python3 dual_lidar_waypoint_demo.py --self-test
坐标格式为 (地图 x 米, 地图 y 米, 车头朝向弧度)。
"""
from dataclasses import dataclass
import argparse
import math
import sys
import threading
import time
import json
import urllib.request

# 本次目标为图一坐标；不需要第二个目标时 POINT_2 保持 None。
POINT_1 = (-7.1804962, 1.4000113, -0.030639436)
POINT_2 = None
START_REFERENCE = (-2.1804962, 1.4000113)  # 实时起点截图的地图 X、Y
START_TOLERANCE_M = 0.30
EXPECTED_MAP = "1027_1"
USE_2D_LIDAR = True
USE_3D_LIDAR = True

SENSOR_TIMEOUT_S = 1.0       # ROS 消息超过此时长未更新则判为不可用
CLEAR_STABLE_S = 1.0         # 所有启用的雷达连续畅通多久后，模拟车才继续
SIMULATED_LEG_S = 8.0        # 每个目标的模拟行驶时间，不代表真实距离或速度
TABLE_URL = "ws://192.168.31.7:6060"
MAX_TEST_SPEED_M_S = 0.10     # 实车模式启动前设置 0x220 并回读；单位 m/s
ARRIVAL_TOLERANCE_M = 0.20
ARRIVAL_YAW_TOLERANCE_RAD = 0.35
LEG_TIMEOUT_S = 1800.0       # 低速、长距离路线留出时间；不含避障停车时间


@dataclass
class Reading:
    received: float
    valid: bool
    blocked: bool
    reason: str


class SensorGate:
    def __init__(self, use_2d, use_3d, timeout=SENSOR_TIMEOUT_S, stable=CLEAR_STABLE_S):
        self.enabled = tuple(name for name, enabled in (("2D", use_2d), ("3D", use_3d)) if enabled)
        if not self.enabled:
            raise ValueError("至少启用一个雷达；两路都关闭时禁止启动")
        self.timeout, self.stable = timeout, stable
        self.readings = {}
        self.clear_since = None
        self.lock = threading.RLock()

    def update(self, name, reading):
        with self.lock:
            if name in self.enabled:
                self.readings[name] = reading
                if not reading.valid or reading.blocked:
                    self.clear_since = None

    def evaluate(self, now):
        with self.lock:
            return self._evaluate(now)

    def _evaluate(self, now):
        problems = []
        for name in self.enabled:
            reading = self.readings.get(name)
            if reading is None:
                problems.append(f"{name} 等待检测数据")
            elif now - reading.received > self.timeout or now < reading.received:
                problems.append(f"{name} 检测消息超时")
            elif not reading.valid:
                problems.append(f"{name} 数据不可用：{reading.reason}")
            elif reading.blocked:
                problems.append(f"{name} 检测到障碍或请求停车")
        if problems:
            self.clear_since = None
            return False, "；".join(problems)
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since < self.stable:
            return False, "等待所选雷达持续畅通"
        return True, "所有选用雷达正常且畅通"


class SimulatedChassis:
    """只推进虚拟计时；不导入底盘客户端、不发送任何运动或急停指令。"""
    def __init__(self, leg_seconds=SIMULATED_LEG_S):
        self.leg_seconds = leg_seconds
        self.target = None
        self.elapsed = 0.0
        self.paused = True
        self.connected = True
        self.error = None
        self.starts = []

    def start(self, target):
        if not self.connected or self.error or self.target is not None:
            raise RuntimeError("模拟底盘不可用或已有路线")
        self.target, self.elapsed, self.paused = target, 0.0, False
        self.starts.append(target)

    def pause(self):
        self.paused = True

    def resume(self):
        if not self.connected or self.error:
            raise RuntimeError("模拟底盘异常，不能恢复")
        self.paused = False

    def poll(self, dt):
        if not self.connected:
            raise ConnectionError("模拟底盘通信中断")
        if self.error:
            raise RuntimeError("模拟路线异常：" + self.error)
        if self.target is not None and not self.paused:
            self.elapsed += max(0.0, dt)
            if self.elapsed >= self.leg_seconds:
                self.target = None
                return True
        return False


class Demo:
    def __init__(self, points, gate, chassis):
        self.points, self.gate, self.chassis = points, gate, chassis
        self.index = 0
        self.state = "等待雷达"
        self.message = "等待检测数据"
        self.last_time = None

    def step(self, now):
        if self.state in ("完成", "异常"):
            return
        dt = 0 if self.last_time is None else max(0, now - self.last_time)
        self.last_time = now
        clear, reason = self.gate.evaluate(now)
        try:
            if not clear:
                self.chassis.pause()
                self.state, self.message = "模拟停车", reason
                # 即使已停车也检查底盘故障，绝不因停车误判到点。
                self.chassis.poll(0)
                return
            if self.chassis.target is None:
                if self.index >= len(self.points):
                    self.state, self.message = "完成", "所有模拟目标均已到达"
                    return
                self.chassis.start(self.points[self.index])
                self.state, self.message = "模拟行驶", f"前往点 {self.index + 1}：{self.points[self.index]}"
                return
            if self.chassis.paused:
                self.chassis.resume()
                self.state, self.message = "模拟行驶", f"障碍已清除，继续点 {self.index + 1}"
                # 清除前的时间不能计入行驶时间。
                dt = 0
            if self.chassis.poll(dt):
                self.index += 1
                self.state, self.message = "到点", f"已模拟到达点 {self.index}"
        except (RuntimeError, ConnectionError) as exc:
            self.chassis.pause()
            self.state, self.message = "异常", str(exc)


def validate_points(points):
    for index, point in enumerate(points, 1):
        if (not isinstance(point, (tuple, list)) or len(point) != 3 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in point)):
            raise ValueError(f"请在文件顶部将 POINT_{index} 设置为 (x, y, yaw) 三个有限数值")


def configured_points():
    points = (POINT_1,) if POINT_2 is None else (POINT_1, POINT_2)
    validate_points(points)
    return points



class GlobalGuardClient:
    def __init__(self, url="http://127.0.0.1:8777"):
        self.url = url
    def request(self, path, value=None):
        data = None if value is None else json.dumps(value).encode("utf-8")
        request = urllib.request.Request(self.url + path, data=data, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(request, timeout=.8) as response:
                return json.load(response)
        except Exception as exc:
            raise RuntimeError("全局避障监控连接失败，避障停车未生效：" + str(exc)) from exc
    def state(self): return self.request("/state")
    def abort(self): return self.request("/control", {"action": "abort"})

class RealRouteRunner:
    """实车命令在单线程串行执行；雷达由独立 ROS 线程更新。"""
    def __init__(self, client, gate, points, guard=None):
        self.client, self.gate, self.points = client, gate, points
        self.guard = guard or GlobalGuardClient()
        self.route_may_run = False

    def sensor_clear(self):
        state = self.guard.state()
        chassis_timeout = state.get("chassis_timeout_s", SENSOR_TIMEOUT_S)
        # A bounded read retry of an already confirmed guard stop is a wait,
        # not a business abort that would permanently latch the guard.
        if (state.get("armed") and state.get("state") == "fault" and
                state.get("status_retrying") is True and not state.get("manual_hold") and
                state.get("chassis_age") is not None and
                0 <= state["chassis_age"] <= chassis_timeout):
            return False, state.get("reason", "等待底盘状态读取恢复")
        if not state.get("armed") or state.get("state") in ("off", "fault", "manual"):
            raise RuntimeError("全局避障监控未就绪：" + str(state.get("reason", "未知")))
        if state.get("chassis_age") is None or state["chassis_age"] > chassis_timeout:
            raise RuntimeError("全局避障的底盘状态已过期")
        return state.get("state") == "clear", state.get("reason", "waiting")

    def status(self):
        from FirstAutoTestV8.speed_test import error_info, flag
        s = self.client.read_state()
        if any(k not in s for k in ("emgstop", "issoftpause", "errorcode", "movement", "agvSpeed", "statuCode", "pos", "collisionwarning")):
            raise RuntimeError("底盘缺少必要的急停、定位或速度状态，禁止继续")
        if (any(type(s[k]) is not bool for k in ("emgstop", "issoftpause", "collisionwarning")) or
                type(s["movement"]) is not int or s["movement"] not in (0, 1)):
            raise RuntimeError("底盘状态字段类型不明确，禁止继续")
        codes, unknown = error_info(s)
        if unknown or codes or flag(s.get("collisionwarning")):
            raise RuntimeError(f"底盘存在故障或防撞状态：{codes} {unknown}")
        # 不能可靠区分实体急停时一律不自动释放，即使这会要求人工处理。
        if flag(s["emgstop"]):
            raise RuntimeError("实体急停或急停来源不明，禁止自动释放")
        if (type(s["statuCode"]) is not int or s["statuCode"] not in (2, 6) or
                not isinstance(s["pos"], dict) or s["pos"].get("mapname") != EXPECTED_MAP):
            raise RuntimeError("底盘定位状态或地图不匹配")
        if flag(s["issoftpause"]):
            raise RuntimeError("软急停来源不明，禁止继续")
        speeds = s["agvSpeed"]
        if not isinstance(speeds, dict) or any(k not in speeds for k in ("x", "t")):
            raise RuntimeError("底盘速度状态缺失")
        for key in ("x", "t"):
            if isinstance(speeds[key], bool) or not math.isfinite(float(speeds[key])):
                raise RuntimeError("底盘速度状态无效")
        return s

    def stop_on_exit(self):
        if self.route_may_run:
            try:
                self.guard.abort()
                print("[实车] 已请求全局监控保持停车，请确认车辆已停", flush=True)
            except Exception as exc:
                print(f"[实车] 无法请求停车：{exc}；请立即使用实体急停", flush=True)

    def run(self):
        from FirstAutoTestV8.control.route_builder import build_route
        from FirstAutoTestV8.speed_test import pose_error
        try:
            for index, target in enumerate(self.points):
                while True:
                    clear, reason = self.sensor_clear()
                    if clear:
                        break
                    print("[等待雷达] " + reason, flush=True)
                    time.sleep(.25)
                self.status()
                if self.client.read_u8("211") != 0 or self.client.read_u8("212") != 0:
                    raise RuntimeError("底盘路线未空闲或路线脱离")
                if abs(self.client.read_float("20")) > .02:
                    raise RuntimeError("底盘尚未停稳")
                control = self.client.read_state(control=True)
                if control.get("currentpathsize") != 0:
                    raise RuntimeError("底盘已有路线或路线状态不明确，未修改参数或下发路线")
                pose = self.client.read_pose()
                if index == 0 and math.hypot(pose[0] - START_REFERENCE[0], pose[1] - START_REFERENCE[1]) > START_TOLERANCE_M:
                    raise RuntimeError("车辆当前位置不在配置起点附近，未修改参数或下发路线")
                height = self.client.read_float("28")
                if height < 0:
                    raise RuntimeError("当前货叉高度无效")
                if not self.sensor_clear()[0]:
                    raise RuntimeError("设置速度前雷达不再畅通")
                self.status()
                self.client.write_float("220", MAX_TEST_SPEED_M_S)
                maximum = self.client.read_float("220")
                if not math.isclose(maximum, MAX_TEST_SPEED_M_S, rel_tol=0, abs_tol=1e-5):
                    raise RuntimeError(f"最大速度回读 {maximum} 与 {MAX_TEST_SPEED_M_S} 不一致，未发路线")
                print(f"[实车] 已设置并回读 0x220={maximum:.3f} m/s；退出后保持该设置", flush=True)
                route = build_route([(9000, pose, 0), (9001 + index, target, 0)], fork_height=height)
                if not self.sensor_clear()[0]:
                    raise RuntimeError("下发路线前雷达不再畅通")
                self.client.write(route)
                if not self.sensor_clear()[0]:
                    raise RuntimeError("路线写入后雷达不再畅通，未启动路线")
                self.status()
                if not self.sensor_clear()[0]:
                    raise RuntimeError("启动前雷达不再畅通")
                self.route_may_run = True
                self.client.write([{"address": "250", "len": 1, "type": "int8", "data": [1]}])
                print(f"[实车] 已下发第 {index + 1} 个目标，等待路线启动", flush=True)
                running_seen = False
                start_deadline = time.monotonic() + 8.0
                last = time.monotonic()
                active_elapsed = 0.0
                while True:
                    now = time.monotonic()
                    clear, reason = self.sensor_clear()
                    if not clear:
                        print("[实车] 停车请求：" + reason, flush=True)
                        while not self.sensor_clear()[0]:
                            time.sleep(.1)
                        running_seen = False
                        start_deadline = time.monotonic() + 8.0
                        last = time.monotonic()
                        continue
                    active_elapsed += max(0, now - last)
                    last = now
                    if active_elapsed > LEG_TIMEOUT_S:
                        raise TimeoutError("路线行驶超时")
                    self.status()
                    if self.client.read_u8("212") != 0:
                        raise RuntimeError("路线脱离")
                    motion = self.client.read_u8("211")
                    if motion:
                        running_seen = True
                    elif running_seen:
                        # 停车时若雷达状态改变，不允许认作到点。
                        if not self.sensor_clear()[0]:
                            continue
                        current = self.client.read_pose()
                        distance, yaw = pose_error(current, target)
                        if (distance > ARRIVAL_TOLERANCE_M or yaw > ARRIVAL_YAW_TOLERANCE_RAD or
                                abs(self.client.read_float("20")) > .02):
                            raise RuntimeError(f"路线停止但未确认到点：距离={distance:.3f}m，角度={yaw:.3f}rad")
                        self.status()
                        if not self.sensor_clear()[0] or self.client.read_u8("211") != 0:
                            continue
                        self.route_may_run = False
                        print(f"[实车] 已确认到达第 {index + 1} 个点", flush=True)
                        break
                    elif time.monotonic() > start_deadline:
                        raise TimeoutError("未观察到路线启动或恢复，未判定到点")
                    time.sleep(.05)
            return 0
        finally:
            self.stop_on_exit()


def run_ros(real=False):
    points = configured_points()
    gate = SensorGate(USE_2D_LIDAR, USE_3D_LIDAR)
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import Bool
        if USE_2D_LIDAR:
            from mid360_suspended_object_detection.msg import LargestObstacle
        if USE_3D_LIDAR:
            from mid360_obstacle_avoidance.msg import ObstacleStatus
    except ImportError as exc:
        raise RuntimeError(
            f"ROS 或雷达消息包导入失败：{type(exc).__name__}: {exc}\n"
            f"当前解释器：{sys.executable}（Python {sys.version.split()[0]}）\n"
            "请先 source /opt/ros/jazzy/setup.bash 和 ~/ws_livox/install/setup.bash，\n"
            "再使用 /usr/bin/python3 -u dual_lidar_waypoint_demo.py 运行；实车时加 --real。\n"
            "Conda 的 python3 可能与 ROS 的本机扩展不兼容。"
        ) from exc

    class Monitor(Node):
        def __init__(self):
            super().__init__("dual_lidar_waypoint_demo")
            self.enabled_3d = None
            self.enabled_at = None
            self.status_3d = None
            self.status_at = None
            reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.VOLATILE)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            if USE_2D_LIDAR:
                self.create_subscription(LargestObstacle, "/mid360_suspended_object_detection/largest_obstacle", self.scan, reliable)
            if USE_3D_LIDAR:
                self.create_subscription(ObstacleStatus, "/mid360_obstacle_avoidance/status", self.cloud, latched)
                self.create_subscription(Bool, "/mid360_obstacle_avoidance/detection_enabled", self.cloud_enabled, latched)

        def scan(self, msg):
            valid = bool(msg.data_valid) and msg.status in ("clear", "detected")
            gate.update("2D", Reading(time.monotonic(), valid, bool(msg.detected), msg.status or "未知状态"))

        def cloud_enabled(self, msg):
            self.enabled_3d, self.enabled_at = bool(msg.data), time.monotonic()
            self.update_cloud()

        def cloud(self, msg):
            self.status_3d, self.status_at = msg, time.monotonic()
            self.update_cloud()

        def update_cloud(self):
            if self.status_3d is None or self.enabled_at is None:
                return
            now = time.monotonic()
            msg = self.status_3d
            # 话题是 transient-local，检查点云原始时间以排除历史缓存。
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            source_age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            fresh = stamp > 0 and -1.0 <= source_age <= SENSOR_TIMEOUT_S
            valid = (self.enabled_3d and msg.data_valid and fresh and
                     now - self.enabled_at <= SENSOR_TIMEOUT_S)
            reason = "未开启检测" if not self.enabled_3d else "点云无效或超时"
            gate.update("3D", Reading(min(self.status_at, self.enabled_at), bool(valid),
                                      bool(msg.stop_required or msg.obstacle_detected), reason))

    rclpy.init()
    node = Monitor()
    if real:
        from rclpy.executors import SingleThreadedExecutor
        from FirstAutoTestV8.speed_test import TableClient
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin, daemon=True)
        worker.start()
        client = TableClient(TABLE_URL, timeout=.5)
        print("实车模式：只在隔离场地、有人掌握实体急停时使用。", flush=True)
        try:
            client.open()
            return RealRouteRunner(client, gate, points).run()
        finally:
            client.close()
            executor.shutdown(timeout_sec=2)
            worker.join(timeout=2)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    demo = Demo(points, gate, SimulatedChassis())
    print("仅模拟：不会控制真实车辆。Ctrl+C 退出。", flush=True)
    print(f"雷达开关：2D={USE_2D_LIDAR}，3D={USE_3D_LIDAR}；目标：{points}", flush=True)
    previous = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            demo.step(time.monotonic())
            current = (demo.state, demo.message)
            if current != previous:
                print(f"[{demo.state}] {demo.message}", flush=True)
                previous = current
            if demo.state in ("完成", "异常"):
                return 0 if demo.state == "完成" else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        print("已退出模拟。", flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def self_test():
    import unittest

    class Scenarios(unittest.TestCase):
        def test_switches_and_stale(self):
            with self.assertRaises(ValueError): SensorGate(False, False)
            for switches in ((True, False), (False, True), (True, True)):
                gate = SensorGate(*switches, timeout=1, stable=0)
                self.assertFalse(gate.evaluate(0)[0])
                for name in gate.enabled: gate.update(name, Reading(1, True, False, ""))
                self.assertTrue(gate.evaluate(1)[0])
                self.assertFalse(gate.evaluate(3)[0])
                for name in gate.enabled:
                    gate.update(name, Reading(4, False, False, "paused"))
                    self.assertFalse(gate.evaluate(4)[0])
                    gate.update(name, Reading(4, True, False, ""))
                for name in gate.enabled:
                    gate.update(name, Reading(4, True, True, "obstacle"))
                    self.assertFalse(gate.evaluate(4)[0])
                    gate.update(name, Reading(4, True, False, ""))

        def test_stop_resume_arrival_and_no_duplicate(self):
            gate = SensorGate(True, True, timeout=100, stable=1)
            chassis = SimulatedChassis(leg_seconds=2)
            demo = Demo(((1, 0, 0), (2, 0, 0)), gate, chassis)
            for name in gate.enabled: gate.update(name, Reading(0, True, False, ""))
            demo.step(0); demo.step(1)
            self.assertEqual(len(chassis.starts), 1)
            demo.step(2)
            gate.update("2D", Reading(2, True, True, "")); demo.step(2.1)
            gate.update("3D", Reading(2.1, True, True, ""))
            gate.update("2D", Reading(2.1, True, False, "")); demo.step(3)
            self.assertEqual(demo.index, 0)
            gate.update("3D", Reading(3, True, False, "")); demo.step(4); demo.step(5)
            self.assertEqual(demo.index, 0)
            demo.step(6.1); self.assertEqual(demo.index, 1)
            demo.step(6.2); demo.step(8.3); demo.step(8.4)
            self.assertEqual(demo.state, "完成")
            self.assertEqual(chassis.starts, [(1, 0, 0), (2, 0, 0)])

        def test_faults_terminate_while_paused(self):
            for failure in ("disconnected", "route_error"):
                gate = SensorGate(True, False, stable=0)
                gate.update("2D", Reading(0, True, False, ""))
                chassis = SimulatedChassis()
                demo = Demo(((1, 0, 0), (2, 0, 0)), gate, chassis)
                demo.step(0)
                gate.update("2D", Reading(0, False, False, "timeout"))
                if failure == "disconnected": chassis.connected = False
                else: chassis.error = "路线异常"
                demo.step(.1)
                self.assertEqual(demo.state, "异常")
                self.assertEqual(demo.index, 0)
                self.assertTrue(chassis.paused)

        def test_either_radar_blocks_release(self):
            for blocked in (("2D",), ("3D",), ("2D", "3D")):
                gate = SensorGate(True, True, timeout=10, stable=0)
                now = time.monotonic()
                for name in gate.enabled:
                    gate.update(name, Reading(now, True, name in blocked, "obstacle"))
                clear, _ = gate.evaluate(now)
                self.assertFalse(clear, blocked)
                for name in blocked:
                    gate.update(name, Reading(now, True, False, ""))
                self.assertTrue(gate.evaluate(now)[0])

        def test_real_preflight_rejects_wrong_map_or_start_without_writes(self):
            from unittest.mock import patch
            gate = SensorGate(True, False, timeout=100, stable=0)
            gate.update("2D", Reading(time.monotonic(), True, False, ""))
            class Client:
                def __init__(self, map_name, pose):
                    self.map_name, self.pose, self.writes = map_name, pose, []
                def read_state(self, control=False):
                    if control: return {"currentpathsize": 0}
                    return {"emgstop": False, "issoftpause": False, "errorcode": [],
                            "movement": 0, "agvSpeed": {"x": 0, "t": 0},
                            "statuCode": 6, "pos": {"mapname": self.map_name}, "collisionwarning": False}
                def read_u8(self, address): return 0
                def read_float(self, address): return 0
                def read_pose(self): return self.pose
                def write_float(self, *args): self.writes.append(args)
                def write(self, rows): self.writes.append(rows)
            for map_name, pose in (("wrong", (0, 0, 0)), ("test", (1, 0, 0))):
                client = Client(map_name, pose)
                with patch.dict(globals(), START_REFERENCE=(0, 0), EXPECTED_MAP="test"):
                    with self.assertRaises(RuntimeError):
                        RealRouteRunner(client, gate, ((2, 0, 0),), guard=type("Guard", (), {"state": lambda self: {"armed": True, "state": "clear", "reason": "ok", "chassis_age": 0}})()).run()
                self.assertEqual(client.writes, [])

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Scenarios))
    return 0 if result.wasSuccessful() else 1


def main():
    parser = argparse.ArgumentParser(description="双雷达双点 demo；默认模拟，--real 连接实车")
    parser.add_argument("--self-test", action="store_true", help="不连接 ROS，运行内置模拟测试")
    parser.add_argument("--real", action="store_true", help="显式选择实车模式；默认模拟")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    try:
        return run_ros(real=args.real)
    except (ValueError, RuntimeError) as exc:
        print(f"无法启动：{exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
