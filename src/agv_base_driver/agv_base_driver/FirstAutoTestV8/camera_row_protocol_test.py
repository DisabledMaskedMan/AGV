#!/usr/bin/env python3
"""独立验证c9整排相机取货坐标协议。

不控制AGV运动或货叉。
"""

import sys
import time

try:
    from .core.camera_protocol import parse_row_message
except ImportError:  # 允许从包目录直接运行此命令行测试
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from agv_base_driver.FirstAutoTestV8.core.camera_protocol import parse_row_message

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
except ModuleNotFoundError:
    # 保持协议解析函数可在未安装ROS2的机器上独立自测。
    rclpy = None
    Node = object
    String = None


NAVIGATION_STATUS_TOPIC = "/agv/navigation_status"
CAMERA_POSE_TOPIC = "/agv/rack_pickup_pose"
TRIGGER_MESSAGE = "ok"
EXPECTED_PROTOCOL = "RACK_PICKUP_ROW_POSES_V2"
EXPECTED_COORDINATE_TYPE = "float_meter_rad"
EXPECTED_ROW_INDEX = 1
EXPECTED_ROW_RACK_COUNTS = [2, 2, 2]
EXPECTED_RACKS = (("r11", "rack_1"), ("r12", "rack_2"))
PREPOINT_ID = 55
PICKUP_POINT_ID = 1
EXPECTED_PREPOINT_DISTANCE_M = 1.50
PREPOINT_DISTANCE_TOLERANCE_M = 0.001
THETA_TOLERANCE_RAD = 1e-6
SUBSCRIBER_WAIT_SECONDS = 30.0
POSE_WAIT_SECONDS = 210.0


def parse_and_validate_row_message(raw_message):
    """严格解析c9第1排消息，保留旧测试工具的 dict/list 返回格式。"""
    parsed = parse_row_message(
        raw_message, EXPECTED_ROW_INDEX,
        expected_distance=EXPECTED_PREPOINT_DISTANCE_M,
    )
    return [
        {
            "rack_name": f"r1{index}",
            "global_rack_name": f"rack_{index}",
            "agv_b_y_m": pose.agv_b_y_m,
            "prepoint_55": pose.prepoint_5,
            "pickup_point_1": pose.pickup_point_1,
            "distance_m": ((pose.prepoint_5[0] - pose.pickup_point_1[0]) ** 2
                           + (pose.prepoint_5[1] - pose.pickup_point_1[1]) ** 2) ** 0.5,
            "theta_difference_rad": abs(pose.prepoint_5[2] - pose.pickup_point_1[2]),
        }
        for index, pose in sorted(parsed.items())
    ]


class CameraRowProtocolTest(Node):
    """仅发送一次触发，并验证一条c9整排坐标消息。

    这是一个ROS2节点。
    """

    def __init__(self):
        super().__init__("camera_row_protocol_test")
        self.publisher = self.create_publisher(
            String, NAVIGATION_STATUS_TOPIC, 10
        )
        self.subscription = self.create_subscription(
            String, CAMERA_POSE_TOPIC, self._pose_callback, 10
        )
        self.received = False
        self.success = False
        self.error = None

    def _pose_callback(self, message):
        if self.received:
            return
        self.received = True
        raw_message = str(message.data)
        print("\n收到c9完整原始JSON：")
        print(raw_message)
        try:
            racks = parse_and_validate_row_message(raw_message)
        except ValueError as exc:
            self.error = str(exc)
            print(f"\n协议解析失败：{self.error}", file=sys.stderr)
            return

        print("\n协议解析成功：")
        for rack in racks:
            prepoint = rack["prepoint_55"]
            pickup = rack["pickup_point_1"]
            print(
                f"  {rack['rack_name']} / {rack['global_rack_name']} "
                f"(AGV-B y={rack['agv_b_y_m']:.6f})\n"
                f"    点55: x={prepoint[0]:.6f}, y={prepoint[1]:.6f}, "
                f"theta={prepoint[2]:.9f}\n"
                f"    点 1: x={pickup[0]:.6f}, y={pickup[1]:.6f}, "
                f"theta={pickup[2]:.9f}\n"
                f"    55->1距离={rack['distance_m']:.6f}m, "
                f"航向差={rack['theta_difference_rad']:.9f}rad"
            )
        self.success = True

    def wait_for_c9_and_trigger(self):
        deadline = time.monotonic() + SUBSCRIBER_WAIT_SECONDS
        print(
            f"等待c9订阅 {NAVIGATION_STATUS_TOPIC}，"
            f"最长{SUBSCRIBER_WAIT_SECONDS:.0f}秒..."
        )
        while self.publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"等待c9订阅{NAVIGATION_STATUS_TOPIC}超时；"
                    "请先启动c9并确认其等待第1排ok"
                )
            rclpy.spin_once(self, timeout_sec=0.2)

        message = String()
        message.data = TRIGGER_MESSAGE
        self.publisher.publish(message)
        print(
            f"已检测到c9订阅者，已发布一次{TRIGGER_MESSAGE!r}；"
            f"等待相机回传，最长{POSE_WAIT_SECONDS:.0f}秒..."
        )

    def wait_for_pose_result(self):
        deadline = time.monotonic() + POSE_WAIT_SECONDS
        while not self.received:
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"等待c9回传超时（{POSE_WAIT_SECONDS:.0f}秒）："
                    f"未收到{CAMERA_POSE_TOPIC}消息"
                )
            rclpy.spin_once(self, timeout_sec=0.5)
        if not self.success:
            raise ValueError(self.error or "相机协议解析失败")


def main():
    """Run one non-motion ROS2 camera-row protocol verification."""
    if rclpy is None:
        print(
            "相机整排协议测试失败：当前Python环境未安装"
            "rclpy；"
            "请在ROS2环境中运行。",
            file=sys.stderr,
        )
        return 2
    rclpy.init()
    node = CameraRowProtocolTest()
    try:
        node.wait_for_c9_and_trigger()
        node.wait_for_pose_result()
    except (TimeoutError, ValueError) as exc:
        print(f"\n相机整排协议测试失败：{exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n相机整排协议测试已取消", file=sys.stderr)
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
