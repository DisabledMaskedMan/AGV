"""ROS runtime 的显式句柄和相机消息队列。"""

from .. import runtime as _legacy


class RosRuntime:
    def __init__(self, node=None, publisher=None):
        self.node = node
        self.publisher = publisher

    def publish(self, value):
        if self.publisher is None:
            return
        from std_msgs.msg import String
        message = String()
        message.data = str(value)
        self.publisher.publish(message)

    def spin_once(self, timeout_sec=None):
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=timeout_sec)

    def clear_messages(self):
        return _legacy.clear_camera_pose_messages()

    def store_message(self, value):
        return _legacy.store_camera_pose_message(value)

    def pop_message(self):
        return _legacy.pop_camera_pose_message()

    def clear_navigation_status_messages(self):
        return _legacy.clear_navigation_status_messages()

    def store_navigation_status_message(self, value):
        return _legacy.store_navigation_status_message(value)

    def pop_navigation_status_message(self):
        return _legacy.pop_navigation_status_message()


__all__ = ["RosRuntime"]
