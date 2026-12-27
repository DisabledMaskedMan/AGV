#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from livox_ros_driver2.msg import CustomMsg
import numpy as np

class WallDistanceNode(Node):
    def __init__(self):
        super().__init__('wall_distance_node')
        
        self.sub_left = self.create_subscription(
            CustomMsg,
            '/livox/lidar_192_168_1_110',  
            self.left_lidar_callback,
            10
        )
        self.sub_right = self.create_subscription(
            CustomMsg,
            '/livox/lidar_192_168_1_143', 
            self.right_lidar_callback,
            10
        )
        
        self.get_logger().info("Wall Distance Measurement Node has been started.")

    def process_lidar_data(self, msg, side_name, y_offset_mm):
        if msg.point_num == 0:
            return

        points = np.array([[p.x, p.y, p.z] for p in msg.points], dtype=np.float32)
        
        distances_from_lidar = np.linalg.norm(points[:, :2], axis=1)
        valid_mask = (distances_from_lidar > 0.5) & (distances_from_lidar < 4.0)
        
        candidate_points = points[valid_mask]
        
        if len(candidate_points) < 50:
            self.get_logger().warn(f"[{side_name}] 有效候选点太少，无法拟合墙面")
            return

        best_inliers_count = 0
        best_dist = -1.0
        
        for _ in range(3000):
            sample_idx = np.random.choice(len(candidate_points), 3, replace=False)
            p1, p2, p3 = candidate_points[sample_idx]
            
            v1 = p2 - p1
            v2 = p3 - p1
            normal = np.cross(v1, v2)
            norm_len = np.linalg.norm(normal)
            if norm_len < 1e-5:
                continue
            normal = normal / norm_len
            
            d = -np.dot(normal, p1)
            
            all_dists = np.abs(np.dot(candidate_points, normal) + d)
            
            inliner_mask = all_dists < 0.03
            inliner_count = np.sum(inliner_mask)
            
            if inliner_count > best_inliers_count:
                best_inliers_count = inliner_count
                
                radar_to_wall = abs(d)
                
                best_dist = radar_to_wall + abs(y_offset_mm / 1000.0)

        if best_dist > 0:
            self.get_logger().info(f"[{side_name}] 距离墙壁垂直距离: {best_dist:.3f} 米 (内点数: {best_inliers_count})")

    def left_lidar_callback(self, msg):
        self.process_lidar_data(msg, "Left Lidar (110)", y_offset_mm=0)

    def right_lidar_callback(self, msg):
        self.process_lidar_data(msg, "Right Lidar (143)", y_offset_mm=0)

def main(args=None):
    rclpy.init(args=args)
    node = WallDistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()