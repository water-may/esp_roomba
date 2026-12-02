import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose
import math


class CleanTracker(Node):
    def __init__(self):
        super().__init__('clean_tracker')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.path_pub = self.create_publisher(Path, '/cleaned_path', 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'

        self.last_x = float('inf')
        self.last_y = float('inf')

        self.get_logger().info("Coverage Tracker Active.")

    def odom_callback(self, msg):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:
            return

        # transform odom pose into map frame
        pose_in_map = do_transform_pose(msg.pose.pose, tf)

        cx = pose_in_map.position.x
        cy = pose_in_map.position.y
        dist = math.hypot(cx - self.last_x, cy - self.last_y)
        if dist < 0.05:
            return

        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'map'
        ps.pose = pose_in_map
        self.path_msg.poses.append(ps)
        self.path_msg.header.stamp = ps.header.stamp
        self.path_pub.publish(self.path_msg)

        self.last_x = cx
        self.last_y = cy


def main():
    rclpy.init()
    node = CleanTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()