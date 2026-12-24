"""Differential-drive odometry from Roomba encoder counts.

Subscribes to /roomba/encoders (left, right counts from OI packets 43/44),
unwraps the 16-bit counter rollover, integrates a diff-drive pose and
publishes /odom plus the odom -> base_footprint TF on every encoder pair.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import math


class RoombaOdometryNode(Node):
    """Integrates encoder ticks into /odom and broadcasts odom -> base_footprint."""

    def __init__(self):
        super().__init__('roomba_odometry_node')

        # Physical Constants (Spec Page 5): wheelbase, wheel diameter, ticks per wheel revolution
        self.WHEELBASE_M      = 0.235
        self.WHEEL_DIAMETER_M = 0.072
        self.COUNTS_PER_REV   = 508.8
        self.METERS_PER_COUNT = (self.WHEEL_DIAMETER_M * math.pi) / self.COUNTS_PER_REV

        self.encoder_sub = self.create_subscription(
            Int32MultiArray, '/roomba/encoders', self._on_encoders, 10
        )
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_stamp = self.get_clock().now()
        self.last_enc_l = None
        self.last_enc_r = None

        self.get_logger().info("RoombaOdometryNode initialized.")

    def _on_encoders(self, msg: Int32MultiArray):
        """Update the pose from a new (left, right) encoder pair and publish /odom + TF."""
        if len(msg.data) < 2:
            return

        enc_l, enc_r = msg.data[0], msg.data[1]
        now = self.get_clock().now()
        dt = (now - self.last_stamp).nanoseconds / 1e9
        if dt <= 0.0:
            dt = 0.01
        self.last_stamp = now

        if self.last_enc_l is not None and self.last_enc_r is not None:
            # Handle 16-bit unsigned encoder rollover (0 to 65535)
            # (values > 32767 are interpreted as negative deltas)
            dl = (enc_l - self.last_enc_l) & 0xFFFF
            if dl > 32767: dl -= 65536
            dr = (enc_r - self.last_enc_r) & 0xFFFF
            if dr > 32767: dr -= 65536

            ds_l = dl * self.METERS_PER_COUNT
            ds_r = dr * self.METERS_PER_COUNT
            ds = (ds_r + ds_l) / 2.0
            dtheta = (ds_r - ds_l) / self.WHEELBASE_M

            mid = self.theta + dtheta / 2.0
            self.x += ds * math.cos(mid)
            self.y += ds * math.sin(mid)
            self.theta = math.atan2(math.sin(self.theta + dtheta), math.cos(self.theta + dtheta))

            qz = math.sin(self.theta / 2.0)
            qw = math.cos(self.theta / 2.0)
            stamp = now.to_msg()

            # Publish Odometry
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = ds / dt
            odom.twist.twist.angular.z = dtheta / dt
            self.odom_pub.publish(odom)

            # Broadcast TF
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

        self.last_enc_l = enc_l
        self.last_enc_r = enc_r


def main(args=None):
    """Spin the odometry node until interrupted."""
    rclpy.init(args=args)
    node = RoombaOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()