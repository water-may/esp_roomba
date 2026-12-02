import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8MultiArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from roomba_interfaces.srv import SendOI
import socket
import struct
import math


class RoombaUdpBridge(Node):
    """
    Pure transport. Talks to the ESP32 over UDP.
    Publishes:
      /scan                (LaserScan)   from LiDAR frames
      /roomba/raw_reply    (UInt8MultiArray)  raw bytes from the Roomba UART
    Provides:
      /roomba/send_oi      (SendOI)      raw bytes out to the Roomba UART
    """

    LIDAR_FRAME_BYTES = 1088

    def __init__(self):
        super().__init__('udp_bridge')

        self.declare_parameter('esp_ip', '192.168.178.71')
        
        self.esp_ip = self.get_parameter('esp_ip').value

        # Ports
        self.lidar_port     = 8888
        self.cmd_port       = 8889
        self.hb_out_port    = 8890   # server -> ESP heartbeat
        self.telemetry_port = 8891   # ESP -> server, raw Roomba bytes
        self.hb_in_port     = 8892   # ESP -> server heartbeat

        # Publishers
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.raw_pub  = self.create_publisher(UInt8MultiArray, '/roomba/raw_reply', 50)

        # TF: static only. odom -> base_footprint is published by the driver.
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_static_base_link()

        # Service: raw OI bytes out
        self.create_service(SendOI, '/roomba/send_oi', self.handle_send_oi)

        # Sockets
        self.lidar_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lidar_sock.bind(('0.0.0.0', self.lidar_port))
        self.lidar_sock.setblocking(False)

        self.telemetry_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.telemetry_sock.bind(('0.0.0.0', self.telemetry_port))
        self.telemetry_sock.setblocking(False)

        self.hb_in_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.hb_in_sock.bind(('0.0.0.0', self.hb_in_port))
        self.hb_in_sock.setblocking(False)

        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Timers
        self.create_timer(0.01, self.poll_sockets)
        self.create_timer(0.2,  self.send_heartbeat)
        self.send_heartbeat()

        self.get_logger().info(f"udp_bridge up (esp={self.esp_ip})")

    # --------------------------------------------------------------
    def publish_static_base_link(self):
        t = TransformStamped()
        t.header.stamp    = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.child_frame_id  = 'base_link'
        t.transform.rotation.w = 1.0
        self.static_tf.sendTransform(t)

    # --------------------------------------------------------------
    # def send_heartbeat(self):
    #     try:
    #         self.cmd_sock.sendto(b'\xff', (self.esp_ip, self.hb_out_port))
    #     except Exception:
    #         pass

    def handle_send_oi(self, request, response):
        try:
            self.cmd_sock.sendto(bytes(request.data), (self.esp_ip, self.cmd_port))
            response.success = True
            response.message = f"sent {len(request.data)} bytes"
        except Exception as e:
            response.success = False
            response.message = str(e)
        return response

    # --------------------------------------------------------------
    def poll_sockets(self):
        self._drain_lidar()
        self._drain_telemetry()
        self._drain_hb()


    def send_heartbeat(self):
        try:
            self.cmd_sock.sendto(b'\xff', (self.esp_ip, self.hb_out_port))
        except Exception as e:
            self.get_logger().warn(f"Heartbeat send failed to {self.esp_ip}: {e}", throttle_duration_sec=2.0)

    def _drain_lidar(self):
        latest = None
        while True:
            try:
                d, addr = self.lidar_sock.recvfrom(2048)
                if addr[0] != self.esp_ip:
                    self.get_logger().info(f"Auto-updated ESP32 IP: {self.esp_ip} -> {addr[0]}")
                    self.esp_ip = addr[0]
            except BlockingIOError:
                break
            
            if len(d) == self.LIDAR_FRAME_BYTES:
                latest = d
        if latest is not None:
            self._publish_lidar(latest)

    def _drain_hb(self):
        while True:
            try:
                _, addr = self.hb_in_sock.recvfrom(16)
                if addr[0] != self.esp_ip:
                    self.get_logger().info(f"Auto-updated ESP32 IP from HB: {self.esp_ip} -> {addr[0]}")
                    self.esp_ip = addr[0]
            except BlockingIOError:
                break

    def _drain_telemetry(self):
        while True:
            try:
                d, _ = self.telemetry_sock.recvfrom(2048)
            except BlockingIOError:
                break
            if d:
                msg = UInt8MultiArray()
                msg.data = list(d)
                self.raw_pub.publish(msg)

    # def _drain_hb(self):
    #     while True:
    #         try:
    #             self.hb_in_sock.recvfrom(16)
    #         except BlockingIOError:
    #             break

    # --------------------------------------------------------------
    def _publish_lidar(self, data):
        fields = struct.unpack('<360H360BQ', data)
        ranges_mm = fields[0:360]
        quality   = fields[360:720]
        
        ranges_mm = ranges_mm[180:] + ranges_mm[:180]   
        quality   = quality[180:]   + quality[:180]

        msg = LaserScan()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.angle_min       = 0.0
        msg.angle_max       = 2.0 * math.pi
        msg.angle_increment = (2.0 * math.pi) / 360.0
        msg.range_min       = 0.15
        msg.range_max       = 8.0
        msg.ranges      = [r / 1000.0 if r > 0 else 0.0 for r in ranges_mm]
        msg.intensities = [float(q) for q in quality]
        self.scan_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RoombaUdpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_sock.sendto(
                struct.pack('>Bhh', 145, 0, 0), (node.esp_ip, node.cmd_port)
            )
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()