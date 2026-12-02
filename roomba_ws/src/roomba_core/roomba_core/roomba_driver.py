import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import UInt8MultiArray
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from roomba_interfaces.srv import (
    SendOI, Drive, DriveDirect, Motors, LEDs, Song, SetDayTime
)
from roomba_interfaces.msg import BumpState
import struct
import math


# ---- OI opcodes (per Create 2 / Roomba 600 Spec Page 32) ----
OP_RESET       = 7
OP_START       = 128
OP_BAUD        = 129
OP_CONTROL     = 130
OP_SAFE        = 131
OP_FULL        = 132
OP_POWER       = 133
OP_SPOT        = 134
OP_CLEAN       = 135
OP_MAX         = 136
OP_DRIVE       = 137
OP_MOTORS      = 138
OP_LEDS        = 139
OP_SONG        = 140
OP_PLAY        = 141
OP_SENSORS     = 142
OP_DOCK        = 143
OP_PWM_MOTORS  = 144
OP_DRIVE_DIR   = 145
OP_DRIVE_PWM   = 146
OP_STREAM      = 148
OP_QUERY       = 149
OP_SET_TIME    = 168
OP_STOP        = 173


class RoombaDriver(Node):
    # Query: [149, 4, 7(bumps:1B), 19(dist:2B), 20(angle:2B), 35(oi_mode:1B)] = 6 bytes
    QUERY_REPLY_BYTES = 6

    def __init__(self):
        super().__init__('roomba_driver')

        self.declare_parameter('dist_scale', -8.1)
        self.declare_parameter('angle_scale', 1.0)

        # ---- Bridge client ----
        self.send_oi = self.create_client(SendOI, '/roomba/send_oi')
        self.get_logger().info("waiting for /roomba/send_oi ...")
        self.send_oi.wait_for_service()
        self.get_logger().info("/roomba/send_oi is up")

        # ---- /cmd_vel ----
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        self.wheelbase_mm    = 233.0   # Spec Page 5: 235.00 mm
        self.max_wheel_mm_s  = 500     # Spec Page 13: -500 to 500 mm/s
        self.cmd_vel_timeout = 0.5
        self.target_v_r      = 0
        self.target_v_l      = 0
        self.last_cmd_stamp  = None
        self._is_moving      = False
        self._oi_ready       = False
        self.oi_mode         = 0       # 0=Off, 1=Passive, 2=Safe, 3=Full

        # ---- Raw bytes from bridge ----
        self.raw_sub = self.create_subscription(
            UInt8MultiArray, '/roomba/raw_reply', self._on_raw, 50
        )
        self.rx_buffer = bytearray()
        self.BUFFER_MAX = 512
        self.last_rx_time = self.get_clock().now()

        # ---- Odometry state ----
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_stamp = self.get_clock().now()

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf       = TransformBroadcaster(self)

        # ---- Bumper ----
        self.bump_pub = self.create_publisher(BumpState, '/roomba/bumper', 10)

        # ---- Services ----
        self.create_service(Trigger, '/roomba/start',      self._start)
        self.create_service(Trigger, '/roomba/reset',      self._reset)
        self.create_service(Trigger, '/roomba/stop_oi',    self._stop_oi)
        self.create_service(Trigger, '/roomba/safe',       self._safe)
        self.create_service(Trigger, '/roomba/full',       self._full)
        self.create_service(Trigger, '/roomba/power_down', self._power_down)
        self.create_service(Trigger, '/roomba/clean',      self._clean)
        self.create_service(Trigger, '/roomba/max',        self._max)
        self.create_service(Trigger, '/roomba/spot',       self._spot)
        self.create_service(Trigger, '/roomba/dock',       self._dock)
        self.create_service(Drive,       '/roomba/drive',        self._drive)
        self.create_service(DriveDirect, '/roomba/drive_direct', self._drive_direct)
        self.create_service(Motors,      '/roomba/motors',       self._motors)
        self.create_service(LEDs,        '/roomba/leds',         self._leds)
        self.create_service(Song,        '/roomba/song',         self._song)
        self.create_service(Trigger,     '/roomba/play_song',    self._play_song)
        self.create_service(SetDayTime,  '/roomba/set_datetime', self._set_datetime)
        self.create_service(SendOI,      '/roomba/send_raw',     self._send_raw)

        self._current_song = 0

        # ---- Auto-init OI: send START (128), then FULL (132) 300ms later ----
        self._init_step = 0
        self._init_timer = self.create_timer(0.3, self._auto_init_oi)

        # ---- Timers ----
        self.create_timer(0.1,  self._send_drive)   # 10 Hz /cmd_vel -> [145]
        self.create_timer(0.2,  self._send_query)   # 5 Hz query [149, 4, 7, 19, 20, 35]
        self.create_timer(0.05, self._publish_tf)   # 20 Hz continuous TF

        self.get_logger().info("RoombaDriver ready")

    # ================================================================
    # Auto-wake into FULL mode (132)
    # ================================================================
    def _auto_init_oi(self):
        if self._init_step == 0:
            self._call(bytes([OP_START]))
            self._init_step = 1
        elif self._init_step == 1:
            self._call(bytes([OP_FULL]))
            self._oi_ready = True
            self.get_logger().info("Sent OP_START (128) and OP_FULL (132) to Roomba")
            self._init_timer.cancel()

    # ================================================================
    # Bridge helper
    # ================================================================
    def _call(self, payload: bytes):
        req = SendOI.Request()
        req.data = list(payload)
        self.send_oi.call_async(req)
        return True

    def _trigger(self, payload: bytes, response: Trigger.Response):
        self._call(payload)
        response.success = True
        response.message = f"sent {list(payload)}"
        return response

    # ================================================================
    # /cmd_vel -> [145] (Drive Direct, Spec Page 13)
    # ================================================================
    def _on_cmd_vel(self, msg: Twist):
        v_mm_s = msg.linear.x * 1000.0
        w      = msg.angular.z
        vr = int(v_mm_s + w * self.wheelbase_mm / 2.0)
        vl = int(v_mm_s - w * self.wheelbase_mm / 2.0)
        self.target_v_r = max(min(vr, self.max_wheel_mm_s), -self.max_wheel_mm_s)
        self.target_v_l = max(min(vl, self.max_wheel_mm_s), -self.max_wheel_mm_s)
        self.last_cmd_stamp = self.get_clock().now()

    def _send_drive(self):
        if not self._oi_ready or self.last_cmd_stamp is None:
            return

        since = (self.get_clock().now() - self.last_cmd_stamp).nanoseconds / 1e9
        if since > self.cmd_vel_timeout:
            if not self._is_moving:
                return
            vr, vl = 0, 0
            self._is_moving = False
        else:
            vr, vl = self.target_v_r, self.target_v_l
            self._is_moving = (vr != 0 or vl != 0)

        # Spec Page 13: [145][Right Hi][Right Lo][Left Hi][Left Lo]
        pkt = struct.pack('>Bhh', OP_DRIVE_DIR, vr, vl)
        self._call(pkt)

    # ================================================================
    # Query List (149) + reply parsing (Spec Pages 20, 22, 26, 28)
    # ================================================================
    def _send_query(self):
        if not self._oi_ready:
            return
        now = self.get_clock().now()
        # Flush stale partial bytes if stuck > 0.4s
        if len(self.rx_buffer) > 0 and (now - self.last_rx_time).nanoseconds / 1e9 > 0.4:
            self.rx_buffer.clear()

        if len(self.rx_buffer) == 0:
            # Request 4 packets: 7 (bumps, 1B), 19 (dist, 2B), 20 (angle, 2B), 35 (OI mode, 1B)
            pkt = struct.pack('>BBBBBB', OP_QUERY, 4, 7, 19, 20, 35)
            self._call(pkt)

    def _on_raw(self, msg: UInt8MultiArray):
        self.last_rx_time = self.get_clock().now()
        self.rx_buffer.extend(bytes(msg.data))

        if len(self.rx_buffer) > self.BUFFER_MAX:
            self.get_logger().warn("rx overflow, reset")
            self.rx_buffer.clear()
            return

        while len(self.rx_buffer) >= self.QUERY_REPLY_BYTES:
            chunk = bytes(self.rx_buffer[:self.QUERY_REPLY_BYTES])
            del self.rx_buffer[:self.QUERY_REPLY_BYTES]
            self._parse_reply(chunk)

    def _parse_reply(self, data: bytes):
        self.get_logger().info(f"reply: {data.hex(' ')}", throttle_duration_sec=0.5)
        bump_byte, d_mm, d_deg, oi_mode = struct.unpack('>BhhB', data)
        self.oi_mode = oi_mode

        self.get_logger().info(
            f"mode={oi_mode} (3=FULL) | d_mm={d_mm} d_deg={d_deg} bump=0x{bump_byte:02x}",
            throttle_duration_sec=0.5,
        )

        # ---- Bumper (Packet 7, Spec Page 22) ----
        bs = BumpState()
        bs.bump_right       = bool(bump_byte & 0x01)
        bs.bump_left        = bool(bump_byte & 0x02)
        bs.wheel_drop_right = bool(bump_byte & 0x04)
        bs.wheel_drop_left  = bool(bump_byte & 0x08)
        self.bump_pub.publish(bs)

        # ---- Odometry (Packets 19 & 20, Spec Page 26) ----
        d_m     = d_mm * -1 / 1000
        d_theta = math.radians(d_deg) * self.get_parameter('angle_scale').value

        now = self.get_clock().now()
        dt = (now - self.last_stamp).nanoseconds / 1e9
        if dt <= 0.0:
            dt = 0.01
        self.last_stamp = now

        mid = self.theta + d_theta / 2.0
        self.x     += d_m * math.cos(mid)
        self.y     += d_m * math.sin(mid)
        self.theta += d_theta
        self.theta  = math.atan2(math.sin(self.theta), math.cos(self.theta))

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)
        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp    = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id  = 'base_footprint'
        odom.pose.pose.position.x    = self.x
        odom.pose.pose.position.y    = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x  = d_m / dt
        odom.twist.twist.angular.z = d_theta / dt
        self.odom_pub.publish(odom)

    def _publish_tf(self):
        t = TransformStamped()
        t.header.stamp    = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z    = math.sin(self.theta / 2.0)
        t.transform.rotation.w    = math.cos(self.theta / 2.0)
        self.tf.sendTransform(t)

    # ================================================================
    # Lifecycle & Cleaning
    # ================================================================
    def _start(self, req, res):      return self._trigger(bytes([OP_START]), res)
    def _reset(self, req, res):      return self._trigger(bytes([OP_RESET]), res)
    def _stop_oi(self, req, res):    return self._trigger(bytes([OP_STOP]), res)
    def _safe(self, req, res):       return self._trigger(bytes([OP_SAFE]), res)
    def _full(self, req, res):       return self._trigger(bytes([OP_FULL]), res)
    def _power_down(self, req, res): return self._trigger(bytes([OP_POWER]), res)

    def _clean(self, req, res): return self._trigger(bytes([OP_CLEAN]), res)
    def _max(self, req, res):   return self._trigger(bytes([OP_MAX]), res)
    def _spot(self, req, res):  return self._trigger(bytes([OP_SPOT]), res)
    def _dock(self, req, res):  return self._trigger(bytes([OP_DOCK]), res)

    # ================================================================
    # Direct Hardware Drive Services (Spec Pages 12 & 13)
    # ================================================================
    def _drive(self, req, res):
        # Sends actual Opcode 137 [137][Vel Hi][Vel Lo][Rad Hi][Rad Lo]
        vel = max(min(int(req.velocity_mm_s), 500), -500)
        rad = max(min(int(req.radius_mm), 32767), -32768)
        pkt = struct.pack('>Bhh', OP_DRIVE, vel, rad)
        self._call(pkt)
        res.success = True
        return res

    def _drive_direct(self, req, res):
        # Sends actual Opcode 145 [145][R Hi][R Lo][L Hi][L Lo]
        vr = max(min(int(req.right_mm_s), 500), -500)
        vl = max(min(int(req.left_mm_s), 500), -500)
        self.target_v_r = vr
        self.target_v_l = vl
        self.last_cmd_stamp = self.get_clock().now()
        self._is_moving = (vr != 0 or vl != 0)
        pkt = struct.pack('>Bhh', OP_DRIVE_DIR, vr, vl)
        self._call(pkt)
        res.success = True
        return res

    # ================================================================
    # Motors / LEDs / Song / Clock / Raw
    # ================================================================
    def _motors(self, req, res):
        bits = 0
        if req.side_brush: bits |= 1 << 0
        if req.vacuum:     bits |= 1 << 1
        if req.main_brush: bits |= 1 << 2
        self._call(bytes([OP_MOTORS, bits]))
        res.success = True
        return res

    def _leds(self, req, res):
        pkt = bytes([OP_LEDS, req.led_bits, req.power_color, req.power_intensity])
        self._call(pkt)
        res.success = True
        return res

    def _song(self, req, res):
        if len(req.notes) % 2 != 0 or len(req.notes) < 2:
            res.success = False
            return res
        n = len(req.notes) // 2
        if n > 16:
            res.success = False
            return res
        payload = bytearray([OP_SONG, req.song_number, n])
        for i in range(n):
            freq = req.notes[2 * i]
            dur  = req.notes[2 * i + 1]
            if freq < 31 or freq > 127 or dur < 1 or dur > 255:
                res.success = False
                return res
            payload += bytes([freq, dur])
        self._call(bytes(payload))
        self._current_song = req.song_number
        res.success = True
        return res

    def _play_song(self, req, res):
        self._call(bytes([OP_PLAY, self._current_song]))
        res.success = True
        return res

    def _set_datetime(self, req, res):
        self._call(bytes([OP_SET_TIME, req.day, req.hour, req.minute]))
        res.success = True
        return res

    def _send_raw(self, req, res):
        self._call(bytes(req.data))
        res.success = True
        res.message = "sent"
        return res


def main(args=None):
    rclpy.init(args=args)
    node = RoombaDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()