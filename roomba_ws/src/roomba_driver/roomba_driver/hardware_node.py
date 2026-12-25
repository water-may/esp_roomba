"""Roomba OI hardware node: protocol logic on top of the UDP bridge.

Translates ROS 2 commands into Open Interface opcodes shipped via
/roomba/send_oi, and decodes the raw 6-byte Query List replies arriving on
/roomba/raw_reply into /roomba/bumper and /roomba/encoders.

  - /cmd_vel (Twist) -> Drive Direct (145) at 10 Hz with a 0.5 s dead-man
  - Query List (149) of packets 7, 43, 44, 35 at 5 Hz
  - 18 services for OI lifecycle, drive, motors, LEDs, songs and raw bytes
"""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import UInt8MultiArray, Int32MultiArray
from geometry_msgs.msg import Twist
from roomba_interfaces.srv import (
    SendOI, Drive, DriveDirect, Motors, LEDs, Song, SetDayTime
)
from roomba_interfaces.msg import BumpState
import struct


# ---- OI opcodes ----
OP_RESET       = 7
OP_START       = 128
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
OP_DRIVE_DIR   = 145
OP_STREAM      = 148
OP_QUERY       = 149
OP_SET_TIME    = 168
OP_STOP        = 173


class RoombaHardwareNode(Node):
    """Translates high-level ROS 2 requests into Roomba OI opcodes.

    All traffic leaves through the /roomba/send_oi service (UDP 8889) and
    arrives on /roomba/raw_reply (UDP 8891). Owns no sockets directly.
    """
    # =========================================================================
    # MODULAR SENSOR REGISTRY: Add or remove encoder packets easily
    # =========================================================================
    SENSOR_REGISTRY = {
        7:  {"size": 1, "fmt": ">B", "name": "bumps"},
        43: {"size": 2, "fmt": ">H", "name": "enc_l"},  # Left encoder counts (packet 43), 2 bytes unsigned
        44: {"size": 2, "fmt": ">H", "name": "enc_r"},  # Right encoder counts (packet 44), 2 bytes unsigned
        35: {"size": 1, "fmt": ">B", "name": "oi_mode"},
    }
    
    # Query List order (packet ids) and total reply size: 1 + 2 + 2 + 1 bytes.
    QUERY_PACKETS = [7, 43, 44, 35]
    QUERY_REPLY_BYTES = 1 + 2 + 2 + 1  # 6 bytes total

    def __init__(self):
        super().__init__('roomba_hardware_node')

        # ---- Bridge client ----
        self.send_oi = self.create_client(SendOI, '/roomba/send_oi')
        self.get_logger().info("waiting for /roomba/send_oi ...")
        self.send_oi.wait_for_service()
        self.get_logger().info("/roomba/send_oi is up")

        # ---- /cmd_vel ----
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        self.wheelbase_mm    = 235.0  # Roomba OI spec: 235 mm wheelbase (matches WHEELBASE_M = 0.235 in odometry_node)
        self.max_wheel_mm_s  = 500
        self.cmd_vel_timeout = 0.5
        self.target_v_r      = 0
        self.target_v_l      = 0
        self.last_cmd_stamp  = None
        self._is_moving      = False
        self._oi_ready       = False
        self.oi_mode         = 0

        # ---- Raw bytes from bridge ----
        self.raw_sub = self.create_subscription(
            UInt8MultiArray, '/roomba/raw_reply', self._on_raw, 50
        )
        self.rx_buffer = bytearray()
        self.BUFFER_MAX = 512
        self.last_rx_time = self.get_clock().now()

        # ---- Publishers ----
        self.bump_pub = self.create_publisher(BumpState, '/roomba/bumper', 10)
        self.encoder_pub = self.create_publisher(Int32MultiArray, '/roomba/encoders', 10)

        # ---- Services ----
        self.create_service(Trigger,     '/roomba/start',        self._start)
        self.create_service(Trigger,     '/roomba/reset',        self._reset)
        self.create_service(Trigger,     '/roomba/stop_oi',      self._stop_oi)
        self.create_service(Trigger,     '/roomba/safe',         self._safe)
        self.create_service(Trigger,     '/roomba/full',         self._full)
        self.create_service(Trigger,     '/roomba/power_down',   self._power_down)
        self.create_service(Trigger,     '/roomba/clean',        self._clean)
        self.create_service(Trigger,     '/roomba/max',          self._max)
        self.create_service(Trigger,     '/roomba/spot',         self._spot)
        self.create_service(Trigger,     '/roomba/dock',         self._dock)
        self.create_service(Drive,       '/roomba/drive',        self._drive)
        self.create_service(DriveDirect, '/roomba/drive_direct', self._drive_direct)
        self.create_service(Motors,      '/roomba/motors',       self._motors)
        self.create_service(LEDs,        '/roomba/leds',         self._leds)
        self.create_service(Song,        '/roomba/song',         self._song)
        self.create_service(Trigger,     '/roomba/play_song',    self._play_song)
        self.create_service(SetDayTime,  '/roomba/set_datetime', self._set_datetime)
        self.create_service(SendOI,      '/roomba/send_raw',     self._send_raw)

        self._current_song = 0

        # ---- Auto-init OI ----
        self._init_step = 0
        self._init_timer = self.create_timer(0.3, self._auto_init_oi)

        # ---- Timers ----
        self.create_timer(0.1, self._send_drive)  # 10 Hz /cmd_vel -> [145]
        self.create_timer(0.2, self._send_query)  # 5 Hz query loop

        self.get_logger().info("RoombaHardwareNode ready")

    def _auto_init_oi(self):
        """0.3 s timer: send START (128), then FULL (132) on the next tick."""
        if self._init_step == 0:
            self._call(bytes([OP_START]))
            self._init_step = 1
        elif self._init_step == 1:
            self._call(bytes([OP_FULL]))
            self._oi_ready = True
            self.get_logger().info("Sent OP_START (128) and OP_FULL (132)")
            self._init_timer.cancel()

    def _call(self, payload: bytes):
        """Send raw bytes to the ESP32 via the /roomba/send_oi service (async)."""
        req = SendOI.Request()
        req.data = list(payload)
        self.send_oi.call_async(req)
        return True

    def _trigger(self, payload: bytes, response: Trigger.Response):
        """Helper for Trigger services: send payload and fill in the response."""
        self._call(payload)
        response.success = True
        response.message = f"sent {list(payload)}"
        return response

    def _on_cmd_vel(self, msg: Twist):
        """Convert Twist (m/s, rad/s) into per-wheel mm/s targets, clamped to +/-500."""
        v_mm_s = msg.linear.x * 1000.0
        w      = msg.angular.z
        vr = int(v_mm_s + w * self.wheelbase_mm / 2.0)
        vl = int(v_mm_s - w * self.wheelbase_mm / 2.0)
        self.target_v_r = max(min(vr, self.max_wheel_mm_s), -self.max_wheel_mm_s)
        self.target_v_l = max(min(vl, self.max_wheel_mm_s), -self.max_wheel_mm_s)
        self.last_cmd_stamp = self.get_clock().now()

    def _send_drive(self):
        """10 Hz timer: emit Drive Direct (145); zero the wheels after 0.5 s without /cmd_vel."""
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

        pkt = struct.pack('>Bhh', OP_DRIVE_DIR, vr, vl)
        self._call(pkt)

    def _send_query(self):
        """5 Hz timer: request packets 7, 43, 44, 35 once the reply buffer is drained."""
        if not self._oi_ready:
            return
        now = self.get_clock().now()
        if len(self.rx_buffer) > 0 and (now - self.last_rx_time).nanoseconds / 1e9 > 0.4:
            self.rx_buffer.clear()

        if len(self.rx_buffer) == 0:
            pkt = bytes([OP_QUERY, len(self.QUERY_PACKETS)] + self.QUERY_PACKETS)
            self._call(pkt)

    def _on_raw(self, msg: UInt8MultiArray):
        """Append incoming bytes and consume 6-byte query replies in order."""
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
        """Decode one 6-byte reply: bumps (1B), enc_l (2B), enc_r (2B), oi_mode (1B)."""
        bump_byte, enc_l, enc_r, oi_mode = struct.unpack('>BHHB', data)
        self.oi_mode = oi_mode

        # Publish Bumper State
        bs = BumpState()
        bs.bump_right       = bool(bump_byte & 0x01)
        bs.bump_left        = bool(bump_byte & 0x02)
        bs.wheel_drop_right = bool(bump_byte & 0x04)
        bs.wheel_drop_left  = bool(bump_byte & 0x08)
        self.bump_pub.publish(bs)

        # Publish raw encoder ticks for the odometry node
        enc_msg = Int32MultiArray()
        enc_msg.data = [int(enc_l), int(enc_r)]
        self.encoder_pub.publish(enc_msg)

    # Lifecycle & Services
    def _start(self, req, res):      return self._trigger(bytes([OP_START]), res)
    def _reset(self, req, res):      return self._trigger(bytes([OP_RESET]), res)
    def _stop_oi(self, req, res):    return self._trigger(bytes([OP_STOP]), res)
    def _safe(self, req, res):       return self._trigger(bytes([OP_SAFE]), res)
    def _full(self, req, res):       return self._trigger(bytes([OP_FULL]), res)
    def _power_down(self, req, res): return self._trigger(bytes([OP_POWER]), res)
    def _clean(self, req, res):      return self._trigger(bytes([OP_CLEAN]), res)
    def _max(self, req, res):        return self._trigger(bytes([OP_MAX]), res)
    def _spot(self, req, res):       return self._trigger(bytes([OP_SPOT]), res)
    def _dock(self, req, res):       return self._trigger(bytes([OP_DOCK]), res)

    def _drive(self, req, res):
        """Service: OI Drive (137) with the requested velocity and radius."""
        vel = max(min(int(req.velocity_mm_s), 500), -500)
        rad = max(min(int(req.radius_mm), 32767), -32768)
        self._call(struct.pack('>Bhh', OP_DRIVE, vel, rad))
        res.success = True
        return res

    def _drive_direct(self, req, res):
        """Service: OI Drive Direct (145); also updates the /cmd_vel dead-man state."""
        vr = max(min(int(req.right_mm_s), 500), -500)
        vl = max(min(int(req.left_mm_s), 500), -500)
        self.target_v_r = vr
        self.target_v_l = vl
        self.last_cmd_stamp = self.get_clock().now()
        self._is_moving = (vr != 0 or vl != 0)
        self._call(struct.pack('>Bhh', OP_DRIVE_DIR, vr, vl))
        res.success = True
        return res

    def _motors(self, req, res):
        """Service: OI Motors (138); bit0 side brush, bit1 vacuum, bit2 main brush."""
        bits = (1 if req.side_brush else 0) | ((1 if req.vacuum else 0) << 1) | ((1 if req.main_brush else 0) << 2)
        self._call(bytes([OP_MOTORS, bits]))
        res.success = True
        return res

    def _leds(self, req, res):
        """Service: OI LEDs (139) with led bits, power colour and intensity."""
        self._call(bytes([OP_LEDS, req.led_bits, req.power_color, req.power_intensity]))
        res.success = True
        return res

    def _song(self, req, res):
        """Service: OI Song (140). notes = [freq, duration] pairs, max 16 notes."""
        if len(req.notes) % 2 != 0 or len(req.notes) < 2 or len(req.notes) // 2 > 16:
            res.success = False
            return res
        n = len(req.notes) // 2
        payload = bytearray([OP_SONG, req.song_number, n])
        for i in range(n):
            payload += bytes([req.notes[2 * i], req.notes[2 * i + 1]])
        self._call(bytes(payload))
        self._current_song = req.song_number
        res.success = True
        return res

    def _play_song(self, req, res):
        """Service: OI Play (141) for the most recently programmed song number."""
        self._call(bytes([OP_PLAY, self._current_song]))
        res.success = True
        return res

    def _set_datetime(self, req, res):
        """Service: OI Set Day/Time (168) with day, hour, minute."""
        self._call(bytes([OP_SET_TIME, req.day, req.hour, req.minute]))
        res.success = True
        return res

    def _send_raw(self, req, res):
        """Service: forward arbitrary OI bytes unchanged."""
        self._call(bytes(req.data))
        res.success = True
        res.message = "sent"
        return res


def main(args=None):
    """Spin the hardware node until interrupted."""
    rclpy.init(args=args)
    node = RoombaHardwareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()