#!/usr/bin/env python3
"""odom_calibrator: measure the Roomba's odometry scale without touching the driver.

It listens to two topics only:
  /cmd_vel           -> integrates the motion the robot was COMMANDED to do
                        (same formula, clamp and 0.5 s timeout as roomba_driver)
  /roomba/raw_reply  -> parses the raw 6-byte query reply and sums the RAW
                        distance (packet 19) and angle (packet 20) values

It then prints the ratio between the two, i.e. the constants to put in the driver:
  m_per_unit  : meters per raw distance unit   (d_m     = raw_dist  * m_per_unit)
  angle_scale : factor on the raw angle        (d_theta = radians(raw_deg * angle_scale))

Two ways to use it:
  Manual:  python3 odom_calibrator.py
           ...then drive with your own /cmd_vel publisher; stats print once per second.
  Auto:    python3 odom_calibrator.py --ros-args -p auto:=true
           it drives forward, then rotates, then prints the final constants and exits.

The driver must be running (it sends the 5 Hz queries that produce raw_reply).
The commanded motion is only a reference: confirm once with a tape measure that the
robot really moved as far as it was told to.
"""
import math
import struct

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt8MultiArray
from std_srvs.srv import Trigger

WHEELBASE_MM = 235.0   # same value as roomba_driver
MAX_WHEEL_MM_S = 500   # same clamp as roomba_driver
CMD_TIMEOUT_S = 0.5    # same timeout as roomba_driver


class OdomCalibrator(Node):
    def __init__(self):
        super().__init__('odom_calibrator')

        self.declare_parameter('auto', False)
        self.declare_parameter('lin_speed', 0.10)   # m/s   (auto mode)
        self.declare_parameter('ang_speed', 0.50)   # rad/s (auto mode)
        self.declare_parameter('fwd_s', 8.0)        # s     (0.8 m at 0.1 m/s)
        self.declare_parameter('rot_s', 12.0)       # s     (~344 deg at 0.5 rad/s)
        self.declare_parameter('settle_s', 2.0)     # wait for the last replies

        self.auto = self.get_parameter('auto').value
        self.lin = self.get_parameter('lin_speed').value
        self.ang = self.get_parameter('ang_speed').value
        self.fwd_s = self.get_parameter('fwd_s').value
        self.rot_s = self.get_parameter('rot_s').value
        self.settle_s = self.get_parameter('settle_s').value

        # commanded state (mirrors the driver)
        self.target_vr = 0
        self.target_vl = 0
        self.last_cmd_t = None
        self.cmd_mm = 0.0
        self.cmd_rad = 0.0
        self._last_int_t = self._now()

        # raw sensor sums
        self.raw_mm = 0
        self.raw_deg = 0
        self.frames = 0
        self.bad_frames = 0

        self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(UInt8MultiArray, '/roomba/raw_reply', self._on_raw, 50)
        self.create_service(Trigger, '~/reset', self._on_reset)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10) if self.auto else None

        self.create_timer(0.05, self._integrate)   # 20 Hz
        self.create_timer(1.0, self._status)

        # auto-mode state machine
        self.done = False
        self.phase = 'WAIT_RAW'
        self.phase_t0 = self._now()
        self.dist_result = None
        self.angle_result = None
        if self.auto:
            self.create_timer(0.05, self._auto_tick)
            self.get_logger().info(
                f'AUTO calibration: {self.fwd_s:.0f}s forward at {self.lin} m/s '
                f'(~{self.fwd_s * self.lin:.2f} m), then {self.rot_s:.0f}s rotation at '
                f'{self.ang} rad/s (~{math.degrees(self.ang * self.rot_s):.0f} deg). '
                'Clear ~1.5 m of floor. Ctrl+C stops it.')
        else:
            self.get_logger().info(
                'Manual mode: drive with /cmd_vel; stats print once per second '
                '(reset with: ros2 service call /odom_calibrator/reset std_srvs/srv/Trigger)')

    # ------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _reset_counters(self):
        self.cmd_mm = 0.0
        self.cmd_rad = 0.0
        self.raw_mm = 0
        self.raw_deg = 0

    def _on_reset(self, req, res):
        self._reset_counters()
        res.success = True
        res.message = 'counters reset'
        return res

    # ------------------------------------------------------------------
    def _on_cmd_vel(self, msg: Twist):
        v_mm_s = msg.linear.x * 1000.0
        w = msg.angular.z
        vr = int(v_mm_s + w * WHEELBASE_MM / 2.0)
        vl = int(v_mm_s - w * WHEELBASE_MM / 2.0)
        self.target_vr = max(min(vr, MAX_WHEEL_MM_S), -MAX_WHEEL_MM_S)
        self.target_vl = max(min(vl, MAX_WHEEL_MM_S), -MAX_WHEEL_MM_S)
        self.last_cmd_t = self._now()

    def _integrate(self):
        now = self._now()
        dt = now - self._last_int_t
        self._last_int_t = now
        if self.last_cmd_t is None or now - self.last_cmd_t > CMD_TIMEOUT_S:
            return
        vr, vl = self.target_vr, self.target_vl
        self.cmd_mm += (vr + vl) / 2.0 * dt
        self.cmd_rad += (vr - vl) / WHEELBASE_MM * dt

    def _on_raw(self, msg: UInt8MultiArray):
        data = bytes(msg.data)
        # query reply: [bumps][dist hi lo][angle hi lo][oi mode]
        if len(data) != 6 or data[0] > 15 or data[5] > 3:
            self.bad_frames += 1
            return
        _, d_mm, d_deg, _ = struct.unpack('>BhhB', data)
        self.raw_mm += d_mm
        self.raw_deg += d_deg
        self.frames += 1

    # ------------------------------------------------------------------
    def _dist_ratio(self):
        if abs(self.cmd_mm) < 150 or self.raw_mm == 0:
            return None
        return (self.cmd_mm / 1000.0) / self.raw_mm

    def _angle_ratio(self):
        cmd_deg = math.degrees(self.cmd_rad)
        if abs(cmd_deg) < 60 or self.raw_deg == 0:
            return None
        return cmd_deg / self.raw_deg

    def _status(self):
        if self.done:
            return
        parts = [f'frames={self.frames}', f'bad={self.bad_frames}',
                 f'cmd={self.cmd_mm:.0f}mm/{math.degrees(self.cmd_rad):.0f}deg',
                 f'raw={self.raw_mm}/{self.raw_deg}']
        r = self._dist_ratio()
        if r is not None:
            parts.append(f'm_per_unit={r:.5f}')
        a = self._angle_ratio()
        if a is not None:
            parts.append(f'angle_scale={a:.4f}')
        self.get_logger().info(' | '.join(parts))
        if self.frames == 0 and self._now() - self.phase_t0 > 5.0:
            self.get_logger().warn(
                'No valid replies on /roomba/raw_reply. Is the driver running '
                '(it sends the 5 Hz queries)?', throttle_duration_sec=5.0)

    # ------------------------------------------------------------------
    def _drive(self, lin=0.0, ang=0.0):
        t = Twist()
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.cmd_pub.publish(t)

    def _goto(self, phase):
        self.phase = phase
        self.phase_t0 = self._now()

    def _auto_tick(self):
        if self.done:
            return
        elapsed = self._now() - self.phase_t0

        if self.phase == 'WAIT_RAW':
            self._drive(0.0, 0.0)
            if self.frames > 0 and elapsed > 1.0:
                self._reset_counters()
                self._goto('FWD')
        elif self.phase == 'FWD':
            self._drive(self.lin, 0.0)
            if elapsed >= self.fwd_s:
                self._goto('SETTLE1')
        elif self.phase == 'SETTLE1':
            self._drive(0.0, 0.0)
            if elapsed >= self.settle_s:
                self.dist_result = (self.cmd_mm, self.raw_mm, self._dist_ratio())
                self._reset_counters()
                self._goto('ROT')
        elif self.phase == 'ROT':
            self._drive(0.0, self.ang)
            if elapsed >= self.rot_s:
                self._goto('SETTLE2')
        elif self.phase == 'SETTLE2':
            self._drive(0.0, 0.0)
            if elapsed >= self.settle_s:
                self.angle_result = (math.degrees(self.cmd_rad), self.raw_deg, self._angle_ratio())
                self._print_summary()
                self.done = True

    def _print_summary(self):
        log = self.get_logger().info
        log('================ CALIBRATION RESULT ================')
        if self.dist_result and self.dist_result[2] is not None:
            cmd, raw, r = self.dist_result
            log(f'DISTANCE: commanded {cmd:.0f} mm, raw sum {raw}  ->  m_per_unit = {r:.5f}')
            log('  (about 0.001 = raw unit is mm, about 0.01 = cm; a negative value means '
                'forward reads negative)')
        else:
            log('DISTANCE: no usable data (raw sum was 0).')
        if self.angle_result and self.angle_result[2] is not None:
            cmd, raw, a = self.angle_result
            log(f'ANGLE:    commanded {cmd:.0f} deg, raw sum {raw}  ->  angle_scale = {a:.4f}')
        else:
            log('ANGLE:    no usable data (raw sum was 0).')
        log('Reference check: this assumes the robot really moved as commanded. '
            'Confirm once with a tape measure.')
        log('====================================================')


def main(args=None):
    rclpy.init(args=args)
    node = OdomCalibrator()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.done:
            # keep the zero-velocity stream going for a moment so the robot is stopped
            for _ in range(5):
                node._drive(0.0, 0.0)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node.cmd_pub is not None and rclpy.ok():
                for _ in range(5):
                    node._drive(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()