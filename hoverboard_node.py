#!/usr/bin/env python3
"""
hoverboard_node.py

ROS 2 driver for a differential-drive robot built on a hoverboard
mainboard (STM32) flashed with the EmanuelFeru hoverboard-firmware-hack-FOC
firmware (VARIANT_USART, FOC commutation, SPEED control mode).

Responsibilities:
  - Subscribe to /cmd_vel (geometry_msgs/Twist)
  - Convert (v, w) into per-wheel command units and pack 8-byte serial frames
  - Read 18-byte feedback frames from the board
  - Integrate wheel odometry and publish /odom + the odom->base_footprint TF

Hardware notes:
  - Two hoverboard hub motors, MIRROR-MOUNTED (left feedback reads opposite
    sign of right). The odometry negates the LEFT feedback channel only.
  - Wheel radius 0.127 m, wheel separation 0.531 m.
  - Serial @ 115200 baud over a udev symlink /dev/hoverboard.

Author: graduation thesis project (autonomous service robot)
"""

import math
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

import serial
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

# ---- Serial frame definitions (must match firmware) ----
START_FRAME = 0xABCD
# Command frame: <start(uint16)> <steer(int16)> <speed(int16)> <checksum(uint16)>
COMMAND_FORMAT = '<HhhH'
# Feedback frame: start, cmd1, cmd2, speedR, speedL, batV, temp, cmdLed, checksum
FEEDBACK_FORMAT = '<HhhhhhhHH'
FEEDBACK_SIZE = struct.calcsize(FEEDBACK_FORMAT)


class HoverboardNode(Node):
    def __init__(self):
        super().__init__('hoverboard_driver')

        # ---- Parameters ----
        self.declare_parameter('port', '/dev/hoverboard')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_radius', 0.127)
        self.declare_parameter('wheel_separation', 0.531)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('cmd_scale', 75.19)     # command units per m/s
        self.declare_parameter('fb_scale', 0.013299)   # m/s per raw feedback unit
        # Mirror-mounted motors: inversion applied to the FINAL speed/steer,
        # NOT to per-wheel rim speeds before mixing (that cancels forward motion).
        self.declare_parameter('invert_left', False)
        self.declare_parameter('invert_right', False)

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_separation = self.get_parameter('wheel_separation').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.cmd_scale = self.get_parameter('cmd_scale').value
        self.fb_scale = self.get_parameter('fb_scale').value
        self.invert_left = self.get_parameter('invert_left').value
        self.invert_right = self.get_parameter('invert_right').value

        # ---- Serial port ----
        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
        self.get_logger().info(f'Opened serial {self.port} @ {self.baud}')

        # ---- State ----
        self.target_v = 0.0
        self.target_w = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_odom_time = self.get_clock().now()
        self.rx_buffer = bytearray()

        # ---- ROS interfaces ----
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # ---- Main loop ----
        self.timer = self.create_timer(1.0 / self.publish_rate, self.loop)
        self.get_logger().info('Hoverboard driver started.')

    # ---------------------------------------------------------------
    def cmd_vel_cb(self, msg: Twist):
        """Store the latest commanded velocity and timestamp it."""
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    # ---------------------------------------------------------------
    def make_command(self, steer: int, speed: int) -> bytes:
        """Pack an 8-byte checksummed command frame."""
        steer = int(max(-1000, min(1000, steer)))
        speed = int(max(-1000, min(1000, speed)))
        checksum = (START_FRAME ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)) & 0xFFFF
        return struct.pack(COMMAND_FORMAT, START_FRAME, steer, speed, checksum)

    # ---------------------------------------------------------------
    def loop(self):
        """Send a command frame, read feedback, update odometry."""
        # --- Command timeout safety: zero out if no recent command ---
        dt_cmd = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        v = self.target_v if dt_cmd < self.cmd_timeout else 0.0
        w = self.target_w if dt_cmd < self.cmd_timeout else 0.0

        # --- Differential-drive inverse kinematics -> per-wheel rim speeds ---
        v_left_cmd = v - w * self.wheel_separation / 2.0
        v_right_cmd = v + w * self.wheel_separation / 2.0

        cmd_left = v_left_cmd * self.cmd_scale
        cmd_right = v_right_cmd * self.cmd_scale

        # --- Mirror-mount sign handling (applied here, parameters default False) ---
        cl = -cmd_left if self.invert_left else cmd_left
        cr = -cmd_right if self.invert_right else cmd_right

        # The firmware uses a speed/steer mixing convention:
        speed = (cl + cr) / 2.0
        steer = (cr - cl) / 2.0

        self.ser.write(self.make_command(int(steer), int(speed)))

        # --- Read any available feedback ---
        data = self.ser.read(256)
        if data:
            self.rx_buffer.extend(data)
        self._parse_feedback()

    # ---------------------------------------------------------------
    def _parse_feedback(self):
        """Extract complete feedback frames and update odometry."""
        while len(self.rx_buffer) >= FEEDBACK_SIZE:
            i = self.rx_buffer.find(b'\xcd\xab')  # 0xABCD little-endian
            if i < 0:
                del self.rx_buffer[:-1]
                return
            if len(self.rx_buffer) - i < FEEDBACK_SIZE:
                del self.rx_buffer[:i]
                return
            frame = bytes(self.rx_buffer[i:i + FEEDBACK_SIZE])
            del self.rx_buffer[:i + FEEDBACK_SIZE]

            vals = struct.unpack(FEEDBACK_FORMAT, frame)
            s, cmd1, cmd2, speedR, speedL, batV, temp, cmdLed, checksum = vals
            calc = (s ^ cmd1 ^ cmd2 ^ speedR ^ speedL ^ batV ^ temp ^ cmdLed) & 0xFFFF
            if calc != checksum:
                continue
            self._update_odom(speedL, speedR)

    # ---------------------------------------------------------------
    def _update_odom(self, sl: int, sr: int):
        """Integrate wheel feedback into an odometry pose and publish."""
        now = self.get_clock().now()
        dt = (now - self.last_odom_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        self.last_odom_time = now

        # Mirror-mounted motors: LEFT feedback reads opposite sign of RIGHT.
        # Negate the left channel ONLY so both are positive moving forward.
        v_left = -sl * self.fb_scale
        v_right = sr * self.fb_scale

        # Differential-drive forward kinematics
        v = (v_left + v_right) / 2.0
        w = (v_right - v_left) / self.wheel_separation

        # Integrate pose
        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += w * dt

        # --- Publish /odom ---
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'   # NOT base_link (TF tree fix)
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        # --- Broadcast TF odom -> base_footprint ---
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'      # NOT base_link (TF tree fix)
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

    # ---------------------------------------------------------------
    def shutdown(self):
        """Send zero-frames so the firmware disarms cleanly (avoids lockout)."""
        try:
            for _ in range(10):
                self.ser.write(self.make_command(0, 0))
                time.sleep(0.01)
            self.ser.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = HoverboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()          # clean disarm: never kill -9 this node
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
