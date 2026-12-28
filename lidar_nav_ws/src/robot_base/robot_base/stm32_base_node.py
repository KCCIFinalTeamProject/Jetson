import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:
    serial = None


class STM32BaseNode(Node):
    """Extensible ROS 2 base driver adapter for STM32H767ZI.

    Exposes the exact same topic/TF contract as OpenCR (`turtlebot3_node`):
      - Subscribes: /cmd_vel (geometry_msgs/msg/Twist)
      - Publishes : /odom (nav_msgs/msg/Odometry)
                    /joint_states (sensor_msgs/msg/JointState)
                    TF (odom -> base_footprint)

    When STM32H767ZI firmware is ready, customize ONLY:
      - `encode_cmd_vel(vx, wz)`
      - `parse_feedback(line)`
    (Or swap to `micro_ros_agent` directly in `robot_base/launch/base.launch.py`.)
    """

    def __init__(self) -> None:
        super().__init__('stm32_base_node')

        self.declare_parameter('serial_port', '/dev/stm32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('serial_timeout', 0.05)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('left_wheel_joint', 'wheel_left_joint')
        self.declare_parameter('right_wheel_joint', 'wheel_right_joint')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.28)
        self.declare_parameter('ticks_per_rev', 4096)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)

        self.serial_port = self.get_parameter('serial_port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.serial_timeout = float(self.get_parameter('serial_timeout').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.left_wheel_joint = self.get_parameter('left_wheel_joint').value
        self.right_wheel_joint = self.get_parameter('right_wheel_joint').value
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev = int(self.get_parameter('ticks_per_rev').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.prev_ticks: Optional[Tuple[int, int]] = None

        now = self.get_clock().now()
        self.last_cmd_time = now
        self.last_odom_time = now

        self.ser = None
        if serial is None:
            self.get_logger().error('pyserial is not installed (python3-serial).')
        else:
            try:
                self.ser = serial.Serial(
                    self.serial_port,
                    self.baudrate,
                    timeout=self.serial_timeout,
                )
                self.get_logger().info(
                    f'Connected to STM32 on {self.serial_port} @ {self.baudrate}'
                )
            except Exception as exc:
                self.get_logger().warn(
                    f'STM32 serial port {self.serial_port} unavailable: {exc}. '
                    'Configure udev rule and firmware protocol when STM32H767ZI is attached.'
                )

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)

        self.timer = self.create_timer(1.0 / max(publish_rate, 1.0), self._on_timer)

    # ------------------------------------------------------------------
    # Protocol hook 1: encode velocity command for STM32H767ZI firmware
    # Default placeholder: ASCII CSV "V,<vx>,<wz>\n"
    # ------------------------------------------------------------------
    def encode_cmd_vel(self, vx: float, wz: float) -> bytes:
        return f'V,{vx:.4f},{wz:.4f}\n'.encode('ascii')

    # ------------------------------------------------------------------
    # Protocol hook 2: parse encoder feedback from STM32H767ZI firmware
    # Default placeholder: ASCII CSV "E,<left_ticks>,<right_ticks>\n"
    # Returns (left_ticks, right_ticks) or None if line is invalid.
    # ------------------------------------------------------------------
    def parse_feedback(self, raw_line: bytes) -> Optional[Tuple[int, int]]:
        try:
            text = raw_line.decode('ascii', errors='ignore').strip()
            if not text.startswith('E,'):
                return None
            _, left_s, right_s = text.split(',', 2)
            return int(left_s), int(right_s)
        except ValueError:
            return None

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.vx = msg.linear.x
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()
        self._send_cmd(self.vx, self.wz)

    def _send_cmd(self, vx: float, wz: float) -> None:
        if self.ser is None or not self.ser.is_open:
            return
        try:
            self.ser.write(self.encode_cmd_vel(vx, wz))
        except Exception as exc:
            self.get_logger().warn(f'Serial write failed: {exc}')

    def _poll_serial(self, dt: float) -> None:
        if self.ser is None or not self.ser.is_open or self.ser.in_waiting <= 0:
            return
        try:
            while self.ser.in_waiting > 0:
                line = self.ser.readline()
                parsed = self.parse_feedback(line)
                if parsed is not None:
                    self._update_odometry_from_ticks(parsed[0], parsed[1], dt)
        except Exception as exc:
            self.get_logger().warn(f'Serial read failed: {exc}')

    def _update_odometry_from_ticks(self, left_ticks: int, right_ticks: int, dt: float) -> None:
        if self.prev_ticks is None or dt <= 0.0:
            self.prev_ticks = (left_ticks, right_ticks)
            return

        d_left_ticks = left_ticks - self.prev_ticks[0]
        d_right_ticks = right_ticks - self.prev_ticks[1]
        self.prev_ticks = (left_ticks, right_ticks)

        rad_per_tick = (2.0 * math.pi) / max(self.ticks_per_rev, 1)
        d_left_rad = d_left_ticks * rad_per_tick
        d_right_rad = d_right_ticks * rad_per_tick

        self.left_pos += d_left_rad
        self.right_pos += d_right_rad
        self.left_vel = d_left_rad / dt
        self.right_vel = d_right_rad / dt

        d_left = d_left_rad * self.wheel_radius
        d_right = d_right_rad * self.wheel_radius
        d_center = 0.5 * (d_left + d_right)
        d_yaw = (d_right - d_left) / max(self.wheel_separation, 1e-6)

        mid_yaw = self.yaw + 0.5 * d_yaw
        self.x += d_center * math.cos(mid_yaw)
        self.y += d_center * math.sin(mid_yaw)
        self.yaw = math.atan2(math.sin(self.yaw + d_yaw), math.cos(self.yaw + d_yaw))
        self.vx = d_center / dt
        self.wz = d_yaw / dt

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_odom_time).nanoseconds * 1e-9
        self.last_odom_time = now

        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_vel_timeout:
            if self.vx != 0.0 or self.wz != 0.0:
                self._send_cmd(0.0, 0.0)
            self.vx = 0.0
            self.wz = 0.0

        self._poll_serial(dt)

        stamp = now.to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.odom_frame
        odom_msg.child_frame_id = self.base_frame
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = self.vx
        odom_msg.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom_msg)

        js = JointState()
        js.header.stamp = stamp
        js.name = [self.left_wheel_joint, self.right_wheel_joint]
        js.position = [self.left_pos, self.right_pos]
        js.velocity = [self.left_vel, self.right_vel]
        self.joint_pub.publish(js)

    def destroy_node(self) -> bool:
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = STM32BaseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
