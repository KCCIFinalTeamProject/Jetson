import math
import socket
import struct
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster

CAN_FRAME_FMT = '=IB3x8s'
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)
CAN_EFF_MASK = 0x1FFFFFFF
CAN_SFF_MASK = 0x7FF


def _clamp_int16(val: float) -> int:
    return max(-32768, min(32767, int(round(val))))


class STM32CanNode(Node):
    """Extensible Linux SocketCAN base driver for STM32H767ZI (`can0`, 500 kbps).

    Uses Python stdlib `socket.AF_CAN` (no extra python-can dependency).
    Exposes the exact same ROS 2 contract as OpenCR (`turtlebot3_node`):
      - Subscribes: /cmd_vel (geometry_msgs/msg/Twist)
                    /e_stop  (std_msgs/msg/Bool)
      - Publishes : /odom (nav_msgs/msg/Odometry)
                    /joint_states (sensor_msgs/msg/JointState)
                    TF (odom -> base_footprint)

    When STM32H767ZI CAN protocol is finalized, update ONLY:
      - `encode_cmd_vel_can(vx, wz, estop)`
      - `decode_odom_can(can_id, data)`
    """

    def __init__(self) -> None:
        super().__init__('stm32_can_node')

        self.declare_parameter('can_interface', 'can0')
        self.declare_parameter('cmd_can_id', 0x101)
        self.declare_parameter('odom_can_id', 0x201)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('left_wheel_joint', 'wheel_left_joint')
        self.declare_parameter('right_wheel_joint', 'wheel_right_joint')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.28)
        self.declare_parameter('ticks_per_rev', 4096)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('tx_rate', 50.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)

        self.can_interface = str(self.get_parameter('can_interface').value)
        self.cmd_can_id = int(self.get_parameter('cmd_can_id').value)
        self.odom_can_id = int(self.get_parameter('odom_can_id').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.left_wheel_joint = str(self.get_parameter('left_wheel_joint').value)
        self.right_wheel_joint = str(self.get_parameter('right_wheel_joint').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev = int(self.get_parameter('ticks_per_rev').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        tx_rate = max(float(self.get_parameter('tx_rate').value), 1.0)
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)

        self.target_vx = 0.0
        self.target_wz = 0.0
        self.estop = False
        self.cmd_enabled = False

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.meas_vx = 0.0
        self.meas_wz = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.prev_ticks: Optional[Tuple[int, int]] = None

        now = self.get_clock().now()
        self.last_cmd_time = now
        self.last_update_time = now

        self.can_sock: Optional[socket.socket] = None
        self._open_can_socket()

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)
        self.estop_sub = self.create_subscription(Bool, 'e_stop', self._estop_cb, 10)

        self.timer = self.create_timer(1.0 / tx_rate, self._on_timer)

    def _open_can_socket(self) -> None:
        if not hasattr(socket, 'AF_CAN'):
            self.get_logger().error('Linux SocketCAN (AF_CAN) is not available on this OS.')
            return
        try:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.bind((self.can_interface,))
            sock.setblocking(False)
            self.can_sock = sock
            self.get_logger().info(
                f'SocketCAN opened on {self.can_interface} '
                f'(TX cmd=0x{self.cmd_can_id:03X}, RX odom=0x{self.odom_can_id:03X})'
            )
        except OSError as exc:
            self.can_sock = None
            self.get_logger().warn(
                f'Failed to open CAN interface "{self.can_interface}": {exc}. '
                'Bring up can0 first via: ./scripts/setup_can0.sh'
            )

    # ------------------------------------------------------------------
    # Protocol Hook 1: Jetson -> STM32H767ZI velocity command frame
    # Default: Standard 11-bit ID 0x101, 8 bytes little-endian <hhBBBB
    #   bytes 0..1: int16 linear velocity  [mm/s]
    #   bytes 2..3: int16 angular velocity [mrad/s]
    #   byte  4   : flags (bit0 = enable, bit1 = estop)
    #   bytes 5..7: reserved (0)
    # ------------------------------------------------------------------
    def encode_cmd_vel_can(self, vx: float, wz: float, estop: bool) -> Tuple[int, bytes]:
        vx_mm_s = _clamp_int16(vx * 1000.0)
        wz_mrad_s = _clamp_int16(wz * 1000.0)
        flags = 0x02 if estop else (0x01 if (vx != 0.0 or wz != 0.0) else 0x00)
        payload = struct.pack('<hhBBBB', vx_mm_s, wz_mrad_s, flags, 0, 0, 0)
        return self.cmd_can_id, payload

    # ------------------------------------------------------------------
    # Protocol Hook 2: STM32H767ZI -> Jetson encoder feedback frame
    # Default: Standard 11-bit ID 0x201, 8 bytes little-endian <ii
    #   bytes 0..3: int32 left encoder cumulative ticks
    #   bytes 4..7: int32 right encoder cumulative ticks
    # ------------------------------------------------------------------
    def decode_odom_can(self, can_id: int, data: bytes) -> Optional[Tuple[int, int]]:
        if can_id != self.odom_can_id or len(data) < 8:
            return None
        left_ticks, right_ticks = struct.unpack('<ii', data[:8])
        return left_ticks, right_ticks

    def _send_can_frame(self, can_id: int, payload: bytes) -> None:
        if self.can_sock is None:
            return
        data = payload[:8].ljust(8, b'\x00')
        dlc = min(len(payload), 8)
        frame = struct.pack(CAN_FRAME_FMT, can_id & CAN_EFF_MASK, dlc, data)
        try:
            self.can_sock.send(frame)
        except BlockingIOError:
            pass
        except OSError as exc:
            self.get_logger().warn(f'CAN TX error on {self.can_interface}: {exc}')

    def _poll_can_rx(self, dt: float) -> None:
        if self.can_sock is None:
            return
        while True:
            try:
                raw_frame = self.can_sock.recv(CAN_FRAME_SIZE)
            except BlockingIOError:
                break
            except OSError as exc:
                self.get_logger().warn(f'CAN RX error on {self.can_interface}: {exc}')
                break

            if len(raw_frame) != CAN_FRAME_SIZE:
                continue
            can_id_raw, dlc, data = struct.unpack(CAN_FRAME_FMT, raw_frame)
            can_id = can_id_raw & (CAN_EFF_MASK if (can_id_raw & 0x80000000) else CAN_SFF_MASK)
            parsed = self.decode_odom_can(can_id, data[:dlc])
            if parsed is not None:
                self._update_odometry_from_ticks(parsed[0], parsed[1], dt)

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
        self.meas_vx = d_center / dt
        self.meas_wz = d_yaw / dt

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.target_vx = msg.linear.x
        self.target_wz = msg.angular.z
        self.cmd_enabled = True
        self.last_cmd_time = self.get_clock().now()

    def _estop_cb(self, msg: Bool) -> None:
        self.estop = bool(msg.data)
        if self.estop:
            self.target_vx = 0.0
            self.target_wz = 0.0

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1e-9
        self.last_update_time = now

        if self.cmd_enabled and (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_vel_timeout:
            self.target_vx = 0.0
            self.target_wz = 0.0
            self.cmd_enabled = False

        tx_vx = 0.0 if self.estop else self.target_vx
        tx_wz = 0.0 if self.estop else self.target_wz
        can_id, payload = self.encode_cmd_vel_can(tx_vx, tx_wz, self.estop)
        self._send_can_frame(can_id, payload)

        self._poll_can_rx(dt)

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
        odom_msg.twist.twist.linear.x = self.meas_vx
        odom_msg.twist.twist.angular.z = self.meas_wz
        self.odom_pub.publish(odom_msg)

        js = JointState()
        js.header.stamp = stamp
        js.name = [self.left_wheel_joint, self.right_wheel_joint]
        js.position = [self.left_pos, self.right_pos]
        js.velocity = [self.left_vel, self.right_vel]
        self.joint_pub.publish(js)

    def destroy_node(self) -> bool:
        try:
            can_id, payload = self.encode_cmd_vel_can(0.0, 0.0, False)
            self._send_can_frame(can_id, payload)
        except Exception:
            pass
        if self.can_sock is not None:
            try:
                self.can_sock.close()
            except OSError:
                pass
            self.can_sock = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = STM32CanNode()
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
