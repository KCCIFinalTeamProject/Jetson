import os
import select
import sys
import termios
import tty
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


BANNER = """
========================================================
  WASD 로봇 조작기 (robot_base / wasd_teleop)
--------------------------------------------------------
  이동:
    W : 전진       S : 후진
    A : 좌회전     D : 우회전
    Space / X : 즉시 정지  (키를 떼면 자동 정지)

  속도 조절:
    + (=) / ↑ : 직진 속도 증가    - / ↓ : 직진 속도 감소
    ] / →     : 회전 속도 증가    [ / ← : 회전 속도 감소
    1 : 저속 (0.08 m/s, 0.50 rad/s)
    2 : 중속 (0.15 m/s, 1.00 rad/s)
    3 : 고속 (0.22 m/s, 1.60 rad/s)

  종료: Ctrl+C
========================================================
"""


def _read_key(fd: int, timeout: float = 0.05) -> Optional[str]:
    """Read a single key or ANSI arrow escape sequence without user-space buffering."""
    rlist, _, _ = select.select([fd], [], [], timeout)
    if not rlist:
        return None
    ch = os.read(fd, 1).decode('utf-8', errors='ignore')
    if ch == '\x1b':
        r2, _, _ = select.select([fd], [], [], 0.02)
        if r2:
            seq = os.read(fd, 1).decode('utf-8', errors='ignore')
            if seq == '[':
                r3, _, _ = select.select([fd], [], [], 0.02)
                if r3:
                    return f'\x1b[{os.read(fd, 1).decode("utf-8", errors="ignore")}'
        return ch
    return ch


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class WasdTeleopNode(Node):
    """Intuitive WASD + dedicated speed-key teleop node publishing geometry_msgs/Twist."""

    def __init__(self) -> None:
        super().__init__('wasd_teleop')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel_teleop')
        self.declare_parameter('max_linear_vel', 0.26)
        self.declare_parameter('max_angular_vel', 1.82)
        self.declare_parameter('default_linear_vel', 0.15)
        self.declare_parameter('default_angular_vel', 1.0)
        self.declare_parameter('linear_step', 0.02)
        self.declare_parameter('angular_step', 0.10)
        self.declare_parameter('key_timeout', 0.6)
        self.declare_parameter('publish_rate', 20.0)

        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.linear_speed = _clamp(
            float(self.get_parameter('default_linear_vel').value),
            0.02,
            self.max_linear_vel,
        )
        self.angular_speed = _clamp(
            float(self.get_parameter('default_angular_vel').value),
            0.10,
            self.max_angular_vel,
        )
        self.linear_step = float(self.get_parameter('linear_step').value)
        self.angular_step = float(self.get_parameter('angular_step').value)
        self.key_timeout = float(self.get_parameter('key_timeout').value)
        self.publish_rate = max(float(self.get_parameter('publish_rate').value), 1.0)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)

        self.cur_linear = 0.0
        self.cur_angular = 0.0
        self.state_label = '정지'
        self.last_move_time = 0.0

    def publish_cmd(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def print_status(self) -> None:
        sys.stdout.write(
            f'\r\033[K[{self.state_label:<4}] '
            f'설정속도 lin={self.linear_speed:.2f} m/s, ang={self.angular_speed:.2f} rad/s | '
            f'출력 cmd_vel=({self.cur_linear:+.2f}, {self.cur_angular:+.2f})'
        )
        sys.stdout.flush()

    def handle_key(self, key: str, now_sec: float) -> bool:
        """Handle one key press. Returns False to request exit."""
        lower = key.lower()

        if key == '\x03':  # Ctrl+C
            return False

        if lower == 'w':
            self.cur_linear = self.linear_speed
            self.cur_angular = 0.0
            self.state_label = '전진'
            self.last_move_time = now_sec
        elif lower == 's':
            self.cur_linear = -self.linear_speed
            self.cur_angular = 0.0
            self.state_label = '후진'
            self.last_move_time = now_sec
        elif lower == 'a':
            self.cur_linear = 0.0
            self.cur_angular = self.angular_speed
            self.state_label = '좌회전'
            self.last_move_time = now_sec
        elif lower == 'd':
            self.cur_linear = 0.0
            self.cur_angular = -self.angular_speed
            self.state_label = '우회전'
            self.last_move_time = now_sec
        elif key == ' ' or lower == 'x':
            self.cur_linear = 0.0
            self.cur_angular = 0.0
            self.state_label = '정지'
            self.last_move_time = 0.0
        elif key in ('+', '=', '\x1b[A'):
            self.linear_speed = _clamp(
                self.linear_speed + self.linear_step, 0.02, self.max_linear_vel
            )
            if self.state_label == '전진':
                self.cur_linear = self.linear_speed
            elif self.state_label == '후진':
                self.cur_linear = -self.linear_speed
        elif key in ('-', '_', '\x1b[B'):
            self.linear_speed = _clamp(
                self.linear_speed - self.linear_step, 0.02, self.max_linear_vel
            )
            if self.state_label == '전진':
                self.cur_linear = self.linear_speed
            elif self.state_label == '후진':
                self.cur_linear = -self.linear_speed
        elif key in (']', '\x1b[C'):
            self.angular_speed = _clamp(
                self.angular_speed + self.angular_step, 0.10, self.max_angular_vel
            )
            if self.state_label == '좌회전':
                self.cur_angular = self.angular_speed
            elif self.state_label == '우회전':
                self.cur_angular = -self.angular_speed
        elif key in ('[', '\x1b[D'):
            self.angular_speed = _clamp(
                self.angular_speed - self.angular_step, 0.10, self.max_angular_vel
            )
            if self.state_label == '좌회전':
                self.cur_angular = self.angular_speed
            elif self.state_label == '우회전':
                self.cur_angular = -self.angular_speed
        elif key == '1':
            self.linear_speed = _clamp(0.08, 0.02, self.max_linear_vel)
            self.angular_speed = _clamp(0.50, 0.10, self.max_angular_vel)
        elif key == '2':
            self.linear_speed = _clamp(0.15, 0.02, self.max_linear_vel)
            self.angular_speed = _clamp(1.00, 0.10, self.max_angular_vel)
        elif key == '3':
            self.linear_speed = _clamp(0.22, 0.02, self.max_linear_vel)
            self.angular_speed = _clamp(1.60, 0.10, self.max_angular_vel)
        else:
            return True

        self.print_status()
        return True

    def run(self) -> None:
        fd = sys.stdin.fileno()
        is_tty = sys.stdin.isatty()
        old_settings = termios.tcgetattr(fd) if is_tty else None
        period = 1.0 / self.publish_rate

        sys.stdout.write(BANNER)
        self.print_status()

        try:
            if is_tty:
                tty.setraw(fd)
            while rclpy.ok():
                key = _read_key(fd, timeout=period)
                now_sec = self.get_clock().now().nanoseconds * 1e-9

                if key is not None:
                    if not self.handle_key(key, now_sec):
                        break
                elif self.state_label != '정지' and self.last_move_time > 0.0:
                    if (now_sec - self.last_move_time) > self.key_timeout:
                        self.cur_linear = 0.0
                        self.cur_angular = 0.0
                        self.state_label = '정지'
                        self.last_move_time = 0.0
                        self.print_status()

                self.publish_cmd(self.cur_linear, self.cur_angular)
                rclpy.spin_once(self, timeout_sec=0.0)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            try:
                if rclpy.ok():
                    self.publish_cmd(0.0, 0.0)
            except Exception:
                pass
            if old_settings is not None:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            sys.stdout.write('\n[wasd_teleop] 정지 명령 전송 후 종료합니다.\n')
            sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WasdTeleopNode()
    try:
        node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
