import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class DummyOdomNode(Node):
    """Temporary odometry/TF publisher until real motor and encoder drivers arrive.

    Subscribes to `/cmd_vel`, integrates planar (x, y, yaw) at a fixed rate,
    publishes `/odom` (`nav_msgs/msg/Odometry`), and broadcasts `odom -> base_footprint`.
    """

    def __init__(self) -> None:
        super().__init__('dummy_odom_node')

        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('publish_tf', True)

        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        self.cmd_vel_timeout = (
            self.get_parameter('cmd_vel_timeout').get_parameter_value().double_value
        )
        self.publish_tf = self.get_parameter('publish_tf').get_parameter_value().bool_value

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        now = self.get_clock().now()
        self.last_update_time = now
        self.last_cmd_time = now

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self._cmd_vel_cb, 10)

        period = 1.0 / max(publish_rate, 1.0)
        self.timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'DummyOdomNode started ({self.odom_frame} -> {self.base_frame} at {publish_rate:.1f} Hz)'
        )

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1e-9
        self.last_update_time = now

        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_vel_timeout:
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0

        if dt > 0.0:
            cos_yaw = math.cos(self.yaw)
            sin_yaw = math.sin(self.yaw)
            self.x += (self.vx * cos_yaw - self.vy * sin_yaw) * dt
            self.y += (self.vx * sin_yaw + self.vy * cos_yaw) * dt
            self.yaw = math.atan2(
                math.sin(self.yaw + self.wz * dt),
                math.cos(self.yaw + self.wz * dt),
            )

        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)
        stamp = now.to_msg()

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
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = self.vx
        odom_msg.twist.twist.linear.y = self.vy
        odom_msg.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DummyOdomNode()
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
