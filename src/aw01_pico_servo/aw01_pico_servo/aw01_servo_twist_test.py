#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped


class Aw01ServoTwistTest(Node):
    def __init__(self):
        super().__init__('aw01_servo_twist_test')

        self.pub = self.create_publisher(
            TwistStamped,
            '/servo_node/delta_twist_cmds',
            10
        )

        self.timer = self.create_timer(0.02, self.timer_callback)  # 50Hz

        self.frame_id = 'eeflink'   # 后面可改 tool0
        self.vx = 0.03              # m/s
        self.get_logger().info('aw01_servo_twist_test started.')

    def timer_callback(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.twist.linear.x = self.vx
        msg.twist.linear.y = 0.0
        msg.twist.linear.z = 0.0

        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = 0.0

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Aw01ServoTwistTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        zero = TwistStamped()
        zero.header.stamp = node.get_clock().now().to_msg()
        zero.header.frame_id = node.frame_id
        node.pub.publish(zero)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()