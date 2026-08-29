#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
class Adapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_stamped_adapter')
        self.pub=self.create_publisher(TwistStamped, '/mecanum_drive_controller/reference', 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
    def cb(self, msg):
        stamped=TwistStamped(); stamped.header.stamp=self.get_clock().now().to_msg(); stamped.twist=msg; self.pub.publish(stamped)
rclpy.init(); rclpy.spin(Adapter())
