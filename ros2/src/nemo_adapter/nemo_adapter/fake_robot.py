"""A pretend robot that speaks the same contract. It stands for another robot, or another simulator."""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from nemo_interfaces.msg import NemoCommand
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_robot')
        self.x, self.y, self.yaw = 0.5, 0.5, 0.0
        self.v_max = self.declare_parameter('v_max', 0.3).value   # m/s at full thrust
        self.cmd, self.cmd_time = (0.0, 0.0), -math.inf
        ns = self.get_namespace().strip('/')
        self.base_frame = f'{ns}/base_link' if ns else 'base_link'
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(NemoCommand, 'cmd', self.on_cmd, 10)
        self.create_timer(0.05, self.step)

    def on_cmd(self, msg):
        self.cmd = (msg.direction, min(1.0, max(0.0, msg.thrust)))
        self.cmd_time = time.monotonic()

    def step(self):
        fresh = time.monotonic() - self.cmd_time < 0.5
        direction, thrust = self.cmd if fresh else (0.0, 0.0)
        # Moves in the commanded direction (map frame) at thrust x v_max; orientation is held
        self.x += thrust * self.v_max * math.cos(direction) * 0.05
        self.y += thrust * self.v_max * math.sin(direction) * 0.05
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeRobot())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
