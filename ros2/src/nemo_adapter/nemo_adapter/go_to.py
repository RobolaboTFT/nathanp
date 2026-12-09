"""A tiny "platform": sends ANY robot of the contract to a point. It never knows which kind it is."""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from nemo_interfaces.msg import NemoCommand
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class GoTo(Node):
    def __init__(self):
        super().__init__('go_to')
        self.robot = self.declare_parameter('robot', 'nemo1').value
        self.goal = (self.declare_parameter('x', 1.0).value, self.declare_parameter('y', 1.0).value)
        self.thrust = self.declare_parameter('thrust', 0.6).value         # 0 to 1, the maximum
        self.slow_down = self.declare_parameter('slow_down', 0.5).value   # m: below, less thrust
        self.tolerance = self.declare_parameter('tolerance', 0.10).value  # m
        self.timeout = self.declare_parameter('timeout', 60.0).value      # s
        self.pose, self.pose_time = None, 0.0
        self.pub = self.create_publisher(NemoCommand, f'/{self.robot}/cmd', 10)
        self.create_subscription(Odometry, f'/{self.robot}/odom', self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.pose_time = time.monotonic()

    def command(self, direction, thrust):
        msg = NemoCommand(direction=float(direction), thrust=float(thrust))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        self.pub.publish(msg)

    def halt(self):
        for _ in range(3):                               # zero thrust, a few times to be sure
            self.command(0.0, 0.0)
            time.sleep(0.05)

    def run(self):
        start = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if now - start > self.timeout:
                print('Too long, giving up. Last position:', self.pose)
                return
            if self.pose is None or now - self.pose_time > 1.0:
                self.command(0.0, 0.0)                   # blind: do not move
                continue
            x, y, _ = self.pose
            dx, dy = self.goal[0] - x, self.goal[1] - y
            distance = math.hypot(dx, dy)
            if distance < self.tolerance:
                print(f'{self.robot} arrived at x={x:.2f} y={y:.2f}')
                return
            # Head straight for the goal (map frame), with less thrust when close
            self.command(math.atan2(dy, dx), self.thrust * min(1.0, distance / self.slow_down))


def main():
    # Ctrl+C must not kill the node before it has sent zero thrust: we handle it ourselves
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GoTo()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.halt()
        rclpy.shutdown()
