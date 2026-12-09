"""Translator for ONE Nemo robot: ROS 2 on one side, MQTT on the other.

Contract: /nemoN/cmd (NemoCommand) in, /nemoN/odom (Odometry) out. Nothing else.
The adapter takes the robot over by itself as soon as it knows the robot's heading, and stops
it when it shuts down.
"""
import math
import signal
import time

import paho.mqtt.client as mqtt
import rclpy
from nav_msgs.msg import Odometry
from nemo_interfaces.msg import NemoCommand
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

STATE_STOP, STATE_SWARM = 3, 5
COMMAND_TIMEOUT = 0.5   # seconds without a command before we ask for zero thrust


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class NemoAdapter(Node):
    def __init__(self):
        super().__init__('adapter')

        def p(name, default):
            return self.declare_parameter(name, default).value

        self.robot = p('robot', 'Nemo1')                  # name used in the MQTT topics
        host = p('broker_host', 'host.docker.internal')
        port = p('broker_port', 1883)
        self.scale = p('metres_per_unit', 0.005)          # 1 camera unit, in metres
        self.frame_h = p('frame_height', 360.0)           # height of the camera frame, in units
        self.sim = p('sim', True)                         # True = simulation.py, False = real robot
        # Control parameters: from nemo_interfaces/config/nemo_params.yaml (shared with the simulator)
        self.sign = p('heading_sign', 1.0)
        offset = p('thrust_offset_deg', 0.0)
        self.offset = 0.0 if self.sim else offset         # a mounting correction: real robots only
        self.level = p('level', 30.0)                     # motor power, 0 to 100
        self.firmware = {                                 # MQTT topic -> value, sent at start
            'Kp1': p('kp1', 0.01), 'Ki1': p('ki1', 0.0), 'Kd1': p('kd1', 0.0),
            'i_term_max': p('i_term_max', 0.5), 'd_filter': p('d_filter', 0.2),
            'max_cmd': p('max_cmd', 70.0), 'slew_rate': p('slew_rate', 200.0),
            'deadband': p('deadband', 3.0), 'reverse_pause_ms': p('reverse_pause_ms', 200.0),
        }

        self.enabled = False             # True once the adapter has taken the robot over
        self.released = False            # True if someone else took it back (STOP ALL...)
        self.cmd = (0.0, 0.0)            # direction of travel (rad, map frame), thrust (0 to 1)
        self.cmd_time = -math.inf
        self.compass = None              # degrees, None until the robot sends one
        self.compass_up = None           # "Motor 1 up" reference, needed with a real robot only
        self.cap = None                  # orientation the robot holds (motor 1 up), compass degrees
        self.x = None
        ns = self.get_namespace().strip('/')
        self.base_frame = f'{ns}/base_link' if ns else 'base_link'

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(NemoCommand, 'cmd', self.on_cmd, 10)
        self.create_timer(0.05, self.control)             # 20 times per second

        self.mqtt = mqtt.Client()
        self.mqtt.on_connect = self.on_connect
        self.mqtt.on_message = self.on_mqtt
        self.mqtt.connect(host, port)
        self.mqtt.loop_start()

    # ---------- ROS 2 -> robot ----------
    def on_cmd(self, msg):
        if not (math.isfinite(msg.direction) and math.isfinite(msg.thrust)):
            self.get_logger().warning('Ignored a command that is not a number')
            return
        self.cmd = (msg.direction, min(1.0, max(0.0, msg.thrust)))
        self.cmd_time = time.monotonic()

    def start(self):
        """Takes the robot over: parameters, fixed orientation, zero thrust, command mode."""
        self.cmd, self.cmd_time = (0.0, 0.0), -math.inf
        # Body orientation is fixed: motor 1 towards the top of the pool (yaw = 0 in map).
        # Real robot: the compass reading saved as "Motor 1 up". simulation.py: compass 0.
        self.cap = 0.0 if self.sim else self.compass_up
        for name, value in self.firmware.items():
            self.send(name, value)
        self.send('level', self.level)
        self.send('desired_orientation', round(self.cap, 1))
        self.send('swarm_cmd', '0.0,0.000')
        self.send('state', STATE_SWARM)
        self.enabled = True
        self.get_logger().info(f'{self.robot} taken over, following cmd')

    def halt(self):
        self.enabled = False
        self.send('state', STATE_STOP)

    def control(self):
        if not self.enabled:
            # Start by ourselves once the heading is known (robot on, "Motor 1 up" set)
            if not self.released and self.yaw() is not None:
                self.start()
            return
        direction, thrust = self.cmd
        yaw = self.yaw()
        if time.monotonic() - self.cmd_time > COMMAND_TIMEOUT or yaw is None:
            direction, thrust, yaw = 0.0, 0.0, 0.0
        # The command is in the map frame, the robot wants it in its own frame (degrees,
        # counterclockwise): subtract the robot's current orientation
        local = (math.degrees(direction - yaw) - self.offset) % 360.0
        self.send('swarm_cmd', f'{local:.1f},{thrust:.3f}')

    def send(self, name, value):
        self.mqtt.publish(f'{self.robot}/{name}', str(value))

    # ---------- robot -> ROS 2 ----------
    def on_connect(self, client, userdata, flags, rc):
        for name in ('x_pos', 'y_pos', 'measured_orientation', 'compass_up', 'state'):
            client.subscribe(f'{self.robot}/{name}')
        self.get_logger().info(f'Connected to the MQTT broker, adapter ready for {self.robot}')

    def on_mqtt(self, client, userdata, msg):
        name = msg.topic.split('/')[1]
        try:
            value = float(msg.payload)
        except ValueError as error:
            self.get_logger().warning(f'Ignored {msg.topic}: {error}')
            return
        if name == 'measured_orientation':
            self.compass = value
        elif name == 'compass_up':
            self.compass_up = value
        elif name == 'state' and int(value) != STATE_SWARM and self.enabled:
            # Someone else (STOP ALL...) took the robot back: leave it until the adapter restarts
            self.enabled, self.released = False, True
            self.get_logger().warning(f'{self.robot} taken back (state {int(value)}), cmd ignored')
        elif name == 'x_pos':
            self.x = value               # x comes first, then y: the pair is one position
        elif name == 'y_pos' and self.x is not None:
            self.publish_odom(self.x, value)

    def compass_sign(self):
        return 1.0 if self.sim else self.sign

    def yaw(self):
        """Heading in radians, 0 = right of the pool, counterclockwise. None if unknown."""
        if self.compass is None or (not self.sim and self.compass_up is None):
            return None
        zero = 0.0 if self.sim else self.compass_up
        return math.radians(wrap180(self.compass_sign() * (self.compass - zero)))

    def publish_odom(self, x, y):
        yaw = self.yaw()
        if yaw is None:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = x * self.scale
        msg.pose.pose.position.y = (self.frame_h - y) * self.scale   # image y points down
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom_pub.publish(msg)


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # We handle Ctrl+C ourselves: ROS 2 must stay alive until the robot has received its stop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NemoAdapter()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # a second Ctrl+C must not cut the stop
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if node.enabled:
            node.halt()
            time.sleep(0.3)                             # leave MQTT the time to send it
        node.mqtt.disconnect()
        node.mqtt.loop_stop()
        rclpy.shutdown()
