"""Swarm node: the lidar swarm brain of every robot, run on the PC.

Each robot (simulated or real) publishes its lidar scan (Nemo{i}/scan) and its compass heading
(Nemo{i}/measured_orientation). For every robot in the SWARM state (5), this node runs the on-board
logic of core/swarm.py on those two inputs only, and sends back Nemo{i}/swarm_cmd = "direction_deg,thrust"
(direction in the robot frame, 0 = heading, counterclockwise; thrust 0..1), which the robot applies.
The node never sees any position: it only receives what a robot can measure itself.
The compass is turned into the heading on the video with the session's "Motor 1 up" reference
(Nemo{i}/compass_up), so that all robots share one fixed frame: flock heading 0 = right of the pool.

The same node drives the simulator and the real robots, so what works in simulation runs unchanged in the pool.

Usage:  python3 swarm_node.py            (next to the dashboard and the simulator or the real robots)
"""
import json
import logging
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import paho.mqtt.client as mqtt

from core.robot import ControlState, robot_ids_from_config
from core.helpers import exit_if_orphaned
from core.lidar import heading_on_video
from core.swarm import SwarmBrain, SwarmParams, perceive

logger = logging.getLogger("swarm_node")

CONTROL_HZ = 20          # swarm commands per second and per robot (the robot drops them after 1.5 s)
SCAN_STALE_S = 0.8       # no scan for this long: stop sending commands (the robot then stops by itself).
                         # Above two camera periods (0.28 s): one missed detection does not stop the robot
HEADING_STALE_S = 0.5    # same for the compass heading
STATUS_PERIOD_S = 5.0    # console summary

# Units. The gains of core/swarm.py are tuned in "brain units" = simulator px (pool 960 px wide, robot
# radius 25). Scans and the dashboard spacing arrive in camera px, converted with BRAIN_PER_SCAN_UNIT.
# For the real robots, these two settings (config.json, key "swarm") are the ones to calibrate in metres.
DEFAULT_ROBOT_RADIUS = 25.0   # the simulator's robots (simulation.ROBOT_RADIUS): always used with --sim


@dataclass
class RobotLink:
    """What the node knows about one robot: its inputs, its settings and its brain."""
    robot_id: int
    brain: SwarmBrain
    state: int = int(ControlState.STOP)
    heading: Optional[float] = None    # degrees, heading on the video (0 = right, counterclockwise)
    heading_time: float = -math.inf
    compass: Optional[float] = None    # raw compass reading
    compass_up: Optional[float] = None # compass value with motor 1 up this session ("Motor 1 up")
    scan_time: float = -math.inf
    params: SwarmParams = field(default_factory=SwarmParams)
    neighbours: int = 0
    last_cmd: Optional[Tuple[float, float]] = None
    cmd_time: float = -math.inf        # when the last command was computed (for the brain's output filter)


class SwarmNode:
    """MQTT-independent core: handle_message() with each incoming message, step() at CONTROL_HZ.
    Time is passed in, so tests can run it with simulated time."""

    def __init__(self, robot_ids: List[int], brain_per_scan_unit: float, robot_radius: float,
                 thrust_offset_deg: Optional[Dict[int, float]] = None, heading_sign: float = 1.0,
                 sim: bool = False):
        self.k = brain_per_scan_unit
        self.radius = robot_radius
        self.robots: Dict[int, RobotLink] = {i: RobotLink(i, SwarmBrain(robot_radius)) for i in robot_ids}
        # Real robots: small correction between the direction asked for and the one really travelled
        # (degrees, counterclockwise), left after the convention of core/lidar.py: thruster asymmetry,
        # imprecise "Motor 1 up". The swarm command is open loop, with no camera feedback to correct it
        # (state 2 has one). 0 in the simulator.
        self.thrust_offset = {i: (thrust_offset_deg or {}).get(i, 0.0) for i in robot_ids}
        # The brain's fixed frame is the VIDEO frame, the same for every robot, so the flock heading
        # (0 = right of the pool) means the same direction for all of them. A raw compass frame would
        # differ per robot (each compass reads differently) and is not the video's.
        self.heading_sign = 1.0 if heading_sign >= 0 else -1.0
        self.sim = sim   # simulator: the compass already gives the heading on the video

    def topics(self) -> List[str]:
        names = ("scan", "measured_orientation", "compass_up", "state", "swarm_behaviour", "swarm_spacing",
                 "swarm_heading")
        return [f"Nemo{i}/{n}" for i in self.robots for n in names]

    def handle_message(self, topic: str, payload: bytes, now: float):
        parts = topic.split("/")
        if len(parts) != 2 or not parts[0].startswith("Nemo") or not parts[0][4:].isdigit():
            return
        link = self.robots.get(int(parts[0][4:]))
        if link is None:
            return
        name = parts[1]
        try:
            if name == "scan":
                self._on_scan(link, json.loads(payload), now)
                return
            value = float(payload)
        except (ValueError, TypeError, KeyError) as e:
            logger.debug(f"Ignored {topic}: {e}")
            return
        if name == "measured_orientation":
            link.compass, link.heading_time = value, now
            self._update_heading(link)
        elif name == "compass_up":
            link.compass_up = value % 360
            self._update_heading(link)
        elif name == "state":
            if int(value) == ControlState.SWARM and link.state != ControlState.SWARM:
                link.brain = SwarmBrain(self.radius)   # fresh start: forget old neighbours
                link.scan_time = -math.inf
            link.state = int(value)
        elif name == "swarm_behaviour":
            link.params.behaviour = int(value)
        elif name == "swarm_spacing":
            link.params.spacing = value * self.k
        elif name == "swarm_heading":
            link.params.heading = value % 360

    def _update_heading(self, link: RobotLink):
        """Heading on the video from the compass (None until the robot has its Motor 1 up reference)."""
        if link.compass is not None:
            link.heading = heading_on_video(link.compass, link.compass_up, self.heading_sign, self.sim)

    def _on_scan(self, link: RobotLink, scan: dict, now: float):
        if link.heading is None or now - link.heading_time > HEADING_STALE_S:
            return  # a scan cannot be placed in the fixed frame without a fresh heading (and Motor 1 up)
        ranges = [None if r is None else r * self.k for r in scan["ranges"]]
        perception = perceive(ranges, scan["angle_increment"], self.radius, scan.get("angle_min", 0.0))
        dt = now - link.scan_time if math.isfinite(link.scan_time) else 0.0
        link.brain.on_scan(perception, link.heading, dt)
        link.scan_time = now
        link.neighbours = len(perception.neighbours)

    def step(self, now: float) -> List[Tuple[str, str]]:
        """Commands to publish now: one per robot in SWARM state whose inputs are fresh. A robot with
        stale inputs gets nothing, so it stops by itself after its timeout."""
        out = []
        for link in self.robots.values():
            if link.state != ControlState.SWARM:
                continue
            if (link.heading is None or now - link.scan_time > SCAN_STALE_S
                    or now - link.heading_time > HEADING_STALE_S):
                link.last_cmd = None
                link.cmd_time = -math.inf
                continue
            # dt for the brain's output filter; a gap (stale inputs, first command) restarts it unfiltered
            dt = now - link.cmd_time if now - link.cmd_time < 0.5 else 0.0
            link.cmd_time = now
            direction, thrust = link.brain.command(link.params, link.heading, dt)
            link.last_cmd = (math.degrees(direction) % 360, thrust)   # wanted direction (map and log)
            sent = (link.last_cmd[0] - self.thrust_offset[link.robot_id]) % 360
            out.append((f"Nemo{link.robot_id}/swarm_cmd", f"{sent:.1f},{thrust:.3f}"))
        return out

    def debug(self) -> List[Tuple[str, str]]:
        """What each robot in SWARM state believes, for the dashboard's lidar map and the trial log:
        neighbours [distance, bearing in degrees] in the robot frame (scan units, 0 = heading,
        counterclockwise) and the last command [direction in degrees, thrust], on Nemo{i}/swarm_debug."""
        out = []
        for link in self.robots.values():
            if link.state != ControlState.SWARM or link.heading is None:
                continue
            h = math.radians(link.heading)
            neighbours = []
            for t in link.brain.tracker.neighbours():
                # compass frame -> robot frame (rotation by -heading), brain units -> scan units
                x = (math.cos(h) * t.x + math.sin(h) * t.y) / self.k
                y = (-math.sin(h) * t.x + math.cos(h) * t.y) / self.k
                neighbours.append([round(math.hypot(x, y), 1), round(math.degrees(math.atan2(y, x)) % 360, 1)])
            cmd = None if link.last_cmd is None else [round(link.last_cmd[0], 1), round(link.last_cmd[1], 3)]
            out.append((f"Nemo{link.robot_id}/swarm_debug", json.dumps({"neighbours": neighbours, "cmd": cmd})))
        return out

    def status(self) -> str:
        rows = []
        for link in self.robots.values():
            if link.state != ControlState.SWARM:
                continue
            cmd = "no command (stale inputs)" if link.last_cmd is None else \
                f"dir {link.last_cmd[0]:5.1f}°, thrust {link.last_cmd[1]:.2f}"
            rows.append(f"Nemo{link.robot_id}: {link.neighbours} neighbours, {cmd}")
        return " | ".join(rows) or "no robot in swarm mode"


def thrust_offsets_from_config(swarm_cfg: dict, robot_ids: List[int]) -> Dict[int, float]:
    """"thrust_offset_deg": one number for every robot, or {"Nemo3": -100, "default": -115}.
    Measured with estimate_thrust_offset.py on a trial log."""
    value = swarm_cfg.get("thrust_offset_deg", 0.0)
    if isinstance(value, dict):
        default = float(value.get("default", 0.0))
        return {i: float(value.get(f"Nemo{i}", value.get(str(i), default))) for i in robot_ids}
    return {i: float(value) for i in robot_ids}


def node_from_config(config: dict, sim: bool = False) -> SwarmNode:
    frame_w = config.get("frame", {}).get("width", 640)
    swarm_cfg = config.get("swarm", {})
    ids = robot_ids_from_config(config)
    return SwarmNode(ids,
                     brain_per_scan_unit=swarm_cfg.get("brain_per_scan_unit", 960 / frame_w),
                     # config.json's radius is the real robots' (thrusters included); the simulated ones keep theirs
                     robot_radius=DEFAULT_ROBOT_RADIUS if sim else swarm_cfg.get("robot_radius", DEFAULT_ROBOT_RADIUS),
                     thrust_offset_deg=None if sim else thrust_offsets_from_config(swarm_cfg, ids),
                     heading_sign=config.get("virtual_lidar", {}).get("heading_sign", 1), sim=sim)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    try:
        with open("config.json") as f:
            config = json.load(f)
    except (OSError, ValueError):
        config = {}
    node = node_from_config(config, sim="--sim" in sys.argv)
    if any(node.thrust_offset.values()):
        logger.info(f"Thrust direction offsets (deg): {node.thrust_offset}")
    network = config.get("network", {})
    broker, port = network.get("broker_ip", "localhost"), network.get("broker_port", 1883)

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    # Messages arrive on the MQTT thread; the node is only touched by one thread at a time
    lock = threading.Lock()

    def on_connect(c, userdata, flags, reason_code, properties):
        logger.info(f"Connected to MQTT broker {broker}:{port} ({reason_code}), robots {list(node.robots)}")
        for t in node.topics():
            c.subscribe(t)

    def on_message(c, userdata, msg):
        with lock:
            node.handle_message(msg.topic, msg.payload, time.monotonic())

    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(broker, port, 60)
    except OSError as e:
        logger.error(f"Cannot reach the MQTT broker {broker}:{port}: {e}")
        sys.exit(1)
    client.loop_start()

    period, next_tick, next_status, tick = 1.0 / CONTROL_HZ, time.monotonic(), time.monotonic(), 0
    try:
        while True:
            exit_if_orphaned()   # started by the dashboard, which is gone
            now = time.monotonic()
            with lock:
                commands = node.step(now)
                tick += 1
                if tick % 2 == 0:   # 10 Hz is enough for the map
                    commands += node.debug()
                summary = node.status() if now >= next_status else None
            for topic, payload in commands:
                client.publish(topic, payload)
            if summary:
                logger.info(summary)
                next_status = now + STATUS_PERIOD_S
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        logger.info("Stopped: robots in swarm mode stop by themselves within their command timeout.")
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
