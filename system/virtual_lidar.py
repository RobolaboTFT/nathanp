"""Virtual lidar: emulates a 2D lidar on every robot from the camera, while the robots have no real lidar.

The dashboard publishes the position of each robot found by the vision module (YOLO) on
Nemo{i}/x_pos and Nemo{i}/y_pos (camera px), and each robot publishes its compass heading on
Nemo{i}/measured_orientation. From those, this program casts the rays of a lidar placed on each
robot (same ray casting as the simulator, core/lidar.py) against the pool edges, the walls set in
config.json and the other detected robots, and publishes Nemo{i}/scan in the same format as a real
lidar would. swarm_node.py then uses these scans without knowing where they come from.

When a real lidar is mounted on a robot, this program is simply not run for it any more.

Heading on the video. A lidar turns with its robot, so each robot's heading in the image is needed,
while the compass gives a magnetic heading that also drifts from one session to the next (the parts
inside the robot move). At the start of each session, the dashboard's "Motor 1 up" button sends, for
each robot, its compass value while its motor 1 points to the top of the video, on Nemo{i}/compass_up.
Then:   heading on the video = heading_sign x (compass - compass_up)    (0 = right, counterclockwise)
The heading is the robot frame's x axis (where direction 0 pushes), 90° clockwise from motor 1:
with motor 1 up, direction 0 goes to the right (core/lidar.py, FRONT_WITH_MOTOR1_UP).
A robot without a compass_up for this session gets no scan, so it does not move in swarm mode.

Usage:  started by main.py, or by hand: python3 virtual_lidar.py
        --sim  rehearsal with "simulation.py --no-lidar": the simulated compass already gives the heading
               on the video (no compass_up needed), and the simulator's walls are added.
        --no-wall  no wall at all (neither config.json's nor the simulator's): only the pool edges.

Settings (config.json, key "virtual_lidar", all optional, camera px and degrees):
  "pool": [left, top, right, bottom]     edges of the pool in the image (default: the whole frame)
  "walls": [[left, top, right, bottom]]  obstacles in the pool (default: none)
  "rate_hz": 10, "rays": 360, "max_range": 266.67 (the simulated lidar's 400 px)
  "heading_sign": 1 or -1                +1 if the compass angle grows counterclockwise on the video
The robot radius comes from the "swarm" key, the same one as swarm_node.py.
"""
import json
import logging
import math
import sys
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import paho.mqtt.client as mqtt

from core.lidar import cast_scan, heading_on_video, scan_message
from core.helpers import exit_if_orphaned
from core.robot import robot_ids_from_config

logger = logging.getLogger("virtual_lidar")

OWN_POSITION_TIMEOUT_S = 0.5   # the robot's own position older than this: no scan (it then stops, see swarm_node.py)
OTHER_POSITION_TIMEOUT_S = 1.0 # another robot not seen for longer than this is no longer an obstacle
HEADING_TIMEOUT_S = 0.5
STATUS_PERIOD_S = 5.0


@dataclass
class Tracked:
    x: float = 0.0
    y: float = 0.0
    pos_time: float = -math.inf
    scanned_pos_time: float = -math.inf  # pos_time of the position the last scan was built from
    scan_time: float = -math.inf         # when the last scan was sent
    pending_x: Optional[float] = None   # x_pos waits for its y_pos (they are published as a pair)
    compass: float = 0.0
    compass_time: float = -math.inf
    compass_up: Optional[float] = None  # compass value with motor 1 to the top of the video (this session)


class VirtualLidar:
    """MQTT-independent core: handle_message() with each incoming message, scans(now) at the lidar rate.
    Time is passed in, so tests can run it with a simulated clock."""

    def __init__(self, robot_ids: List[int], frame: Tuple[int, int], robot_radius: float, settings: dict,
                 default_max_range: float = 400 * 640 / 960, sim_compass: bool = False):
        self.robots: Dict[int, Tracked] = {i: Tracked() for i in robot_ids}
        self.pool = tuple(settings.get("pool", (0, 0, frame[0], frame[1])))
        self.walls = [tuple(w) for w in settings.get("walls", [])]
        self.rays = int(settings.get("rays", 360))
        self.max_range = float(settings.get("max_range", default_max_range))
        self.rate_hz = float(settings.get("rate_hz", 10))
        self.sign = 1.0 if settings.get("heading_sign", 1) >= 0 else -1.0
        self.sim_compass = sim_compass   # simulator: the compass IS the heading on the video
        self.radius = robot_radius
        self.sent = 0

    def topics(self) -> List[str]:
        return [f"Nemo{i}/{n}" for i in self.robots for n in ("x_pos", "y_pos", "measured_orientation", "compass_up")]

    def handle_message(self, topic: str, payload: bytes, now: float):
        parts = topic.split("/")
        if len(parts) != 2 or not parts[0].startswith("Nemo") or not parts[0][4:].isdigit():
            return
        r = self.robots.get(int(parts[0][4:]))
        if r is None:
            return
        try:
            value = float(payload)
        except ValueError:
            return
        if parts[1] == "x_pos":
            r.pending_x = value
        elif parts[1] == "y_pos" and r.pending_x is not None:
            if r.pending_x >= 0 and value >= 0:   # -1 = not detected
                r.x, r.y, r.pos_time = r.pending_x, value, now
            r.pending_x = None
        elif parts[1] == "measured_orientation":
            r.compass, r.compass_time = value, now
        elif parts[1] == "compass_up":
            r.compass_up = value % 360

    def heading_on_video(self, robot_id: int) -> Optional[float]:
        """Heading of the robot in the image (0 = to the right, counterclockwise) from its compass,
        or None while its compass_up reference is not set for this session."""
        r = self.robots[robot_id]
        return heading_on_video(r.compass, r.compass_up, self.sign, self.sim_compass)

    def scans(self, now: float) -> List[Tuple[str, str]]:
        """One scan per robot whose position and compass are fresh, as (topic, payload).
        Only from a NEW camera position: the camera gives one every ~0.28 s, so at 10 Hz two scans
        out of three would repeat the same one, and the swarm node, which measures speeds between
        scans, would see zero then three times the real speed (spikes in its damping and wall brake)."""
        out = []
        for i, r in self.robots.items():
            heading = self.heading_on_video(i)
            if heading is None or now - r.pos_time > OWN_POSITION_TIMEOUT_S or now - r.compass_time > HEADING_TIMEOUT_S:
                continue
            if r.pos_time <= r.scanned_pos_time:
                continue   # no new camera position since the last scan
            if now - r.scan_time < 0.95 / self.rate_hz:
                continue   # at most rate_hz scans per second, like a real lidar (and the simulated one)
            r.scanned_pos_time, r.scan_time = r.pos_time, now
            left, top, right, bottom = self.pool
            origin = (min(max(r.x, left), right), min(max(r.y, top), bottom))
            others = [(o.x, o.y) for j, o in self.robots.items()
                      if j != i and now - o.pos_time <= OTHER_POSITION_TIMEOUT_S]
            ranges = cast_scan(origin, heading, self.pool, self.walls, others,
                               self.radius, self.rays, self.max_range)
            out.append((f"Nemo{i}/scan", scan_message(ranges, self.max_range)))
        self.sent += len(out)
        return out

    def status(self, now: float) -> str:
        rows = []
        for i, r in self.robots.items():
            pos = "no position" if now - r.pos_time > OWN_POSITION_TIMEOUT_S else f"({r.x:.0f}, {r.y:.0f})"
            heading = self.heading_on_video(i)
            head = ("no compass" if now - r.compass_time > HEADING_TIMEOUT_S else
                    "no motor-1-up reference" if heading is None else f"{heading:.0f}°")
            rows.append(f"Nemo{i} {pos} {head}")
        return " | ".join(rows)


def lidar_from_config(config: dict, sim: bool = False, walls: bool = True) -> VirtualLidar:
    frame = config.get("frame", {})
    frame_size = (frame.get("width", 640), frame.get("height", 360))
    swarm = config.get("swarm", {})
    # Same robot size as swarm_node.py: its radius in brain units, converted to camera px
    k = swarm.get("brain_per_scan_unit", 960 / frame_size[0])
    radius = swarm.get("robot_radius", 25.0) / k
    if sim:
        import simulation   # rehearsal: the simulated robots keep their own size, not the real robots'
        radius = simulation.ROBOT_RADIUS * simulation.FRAME_W / simulation.WIDTH
    # Default range: the simulated lidar's 400 px, in camera px
    lidar = VirtualLidar(robot_ids_from_config(config), frame_size, radius, config.get("virtual_lidar", {}),
                         default_max_range=400 / k, sim_compass=sim)
    if sim:
        # Rehearsal with "simulation.py --no-lidar": add the simulator's walls (camera px) unless
        # config.json already has them
        import simulation
        kx, ky = simulation.FRAME_W / simulation.WIDTH, simulation.FRAME_H / simulation.HEIGHT
        for w in simulation.WALLS:
            wall = (w.left * kx, w.top * ky, w.right * kx, w.bottom * ky)
            if not any(all(abs(a - b) < 0.5 for a, b in zip(wall, old)) for old in lidar.walls):
                lidar.walls.append(wall)
    if not walls:
        lidar.walls = []
    return lidar


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    try:
        with open("config.json") as f:
            config = json.load(f)
    except (OSError, ValueError):
        config = {}
    lidar = lidar_from_config(config, sim="--sim" in sys.argv, walls="--no-wall" not in sys.argv)
    network = config.get("network", {})
    broker, port = network.get("broker_ip", "localhost"), network.get("broker_port", 1883)

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    lock = threading.Lock()

    def on_connect(c, userdata, flags, reason_code, properties):
        logger.info(f"Connected to MQTT broker {broker}:{port} ({reason_code}). Pool {lidar.pool}, "
                    f"{len(lidar.walls)} walls, robot radius {lidar.radius:.1f} px, heading on video = "
                    + ("simulated compass" if lidar.sim_compass else
                       f"{'+' if lidar.sign > 0 else '-'}(compass - compass_up of each robot), 0 = right with motor 1 up"))
        for t in lidar.topics():
            c.subscribe(t)

    def on_message(c, userdata, msg):
        with lock:
            lidar.handle_message(msg.topic, msg.payload, time.monotonic())

    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(broker, port, 60)
    except OSError as e:
        logger.error(f"Cannot reach the MQTT broker {broker}:{port}: {e}")
        sys.exit(1)
    client.loop_start()

    # Checked every 20 ms, so a new camera position is turned into a scan within 20 ms (scans() keeps
    # at most rate_hz scans per second per robot)
    period, next_tick, next_status = 0.02, time.monotonic(), time.monotonic() + 2
    try:
        while True:
            exit_if_orphaned()   # started by the dashboard, which is gone
            now = time.monotonic()
            with lock:
                scans = lidar.scans(now)
                summary = lidar.status(now) if now >= next_status else None
            for topic, payload in scans:
                client.publish(topic, payload)
            if summary:
                logger.info(summary)
                next_status = now + STATUS_PERIOD_S
            next_tick += period
            time.sleep(max(0.0, next_tick - time.monotonic()))
    except KeyboardInterrupt:
        logger.info("Stopped.")
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
