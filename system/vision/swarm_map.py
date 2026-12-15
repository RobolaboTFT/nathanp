"""Lidar map of the swarm: a top view drawn with the same framing as the camera (a robot at the top left
of the video is at the top left of the map), like the lidar view of the simulator (key L).

It shows the pool edges and the walls of the virtual lidar, each robot at its camera (or simulator)
position with its heading, what its lidar sees (area and echoes, from Nemo{i}/scan), the neighbours the
swarm node believes it sees and the command it sends (from Nemo{i}/swarm_debug), and the swarm settings.

Fed from the MQTT thread and the vision loop, drawn from the Tk thread: every method takes the lock.
All positions are in the dashboard frame (640x360 by default).
"""
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from core.lidar import heading_on_video

# Same colors as the robot cards of the dashboard (Tk names), in BGR
ROBOT_BGR = [(0, 255, 255), (73, 154, 238), (0, 0, 255), (255, 0, 0), (89, 89, 89),
             (0, 205, 0), (205, 0, 205), (205, 205, 0), (0, 165, 255), (205, 38, 125)]
POOL_BGR = (255, 226, 176)        # same water color as the simulator
OUTSIDE_BGR = (70, 70, 70)        # image area outside the pool setting
WALL_BGR = (100, 90, 90)
CAMERA_WALL_BGR = (0, 140, 255)   # virtual walls on the camera image: orange, visible on the water
CAMERA_WALL_OPACITY = 0.35        # the water and the robots stay visible under them
BEHAVIOURS = ["Avoid", "Aggregate", "Disperse", "Flock"]

POSITION_FRESH_S = 1.0            # a robot not seen for longer is not drawn
SCAN_FRESH_S = 0.5                # same for its last scan and swarm node view


def robot_bgr(robot_id: int) -> Tuple[int, int, int]:
    return ROBOT_BGR[(robot_id - 1) % len(ROBOT_BGR)]


@dataclass
class RobotView:
    x: float = 0.0
    y: float = 0.0
    pos_time: float = -math.inf
    compass: Optional[float] = None
    compass_up: Optional[float] = None
    state: int = 3
    echoes: List[Tuple[float, float]] = field(default_factory=list)   # absolute positions
    area: List[Tuple[float, float]] = field(default_factory=list)     # outline of what the lidar sees
    scan_time: float = -math.inf
    neighbours: List[Tuple[float, float]] = field(default_factory=list)  # [distance, bearing deg], robot frame
    cmd: Optional[Tuple[float, float]] = None                          # [direction deg, thrust], robot frame
    debug_time: float = -math.inf


class SwarmMap:
    def __init__(self, robot_ids: List[int], frame: Tuple[int, int], robot_radius: float,
                 pool: Optional[Tuple[float, float, float, float]] = None, walls: Optional[list] = None,
                 heading_sign: float = 1.0, sim: bool = False):
        self.frame = frame
        self.radius = robot_radius
        self.pool = tuple(pool) if pool else (0, 0, frame[0], frame[1])
        self.walls = [tuple(w) for w in (walls or [])]
        self.sign = heading_sign
        self.sim = sim
        self.robots: Dict[int, RobotView] = {i: RobotView() for i in robot_ids}
        self.settings = {"behaviour": None, "spacing": None, "heading": None}
        self.lock = threading.Lock()

    # ---------------------------------------------------------------- inputs
    def update_position(self, robot_id: int, x: float, y: float):
        with self.lock:
            r = self.robots.get(robot_id)
            if r is not None and x >= 0 and y >= 0:
                r.x, r.y, r.pos_time = x, y, time.monotonic()

    def update_value(self, robot_id: int, name: str, value: float):
        """Telemetry and commands seen by the dashboard: compass, state, swarm settings."""
        with self.lock:
            r = self.robots.get(robot_id)
            if r is None:
                return
            if name == "measured_orientation":
                r.compass = value
            elif name == "state":
                r.state = int(value)
            elif name == "swarm_behaviour":
                self.settings["behaviour"] = int(value)
            elif name == "swarm_spacing":
                self.settings["spacing"] = value
            elif name == "swarm_heading":
                self.settings["heading"] = value

    def set_compass_up(self, robot_id: int, value: float):
        with self.lock:
            if robot_id in self.robots:
                self.robots[robot_id].compass_up = value

    def _heading(self, r: RobotView) -> Optional[float]:
        if r.compass is None:
            return None
        return heading_on_video(r.compass, r.compass_up, self.sign, self.sim)

    def on_json(self, robot_id: int, kind: str, data: dict):
        with self.lock:
            r = self.robots.get(robot_id)
            if r is None:
                return
            now = time.monotonic()
            if kind == "swarm_debug":
                r.neighbours = [tuple(n) for n in data.get("neighbours", [])]
                r.cmd = tuple(data["cmd"]) if data.get("cmd") else None
                r.debug_time = now
                return
            heading = self._heading(r)
            if kind != "scan" or heading is None or now - r.pos_time > POSITION_FRESH_S:
                return
            # The scan is placed with the robot's pose at reception, so it stays where it was seen
            ranges, step = data.get("ranges", []), data.get("angle_increment", 0.0)
            reach_max = data.get("range_max", 0.0)
            h, a0 = math.radians(heading), data.get("angle_min", 0.0)
            echoes, area = [], []
            for k, d in enumerate(ranges):
                a = h + a0 + k * step
                reach = reach_max if d is None else d
                p = (r.x + reach * math.cos(a), r.y - reach * math.sin(a))
                area.append(p)
                if d is not None:
                    echoes.append(p)
            r.echoes, r.area, r.scan_time = echoes, area, now

    # ---------------------------------------------------------------- outputs
    def snapshot(self) -> dict:
        """State of every robot now, for the trial log (frame units, degrees)."""
        now = time.monotonic()
        with self.lock:
            robots = {}
            for i, r in self.robots.items():
                seen = now - r.pos_time <= POSITION_FRESH_S
                fresh_debug = now - r.debug_time <= SCAN_FRESH_S
                robots[i] = {
                    "x": round(r.x, 1) if seen else None, "y": round(r.y, 1) if seen else None,
                    "compass": None if r.compass is None else round(r.compass, 1),
                    "heading_video": None if self._heading(r) is None else round(self._heading(r), 1),
                    "state": r.state,
                    "cmd": list(r.cmd) if fresh_debug and r.cmd else None,
                    "neighbours": [list(n) for n in r.neighbours] if fresh_debug else None,
                }
            return {"settings": dict(self.settings), "robots": robots}

    def render(self, width: int, height: int, recording_since: Optional[float] = None) -> np.ndarray:
        """The map as a BGR image of width x height (same aspect ratio as the frame)."""
        s = min(width / self.frame[0], height / self.frame[1])
        P = lambda x, y: (int(round(x * s)), int(round(y * s)))
        img = np.full((height, width, 3), OUTSIDE_BGR, np.uint8)
        left, top, right, bottom = self.pool
        cv2.rectangle(img, P(left, top), P(right, bottom), POOL_BGR, -1)
        now = time.monotonic()
        with self.lock:
            # Lidar areas of all robots, blended once
            overlay = img.copy()
            for i, r in self.robots.items():
                if now - r.scan_time <= SCAN_FRESH_S and len(r.area) > 2:
                    cv2.fillPoly(overlay, [np.array([P(*p) for p in r.area], np.int32)], robot_bgr(i))
            img = cv2.addWeighted(overlay, 0.22, img, 0.78, 0)
            for w in self.walls:
                cv2.rectangle(img, P(w[0], w[1]), P(w[2], w[3]), WALL_BGR, -1)
            for i, r in self.robots.items():
                if now - r.scan_time > SCAN_FRESH_S:
                    continue
                dot = tuple(int(c * 0.6) for c in robot_bgr(i))
                for p in r.echoes:
                    cv2.circle(img, P(*p), 2, dot, -1, cv2.LINE_AA)
            for i, r in self.robots.items():
                if now - r.pos_time > POSITION_FRESH_S:
                    continue
                color = robot_bgr(i)
                c = P(r.x, r.y)
                rad = max(3, int(round(self.radius * s)))
                heading = self._heading(r)
                cv2.circle(img, c, rad, color, -1, cv2.LINE_AA)
                cv2.circle(img, c, rad + 1, (0, 0, 0), 1, cv2.LINE_AA)
                if heading is not None:
                    h = math.radians(heading)
                    cv2.line(img, c, P(r.x + self.radius * math.cos(h), r.y - self.radius * math.sin(h)),
                             (0, 0, 255), 2, cv2.LINE_AA)
                label = str(i)
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
                cv2.putText(img, label, (c[0] - tw // 2, c[1] + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 0, 0), 1, cv2.LINE_AA)
                if heading is None or now - r.debug_time > SCAN_FRESH_S:
                    continue
                h = math.radians(heading)
                ring = tuple(int(v * 0.6) for v in color)
                for d, b in r.neighbours:     # where this robot believes its neighbours are
                    a = h + math.radians(b)
                    cv2.circle(img, P(r.x + d * math.cos(a), r.y - d * math.sin(a)), rad + 4, ring, 2, cv2.LINE_AA)
                if r.cmd and r.cmd[1] > 0.02:  # command of the swarm node: direction and thrust
                    a = h + math.radians(r.cmd[0])
                    length = self.radius * (1.0 + 2.5 * r.cmd[1])
                    cv2.arrowedLine(img, c, P(r.x + length * math.cos(a), r.y - length * math.sin(a)),
                                    (40, 40, 40), 2, cv2.LINE_AA, tipLength=0.3)
            settings = dict(self.settings)
        self._draw_header(img, settings, recording_since)
        return img

    def draw_walls_on_camera(self, panel: np.ndarray) -> np.ndarray:
        """The virtual lidar's walls over a camera panel (from place_in_panel), where the robots believe
        they are: same scale as render(). Only the part inside the pool, the one the lidar sees.
        Returns a new image: the panel is not modified."""
        s = min(panel.shape[1] / self.frame[0], panel.shape[0] / self.frame[1])
        P = lambda x, y: (int(round(x * s)), int(round(y * s)))
        left, top, right, bottom = self.pool
        visible = [(max(l, left), max(t, top), min(r, right), min(b, bottom)) for l, t, r, b in self.walls]
        visible = [w for w in visible if w[0] < w[2] and w[1] < w[3]]
        overlay = panel.copy()
        for w in visible:
            cv2.rectangle(overlay, P(w[0], w[1]), P(w[2], w[3]), CAMERA_WALL_BGR, -1)
        out = cv2.addWeighted(overlay, CAMERA_WALL_OPACITY, panel, 1.0 - CAMERA_WALL_OPACITY, 0)
        for w in visible:
            cv2.rectangle(out, P(w[0], w[1]), P(w[2], w[3]), CAMERA_WALL_BGR, 2, cv2.LINE_AA)
        return out

    def _draw_header(self, img: np.ndarray, settings: dict, recording_since: Optional[float]):
        b = settings.get("behaviour")
        parts = [time.strftime("%H:%M:%S"),
                 f"behaviour: {BEHAVIOURS[b] if b is not None and 0 <= b < len(BEHAVIOURS) else '-'}"]
        if settings.get("spacing") is not None:
            parts.append(f"spacing {settings['spacing']:.0f}")
        if b == 3 and settings.get("heading") is not None:
            parts.append(f"heading {settings['heading']:.0f} deg")
        text = "   ".join(parts)
        cv2.rectangle(img, (0, 0), (img.shape[1], 24), (30, 30, 30), -1)
        cv2.putText(img, text, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA)
        if recording_since is not None:
            t = int(time.monotonic() - recording_since)
            rec = f"REC {t // 60:02d}:{t % 60:02d}"
            cv2.circle(img, (img.shape[1] - 95, 12), 6, (0, 0, 220), -1, cv2.LINE_AA)
            cv2.putText(img, rec, (img.shape[1] - 82, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA)
