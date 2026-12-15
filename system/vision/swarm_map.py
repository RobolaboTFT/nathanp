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
WHITE_TEXT_IDS = {3, 4, 5, 7, 10}  # robots whose number is written in white on the dashboard (dark color)
POOL_BGR = (255, 226, 176)        # same water color as the simulator
OUTSIDE_BGR = (70, 70, 70)        # image area outside the pool setting
WALL_BGR = (100, 90, 90)
CAMERA_WALL_BGR = (0, 140, 255)   # virtual walls on the camera image: orange, visible on the water
CAMERA_WALL_OPACITY = 0.35        # the water and the robots stay visible under them
PATH_BGR = (90, 90, 90)           # formation path A -> B and its final shape
BEHAVIOURS = ["Avoid", "Aggregate", "Disperse", "Flock"]

POSITION_FRESH_S = 1.0            # a robot not seen for longer is not drawn
SCAN_FRESH_S = 0.5                # same for its last scan and swarm node view


def _dashed_line(img, p1, p2, color, width, dash, gap):
    """Dashed line from p1 to p2, like the dashboard's target line (Tk dash=(6, 4))."""
    length = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    if length < 1:
        return
    ux, uy = (p2[0] - p1[0]) / length, (p2[1] - p1[1]) / length
    d = 0.0
    while d < length:
        e = min(d + dash, length)
        cv2.line(img, (int(p1[0] + ux * d), int(p1[1] + uy * d)), (int(p1[0] + ux * e), int(p1[1] + uy * e)),
                 color, width, cv2.LINE_AA)
        d = e + gap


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
        self.show_lidar = True   # False: only the pool, walls and robots (no lidar areas, echoes, neighbours, command)
        self.show_formation = True   # desired formation of a run in progress, from set_formation()
        self.formation: Optional[dict] = None   # FormationRunner.view(), or None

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

    def set_formation(self, view: Optional[dict]):
        """The formation run in progress (FormationRunner.view()), drawn if show_formation."""
        with self.lock:
            self.formation = view if view and view.get("running") else None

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
                if self.show_lidar and now - r.scan_time <= SCAN_FRESH_S and len(r.area) > 2:
                    cv2.fillPoly(overlay, [np.array([P(*p) for p in r.area], np.int32)], robot_bgr(i))
            img = cv2.addWeighted(overlay, 0.22, img, 0.78, 0)
            for w in self.walls:
                cv2.rectangle(img, P(w[0], w[1]), P(w[2], w[3]), WALL_BGR, -1)
            if self.show_formation and self.formation is not None:
                self._draw_formation(img, P, s)
            for i, r in self.robots.items():
                if not self.show_lidar or now - r.scan_time > SCAN_FRESH_S:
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
                if not self.show_lidar or heading is None or now - r.debug_time > SCAN_FRESH_S:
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

    def _draw_formation(self, img: np.ndarray, P, s: float):
        """Desired formation (lock held): path A -> B, the shape at B in grey, the shape where it should
        be now with each robot's place in its color, and a thin line from each robot to its place."""
        f = self.formation
        a, b = f["start"], f["end"]
        cv2.arrowedLine(img, P(*a), P(*b), PATH_BGR, 2, cv2.LINE_AA, tipLength=0.04)
        for label, p in (("A", a), ("B", b)):
            cv2.putText(img, label, (P(*p)[0] + 6, P(*p)[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        PATH_BGR, 2, cv2.LINE_AA)
        rad = max(3, int(round(self.radius * s)))
        offsets = f["offsets"]
        for ox, oy in offsets.values():                      # final shape at B
            cv2.circle(img, P(b[0] + ox, b[1] + oy), rad, PATH_BGR, 1, cv2.LINE_AA)
        cx, cy = f["center"]
        now = time.monotonic()
        for i, (ox, oy) in offsets.items():                  # shape now: each robot's place
            color = robot_bgr(i)
            place = P(cx + ox, cy + oy)
            r = self.robots.get(i)
            if r is not None and now - r.pos_time <= POSITION_FRESH_S:
                cv2.line(img, P(r.x, r.y), place, color, 1, cv2.LINE_AA)
            cv2.circle(img, place, rad, color, 2, cv2.LINE_AA)
            cv2.drawMarker(img, place, color, cv2.MARKER_CROSS, rad, 2, cv2.LINE_AA)
            cv2.putText(img, str(i), (place[0] + rad + 2, place[1] - rad), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        color, 2, cv2.LINE_AA)

    def draw_markers_on_camera(self, panel: np.ndarray, robots: Dict[int, dict]) -> np.ndarray:
        """The dashboard's video overlay on a camera panel: for each robot seen, a dot in its color with
        its number, and in POSITION mode a cross on its target with a dashed line to it.
        robots: {id: {"pos": (x, y) or None, "target": (x, y) or None}} in frame units.
        Same sizes as the dashboard (dot radius 9, cross 8, for a 640 px wide video), scaled to the panel."""
        s = min(panel.shape[1] / self.frame[0], panel.shape[0] / self.frame[1])
        P = lambda x, y: (int(round(x * s)), int(round(y * s)))
        k = panel.shape[1] / 640.0
        r, rt, w = max(3, round(9 * k)), max(3, round(8 * k)), max(1, round(2 * k))
        out = panel.copy()
        for i, m in robots.items():
            color = robot_bgr(i)
            pos, target = m.get("pos"), m.get("target")
            if target is not None:
                tx, ty = P(*target)
                if pos is not None:
                    _dashed_line(out, P(*pos), (tx, ty), color, w, 6 * k, 4 * k)
                cv2.line(out, (tx - rt, ty - rt), (tx + rt, ty + rt), color, round(3 * k), cv2.LINE_AA)
                cv2.line(out, (tx - rt, ty + rt), (tx + rt, ty - rt), color, round(3 * k), cv2.LINE_AA)
        for i, m in robots.items():
            if m.get("pos") is None:
                continue
            c = P(*m["pos"])
            cv2.circle(out, c, r, robot_bgr(i), -1, cv2.LINE_AA)
            cv2.circle(out, c, r, (0, 0, 0), 1, cv2.LINE_AA)
            label, scale = str(i), 0.45 * k
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
            cv2.putText(out, label, (c[0] - tw // 2, c[1] + th // 2), cv2.FONT_HERSHEY_SIMPLEX, scale,
                        (255, 255, 255) if i in WHITE_TEXT_IDS else (0, 0, 0), 2, cv2.LINE_AA)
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
