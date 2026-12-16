"""Moving formation, driven from the camera positions (centralized).

A formation is a template (the places of the robots around a center) carried by a virtual center that
travels in a straight line from A to B. Each robot is given one place once, then follows
center + its place with the position control it already has (state POSITION). The shape and the
distances between robots are those of the template, as long as every robot keeps up: the center slows
down, and stops, when the robot farthest from its place falls behind.

Pure logic: no MQTT, no Tkinter. The caller gives the camera positions and the time step, and sends
the targets it gets back.

Frame: the video one (camera px, x to the right, y DOWN). Angles in degrees, counterclockwise on the
video, 0 = right (same as the swarm heading). Templates are written in the formation's own frame:
u = forward (travel direction), v = to its left.
"""
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import linear_sum_assignment

Point = Tuple[float, float]

TEMPLATE_NAMES = ("triangle", "line", "column", "v", "circle", "grid")


# =====================================================================================
# Templates
# =====================================================================================

def make_template(name: str, n: int, spacing: float) -> List[Point]:
    """Places of n robots, (u forward, v left), centered on their centroid.
    spacing = distance between neighbouring robots along the shape.

    triangle: pointing forward. The 3 corners, the other robots spread over the sides, one more per
              side in turn (back side first): n=5 -> corners + middle of the back and of one other side
              (side 2 x spacing); n=6 -> corners + the 3 middles. When the sides do not hold the same
              number of robots (n=4, 5, 7...), the steps on the emptier sides are longer than spacing.
    line:     side by side, across the travel direction.
    column:   one behind the other.
    v:        apex in front, two arms going back 30 degrees each side of the travel axis
              (the first two robots behind the apex are spacing apart too).
    circle:   evenly on a circle (neighbours spacing apart).
    grid:     rows of ceil(sqrt(n)) across, the last row centered.
    """
    if n < 1:
        raise ValueError("a formation needs at least one robot")
    if spacing <= 0:
        raise ValueError("spacing must be positive")
    if name == "line":
        pts = [(0.0, (i - (n - 1) / 2) * spacing) for i in range(n)]
    elif name == "column":
        pts = [(-(i - (n - 1) / 2) * spacing, 0.0) for i in range(n)]
    elif name == "triangle":
        pts = _triangle(n, spacing)
    elif name == "v":
        pts = [(0.0, 0.0)]
        for i in range(1, n):
            k = (i + 1) // 2                       # rank on its arm
            side = 1 if i % 2 else -1              # left, right, left...
            pts.append((-k * spacing * math.cos(math.radians(30)),
                        side * k * spacing * math.sin(math.radians(30))))
    elif name == "circle":
        if n == 1:
            pts = [(0.0, 0.0)]
        else:
            r = spacing / (2 * math.sin(math.pi / n))   # chord between neighbours = spacing
            pts = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    elif name == "grid":
        cols = math.ceil(math.sqrt(n))
        pts = []
        for i in range(n):
            row, col = divmod(i, cols)
            in_row = min(cols, n - row * cols)
            pts.append((-row * spacing, (col - (in_row - 1) / 2) * spacing))
    else:
        raise ValueError(f"unknown formation '{name}', expected one of {TEMPLATE_NAMES}")
    return _centered(pts)


def _triangle(n: int, spacing: float) -> List[Point]:
    if n <= 2:
        return make_template("line", n, spacing)
    # Robots added on each side (back, left, right, back...), the side split in equal steps
    extra = [0, 0, 0]
    for i in range(n - 3):
        extra[i % 3] += 1
    side = (max(extra) + 1) * spacing
    h = side * math.sqrt(3) / 2
    apex, back_left, back_right = (h, 0.0), (0.0, side / 2), (0.0, -side / 2)
    # back side first, then the left side, then the right side
    sides = [(back_left, back_right), (apex, back_left), (back_right, apex)]
    pts = [apex, back_left, back_right]
    for (a, b), k in zip(sides, extra):
        for j in range(1, k + 1):
            t = j / (k + 1)
            pts.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return pts


def _centered(pts: List[Point]) -> List[Point]:
    cu = sum(p[0] for p in pts) / len(pts)
    cv = sum(p[1] for p in pts) / len(pts)
    return [(u - cu, v - cv) for u, v in pts]


def place_template(template: Sequence[Point], center: Point, orientation_deg: float) -> List[Point]:
    """Template places on the video: forward = orientation_deg (counterclockwise on the video, y down)."""
    a = math.radians(orientation_deg)
    fx, fy = math.cos(a), -math.sin(a)        # forward on the video
    lx, ly = -math.sin(a), -math.cos(a)       # left of forward on the video
    return [(center[0] + u * fx + v * lx, center[1] + u * fy + v * ly) for u, v in template]


def template_radius(template: Sequence[Point]) -> float:
    """Distance from the center to the farthest place."""
    return max(math.hypot(u, v) for u, v in template)


# =====================================================================================
# Assignment
# =====================================================================================

def assign(positions: Dict[int, Point], targets: Sequence[Point]) -> Dict[int, int]:
    """{robot_id: index of its target}, minimizing the sum of squared distances (Hungarian).
    Squared distances keep the robots' order: straight paths taken together do not cross."""
    ids = list(positions)
    if len(ids) != len(targets):
        raise ValueError(f"{len(ids)} robots for {len(targets)} places")
    cost = np.array([[(positions[r][0] - tx) ** 2 + (positions[r][1] - ty) ** 2 for tx, ty in targets]
                     for r in ids])
    rows, cols = linear_sum_assignment(cost)
    return {ids[i]: int(j) for i, j in zip(rows, cols)}


def shape_targets(shape: str, spacing: float, center: Point, orientation_deg: float,
                  positions: Dict[int, Point]) -> Dict[int, Point]:
    """Fixed shape: the places of the template centered on `center`, one per robot of `positions`,
    given by the Hungarian assignment. {robot_id: (x, y)}."""
    places = place_template(make_template(shape, len(positions), spacing), center, orientation_deg)
    return {r: places[j] for r, j in assign(positions, places).items()}


# =====================================================================================
# Checking the path
# =====================================================================================

def check_path(template: Sequence[Point], start: Point, end: Point, orientation_deg: float,
               pool: Tuple[float, float, float, float],
               walls: Sequence[Tuple[float, float, float, float]] = (),
               margin: float = 30.0) -> List[str]:
    """Problems with carrying the formation from start to end ([] = fine).
    pool and walls: (x0, y0, x1, y1) rectangles on the video (as in config.json "virtual_lidar").
    margin: room kept around each robot center (its radius + a little)."""
    problems = []
    x0, y0, x1, y1 = pool
    a = place_template(template, start, orientation_deg)
    b = place_template(template, end, orientation_deg)
    for k, (p, q) in enumerate(zip(a, b)):
        for name, pt in (("start", p), ("end", q)):
            if not (x0 + margin <= pt[0] <= x1 - margin and y0 + margin <= pt[1] <= y1 - margin):
                problems.append(f"place {k + 1} is too close to the pool edge at the {name}")
        for w in walls:
            inflated = (min(w[0], w[2]) - margin, min(w[1], w[3]) - margin,
                        max(w[0], w[2]) + margin, max(w[1], w[3]) + margin)
            if _segment_hits_box(p, q, inflated):
                problems.append(f"place {k + 1} runs into the wall {tuple(round(c) for c in w)}")
                break
    return problems


def _segment_hits_box(p: Point, q: Point, box: Tuple[float, float, float, float]) -> bool:
    """Slab test: does the segment p-q cross the rectangle?"""
    t0, t1 = 0.0, 1.0
    for axis in (0, 1):
        d = q[axis] - p[axis]
        lo, hi = box[axis], box[axis + 2]
        if abs(d) < 1e-12:
            if not lo <= p[axis] <= hi:
                return False
            continue
        ta, tb = (lo - p[axis]) / d, (hi - p[axis]) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


# =====================================================================================
# Controller
# =====================================================================================

class Phase(Enum):
    ASSEMBLE = "assemble"   # going to the places around the start point
    MOVE = "move"           # the center travels from start to end
    DONE = "done"           # arrived, the places are held


@dataclass
class FormationParams:
    """Camera px and seconds. Defaults for the real robots (~7 camera px/s at full level)."""
    v_max: float = 6.0              # px/s, top speed of the center
    accel: float = 3.0              # px/s², speeding up and slowing down of the center
    error_ok: float = 15.0          # px, below this shape error the center goes at full speed...
    error_stop: float = 40.0        # px, ...and above this one it stops (linear in between)
    assemble_tol: float = 15.0      # px, every robot this close to its place...
    assemble_hold_s: float = 3.0    # ...for this long ends the assembly
    # Lenient assembly (off by default, the "Assembly lenient" box of the tab; can be switched
    # during a run). Strict: the raw error of every robot <= assemble_tol for assemble_hold_s. Lenient:
    lenient: bool = False
    assemble_filter_s: float = 2.0  # s, each robot's error smoothed over about this long (a robot circling
                                    # 10-20 px around its place is "there")
    assemble_timeout_s: float = 45.0  # s, after this long assembling...
    assemble_tol_late: float = 25.0   # px, ...this looser tolerance is enough (a robot that stays a bit off
                                      # its place must not block the run: the move then slows on the error)
    lead_s: float = 0.0             # s, targets published this far ahead along the travel (lag of the
                                    # proportional position control on a moving target; tune in the pool)


@dataclass
class FormationStatus:
    phase: Phase
    targets: Dict[int, Point]       # what to send to each robot
    center: Point
    speed: float                    # px/s, current speed of the center
    progress: float                 # 0..1 along start -> end
    error: float                    # px, largest distance robot - place (inf if a robot is missing)
    errors: Dict[int, float] = field(default_factory=dict)
    missing: List[int] = field(default_factory=list)   # robots without a position this step


class FormationController:
    """One run: assemble at start, carry the shape to end, hold it there.

    ctrl = FormationController(template, start, end, orientation_deg, positions)
    every camera period: status = ctrl.step(positions, dt); send status.targets.
    A robot whose position is None (not detected) freezes the center until it is back."""

    def __init__(self, template: Sequence[Point], start: Point, end: Point, orientation_deg: float,
                 positions: Dict[int, Point], params: Optional[FormationParams] = None):
        self.template = list(template)
        self.start, self.end = start, end
        self.orientation_deg = orientation_deg
        self.params = params or FormationParams()
        self.length = math.hypot(end[0] - start[0], end[1] - start[1])
        self.direction = ((end[0] - start[0]) / self.length, (end[1] - start[1]) / self.length) \
            if self.length > 1e-9 else (0.0, 0.0)
        places = place_template(self.template, (0.0, 0.0), orientation_deg)
        start_places = [(start[0] + x, start[1] + y) for x, y in places]
        # Assigned once, kept for the whole run: robots never swap places on the way
        self.assignment = assign(positions, start_places)
        self.offsets = {r: places[j] for r, j in self.assignment.items()}
        self.phase = Phase.ASSEMBLE
        self.s = 0.0           # distance travelled by the center
        self.speed = 0.0
        self._settled_s = 0.0  # time spent with every robot within the assembly tolerance
        self._assemble_t = 0.0  # time spent assembling
        self._smoothed: Dict[int, float] = {}   # per-robot error, smoothed over assemble_filter_s
        self.lenient = self.params.lenient       # can be changed during the run

    def center(self) -> Point:
        return (self.start[0] + self.s * self.direction[0], self.start[1] + self.s * self.direction[1])

    def step(self, positions: Dict[int, Optional[Point]], dt: float) -> FormationStatus:
        p = self.params
        cx, cy = self.center()
        errors, missing = {}, []
        for r, (ox, oy) in self.offsets.items():
            pos = positions.get(r)
            if pos is None:
                missing.append(r)
            else:
                errors[r] = math.hypot(pos[0] - (cx + ox), pos[1] - (cy + oy))
        error = math.inf if missing else max(errors.values(), default=0.0)

        if self.phase == Phase.ASSEMBLE:
            self._assemble_t += dt
            smoothed = self._smoothed_error(errors, missing, dt)   # kept up to date even when strict
            if self.lenient:
                tol = p.assemble_tol if self._assemble_t < p.assemble_timeout_s else p.assemble_tol_late
                settled = smoothed <= tol
            else:
                settled = error <= p.assemble_tol
            self._settled_s = self._settled_s + dt if settled else 0.0
            if self._settled_s >= p.assemble_hold_s:
                self.phase = Phase.MOVE if self.length > 1e-9 else Phase.DONE

        elif self.phase == Phase.MOVE:
            # Wanted speed: limited by the shape error, and by the distance left (stop at end)
            if error <= p.error_ok:
                factor = 1.0
            else:
                factor = max(0.0, (p.error_stop - error) / (p.error_stop - p.error_ok))
            remaining = self.length - self.s
            wanted = min(p.v_max * factor, math.sqrt(2 * p.accel * max(remaining, 0.0)))
            # Speeding up is limited; slowing down is not (a robot falling behind must stop the center now)
            self.speed = min(wanted, self.speed + p.accel * dt)
            self.s = min(self.length, self.s + self.speed * dt)
            if self.length - self.s < 0.5:
                self.s, self.speed, self.phase = self.length, 0.0, Phase.DONE
            cx, cy = self.center()

        lead = self.speed * p.lead_s if self.phase == Phase.MOVE else 0.0
        tx, ty = cx + lead * self.direction[0], cy + lead * self.direction[1]
        targets = {r: (tx + ox, ty + oy) for r, (ox, oy) in self.offsets.items()}
        return FormationStatus(self.phase, targets, (cx, cy), self.speed,
                               self.s / self.length if self.length > 1e-9 else 1.0,
                               error, errors, missing)

    def _smoothed_error(self, errors: Dict[int, float], missing: List[int], dt: float) -> float:
        """Largest per-robot error after a first-order low-pass of time constant assemble_filter_s
        (inf while a robot is missing). The camera position of a moving robot jitters and the position
        control circles around the place: the raw error crosses any tolerance often."""
        tau = self.params.assemble_filter_s
        a = 1.0 if tau <= 0 else 1.0 - math.exp(-max(dt, 0.0) / tau)
        for r, e in errors.items():
            prev = self._smoothed.get(r)
            self._smoothed[r] = e if prev is None else prev + a * (e - prev)
        if missing:
            return math.inf
        return max((self._smoothed[r] for r in errors), default=0.0)
