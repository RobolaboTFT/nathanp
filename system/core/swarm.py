"""On-robot swarm logic: everything here only uses what a real Nemo would have on board,
its own lidar scan and its own compass. No absolute position, no information about the others.

Frame used everywhere in this file: the robot's own frame, x pointing along its heading,
y to its left, angles counterclockwise from the heading (same as the lidar rays).
Distances are in the unit of the scan (simulator px for now).
"""
import bisect
import math
from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Optional, Tuple

# --- Clustering of the scan ---
CLUSTER_JUMP = 12.0     # two consecutive echoes farther apart than this belong to different objects
MAX_MISSING_RAYS = 1    # rays without echo tolerated inside one object (dropouts)

# --- Recognising a robot: an arc of a circle of the robot radius ---
ROBOT_FIT_TOLERANCE = 6.0   # an object up to the robot diameter + this wide can be a robot
ROBOT_FIT_MAX_RMS = 1.6     # echoes must lie on a circle of the robot radius within this (~1.6 x lidar noise)
ROBOT_MIN_ECHOES = 5        # a circle fits any 3 or 4 echoes: too few to tell a robot from a wall corner
MERGE_DISTANCE_FACTOR = 1.0 # two detections closer than radius * this are the same robot
MIN_BULGE_SHARE = 0.5       # the arc must bulge at least half as much as a robot of that width would
MIN_BULGE = 1.0             # and at least this much (above the lidar range noise)


@dataclass
class Neighbour:
    distance: float   # to the neighbour's center
    bearing: float    # radians, robot frame (0 = straight ahead, positive = to the left)

    @property
    def xy(self) -> Tuple[float, float]:
        return self.distance * math.cos(self.bearing), self.distance * math.sin(self.bearing)


@dataclass
class Perception:
    neighbours: List[Neighbour] = field(default_factory=list)
    obstacles: List[Tuple[float, float]] = field(default_factory=list)  # echoes that are not robots (walls, edges)


def scan_to_points(ranges: List[Optional[float]], angle_increment: float, angle_min: float = 0.0):
    """Echo positions in the robot frame, index-aligned with the rays (None where no echo)."""
    points = []
    for k, d in enumerate(ranges):
        if d is None:
            points.append(None)
        else:
            a = angle_min + k * angle_increment
            points.append((d * math.cos(a), d * math.sin(a)))
    return points


def cluster_scan(points) -> List[List[Tuple[float, float]]]:
    """Splits the echoes of one turn into objects: consecutive echoes close to each other.
    The scan is circular, so an object crossing ray 0 is joined back together."""
    n = len(points)
    if not any(points):
        return []
    # Start right after a gap so no object is cut by the start of the list
    start = next((k for k in range(n) if points[k] is None or
                  _far(points[k - 1], points[k])), 0)
    clusters, current, missing, last = [], [], 0, None
    for i in range(n):
        p = points[(start + i) % n]
        if p is None:
            missing += 1
            if missing > MAX_MISSING_RAYS and current:
                clusters.append(current)
                current, last = [], None
            continue
        if last is not None and _far(last, p, missing):
            clusters.append(current)
            current = []
        current.append(p)
        last, missing = p, 0
    if current:
        clusters.append(current)
    return clusters


def _far(p, q, missing=0):
    if p is None or q is None:
        return True
    # A skipped ray is allowed to stretch the gap a bit
    return math.hypot(p[0] - q[0], p[1] - q[1]) > CLUSTER_JUMP * (1 + missing)


def fit_robot(cluster, robot_radius: float) -> Optional[Neighbour]:
    """Returns the neighbour if the echoes look like the visible side of a robot, else None.
    Three checks: not wider than a robot, round (not a flat piece of wall), and lying on a circle
    of the robot radius (not a wall corner)."""
    if len(cluster) < ROBOT_MIN_ECHOES:
        return None
    (x0, y0), (x1, y1) = cluster[0], cluster[-1]
    chord = math.hypot(x1 - x0, y1 - y0)
    if chord > 2 * robot_radius + ROBOT_FIT_TOLERANCE:
        return None  # wider than a robot
    if not _bulges_like_a_robot(cluster, chord, robot_radius):
        return None  # flat: a piece of wall
    # First guess: behind the closest echo, one radius farther along the mean direction
    sx = sum(math.cos(math.atan2(y, x)) for x, y in cluster)
    sy = sum(math.sin(math.atan2(y, x)) for x, y in cluster)
    bearing = math.atan2(sy, sx)
    closest = min(math.hypot(x, y) for x, y in cluster)
    cx, cy, rms = _fit_circle(cluster, (closest + robot_radius) * math.cos(bearing),
                              (closest + robot_radius) * math.sin(bearing), robot_radius)
    if rms > ROBOT_FIT_MAX_RMS:
        return None  # not round enough: a wall corner or two objects touching
    return Neighbour(math.hypot(cx, cy), math.atan2(cy, cx))


def _fit_circle(points, cx: float, cy: float, radius: float, iterations: int = 8):
    """Least-squares center of a circle of known radius through the points (Gauss-Newton),
    starting from (cx, cy). Returns the center and the RMS distance of the points to the circle."""
    for _ in range(iterations):
        a = b = c = gx = gy = 0.0
        for x, y in points:
            dx, dy = cx - x, cy - y
            d = math.hypot(dx, dy) or 1e-9
            jx, jy, r = dx / d, dy / d, d - radius
            a += jx * jx; b += jx * jy; c += jy * jy
            gx += jx * r; gy += jy * r
        det = a * c - b * b
        if abs(det) < 1e-9:
            break
        step_x, step_y = (c * gx - b * gy) / det, (a * gy - b * gx) / det
        cx, cy = cx - step_x, cy - step_y
        if step_x * step_x + step_y * step_y < 1e-4:
            break
    rms = math.sqrt(sum((math.hypot(x - cx, y - cy) - radius) ** 2 for x, y in points) / len(points))
    return cx, cy, rms


def _bulges_like_a_robot(cluster, chord: float, robot_radius: float) -> bool:
    """The visible side of a robot is round, so its middle comes closer to the lidar than the line
    joining its two ends. A piece of wall is flat. Compares the mean bulge of the echoes with what an
    arc of a robot of this width would give (2/3 of its sagitta), with a floor above the range noise."""
    if chord < 1e-6 or len(cluster) < 3:
        return False
    (x0, y0), (x1, y1) = cluster[0], cluster[-1]
    nx, ny = -(y1 - y0) / chord, (x1 - x0) / chord     # unit normal of the chord
    if nx * -x0 + ny * -y0 < 0:                         # make it point toward the lidar (origin)
        nx, ny = -nx, -ny
    inner = cluster[1:-1]
    bulge = sum((x - x0) * nx + (y - y0) * ny for x, y in inner) / len(inner)
    half = min(chord / 2, robot_radius)
    sagitta = robot_radius - math.sqrt(robot_radius ** 2 - half ** 2)
    return bulge >= max(MIN_BULGE_SHARE * (2 / 3) * sagitta, MIN_BULGE)


def perceive(ranges: List[Optional[float]], angle_increment: float, robot_radius: float,
             angle_min: float = 0.0) -> Perception:
    """From one lidar turn to: which robots are around (distance, bearing) and which echoes are obstacles."""
    out = Perception()
    for cluster in cluster_scan(scan_to_points(ranges, angle_increment, angle_min)):
        robot = fit_robot(cluster, robot_radius)
        if robot is None:
            out.obstacles.extend(cluster)
            continue
        # A dropout can split one robot into two arcs: keep a single detection
        for other in out.neighbours:
            ox, oy = other.xy
            rx, ry = robot.xy
            if math.hypot(ox - rx, oy - ry) < robot_radius * MERGE_DISTANCE_FACTOR:
                break
        else:
            out.neighbours.append(robot)
    return out


# =====================================================================================
# Behaviours
# =====================================================================================
# The robot cannot measure its own speed or position, but by following its neighbours from one
# scan to the next it gets their position AND speed relative to itself. Both are expressed in a
# frame that does not turn with the robot ("compass frame": axes fixed to north, thanks to the
# compass), so a rotation of the robot is not mistaken for a motion of the neighbours.

class Behaviour(IntEnum):
    AVOID = 0       # stay still, only move away from anything too close
    AGGREGATE = 1   # gather and hold a spacing with the neighbours (lattice)
    DISPERSE = 2    # spread out: push neighbours away up to a large spacing (area coverage)
    FLOCK = 3       # aggregate + match the neighbours' speed + travel together toward a compass heading


@dataclass
class SwarmParams:
    behaviour: int = Behaviour.AVOID
    spacing: float = 90.0        # wanted center-to-center distance between neighbours (aggregate, flock, disperse)
    heading: float = 0.0         # degrees, compass frame: travel direction of the flock


# --- Gains (thrust 1 = full power at the dashboard Level) ---
SAFE_DISTANCE = 30.0     # free space wanted between the hull and any obstacle or robot
K_OBSTACLE = 1.0         # thrust away from an obstacle touching the hull (fades to 0 at SAFE_DISTANCE)
K_SPACING = 0.012        # thrust per px of spacing error (spring between neighbours)
MAX_SPACING_ERROR = 60.0 # px, a far neighbour does not pull harder than this
K_DAMPING = 0.010        # thrust per px/s of approach speed along the line between two robots
K_ALIGN = 0.002          # flock: thrust per px/s of relative speed (match the neighbours' velocity). 0.006 until
                         # 2026-11-27: all robots already share the heading (compass), so alignment mostly added noise
K_MIGRATION = 0.55       # flock: constant thrust toward the flock heading (0.35 until 2026-11-27: the real
                         # robots only used ~0.2 of thrust toward the heading, the rest went into the social forces)
NEIGHBOUR_RANGE = 250.0  # px, farther neighbours are ignored (local rules only)
SPRING_RANGE = 1.3       # the spacing spring only links neighbours closer than spacing * this (lattice):
                         # pulling on every visible robot would squeeze the group tighter than the spacing
K_COHESION = 0.15        # weak constant pull toward neighbours beyond the spring range, so groups still merge
# Walls: the robot cannot measure its speed, but a wall does not move, so how fast it gets closer
# IS the robot's approach speed toward it. Measured per direction (compass-frame sector).
WALL_SECTORS = 24        # 15° sectors
BRAKE_DISTANCE = 120.0   # px of free space: closer walls are watched for approach speed
K_WALL_BRAKE = 0.02      # thrust per px/s of approach speed toward a close wall
WALL_SPEED_DEADBAND = 12.0 # px/s, slower approaches are noise. With the virtual lidar the camera gives ~1 camera px
                          # = 1.5 px of noise every ~0.12 s: ~15 px/s of noise on one raw measurement, more than
                          # the real robots' speed (~10 px/s). After the filter below it drops to a few px/s.
WALL_SPEED_TAU = 0.5     # s, time constant of the low-pass filter on the approach speeds
# Flock: finding an opening. When a wall blocks the way toward the flock heading, the robot looks
# in its scan for the closest direction to the heading through which it fits PAST the wall's plane
# (a door), and migrates that way. A flat wall offers no such direction, so the flock still stops there.
# Without it, the flock only drifts along the wall to the door by chance: fine at simulator speed,
# minutes for the slower real robots.
OPENING_LOOKAHEAD = 200.0  # px, a wall farther than this along the heading does not trigger the search
OPENING_MAX_ANGLE = 75.0   # degrees, widest detour from the heading
OPENING_STEP = 5.0         # degrees between tested directions
OPENING_MARGIN = 8.0       # px of side clearance on top of the robot radius
OPENING_DEPTH = 50.0       # px, the free path must reach this far beyond the blocking wall's plane
# When no direction from where the robot stands gets through (it is off to the side of the door: a door
# of 150 px seen at 60° is only 75 px wide, less than the robot needs), it slides along the wall to the
# closest point facing the door, then goes straight through. Without it a robot beside the door pushed
# into the wall and waited for noise to move it (Nemo4 stuck ~100 s at the door post, 2026-11-23).
OPENING_SLIDE_RANGE = 300.0  # px, farthest sideways shift looked at
OPENING_SLIDE_STEP = 6.0     # px between tested shifts
OPENING_STANDOFF = 60.0      # px, distance to the wall kept while sliding (center to wall)
# Flock: the neighbours may slow a robot down but not pull it backwards against the migration.
# The spacing spring (up to K_SPACING x MAX_SPACING_ERROR = 0.72) is stronger than the migration
# (0.55): neighbours stuck behind a wall would pull the robot already in the door back to them.
# Their pull opposite to the travel direction is capped below the migration, so the robot keeps a
# small net advance and the group can stretch into a line through a narrow passage.
# The hull safety (a neighbour too close ahead) is never capped.
MAX_BACK_PULL = 0.8 * K_MIGRATION
# Command output. The thrust vector is low-pass filtered in the fixed (compass) frame before being sent:
# what is left of the scan noise would otherwise flip the direction from one command to the next. Each
# flip reverses some thrusters, and the firmware's reversal guard then holds them at neutral (ramp down
# + REVERSE_PAUSE_MS): ~2 reversals per second and per robot in the pool trials of 2026-11-23.
COMMAND_TAU = 0.3        # s, time constant of the filter (the real robots take ~1.5 s to reach their speed)
MIN_THRUST = 0.06        # below this, send 0: the direction of a tiny vector is noise and would reverse thrusters


@dataclass
class Track:
    """A neighbour followed across scans, in the compass frame relative to the robot."""
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    seen: int = 1     # scans in a row where it was detected
    missed: int = 0   # scans in a row where it was not


class NeighbourTracker:
    """Matches the neighbours of each new scan with those of the previous one (nearest within a gate)
    and estimates their relative speed. A neighbour lost for a scan or two is kept and extrapolated."""
    GATE = 30.0        # px, farthest a neighbour can move between two scans and still be matched
    MAX_MISSED = 2     # scans before a lost neighbour is forgotten
    SPEED_TAU = 0.5    # s, time constant of the low-pass filter on the speeds. Speeds come from differences of
                       # positions between scans: 1.5 px of noise over ~0.12 s is ~15 px/s, more than the real
                       # robots' speed. Unfiltered, the damping and alignment turned that noise into commands
                       # changing direction every scan (pool trials of 2026-11-23).

    def __init__(self):
        self.tracks: List[Track] = []

    def update(self, detections: List[Tuple[float, float]], dt: float):
        pairs = sorted(((math.hypot(t.x - x, t.y - y), i, j)
                        for i, t in enumerate(self.tracks) for j, (x, y) in enumerate(detections)))
        used_t, used_d = set(), set()
        for dist, i, j in pairs:
            if dist > self.GATE or i in used_t or j in used_d:
                continue
            used_t.add(i); used_d.add(j)
            t, (x, y) = self.tracks[i], detections[j]
            if dt > 0:
                vx, vy = (x - t.x) / dt, (y - t.y) / dt
                k = 1.0 - math.exp(-dt / self.SPEED_TAU) if t.seen > 1 else 0.5
                t.vx, t.vy = t.vx + k * (vx - t.vx), t.vy + k * (vy - t.vy)
            t.x, t.y, t.seen, t.missed = x, y, t.seen + 1, 0
        for i, t in enumerate(self.tracks):
            if i not in used_t:
                t.missed += 1
                t.seen = 0
                t.x += t.vx * dt
                t.y += t.vy * dt
        self.tracks = [t for t in self.tracks if t.missed <= self.MAX_MISSED]
        self.tracks += [Track(x, y) for j, (x, y) in enumerate(detections) if j not in used_d]

    def neighbours(self) -> List[Track]:
        """Neighbours currently in sight (not the extrapolated ones)."""
        return [t for t in self.tracks if t.missed == 0]


class SwarmBrain:
    """The on-board swarm controller of one robot. Inputs: its scans and its compass, nothing else.
    on_scan() is called at the lidar rate, command() at the control rate."""

    def __init__(self, robot_radius: float):
        self.robot_radius = robot_radius
        self.tracker = NeighbourTracker()
        self.obstacles_compass: List[Tuple[float, float]] = []
        self.walls = {}          # sector -> (distance to the closest echo, unit vector toward it)
        self.wall_approach = {}  # sector -> approach speed (px/s, > 0 = getting closer), filtered
        self.smoothed = (0.0, 0.0)  # filtered thrust vector, compass frame

    def on_scan(self, perception: Perception, heading_deg: float, dt: float):
        """New lidar turn: everything goes to the compass frame (rotation by the compass heading)."""
        c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
        rot = lambda x, y: (c * x - s * y, s * x + c * y)
        self.tracker.update([rot(*n.xy) for n in perception.neighbours], dt)
        self.obstacles_compass = [rot(x, y) for x, y in perception.obstacles]
        self._update_walls(dt)

    def _update_walls(self, dt: float):
        """Closest echo per compass sector, and how fast it gets closer since the previous scan."""
        walls = {}
        for x, y in self.obstacles_compass:
            d = math.hypot(x, y)
            if d < 1e-6:
                continue
            k = int((math.atan2(y, x) % (2 * math.pi)) / (2 * math.pi) * WALL_SECTORS) % WALL_SECTORS
            if k not in walls or d < walls[k][0]:
                walls[k] = (d, (x / d, y / d))
        approach = {}
        for k, (d, u) in walls.items():
            if k in self.walls and dt > 0:
                measured = (self.walls[k][0] - d) / dt
                old = self.wall_approach.get(k)
                approach[k] = measured * 0.5 if old is None else \
                    old + (1.0 - math.exp(-dt / WALL_SPEED_TAU)) * (measured - old)
        self.walls, self.wall_approach = walls, approach

    def command(self, params: SwarmParams, heading_deg: float, dt: float = 0.0) -> Tuple[float, float]:
        """Returns (direction in radians in the robot frame, thrust 0..1).
        dt: time since the previous command, for the output filter (0 = no filtering)."""
        fx, fy = self._obstacle_force()
        travel = self._opening(math.radians(params.heading)) if params.behaviour == Behaviour.FLOCK else None
        nfx, nfy = self._neighbour_force(params, travel)
        fx, fy = fx + nfx, fy + nfy
        if params.behaviour == Behaviour.FLOCK:
            mx, my = self._migration(travel)
            fx, fy = fx + mx, fy + my
        bx, by = self._wall_brake()
        fx, fy = fx + bx, fy + by
        n = math.hypot(fx, fy)
        if n > 1.0:
            fx, fy = fx / n, fy / n      # saturate before filtering, as the robot will
        if dt > 0:
            a = 1.0 - math.exp(-dt / COMMAND_TAU)
            sx, sy = self.smoothed
            fx, fy = sx + a * (fx - sx), sy + a * (fy - sy)
        self.smoothed = (fx, fy)
        thrust = math.hypot(fx, fy)
        if thrust < MIN_THRUST:
            return 0.0, 0.0
        # Compass frame -> robot frame
        return math.atan2(fy, fx) - math.radians(heading_deg), min(1.0, thrust)

    def _migration(self, h: float) -> Tuple[float, float]:
        """Constant pull along h (radians, compass frame: the flock heading or the opening found toward
        it, see _opening), minus its part
        going into a close wall in the way (fully removed at contact): the flock stops at a wall instead
        of being pushed into it. Walls beside the path (the posts of a door being crossed) do not count."""
        cx, cy = math.cos(h), math.sin(h)
        mx, my = K_MIGRATION * cx, K_MIGRATION * cy
        half_width = self.robot_radius + OPENING_MARGIN
        for d, (ux, uy) in self.walls.values():
            gap = d - self.robot_radius
            into = mx * ux + my * uy
            in_the_way = abs(d * (ux * cy - uy * cx)) < half_width
            if gap < BRAKE_DISTANCE and into > 0 and in_the_way:
                w = 1.0 - max(gap, 0.0) / BRAKE_DISTANCE
                mx, my = mx - w * into * ux, my - w * into * uy
        return mx, my

    def _free_length(self, ux: float, uy: float, neighbours: bool = True) -> float:
        """How far the robot can travel along the unit direction (ux, uy) before its hull meets an
        obstacle echo or (if `neighbours`) a neighbour. inf if nothing is in the way. Neighbours count
        when looking for an opening because they hide what is behind them: a wall in their shadow
        would otherwise look like an opening."""
        half_width = self.robot_radius + OPENING_MARGIN
        free = math.inf
        for x, y in self.obstacles_compass:
            along = x * ux + y * uy
            if along > 0 and abs(x * uy - y * ux) < half_width:
                free = min(free, along)
        for t in (self.tracker.neighbours() if neighbours else ()):
            along = t.x * ux + t.y * uy
            if along > 0 and abs(t.x * uy - t.y * ux) < half_width + self.robot_radius:
                free = min(free, max(0.0, along - self.robot_radius))
        return free

    def _slide(self, h: float, blocked: float) -> Optional[float]:
        """Direction (radians, compass frame) toward the closest point, shifted sideways from the robot,
        from which the straight path along h leads past the blocking wall; None if there is none in range.
        The robot keeps OPENING_STANDOFF from the wall while it slides."""
        cx, cy = math.cos(h), math.sin(h)
        nx, ny = -cy, cx                                    # sideways (left of the heading)
        half_width = self.robot_radius + OPENING_MARGIN
        needed = blocked + OPENING_DEPTH
        # Echoes in the heading frame: one pass, then every tested shift is a bisect
        ahead = []                                          # sideways position of echoes in the way ahead
        room = {1: OPENING_SLIDE_RANGE, -1: OPENING_SLIDE_RANGE}   # free sideways travel on each side
        for x, y in self.obstacles_compass:
            along, lateral = x * cx + y * cy, x * nx + y * ny
            if 0 < along < needed:
                ahead.append(lateral)
            if abs(along) < half_width and lateral != 0:    # the way sideways (pool edge, another wall)
                side = 1 if lateral > 0 else -1
                room[side] = min(room[side], abs(lateral) - half_width)
        ahead.sort()
        steps = int(OPENING_SLIDE_RANGE / OPENING_SLIDE_STEP)
        for k in range(1, steps + 1):
            for side in (1, -1):
                shift = side * k * OPENING_SLIDE_STEP
                if abs(shift) > room[side]:
                    continue
                i = bisect.bisect_right(ahead, shift - half_width)
                if i < len(ahead) and ahead[i] < shift + half_width:
                    continue                                # wall ahead of that point
                forward = max(0.0, blocked - OPENING_STANDOFF)
                return math.atan2(ny * shift + cy * forward, nx * shift + cx * forward)
        return None

    def _opening(self, h: float) -> float:
        """Migration direction (radians, compass frame): the heading, or, when a wall closer than
        OPENING_LOOKAHEAD blocks it, the direction closest to it that leads past that wall's plane,
        or else the way along the wall to the point facing an opening (_slide)."""
        # Only a wall triggers the search (a neighbour ahead moves out of the way by itself)
        blocked = self._free_length(math.cos(h), math.sin(h), neighbours=False)
        if blocked > OPENING_LOOKAHEAD:
            return h
        steps = int(OPENING_MAX_ANGLE / OPENING_STEP)
        for k in range(1, steps + 1):
            delta = math.radians(k * OPENING_STEP)
            # Through a flat wall at `blocked` ahead, a path at angle delta is cut at blocked / cos(delta)
            needed = blocked / math.cos(delta) + OPENING_DEPTH
            for a in (h + delta, h - delta):
                if self._free_length(math.cos(a), math.sin(a)) >= needed:
                    return a
        slide = self._slide(h, blocked)
        return h if slide is None else slide

    def _wall_brake(self) -> Tuple[float, float]:
        """Brakes when a close wall gets closer: thrust away from it, proportional to the approach speed.
        Only the sectors holding the closest point of a wall (a local minimum of distance over the
        sectors) count: there, the distance shrinks exactly at the robot's approach speed. In the other
        sectors the closest echo slides along the wall seen at an angle, and its distance changes several
        times faster than the robot moves; summing them gave brakes of full thrust at walking pace."""
        bx = by = 0.0
        far = (math.inf, None)
        for k, speed in self.wall_approach.items():
            d, (ux, uy) = self.walls[k]
            if d > self.walls.get((k - 1) % WALL_SECTORS, far)[0] or d > self.walls.get((k + 1) % WALL_SECTORS, far)[0]:
                continue   # not the closest point of this wall
            speed -= WALL_SPEED_DEADBAND
            if speed > 0 and d - self.robot_radius < BRAKE_DISTANCE:
                bx, by = bx - K_WALL_BRAKE * speed * ux, by - K_WALL_BRAKE * speed * uy
        n = math.hypot(bx, by)
        return (bx / n, by / n) if n > 1.0 else (bx, by)

    def _obstacle_force(self) -> Tuple[float, float]:
        """Away from walls, edges and anything not recognised as a robot (including unrecognised robots).
        Uses the strongest push, in the mean direction of all close echoes, so that a wall seen as
        many echoes does not push harder than a small object."""
        sx = sy = 0.0
        strongest = 0.0
        for x, y in self.obstacles_compass:
            d = math.hypot(x, y)
            gap = d - self.robot_radius
            if gap < SAFE_DISTANCE and d > 1e-6:
                push = 1.0 - max(gap, 0.0) / SAFE_DISTANCE
                sx -= push * x / d
                sy -= push * y / d
                strongest = max(strongest, push)
        norm = math.hypot(sx, sy)
        if norm < 1e-6:
            return 0.0, 0.0
        return K_OBSTACLE * strongest * sx / norm, K_OBSTACLE * strongest * sy / norm

    def _neighbour_force(self, params: SwarmParams, travel: Optional[float] = None) -> Tuple[float, float]:
        """Hull safety + spacing spring, damping, cohesion and alignment with the neighbours.
        travel (radians, compass frame, flock only): the migration direction; the social pull
        opposite to it is capped at MAX_BACK_PULL."""
        fx = fy = 0.0     # social forces (spring, damping, cohesion, alignment)
        sx = sy = 0.0     # hull safety
        for t in self.tracker.neighbours():
            d = math.hypot(t.x, t.y)
            if d < 1e-6 or d > NEIGHBOUR_RANGE:
                continue
            ux, uy = t.x / d, t.y / d
            closing = t.vx * ux + t.vy * uy                 # < 0: the neighbour comes closer
            # Hull safety, in every behaviour: a neighbour closer than SAFE_DISTANCE pushes like an obstacle
            gap = d - 2 * self.robot_radius
            if gap < SAFE_DISTANCE:
                push = K_OBSTACLE * (1.0 - max(gap, 0.0) / SAFE_DISTANCE)
                sx, sy = sx - push * ux, sy - push * uy
            if params.behaviour == Behaviour.AVOID:
                if gap < SAFE_DISTANCE and closing < 0:     # and brake if it is still coming
                    fx, fy = fx + K_DAMPING * closing * ux, fy + K_DAMPING * closing * uy
                continue
            if params.behaviour != Behaviour.DISPERSE and d > SPRING_RANGE * params.spacing:
                # Beyond the lattice links: weak pull, so separate groups still come together
                fx, fy = fx + K_COHESION * ux / len(self.tracker.tracks), fy + K_COHESION * uy / len(self.tracker.tracks)
                if params.behaviour == Behaviour.FLOCK:
                    fx, fy = fx + K_ALIGN * t.vx, fy + K_ALIGN * t.vy
                continue
            error = d - params.spacing                      # > 0: too far, < 0: too close
            if params.behaviour == Behaviour.DISPERSE:
                error = min(error, 0.0)                     # only push, never pull
            error = max(-params.spacing, min(MAX_SPACING_ERROR, error))
            pull = K_SPACING * error + K_DAMPING * closing  # spring + damper along the line between us
            if params.behaviour == Behaviour.DISPERSE and error == 0.0:
                pull = 0.0                                  # out of reach: no damping either
            fx, fy = fx + pull * ux, fy + pull * uy
            if params.behaviour == Behaviour.FLOCK:
                fx, fy = fx + K_ALIGN * t.vx, fy + K_ALIGN * t.vy   # match the neighbour's speed
        if travel is not None:
            cx, cy = math.cos(travel), math.sin(travel)
            along = fx * cx + fy * cy
            if along < -MAX_BACK_PULL:
                fx, fy = fx + (-MAX_BACK_PULL - along) * cx, fy + (-MAX_BACK_PULL - along) * cy
        return fx + sx, fy + sy
