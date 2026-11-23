"""2D lidar by ray casting, shared by the simulator and the virtual lidar (camera positions).

Coordinates are image-like: x to the right, y DOWN (pixels of the simulator or of the camera).
Angles are counterclockwise as seen on the image, 0 = to the right, like the robot heading in the
simulator: a direction a is the vector (cos a, -sin a).
A scan has `rays` ranges, ray k pointing at heading + k * 360 / rays degrees; None = no echo.
"""
import json
import math
import random
from typing import List, Optional, Sequence, Tuple

Rect = Tuple[float, float, float, float]   # left, top, right, bottom


def ray_box_exit(ox: float, oy: float, dx: float, dy: float, box: Rect) -> float:
    """Distance from a point inside the box to its edge along the unit direction (dx, dy)."""
    left, top, right, bottom = box
    tx = (right - ox) / dx if dx > 0 else ((left - ox) / dx if dx < 0 else math.inf)
    ty = (bottom - oy) / dy if dy > 0 else ((top - oy) / dy if dy < 0 else math.inf)
    return max(0.0, min(tx, ty))


def ray_rect(ox: float, oy: float, dx: float, dy: float, rect: Rect) -> Optional[float]:
    """Distance to the first face of an axis-aligned rectangle hit by the ray, or None (slab method)."""
    left, top, right, bottom = rect
    tmin, tmax = 0.0, math.inf
    for o, d, lo, hi in ((ox, dx, left, right), (oy, dy, top, bottom)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax:
            return None
    return tmin


def ray_circle(ox: float, oy: float, dx: float, dy: float, cx: float, cy: float, radius: float) -> Optional[float]:
    """Distance to the first point of a circle hit by the ray, or None (also None if the origin is inside)."""
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - radius * radius)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else None


def cast_scan(origin: Tuple[float, float], heading_deg: float, pool: Rect, walls: Sequence[Rect],
              robots: Sequence[Tuple[float, float]], robot_radius: float, rays: int, max_range: float,
              noise_std: float = 0.0, dropout: float = 0.0) -> List[Optional[float]]:
    """One full turn of a lidar at `origin`: it sees the pool edges, the walls and the robots
    (discs of robot_radius; do not include the robot carrying the lidar)."""
    ox, oy = origin
    heading = math.radians(heading_deg)
    ranges = []
    for k in range(rays):
        a = heading + 2 * math.pi * k / rays
        dx, dy = math.cos(a), -math.sin(a)   # y axis points down
        t = ray_box_exit(ox, oy, dx, dy, pool)
        for wall in walls:
            hit = ray_rect(ox, oy, dx, dy, wall)
            if hit is not None and hit < t:
                t = hit
        for cx, cy in robots:
            hit = ray_circle(ox, oy, dx, dy, cx, cy, robot_radius)
            if hit is not None and hit < t:
                t = hit
        if t > max_range or (dropout > 0 and random.random() < dropout):
            ranges.append(None)
        else:
            ranges.append(max(0.0, t + random.gauss(0.0, noise_std)) if noise_std > 0 else t)
    return ranges


# Direction on the video (0 = right, counterclockwise) of the robot frame's x axis, i.e. where
# direction 0 of the motor mixing pushes, when motor 1 points to the top of the video. Observed in
# DIRECTION mode on the real robots: direction 0 with motor 1 up goes to the RIGHT of the pool, so the
# robot frame is 90° clockwise from motor 1 (not along it).
FRONT_WITH_MOTOR1_UP = 0.0


def heading_on_video(compass: float, compass_up: Optional[float], sign: float, sim: bool = False) -> Optional[float]:
    """Heading of a robot in the image (0 = to the right, counterclockwise) from its compass reading:
    the direction of its frame's x axis, where swarm/DIRECTION direction 0 pushes and lidar ray 0 points.
    compass_up: its compass value with motor 1 to the top of the video, set at each session ("Motor 1 up").
    sim: in the simulator the compass already gives the heading in the image.
    None while the reference is missing. Shared by the virtual lidar and the dashboard's lidar map."""
    if sim:
        return compass % 360
    if compass_up is None:
        return None
    return (FRONT_WITH_MOTOR1_UP + sign * (compass - compass_up)) % 360


def scan_message(ranges: List[Optional[float]], max_range: float, scale: float = 1.0) -> str:
    """JSON payload of Nemo{i}/scan, shaped like a ROS 2 LaserScan: ranges multiplied by `scale`
    (to camera px), null = no echo, angles in radians from the robot heading, counterclockwise."""
    return json.dumps({
        "angle_min": 0.0,
        "angle_increment": 2 * math.pi / len(ranges),
        "range_max": round(max_range * scale, 1),
        "ranges": [None if d is None else round(d * scale, 1) for d in ranges],
    })
