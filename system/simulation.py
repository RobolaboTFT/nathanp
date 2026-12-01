import pygame
import math
import random
import sys
import time
import json
import os
from collections import deque
import paho.mqtt.client as mqtt

from core.robot import robot_ids_from_config, ControlState
from core.helpers import exit_if_orphaned
from core.swarm import perceive
from core.lidar import cast_scan, scan_message as lidar_message

# Relative paths (config.json, ...) are resolved from this folder, whatever the launch directory
os.chdir(os.path.dirname(os.path.abspath(__file__)))

# --- Visual variables ---
POOL_COLOR = (176, 226, 255)
ROBOT_RADIUS = 25
WIDTH, HEIGHT = 960, 540  # 16:9 like the camera

# --- Obstacle: a vertical wall across the middle of the pool, with a gap in its center ---
WALL_COLOR = (90, 90, 100)
WALL_THICKNESS = 20   # px
WALL_GAP = 150        # px, height of the opening (a robot is 2 * ROBOT_RADIUS = 50 px wide)
_wall_x = (WIDTH - WALL_THICKNESS) // 2
_gap_top = (HEIGHT - WALL_GAP) // 2
WALLS = [
    pygame.Rect(_wall_x, 0, WALL_THICKNESS, _gap_top),                                # upper part
    pygame.Rect(_wall_x, _gap_top + WALL_GAP, WALL_THICKNESS, HEIGHT - _gap_top - WALL_GAP),  # lower part
]
# --no-wall: an empty pool (no wall to collide with, see or draw), only its edges
if "--no-wall" in sys.argv:
    WALLS = []

# --- Settings shared with the dashboard (config.json): frame, broker and robot list ---
try:
    with open("config.json", "r") as f:
        _config = json.load(f)
except Exception:
    _config = {}
_frame = _config.get("frame", {})
FRAME_W, FRAME_H = _frame.get("width", 640), _frame.get("height", 360)
ROBOT_IDS = robot_ids_from_config(_config)
FPS = 60

# --- Contact model ---
ROBOT_RESTITUTION = 0.1     # bounciness of robot/robot contacts (0 = no bounce, 1 = perfectly elastic)
WALL_RESTITUTION = 0.1      # bounciness of walls and pool edges
BOUNCE_MIN_SPEED = 5.0      # px/s, slower impacts do not bounce (avoids jitter at rest)
COLLISION_ITERATIONS = 4    # contact passes per frame (stabilizes dense swarms)

# --- Simulated 2D lidar: one per robot, spinning at its center just above the water (like an LD06) ---
LIDAR_RAYS = 360            # rays per turn (1° resolution)
LIDAR_RATE_HZ = 10          # full scans per second
LIDAR_MAX_RANGE = 400.0     # px, farther surfaces return no echo
LIDAR_NOISE_STD = 1.0       # px, gaussian noise added to each range
LIDAR_DROPOUT = 0.01        # probability that a ray returns no echo (spray, reflections on the water)

# --- Swarm state (5): commands come from swarm_node.py, exactly like on the real robots ---
SWARM_CMD_TIMEOUT = 1.5     # s, older commands are dropped (thrust 0), same as SWARM_CMD_TIMEOUT_MS in the firmware
CLOCK = time.monotonic      # time source of the swarm commands (replaced by simulated time in tests)

# --- PID telemetry (Nemo{i}/telemetry), same format and same switch as the firmware: Nemo{i}/telemetry_on = N
# turns it on for N seconds (0 = off, at most 600). Used by step_test.py, described in the README. ---
TELEMETRY_PERIOD_MS = 20
TELEMETRY_MAX_S = 600

# --- Firmware settings tunable over MQTT (Nemo{i}/<name>), with the firmware's defaults and bounds.
# ESC protection (amplitude limit, deadband, reversal guard, slew rate), PID safety (anti-windup,
# derivative filter) and position loop (direction of travel, position timeout, target jump). ---
FIRMWARE_PARAMS = {             # name: (default, min, max)
    "max_cmd":          (70.0,   0.0,   90.0),    # max |command - 90|
    "slew_rate":        (200.0,  10.0,  2000.0),  # command units per second
    "deadband":         (3.0,    0.0,   20.0),    # |command - 90| below this -> 90
    "reverse_pause_ms": (200.0,  0.0,   2000.0),  # time at neutral before a thruster reverses
    "i_term_max":       (0.5,    0.0,   2.0),     # max |Ki1 * integral| (normalized force)
    "d_filter":         (0.2,    0.01,  1.0),     # low-pass on the heading derivative (smaller = smoother)
    "min_move":         (2.0,    0.0,   50.0),    # camera px between two measures of the direction of travel
    "pos_timeout_ms":   (1000.0, 100.0, 10000.0), # no position for this long -> stop translating
    "target_jump":      (30.0,   0.0,   640.0),   # camera px, a larger move of the target is a new goal
}
NEUTRAL = 90.0
CAMERA_PERIOD = 0.05            # s, the simulated camera gives a position every 50 ms (the x_pos / y_pos rate)


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def clamp_integral(integ, ki, max_term):
    """Anti-windup: bound the integral so that |ki * integral| <= max_term (clampIntegral in the firmware)."""
    if ki == 0:
        return 0.0
    lim = max_term / abs(ki)
    return clamp(integ, -lim, lim)


def sign3(v, eps):
    return (v > eps) - (v < -eps)

# --no-lidar: the simulated robots have no lidar, like the real ones today. The simulator then only
# publishes what the camera and the compass give (x_pos, y_pos, measured_orientation), and
# virtual_lidar.py builds the scans from those positions, exactly as it does with the real camera.
SIM_LIDAR = "--no-lidar" not in sys.argv

# --- Colors matching the UI palette (Nemo 1, 2, 3...), reused from the start beyond 10 robots ---
ROBOT_PALETTE = [
    (255, 235, 59),   # Yellow
    (238, 154, 73),   # Tan2
    (244, 67, 54),    # Red
    (33, 150, 243),   # Blue
    (89, 89, 89),     # Gray
    (0, 205, 0),      # Green3
    (205, 0, 205),    # Magenta3
    (0, 205, 205),    # Cyan3
    (255, 165, 0),    # Orange
    (125, 38, 205),   # Purple3
]


def robot_color(r_id):
    return ROBOT_PALETTE[(r_id - 1) % len(ROBOT_PALETTE)]

# --- MQTT variables (same broker as the dashboard) ---
_network = _config.get("network", {})
MQTT_BROKER = _network.get("broker_ip", "localhost")
MQTT_PORT = _network.get("broker_port", 1883)

def bounce(v, restitution, inward_sign):
    """Reflects a speed component that points out of the pool (inward_sign = sign of the speed
    when it points back inside). Slow impacts are simply stopped."""
    if v * inward_sign >= 0:
        return v  # already moving away from the edge
    return 0.0 if abs(v) < BOUNCE_MIN_SPEED else -restitution * v


class RobotPhysique:
    def __init__(self, robot_id, start_x, start_y, color):
        self.is_active = True  # Toggle for enabling/disabling the robot

        self.robot_id = robot_id
        self.color = color
        self.start_x = start_x
        self.start_y = start_y
        
        self.x = start_x
        self.y = start_y
        self.angle = 20.0  # Heading in degrees (0 = right, trigonometric direction)
        
        # Speeds
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        
        # Motor commands (0-180, 90 = stop)
        self.M1 = 90.0
        self.M2 = 90.0
        self.M3 = 90.0
        
        # Physical parameters
        self.force_multiplier:float = 30      # Global power of the simulated motors
        self.torque_multiplier:float = 30     # Efficiency of the rotation
        self.linear_viscosity:float = 0.2     # Linear drag coefficient on translation (force = -c * v): 0 = no drag, higher = water brakes more
        self.angular_viscosity:float = 0.2    # Same drag coefficient on rotation (torque = -c * omega)
        self.mass:float = 1.0 
        self.inertia:float = 1.0

        # --- Command variables ---
        self.state = 3  # 3 = STOP by default
        self.level = 0.0
        
        self.desired_direction = 0.0
        self.desired_rotation = 0.0
        self.desired_orientation = 0.0
        self.desired_x_pos = start_x
        self.desired_y_pos = start_y
        
        # --- PID: same gains at boot as the firmware (the dashboard sends its own) ---
        self.Kp1, self.Ki1, self.Kd1 = 0.03, 0.01, 0.01
        self.Kp2, self.Ki2, self.Kd2 = 0.0, 0.0, 0.0
        self.Kp3, self.Kd3 = 0.0, 0.0

        # Firmware settings tunable over MQTT (FIRMWARE_PARAMS), target_jump included
        for name, (default, _, _) in FIRMWARE_PARAMS.items():
            setattr(self, name, default)

        self.integral = 0.0
        self.previouserror = 0.0
        self.pid_fresh = True      # right after reset_val(): no derivative on the first step (no derivative kick)
        self.d_heading_filt = 0.0
        self.integral2 = 0.0
        self.prev_dir_error = 0.0
        self.previous_position_error = 0.0

        # Position loop (state 2), run once per camera position like updatePositionLoop()
        self.sim_time = 0.0        # s, advanced by update_PID: drives the camera, the ESC guard and the timeouts
        self.last_pos_time = -1e9
        self.next_camera_time = 0.0   # the simulated camera gives a position every CAMERA_PERIOD
        self.pos_fresh = True
        self.outer_ready = False
        self.dir_theta = 0.0
        self.speedadjust = 0.0
        self.prex = -1.0           # anchor of the direction-of-travel measurement (-1 = none)
        self.prey = -1.0
        self.computed_direction = 0.0

        # ESC protection, one channel per thruster: [command sent, last direction, sim_time back at neutral]
        self.esc = [[NEUTRAL, 0, 0.0] for _ in range(3)]

        # --- Lidar: latest scan (px, None = no echo), ray k points at heading + k * 360/LIDAR_RAYS degrees ---
        self.scan = None
        self.scan_points = []  # screen positions of the echoes, for drawing
        self.scan_area = []    # outline of the area seen by the lidar, for drawing
        self.perception = None # what perceive() makes of the last scan: only drawn (key L), not used to control
        # Last command of the swarm node (Nemo{i}/swarm_cmd): direction in degrees in the robot frame, thrust 0..1
        self.swarm_cmd = None  # (direction_deg, thrust, CLOCK() at reception)
        # Moving target (Nemo{i}/desired_pos = "x,y", camera px), as in the firmware: a move of the target
        # larger than target_jump is a new goal and resets the controllers, a smaller one keeps them running
        # PID telemetry: CLOCK() at which it stops, and the terms of the last heading PID step (nan = none)
        self.telemetry_until = 0.0
        self.tel_ms = 0
        self.tel = (math.nan,) * 5   # setpoint, error, p, i, d

    def heading_pid(self, setpoint, err, dt):
        """Heading PID of states 0, 1, 2 and 5 (headingPid in the firmware): integral with anti-windup,
        filtered derivative, no derivative on the first step after a reset. Returns the normalized force
        and keeps each term for the telemetry."""
        self.integral = clamp_integral(self.integral + err * dt, self.Ki1, self.i_term_max)
        if self.pid_fresh:
            self.d_heading_filt = 0.0
        else:
            d_raw = wrap180(err - self.previouserror) / dt
            self.d_heading_filt += self.d_filter * (d_raw - self.d_heading_filt)
        p = err * self.Kp1
        i = self.integral * self.Ki1
        d = self.d_heading_filt * self.Kd1
        self.tel = (setpoint, err, p, i, d)
        self.previouserror = err
        self.pid_fresh = False
        return p + i + d

    def telemetry_line(self):
        """One line of Nemo{i}/telemetry, same fields as the firmware (see the README, "PID telemetry")."""
        setpoint, err, p, i, d = self.tel
        return (f"1,{self.tel_ms},{int(self.state)},{setpoint:.2f},{self.angle % 360:.2f},{err:.2f},"
                f"{p:.4f},{i:.4f},{d:.4f},{self.M1:.1f},{self.M2:.1f},{self.M3:.1f},{self.level:.2f}")

    def reset_val(self):
        """Reset memory errors (resetval in the firmware)."""
        self.integral = 0.0
        self.integral2 = 0.0
        self.previouserror = 0.0
        self.prev_dir_error = 0.0
        self.pid_fresh = True
        self.pos_fresh = True
        self.outer_ready = False   # wait for the next camera position before translating again

    def reset_position(self):
        """Reset the robot to its starting position in STOP mode."""
        self.x = self.start_x
        self.y = self.start_y
        self.angle = 0.0  # Starting angle
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.M1 = 90.0
        self.M2 = 90.0
        self.M3 = 90.0
        self.esc = [[NEUTRAL, 0, 0.0] for _ in range(3)]
        self.state = 3     
        self.reset_val()   # Empty the PID memory for a fresh start
        self.prex = -1.0
        self.prey = -1.0
        self.swarm_cmd = None

    def protect_command(self, k, target, dt):
        """ESC protection of thruster k (protectCommand in the firmware): amplitude limit, deadband,
        reversal guard (ramp to neutral and wait reverse_pause_ms), slew rate. Returns the command sent."""
        ch = self.esc[k]
        cur = ch[0] - NEUTRAL
        cur_dir = sign3(cur, 0.5)

        off = clamp(target - NEUTRAL, -self.max_cmd, self.max_cmd)          # 1. amplitude limit
        if abs(off) < self.deadband:                                         # 2. deadband
            off = 0.0
        want_dir = sign3(off, 0)

        if want_dir != 0 and cur_dir != 0 and want_dir != cur_dir:          # 3. reversal guard
            off = 0.0                                  # still spinning the other way: ramp down first
        elif (want_dir != 0 and cur_dir == 0 and ch[1] != 0 and want_dir != ch[1]
              and (self.sim_time - ch[2]) * 1000 < self.reverse_pause_ms):
            off = 0.0                                  # at neutral but not long enough: wait

        max_step = self.slew_rate * dt                                       # 4. slew rate
        nxt = cur + clamp(off - cur, -max_step, max_step)

        next_dir = sign3(nxt, 0.5)
        if next_dir == 0 and cur_dir != 0:
            ch[2] = self.sim_time
        if next_dir != 0:
            ch[1] = next_dir
        else:
            nxt = 0.0
        ch[0] = NEUTRAL + nxt
        return ch[0]

    def update_position_loop(self):
        """Outer position loop of state 2 (updatePositionLoop in the firmware), run once per camera
        position. Works in camera px like the firmware, so Kp3 / Kd3 / min_move mean the same thing.
        Computes dir_theta (direction to push) and speedadjust (0..level), held by the inner loop."""
        first = self.pos_fresh or not self.outer_ready   # no derivative on the first sample
        dt_pos = clamp(self.sim_time - self.last_pos_time, 0.02, 1.0)
        self.last_pos_time = self.sim_time

        to_cam = FRAME_W / WIDTH                          # same scale on both axes (16:9)
        x, y = self.x * to_cam, self.y * to_cam
        poserrorx = self.desired_x_pos * to_cam - x
        poserrory = self.desired_y_pos * to_cam - y
        target_bearing = -math.atan2(poserrory, poserrorx)

        # Direction of travel, measured between positions at least min_move apart
        have_dir = False
        if self.prex == -1:
            self.prex, self.prey = x, y
        else:
            mx, my = x - self.prex, y - self.prey
            if math.hypot(mx, my) >= self.min_move:
                self.computed_direction = -math.atan2(my, mx)
                self.prex, self.prey = x, y
                have_dir = True

        if have_dir:
            dir_error = wrap_pi(target_bearing - self.computed_direction)
            self.integral2 = clamp_integral(self.integral2 + dir_error * dt_pos, self.Ki2, math.pi / 2)
            d_dir = 0.0 if first else wrap_pi(dir_error - self.prev_dir_error) / dt_pos
            self.dir_theta = target_bearing + dir_error * self.Kp2 + self.integral2 * self.Ki2 + d_dir * self.Kd2
            self.prev_dir_error = dir_error
        elif first:
            self.dir_theta = target_bearing   # not moving yet: head straight for the target
        # else: barely moved, keep the previous dir_theta

        distance = math.hypot(poserrorx, poserrory)
        d_dist = 0.0 if first else (distance - self.previous_position_error) / dt_pos
        s = d_dist * self.Kd3 + distance * self.Kp3
        speedadjust = self.level * s if s < 1 else self.level
        self.speedadjust = clamp(speedadjust, 0.0, self.level)   # never a full reversal of every motor
        self.previous_position_error = distance

        self.pos_fresh = False
        self.outer_ready = True

    def set_motors(self, dir_theta, thrust, pid, scale):
        """Mixing of states 0, 2 and 5: translation towards dir_theta (robot frame) + rotation pid."""
        c, s = math.cos(dir_theta), math.sin(dir_theta)
        F1 = thrust * 2 * c / math.sqrt(3) + pid
        F2 = -thrust * (c + math.sqrt(3) * s) / math.sqrt(3) + pid
        F3 = -thrust * (c - math.sqrt(3) * s) / math.sqrt(3) + pid
        k = 90 * math.sqrt(3) / 2 * scale
        self.M1, self.M2, self.M3 = 90 + F1 * k, 90 + F2 * k, 90 + F3 * k

    def update_PID(self, dt):
        """Control loop of the firmware (loop() and updatePositionLoop() in the .ino file)"""
        if dt < 0.01:
            return  # Security to avoid division by zero or too small dt
        self.sim_time += dt

        measured_orientation = self.angle
        self.tel_ms = int(CLOCK() * 1000)
        self.tel = (math.nan,) * 5   # no heading PID in this step until a state computes one

        # New camera position? -> run the outer position loop once (state 2 only)
        if self.sim_time >= self.next_camera_time - 1e-9:
            self.next_camera_time = max(self.next_camera_time + CAMERA_PERIOD, self.sim_time)
            if self.state == 2:
                self.update_position_loop()

        # State 0: Moving in a direction while maintaining the heading
        if self.state == 0:
            err = wrap180(self.desired_orientation - measured_orientation)
            pid = self.heading_pid(self.desired_orientation, err, dt)
            self.set_motors(math.radians(self.desired_direction), 1.0, pid, self.level)

        # State 1: Pure rotation control
        elif self.state == 1:
            err = wrap180(self.desired_rotation - measured_orientation)
            pid = self.heading_pid(self.desired_rotation, err, dt)
            # Same scale as states 0 and 2: the PID output is a normalized force (±1),
            # converted to a motor command with the same 90 * sqrt(3)/2 factor
            self.M1 = self.M2 = self.M3 = 90 + pid * 90 * math.sqrt(3) / 2 * self.level

        # State 2: Position control. Inner loop: heading hold at every step, with the last
        # dir_theta / speedadjust of the outer loop; no (recent) position -> no translation.
        elif self.state == 2:
            if not self.outer_ready or (self.sim_time - self.last_pos_time) * 1000 > self.pos_timeout_ms:
                self.speedadjust = 0.0
                self.outer_ready = False
            err = wrap180(self.desired_orientation - measured_orientation)
            pid = self.heading_pid(self.desired_orientation, err, dt)
            self.set_motors(self.dir_theta, 1.0, pid, self.speedadjust)

        # State 5: Swarm. Same as the firmware: applies the last command of the swarm node
        # (swarm_node.py, which only sees the scans and the compass), thrust 0 if it is too old.
        elif self.state == ControlState.SWARM:
            if self.swarm_cmd is None or CLOCK() - self.swarm_cmd[2] > SWARM_CMD_TIMEOUT:
                dir_theta, thrust = 0.0, 0.0
            else:
                dir_theta, thrust = math.radians(self.swarm_cmd[0]), self.swarm_cmd[1]
            # Hold the heading set by the dashboard (Cap), like in state 0
            err = wrap180(self.desired_orientation - measured_orientation)
            pid = self.heading_pid(self.desired_orientation, err, dt)
            self.set_motors(dir_theta, thrust, pid, self.level)

        # State 3: Stop. Unknown state: stop too, like the firmware (never keep the last command)
        else:
            self.M1 = self.M2 = self.M3 = 90.0

        # ESC protection in every state, STOP included (ramped stop). M1..M3 then hold the command
        # really sent, as on the robot, so the dashboard and the telemetry show the true output.
        dt_out = min(dt, 0.05)   # same bound as the firmware
        self.M1 = self.protect_command(0, self.M1, dt_out)
        self.M2 = self.protect_command(1, self.M2, dt_out)
        self.M3 = self.protect_command(2, self.M3, dt_out)

    def update_physics(self,dt):
        """Physics"""
        # 1. Thrust normalization [-1,1]
        T1 = (self.M1 - 90.0) / 90.0
        T2 = (self.M2 - 90.0) / 90.0
        T3 = (self.M3 - 90.0) / 90.0
        
        # 2. Sum of forces in local coordinate system
        fx_local = T1 - (T2 + T3) / 2.0
        fy_local = (T3 - T2) * math.sqrt(3) / 2.0
        torque = (T1 + T2 + T3) / 3.0
        
        # 3. From local coordinates to global
        rad = math.radians(self.angle)
        cos_a = math.cos(rad)
        sin_a = math.sin(rad)
        
        ax_global = ( (fx_local * cos_a - fy_local * sin_a) * self.force_multiplier - self.vx * self.linear_viscosity ) / self.mass
        ay_global = ( (fx_local * sin_a + fy_local * cos_a) * self.force_multiplier - self.vy * self.linear_viscosity ) / self.mass
        aangle = ( torque * self.torque_multiplier - self.omega * self.angular_viscosity ) / self.inertia
        
        # 4. First integration (speed)
        self.vx += ax_global*dt
        self.vy += ay_global*dt
        self.omega += aangle*dt
        
        # 5. Second integration (position)
        self.x += self.vx*dt
        self.y -= self.vy*dt  # Y axis inverted in Pygame
        self.angle = (self.angle + self.omega*dt) % 360

        # 6. Pool edges: pushed back inside, normal speed reflected with restitution
        if self.x < ROBOT_RADIUS:
            self.x = ROBOT_RADIUS
            self.vx = bounce(self.vx, WALL_RESTITUTION, 1)
        elif self.x > WIDTH - ROBOT_RADIUS:
            self.x = WIDTH - ROBOT_RADIUS
            self.vx = bounce(self.vx, WALL_RESTITUTION, -1)

        if self.y < ROBOT_RADIUS:
            self.y = ROBOT_RADIUS
            self.vy = bounce(self.vy, WALL_RESTITUTION, -1)  # screen top = robot "up"
        elif self.y > HEIGHT - ROBOT_RADIUS:
            self.y = HEIGHT - ROBOT_RADIUS
            self.vy = bounce(self.vy, WALL_RESTITUTION, 1)

    def draw(self, surface, font):
        """Drawing robot and heading"""
        pygame.draw.circle(surface, (0, 0, 0), (int(self.x), int(self.y)), ROBOT_RADIUS + 2, 1)
        pygame.draw.circle(surface, self.color, (int(self.x), int(self.y)), ROBOT_RADIUS)
        
        rad = math.radians(self.angle)
        end_x = self.x + ROBOT_RADIUS * math.cos(rad)
        end_y = self.y - ROBOT_RADIUS * math.sin(rad)
        pygame.draw.line(surface, (255, 0, 0), (int(self.x), int(self.y)), (int(end_x), int(end_y)), 4)

        # Display the robot ID
        txt = font.render(str(self.robot_id), True, (0, 0, 0))
        surface.blit(txt, (self.x - txt.get_width() // 2, self.y - txt.get_height() // 2))


def handle_walls(robots_dict):
    """Keeps active robots out of the walls (like the pool edges)."""
    for r in robots_dict.values():
        if r.is_active:
            push_out_of_walls(r)


def push_out_of_walls(r):
    """Pushes a robot back to the surface of any wall it overlaps
    and cancels the part of its speed that goes into the wall."""
    for wall in WALLS:
        # Closest point of the wall to the robot center
        cx = min(max(r.x, wall.left), wall.right)
        cy = min(max(r.y, wall.top), wall.bottom)
        dx, dy = r.x - cx, r.y - cy
        dist = math.hypot(dx, dy)
        if dist >= ROBOT_RADIUS:
            continue
        if dist > 0:
            nx, ny = dx / dist, dy / dist          # outward normal (screen coordinates)
            push = ROBOT_RADIUS - dist
        else:
            # Center inside the wall (dropped there by hand): leave by the nearest face
            exits = [(r.x - wall.left, -1, 0), (wall.right - r.x, 1, 0),
                     (r.y - wall.top, 0, -1), (wall.bottom - r.y, 0, 1)]
            depth, nx, ny = min(exits)
            push = depth + ROBOT_RADIUS
        r.x += nx * push
        r.y += ny * push
        # Speed in screen coordinates is (vx, -vy): Pygame's y axis points down
        into = r.vx * nx - r.vy * ny
        if into < 0:
            e = 0.0 if -into < BOUNCE_MIN_SPEED else WALL_RESTITUTION
            r.vx -= (1 + e) * into * nx
            r.vy += (1 + e) * into * ny


def lidar_scan(robot, robots_dict, noise=True):
    """Simulates one full turn of the robot's lidar (core/lidar.py). It sees the pool edges, the walls
    and the other active robots, but not itself. Returns LIDAR_RAYS ranges in px (None = no echo),
    ray k pointing at heading + k * 360 / LIDAR_RAYS degrees (counterclockwise, like the robot angle)."""
    others = [(o.x, o.y) for o in robots_dict.values() if o.is_active and o is not robot]
    return cast_scan((robot.x, robot.y), robot.angle, (0, 0, WIDTH, HEIGHT),
                     [(w.left, w.top, w.right, w.bottom) for w in WALLS], others, ROBOT_RADIUS,
                     LIDAR_RAYS, LIDAR_MAX_RANGE,
                     LIDAR_NOISE_STD if noise else 0.0, LIDAR_DROPOUT if noise else 0.0)


def update_lidars(robots_dict):
    """New scan for every active robot, what it recognises in it (drawn with key L), and the echo
    positions on screen for drawing. The scans are published; the swarm node does the control."""
    for r in robots_dict.values():
        if not r.is_active:
            r.scan, r.scan_points, r.scan_area, r.perception = None, [], [], None
            continue
        r.scan = lidar_scan(r, robots_dict)
        r.perception = perceive(r.scan, 2 * math.pi / LIDAR_RAYS, ROBOT_RADIUS)
        heading = math.radians(r.angle)
        r.scan_points, r.scan_area = [], []
        for k, d in enumerate(r.scan):
            a = heading + 2 * math.pi * k / LIDAR_RAYS
            reach = LIDAR_MAX_RANGE if d is None else d
            p = (r.x + reach * math.cos(a), r.y - reach * math.sin(a))
            r.scan_area.append(p)  # outline of what the robot can see (max range where no echo)
            if d is not None:
                r.scan_points.append(p)


def scan_message(scan):
    """JSON payload for Nemo{i}/scan (core/lidar.py), ranges converted to camera px like x_pos / y_pos."""
    return lidar_message(scan, LIDAR_MAX_RANGE, FRAME_W / WIDTH)


class HandDrag:
    """Lets the mouse pick a robot up and move it, like a hand in the pool.
    The robot's controller keeps running (its motors still react), only its motion is imposed.
    On release it keeps part of the hand's speed, then the water viscosity slows it down."""
    THROW_WINDOW_MS = 100   # hand speed measured over the last 100 ms of movement
    THROW_FACTOR = 0.5      # share of the hand speed given to the robot on release
    MAX_THROW = 300.0       # px/s

    def __init__(self):
        self.robot = None
        self.offset = (0.0, 0.0)  # keeps the grab point under the cursor (no jump to the center)
        self.pos = (0, 0)
        self.trail = deque()

    def grab(self, robots_dict, pos):
        """Picks up the active robot under the cursor, if any. Returns True when one was grabbed."""
        under = [(math.hypot(r.x - pos[0], r.y - pos[1]), r) for r in robots_dict.values() if r.is_active]
        under = [(d, r) for d, r in under if d <= ROBOT_RADIUS]
        if not under:
            return False
        self.robot = min(under, key=lambda t: t[0])[1]
        self.offset = (self.robot.x - pos[0], self.robot.y - pos[1])
        self.trail.clear()
        self.move(pos)
        return True

    def move(self, pos):
        if self.robot is None:
            return
        self.pos = pos
        now = pygame.time.get_ticks()
        self.trail.append((now, pos))
        while len(self.trail) > 1 and now - self.trail[0][0] > self.THROW_WINDOW_MS:
            self.trail.popleft()

    def hold(self):
        """Called every frame after physics and collisions: brings the held robot under the cursor.
        It travels there in small steps, each checked against the walls, so the hand cannot
        pull it through a wall (it slides along it instead)."""
        r = self.robot
        if r is None:
            return
        tx = min(max(self.pos[0] + self.offset[0], ROBOT_RADIUS), WIDTH - ROBOT_RADIUS)
        ty = min(max(self.pos[1] + self.offset[1], ROBOT_RADIUS), HEIGHT - ROBOT_RADIUS)
        step = ROBOT_RADIUS / 2  # shorter than a wall is thick: no step can jump over one
        for _ in range(int(math.hypot(WIDTH, HEIGHT) / step) + 1):
            dx, dy = tx - r.x, ty - r.y
            dist = math.hypot(dx, dy)
            if dist < 0.5:
                break
            k = min(1.0, step / dist)
            r.x += dx * k
            r.y += dy * k
            push_out_of_walls(r)  # when blocked, the robot stays against the wall (or slides along it)
        r.vx = r.vy = 0.0

    def release(self, pos):
        r = self.robot
        if r is None:
            return
        self.move(pos)
        self.hold()
        (t0, (x0, y0)), (t1, (x1, y1)) = self.trail[0], self.trail[-1]
        if t1 > t0:
            dt = (t1 - t0) / 1000.0
            vx = (x1 - x0) / dt * self.THROW_FACTOR
            vy = -(y1 - y0) / dt * self.THROW_FACTOR  # robot vy points up (Pygame y points down)
            speed = math.hypot(vx, vy)
            if speed > self.MAX_THROW:
                vx, vy = vx * self.MAX_THROW / speed, vy * self.MAX_THROW / speed
            r.vx, r.vy = vx, vy
        self.robot = None


def handle_collisions(robots_dict, held=None):
    """Active robots collide like discs: positions are separated in proportion to their inverse
    mass, and an impulse along the contact normal changes their speeds (with restitution).
    A robot held by the hand ('held') is immovable: the others get pushed instead of it."""
    ids = [r_id for r_id, r in robots_dict.items() if r.is_active]
    min_dist = ROBOT_RADIUS * 2

    for _ in range(COLLISION_ITERATIONS):
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                r1 = robots_dict[ids[i]]
                r2 = robots_dict[ids[j]]
                dx = r2.x - r1.x
                dy = r2.y - r1.y
                dist = math.hypot(dx, dy)
                if not 0 < dist < min_dist:
                    continue

                w1 = 0.0 if r1 is held else 1.0 / r1.mass   # inverse masses
                w2 = 0.0 if r2 is held else 1.0 / r2.mass
                w = w1 + w2
                if w == 0:
                    continue
                nx, ny = dx / dist, dy / dist   # normal from r1 to r2 (screen coordinates)

                # 1. Position: remove the overlap, the lighter robot moves more
                overlap = min_dist - dist
                r1.x -= nx * overlap * w1 / w
                r1.y -= ny * overlap * w1 / w
                r2.x += nx * overlap * w2 / w
                r2.y += ny * overlap * w2 / w

                # 2. Speed: impulse along the normal, only if they are approaching
                # (screen speed is (vx, -vy) because Pygame's y axis points down)
                v_rel = (r2.vx - r1.vx) * nx - (r2.vy - r1.vy) * ny
                if v_rel >= 0:
                    continue
                e = 0.0 if -v_rel < BOUNCE_MIN_SPEED else ROBOT_RESTITUTION
                j_imp = -(1 + e) * v_rel / w
                r1.vx -= j_imp * w1 * nx
                r1.vy += j_imp * w1 * ny
                r2.vx += j_imp * w2 * nx
                r2.vy -= j_imp * w2 * ny


# --- Instantiation of the robots listed in config.json ---
robots = {
    i: RobotPhysique(
        robot_id=i,
        start_x=WIDTH * (2 * k + 1) / (2 * len(ROBOT_IDS)),  # Spread evenly on one line
        start_y=HEIGHT // 2,
        color=robot_color(i)
    )
    for k, i in enumerate(ROBOT_IDS)
}


# --- MQTT Callbacks ---
def on_connect(client, userdata, flags, rc):
    print(f"Connected to MQTT broker {MQTT_BROKER} with result code {rc}")
    for i in robots:
        client.subscribe(f"Nemo{i}/#")

def on_message(client, userdata, msg):
    """Intercepts dashboard commands and updates the corresponding virtual robot."""
    topic = msg.topic
    try:
        parts = topic.split("/")
        if len(parts) >= 2 and parts[0].startswith("Nemo"):
            r_id = int(parts[0][4:])
            if r_id in robots:
                target_robot = robots[r_id]
                param = parts[1]
                payload = msg.payload.decode('utf-8')
                if param == "swarm_cmd":   # "direction_deg,thrust" from swarm_node.py, as on the real robots
                    direction, thrust = (float(v) for v in payload.split(","))
                    target_robot.swarm_cmd = (direction, min(1.0, max(0.0, thrust)), CLOCK())
                    return
                if param == "desired_pos":  # "x,y" in camera px, moving target (formation), as in the firmware
                    x, y = (float(v) for v in payload.split(","))
                    x, y = x * (WIDTH / FRAME_W), y * (HEIGHT / FRAME_H)
                    jump_cam = math.hypot((x - target_robot.desired_x_pos) * FRAME_W / WIDTH,
                                          (y - target_robot.desired_y_pos) * FRAME_H / HEIGHT)
                    if jump_cam > target_robot.target_jump:
                        target_robot.reset_val()   # a new goal, not the same one moving on
                    target_robot.desired_x_pos, target_robot.desired_y_pos = x, y
                    return
                val = float(payload)

                if param == "telemetry_on":   # seconds, as in the firmware
                    target_robot.telemetry_until = CLOCK() + max(0.0, min(TELEMETRY_MAX_S, val))
                    return

                if hasattr(target_robot, param):
                    if param == "level":
                        target_robot.level = clamp(val / 100.0, 0.0, 1.0)
                    elif param in FIRMWARE_PARAMS:   # bounded like the firmware
                        _, lo, hi = FIRMWARE_PARAMS[param]
                        setattr(target_robot, param, clamp(val, lo, hi))
                    # --- TARGET COORDINATES SCALE CORRECTION ---
                    elif param == "desired_x_pos":
                        target_robot.desired_x_pos = val * (WIDTH / FRAME_W)
                    elif param == "desired_y_pos":
                        target_robot.desired_y_pos = val * (HEIGHT / FRAME_H)
                    else:
                        setattr(target_robot, param, val)
                        
                    # Reset errors on setpoint or PID change
                    if param in ["Kp1", "Kp2", "Kp3", "Ki1", "Ki2", "Kd1", "Kd2", "Kd3", 
                                 "state", "desired_direction", "desired_rotation", 
                                 "desired_orientation", "desired_x_pos", "desired_y_pos"]:
                        target_robot.reset_val()
    except ValueError:
        pass


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption(f"Nemo Simulator - {len(robots)} Robots" + ("" if SIM_LIDAR else " - no lidar (virtual_lidar.py)"))
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Arial", 16, bold=True)

    client = mqtt.Client()
    client.on_connect = on_connect
    client.on_message = on_message
    
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, 60)
        client.loop_start()  
    except Exception as e:
        print(f"MQTT connection error: {e}. Simulator will run offline.")

    last_pub_time = 0
    last_tel_time = 0
    running = True
    
    # Create clickable zones (buttons) for each robot at the top left, wrapping when the row is full
    buttons = {}
    per_row = max(1, (WIDTH - 10) // 70)
    for k, i in enumerate(robots):
        buttons[i] = pygame.Rect(10 + (k % per_row) * 70, 10 + (k // per_row) * 40, 60, 30)

    hand = HandDrag()
    hint = font.render("Drag a robot to move it  |  R: reset positions  |  L: show lidar", True, (60, 60, 60))
    show_lidar = True
    last_scan_time = 0
    lidar_layer = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)

    while running:
        exit_if_orphaned()   # started by the dashboard, which is gone
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    hand.robot = None
                    for r in robots.values():
                        r.reset_position()
                elif event.key == pygame.K_l:
                    show_lidar = not show_lidar
            # --- Click detection: robot buttons first, otherwise pick up the robot under the cursor ---
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                clicked = [r_id for r_id, rect in buttons.items() if rect.collidepoint(event.pos)]
                for r_id in clicked:
                    # Toggle the robot state
                    robots[r_id].is_active = not robots[r_id].is_active
                if not clicked:
                    hand.grab(robots, event.pos)
            elif event.type == pygame.MOUSEMOTION:
                hand.move(event.pos)
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                hand.release(event.pos)

        # Simulation process
        dt = clock.tick(FPS) / 1000.0
        
        for r in robots.values():
            if r.is_active:  # Update physics only if active
                r.update_PID(dt)
                r.update_physics(dt)

        # Collision management (a held robot pushes the others, then stays under the cursor)
        handle_collisions(robots, hand.robot)
        hand.hold()
        handle_walls(robots)  # last, so nothing (collision, hand) can leave a robot inside a wall

        current_time = pygame.time.get_ticks()

        # PID telemetry, only for the robots that were asked for it (Nemo{i}/telemetry_on)
        if current_time - last_tel_time >= TELEMETRY_PERIOD_MS:
            now = CLOCK()
            for r_id, r in robots.items():
                if r.is_active and now < r.telemetry_until:
                    client.publish(f"Nemo{r_id}/telemetry", r.telemetry_line())
            last_tel_time = current_time

        # Lidar scans at LIDAR_RATE_HZ, published on Nemo{i}/scan (unless --no-lidar)
        if SIM_LIDAR and current_time - last_scan_time >= 1000 / LIDAR_RATE_HZ:
            update_lidars(robots)
            for r_id, r in robots.items():
                if r.scan is not None:
                    client.publish(f"Nemo{r_id}/scan", scan_message(r.scan))
            last_scan_time = current_time

        # MQTT publish every 50ms
        if current_time - last_pub_time > 50:
            for r_id, r in robots.items():
                if r.is_active:  # Publish only for active robots
                    prefix = f"Nemo{r_id}"
                    client.publish(f"{prefix}/measured_orientation", r.angle)
                    client.publish(f"{prefix}/M1", r.M1)
                    client.publish(f"{prefix}/M2", r.M2)
                    client.publish(f"{prefix}/M3", r.M3)
                    client.publish(f"{prefix}/computed_direction", r.computed_direction)

                    # Bypassing vision module
                    client.publish(f"{prefix}/x_pos", r.x * FRAME_W / WIDTH)
                    client.publish(f"{prefix}/y_pos", r.y * FRAME_H / HEIGHT)

            last_pub_time = current_time

        # Rendering
        screen.fill(POOL_COLOR)
        for wall in WALLS:
            pygame.draw.rect(screen, WALL_COLOR, wall)

        # --- Lidar: translucent area seen by each robot, then one dot per echo (darker robot color) ---
        if show_lidar:
            for r in robots.values():
                if len(r.scan_area) > 2:
                    lidar_layer.fill((0, 0, 0, 0))
                    pygame.draw.polygon(lidar_layer, (*r.color, 45), r.scan_area)
                    screen.blit(lidar_layer, (0, 0))
            for r in robots.values():
                dot = tuple(c * 3 // 5 for c in r.color)
                for px, py in r.scan_points:
                    pygame.draw.circle(screen, dot, (int(px), int(py)), 2)

        # --- What each robot believes about its neighbours: a ring where it thinks each one is.
        # (Its own pose is only used here to draw the belief on screen.) ---
        if show_lidar:
            for r in robots.values():
                if r.perception is None:
                    continue
                heading = math.radians(r.angle)
                ring = tuple(c * 3 // 5 for c in r.color)
                for n in r.perception.neighbours:
                    a = heading + n.bearing
                    nx, ny = r.x + n.distance * math.cos(a), r.y - n.distance * math.sin(a)
                    pygame.draw.circle(screen, ring, (int(nx), int(ny)), ROBOT_RADIUS + 6, 2)

        # --- Draw active robots ---
        for r in robots.values():
            if r.is_active:
                r.draw(screen, font)
                
        # --- Draw button interface ---
        for r_id, rect in buttons.items():
            r = robots[r_id]
            # Bright color if active, gray if disabled
            btn_color = r.color if r.is_active else (150, 150, 150)
            
            pygame.draw.rect(screen, btn_color, rect)
            pygame.draw.rect(screen, (0, 0, 0), rect, 2)  # Border
            
            # Button text
            txt = font.render(f"R{r_id}", True, (0, 0, 0))
            screen.blit(txt, (rect.x + (rect.width - txt.get_width()) // 2, rect.y + (rect.height - txt.get_height()) // 2))

        screen.blit(hint, (10, HEIGHT - hint.get_height() - 8))

        pygame.display.flip()

    client.loop_stop()
    client.disconnect()
    pygame.quit()
    sys.exit()

if __name__ == "__main__":
    main()