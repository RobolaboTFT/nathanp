import pygame
import math
import sys
import json
import paho.mqtt.client as mqtt

# --- Visual variables ---
POOL_COLOR = (176, 226, 255)
ROBOT_RADIUS = 25
WIDTH, HEIGHT = 960, 540  # 16:9 like the camera

# --- Coordinate frame shared with the dashboard (config.json "frame") ---
try:
    with open("config.json", "r") as f:
        _frame = json.load(f).get("frame", {})
except Exception:
    _frame = {}
FRAME_W, FRAME_H = _frame.get("width", 640), _frame.get("height", 360)
FPS = 60

# --- Colors matching the UI (Nemo 1 to 5) ---
ROBOT_COLORS = {
    1: (255, 235, 59),  # Nemo 1 : Yellow
    2: (238, 154, 73),  # Nemo 2 : Tan2
    3: (244, 67, 54),   # Nemo 3 : Red
    4: (33, 150, 243),  # Nemo 4 : Blue
    5: (89, 89, 89)     # Nemo 5 : Gray
}

# --- MQTT variables ---
MQTT_BROKER = "localhost" 
MQTT_PORT = 1883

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
        self.linear_viscosity:float = 0.2     # Water viscosity on translation (1 = none, 0 = frozen)
        self.angular_viscosity:float = 0.2    # Water viscosity on rotation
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
        
        # --- PID  ---
        self.Kp1, self.Ki1, self.Kd1 = 0.0, 0.0, 0.0
        self.Kp2, self.Ki2, self.Kd2 = 0.0, 0.0, 0.0
        self.Kp3, self.Kd3 = 0.0, 0.0
        
        self.integral = 0.0
        self.previouserror = 0.0
        self.integral2 = 0.0
        self.prev_dir_error = 0.0
        self.previous_position_error = 0.0
        
        self.prex = -1.0
        self.prey = -1.0
        self.computed_direction = 0.0

    def reset_val(self):
        """Reset memory errors."""
        self.integral = 0.0
        self.integral2 = 0.0
        self.previouserror = 0.0
        self.prev_dir_error = 0.0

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
        self.state = 3     
        self.reset_val()   # Empty the PID memory for a fresh start
        self.prex = -1.0
        self.prey = -1.0
    
    def update_PID(self, dt):
        """Exact PID control loop in arduino"""
        if dt < 0.01:
            return  # Security to avoid division by zero or too small dt

        measured_orientation = self.angle
        
        # State 0: Moving in a direction while maintaining the heading
        if self.state == 0:
            dir_theta = math.radians(self.desired_direction)
            headingerror = (self.desired_orientation - measured_orientation + 180) % 360 - 180
            self.integral += headingerror * dt

            pid_cap = headingerror * self.Kp1 + self.integral * self.Ki1 + (headingerror - self.previouserror) * self.Kd1 / dt
            
            F1 = 2 * math.cos(dir_theta) / math.sqrt(3) + pid_cap
            F2 = -(math.cos(dir_theta) + math.sqrt(3) * math.sin(dir_theta)) / math.sqrt(3) + pid_cap
            F3 = -(math.cos(dir_theta) - math.sqrt(3) * math.sin(dir_theta)) / math.sqrt(3) + pid_cap

            self.M1 = 90 + F1 * 90 * math.sqrt(3) / 2
            self.M2 = 90 + F2 * 90 * math.sqrt(3) / 2
            self.M3 = 90 + F3 * 90 * math.sqrt(3) / 2

            self.M1 = (self.M1 - 90) * self.level + 90
            self.M2 = (self.M2 - 90) * self.level + 90
            self.M3 = (self.M3 - 90) * self.level + 90
            
            self.previouserror = headingerror

        # State 1: Pure rotation control
        elif self.state == 1:
            err = (self.desired_rotation - measured_orientation + 180) % 360 - 180
            self.integral += err * dt
            
            pid_rot = err * self.Kp1 + self.integral * self.Ki1 + (err - self.previouserror) * self.Kd1 / dt
            
            self.M1 = pid_rot + 90
            self.M2 = pid_rot + 90
            self.M3 = pid_rot + 90

            self.M1 = (self.M1 - 90) * self.level + 90
            self.M2 = (self.M2 - 90) * self.level + 90
            self.M3 = (self.M3 - 90) * self.level + 90
            
            self.previouserror = err

        # State 2: Position control
        elif self.state == 2 and self.prex != -1:
            poserrorx = self.desired_x_pos - self.x
            poserrory = self.desired_y_pos - self.y
            
            self.computed_direction = -math.atan2(self.y - self.prey, self.x - self.prex)
            if self.computed_direction > math.pi: 
                self.computed_direction -= 2 * math.pi

            dir_error = -math.atan2(poserrory, poserrorx) - self.computed_direction
            if dir_error > math.pi: dir_error -= 2 * math.pi
            if dir_error < -math.pi: dir_error += 2 * math.pi

            self.integral2 += dir_error * dt
            dir_theta = -math.atan2(poserrory, poserrorx) + dir_error * self.Kp2 + self.integral2 * self.Ki2 + (dir_error - self.prev_dir_error) * self.Kd2 / dt
            self.prev_dir_error = dir_error

            headingerror = (self.desired_orientation - measured_orientation + 180) % 360 - 180
            self.integral += headingerror * dt

            pid_cap = headingerror * self.Kp1 + self.integral * self.Ki1 + (headingerror - self.previouserror) * self.Kd1 / dt

            F1 = 2 * math.cos(dir_theta) / math.sqrt(3) + pid_cap
            F2 = -(math.cos(dir_theta) + math.sqrt(3) * math.sin(dir_theta)) / math.sqrt(3) + pid_cap
            F3 = -(math.cos(dir_theta) - math.sqrt(3) * math.sin(dir_theta)) / math.sqrt(3) + pid_cap

            self.M1 = 90 + F1 * 90 * math.sqrt(3) / 2
            self.M2 = 90 + F2 * 90 * math.sqrt(3) / 2
            self.M3 = 90 + F3 * 90 * math.sqrt(3) / 2

            distance = math.sqrt(poserrorx**2 + poserrory**2)
            speedadjust = self.level
            
            # Slow down when approaching the target with another PID loop on the distance
            deriv_dist = (distance - self.previous_position_error) / dt
            if (deriv_dist * self.Kd3 + distance * self.Kp3) < 1:
                speedadjust = self.level * (deriv_dist * self.Kd3 + distance * self.Kp3)

            self.M1 = (self.M1 - 90) * speedadjust + 90
            self.M2 = (self.M2 - 90) * speedadjust + 90
            self.M3 = (self.M3 - 90) * speedadjust + 90
            
            self.previouserror = headingerror
            self.previous_position_error = distance

        # State 3: Stop
        elif self.state == 3:
            self.M1 = 90.0
            self.M2 = 90.0
            self.M3 = 90.0

        # Motor commands are limited to [0,180]
        self.M1 = max(0.0, min(180.0, self.M1))
        self.M2 = max(0.0, min(180.0, self.M2))
        self.M3 = max(0.0, min(180.0, self.M3))

        self.prex = self.x
        self.prey = self.y
        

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

        # 6. Blocking the robots on the edge of the environment
        if self.x < ROBOT_RADIUS:
            self.x = ROBOT_RADIUS
            self.vx = 0.0
        elif self.x > WIDTH - ROBOT_RADIUS:
            self.x = WIDTH - ROBOT_RADIUS
            self.vx = 0.0

        if self.y < ROBOT_RADIUS:
            self.y = ROBOT_RADIUS
            self.vy = 0.0
        elif self.y > HEIGHT - ROBOT_RADIUS:
            self.y = HEIGHT - ROBOT_RADIUS
            self.vy = 0.0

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


def handle_collisions(robots_dict):
    """Separates active robots to prevent overlapping upon contact."""
    # Filter to keep only active robots
    ids = [r_id for r_id, r in robots_dict.items() if r.is_active]
    
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            r1 = robots_dict[ids[i]]
            r2 = robots_dict[ids[j]]
            dx = r2.x - r1.x
            dy = r2.y - r1.y
            dist = math.hypot(dx, dy)
            min_dist = ROBOT_RADIUS * 2

            if 0 < dist < min_dist:
                overlap = 0.5 * (min_dist - dist)
                nx = dx / dist
                ny = dy / dist
                r1.x -= nx * overlap
                r1.y -= ny * overlap
                r2.x += nx * overlap
                r2.y += ny * overlap


# --- Instantiation of the 5 robots ---
robots = {
    i: RobotPhysique(
        robot_id=i,
        start_x=WIDTH * (2 * i - 1) / 10,  # Initial horizontal spacing
        start_y=HEIGHT // 2,
        color=ROBOT_COLORS[i]
    )
    for i in range(1, 6)
}


# --- MQTT Callbacks ---
def on_connect(client, userdata, flags, rc):
    print(f"Connected to MQTT broker {MQTT_BROKER} with result code {rc}")
    for i in range(1, 6):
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
                val = float(payload)
                
                if hasattr(target_robot, param):
                    if param == "level":
                        target_robot.level = val / 100.0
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
    pygame.display.set_caption("Nemo Simulator - 5 Robots")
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
    running = True
    
    # Create clickable zones (buttons) for each robot at the top left
    buttons = {}
    for i in range(1, 6):
        buttons[i] = pygame.Rect(10 + (i - 1) * 70, 10, 60, 30)

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    for r in robots.values():
                        r.reset_position()
            # --- Click detection ---
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:  # Left click
                    for r_id, rect in buttons.items():
                        if rect.collidepoint(event.pos):
                            # Toggle the robot state
                            robots[r_id].is_active = not robots[r_id].is_active

        # Simulation process
        dt = clock.tick(FPS) / 1000.0
        
        for r in robots.values():
            if r.is_active:  # Update physics only if active
                r.update_PID(dt)
                r.update_physics(dt)

        # Collision management
        handle_collisions(robots)

        # MQTT publish every 50ms
        current_time = pygame.time.get_ticks()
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

        pygame.display.flip()

    client.loop_stop()
    client.disconnect()
    pygame.quit()
    sys.exit()

if __name__ == "__main__":
    main()