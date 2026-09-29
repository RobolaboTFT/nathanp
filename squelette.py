import pygame
import math
import sys
import paho.mqtt.client as mqtt

# --- Visual variables ---
POOL_COLOR = (176, 226, 255)
ROBOT_COLOR = (255, 255, 0)
ROBOT_RADIUS = 25
WIDTH, HEIGHT = 800, 600
FPS = 60

# --- MQTT variables ---
MQTT_BROKER = "localhost" 
MQTT_PORT = 1883
ROBOT_NAME = "Nemo1"

class RobotPhysique:
    def __init__(self, x, y):
        self.x = x
        self.y = y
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
        self.force_multiplier:float = 30    # Global power of the simulated motors
        self.torque_multiplier:float = 30     # Efficiency of the rotation
        self.linear_viscosity:float = 0.2     # Water viscosity on translation (1 = none, 0 = frozen)
        self.angular_viscosity:float = 0.2    # Water viscosity on rotation
        self.mass:float = 1.0 
        #self.inertia = self.mass * ROBOT_RADIUS**2 / 2
        self.inertia:float = 1.0

        # --- Command variables ---
        self.state = 3  # 3 = STOP par défaut
        self.level = 0.0
        
        self.desired_direction = 0.0
        self.desired_rotation = 0.0
        self.desired_orientation = 0.0
        self.desired_x_pos = 0.0
        self.desired_y_pos = 0.0
        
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

    def reset_position(self, start_x, start_y):
        """Reset the robot to the center of the screen in STOP mode."""
        self.x = start_x
        self.y = start_y
        self.angle = 0.0  # Starting angle
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        self.M1 = 90.0
        self.M2 = 90.0
        self.M3 = 90.0
        self.state = 3     
        self.reset_val()   # Empty the PID memory for a fresh sart
        self.prex = -1.0
        self.prey = -1.0
    
    def update_PID(self, dt):
        """Exact PID control loop in arduino"""
        if dt < 0.01:
            return  # Security to avoid division by zero or too small dt

        measured_orientation = self.angle
        
        # State 0 : Moving in a direction while maintaining the heading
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

        # State 1 : Pure rotation control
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

        # State 2 : Position control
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

        # State 3 : Stop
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
        # 1. Thrust normzalization [-1,1]
        T1 = (self.M1 - 90.0) / 90.0
        T2 = (self.M2 - 90.0) / 90.0
        T3 = (self.M3 - 90.0) / 90.0
        
        # 2. Sum of forces in local coordinates system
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
        self.y -= self.vy*dt  # Y axis inverted in PyGames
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

    def draw(self, surface):
        """Drawing robot and heading"""
        pygame.draw.circle(surface, (0, 0, 0), (int(self.x), int(self.y)), ROBOT_RADIUS + 2, 1)
        pygame.draw.circle(surface, ROBOT_COLOR, (int(self.x), int(self.y)), ROBOT_RADIUS)
        
        rad = math.radians(self.angle)
        end_x = self.x + ROBOT_RADIUS * math.cos(rad)
        end_y = self.y - ROBOT_RADIUS * math.sin(rad)
        pygame.draw.line(surface, (255, 0, 0), (int(self.x), int(self.y)), (int(end_x), int(end_y)), 4)

#Gloval variable for access through MQTT callbacks
robot = RobotPhysique(WIDTH // 2, HEIGHT // 2)

# --- MQTT Callbacks ---
def on_connect(client, userdata, flags, rc):
    print(f"Connecté au broker MQTT {MQTT_BROKER} avec le code {rc}")
    client.subscribe(f"{ROBOT_NAME}/#")

def on_message(client, userdata, msg):
    """Intercepte les consignes du dashboard et met à jour le robot virtuel."""
    topic = msg.topic
    try:
        payload = msg.payload.decode('utf-8')
        val = float(payload)
        param = topic.split("/")[-1]
        
        if hasattr(robot, param):
            if param == "level":
                robot.level = val / 100.0
            # --- CORRECTION DE L'ÉCHELLE DES COORDONNÉES CIBLES ---
            elif param == "desired_x_pos":
                robot.desired_x_pos = val * (WIDTH / 480.0)
            elif param == "desired_y_pos":
                robot.desired_y_pos = val * (HEIGHT / 320.0)
            else:
                setattr(robot, param, val)
                
            # Réinitialisation des erreurs sur changement de consigne ou de PID
            if param in ["Kp1", "Kp2", "Kp3", "Ki1", "Ki2", "Kd1", "Kd2", "Kd3", 
                         "state", "desired_direction", "desired_rotation", 
                         "desired_orientation", "desired_x_pos", "desired_y_pos"]:
                robot.reset_val()
                
            print(f"[{ROBOT_NAME}] {param} mis à jour : {val}")
    except ValueError:
        pass

def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Simulateur Nemo - Connecté au Dashboard")
    clock = pygame.time.Clock()

    client = mqtt.Client()
    client.on_connect = on_connect
    client.on_message = on_message
    
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, 60)
        client.loop_start()  
    except Exception as e:
        print(f"Erreur de connexion MQTT: {e}. Le simulateur tournera hors-ligne.")

    last_pub_time = 0
    running = True

    robot.state = 3             

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    robot.reset_position(WIDTH // 2, HEIGHT // 2)

        #  Simulation process
        dt = clock.tick(FPS) / 1000.0
        robot.update_PID(dt)
        #print(f"M1: {robot.M1:.2f}, M2: {robot.M2:.2f}, M3: {robot.M3:.2f}")
        robot.update_physics(dt)

        # MQTT publish every 50ms
        current_time = pygame.time.get_ticks()
        if current_time - last_pub_time > 50:
            client.publish(f"{ROBOT_NAME}/measured_orientation", robot.angle)
            client.publish(f"{ROBOT_NAME}/M1", robot.M1)
            client.publish(f"{ROBOT_NAME}/M2", robot.M2)
            client.publish(f"{ROBOT_NAME}/M3", robot.M3)
            client.publish(f"{ROBOT_NAME}/computed_direction", robot.computed_direction)

            #bypassing vision module
            client.publish(f"{ROBOT_NAME}/x_pos", robot.x*480/WIDTH)
            client.publish(f"{ROBOT_NAME}/y_pos", robot.y*320/HEIGHT)

            last_pub_time = current_time

        # Rendering
        screen.fill(POOL_COLOR)
        robot.draw(screen)
        pygame.display.flip()

    client.loop_stop()
    client.disconnect()
    pygame.quit()
    sys.exit()

if __name__ == "__main__":
    main()