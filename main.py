import json
import os
import logging
import tkinter as tk
import cv2
import time
import sys
import math                  
import numpy as np           
from scipy.optimize import linear_sum_assignment  
from typing import Dict, Any
from core.robot import RobotState, ControlState
from network.mqtt_manager import MQTTManager
from vision.tracker import VisionTracker
from ui.dashboard import DashboardUI

# Configuration du logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')
logger = logging.getLogger("Main")

class SwarmOrchestrator:
    """
    Orchastrator : links vision, network, GUI, and in-memory robot states.
    """
    def __init__(self, simulation: bool = False):
        self.simulation = simulation
        self.config = self._load_config()
        
        # 1. Initialization : stagte of the swarm robots
        self.swarm_states: Dict[int, RobotState] = {i: RobotState(robot_id=i) for i in range(1, 6)}
        
        # 2. Initialization of subsystems
        self.root = tk.Tk()
        
        network_cfg = self.config.get("network", {"broker_ip": "localhost", "broker_port": 1883})
        self.mqtt = MQTTManager(
            broker_ip=network_cfg["broker_ip"],
            broker_port=network_cfg["broker_port"],
            robots_config=self.config.get("robots", {})
        )
        
        self.vision = VisionTracker()
        self.ui = DashboardUI(self.root, self.swarm_states)
        
        self.is_recording_pictures = False
        
        # 3. Wiring of events between subsystems (callbacks)
        self._wire_events()

    def _load_config(self) -> Dict[str, Any]:
        """Charge le fichier de configuration avec une valeur par défaut sécurisée."""
        try:
            with open("config.json", "r") as f:
                logger.info("Configuration config.json chargée avec succès.")
                return json.load(f)
        except Exception as e:
            logger.error(f"Impossible de charger config.json: {e}. Utilisation des paramètres par défaut.")
            return {"network": {"broker_ip": "192.168.0.100", "broker_port": 1883}, "robots": {}}

    def _wire_events(self):
        """Wires all the callbacks from different subsystems"""
        
        # Network > UI
        self.mqtt.on_telemetry_received = self._handle_telemetry
        self.mqtt.on_connection_change = self.ui.set_connection_status
        
        # UI > Network
        self.ui.on_command = self._handle_ui_command
        self.ui.on_connect_request = self._handle_connect_request
        self.ui.on_picture_toggle = self._handle_picture_toggle
        self.ui.on_window_close = self.shutdown
        self.ui.on_optimized_shape_request = self._handle_optimized_shape_request
        
        # Vision > Network & UI
        self.vision.on_robot_detected = self._handle_robot_detected
        self.vision.on_frame_ready = self._handle_frame_ready

    # ==========================================
    # HANDLERS
    # ==========================================

    def _handle_telemetry(self, robot_id: int, param: str, value: float):
        """Receive info and update the local state."""
        if robot_id in self.swarm_states:
            self.swarm_states[robot_id].update_parameter(param, value)

    def _handle_ui_command(self, robot_id: int, param: str, value: float):
        """Receive a command from the UI and send it to the robot."""
        if robot_id in self.swarm_states:
            self.swarm_states[robot_id].update_parameter(param, value)
        self.mqtt.publish(f"Nemo{robot_id}/{param}", value)

    def _handle_connect_request(self, ip: str, port: int):
        """Receive a connection request from the UI."""
        self.mqtt.broker_ip = ip
        self.mqtt.broker_port = port
        self.mqtt.start()

    def _handle_robot_detected(self, robot_id: int, x: float, y: float):
        """The AI (YOLO) has detected a robot. Update its state and notify the robot."""
        if robot_id in self.swarm_states:
            # 1. Update the Python model
            self.swarm_states[robot_id].x_pos = x
            self.swarm_states[robot_id].y_pos = y
            # 2. Send to the robot via MQTT for its own position control
            self.mqtt.publish(f"Nemo{robot_id}/x_pos", x)
            self.mqtt.publish(f"Nemo{robot_id}/y_pos", y)

    def _handle_frame_ready(self, rgb_frame):
        """New anotated frame from the vision system is ready. 
        Send it to the UI and optionally save it."""
        self.ui.update_video_frame(rgb_frame)
        if self.is_recording_pictures:
            bgr_frame = cv2.cvtColor(rgb_frame, cv2.COLOR_RGB2BGR)
            filename = f"Pic/img_{int(time.time() * 1000)}.png"
            cv2.imwrite(filename, bgr_frame)

    def _handle_optimized_shape_request(self, targets: list):
        """
        Calculates the optimal assignment of robots to targets to minimize total distance 
        (Hungarian Algorithm), then sends the positioning commands.
        """
        robot_ids = list(self.swarm_states.keys())
        n = len(robot_ids)
        
        # Ensure we have the same number of targets and robots
        if len(targets) != n:
            logger.error(f"Target count ({len(targets)}) does not match robot count ({n}).")
            return
            
        # 1. Build the cost matrix (n x n)
        cost_matrix = np.zeros((n, n))
        
        for i, r_id in enumerate(robot_ids):
            robot = self.swarm_states[r_id]
            # Use current position; fallback to (0,0) if the robot hasn't reported its position yet
            rx = robot.x_pos if robot.x_pos != -1.0 else 0.0
            ry = robot.y_pos if robot.y_pos != -1.0 else 0.0
            
            for j, (tx, ty) in enumerate(targets):
                # Calculate Euclidean distance between robot i and target j
                dist = math.hypot(rx - tx, ry - ty)
                cost_matrix[i, j] = dist
                
        # 2. Solve the assignment problem using the Hungarian algorithm
        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        
        # 3. Apply and broadcast the commands
        logger.info("Sending optimized formation (Hungarian Algorithm):")
        for i, j in zip(row_ind, col_ind):
            r_id = robot_ids[i]
            target_x, target_y = targets[j]
            
            logger.info(f" -> Robot Nemo {r_id} assigned to target {j+1} ({target_x:.1f}, {target_y:.1f})")
            
            # Update Python model in memory
            self.swarm_states[r_id].update_parameter("desired_x_pos", target_x)
            self.swarm_states[r_id].update_parameter("desired_y_pos", target_y)
            self.swarm_states[r_id].update_parameter("state", float(ControlState.POSITION.value))
            
            # Send commands to the actual robot via MQTT
            self.mqtt.publish(f"Nemo{r_id}/desired_x_pos", target_x)
            self.mqtt.publish(f"Nemo{r_id}/desired_y_pos", target_y)
            self.mqtt.publish(f"Nemo{r_id}/state", float(ControlState.POSITION.value))

    def _handle_picture_toggle(self, is_recording: bool):
        """Activate or deactivate the picture recording mode."""
        self.is_recording_pictures = is_recording
        if is_recording:
            os.makedirs("Pic", exist_ok=True)
        logger.info(f"Enregistrement d'images: {'ON' if is_recording else 'OFF'}")

    # ==========================================
    # LOOP START / STOP
    # ==========================================

    def _vision_loop(self):
        """
        Async loop to process vision frames. 
        This method is called every 30 ms by the Tkinter main loop.
        """
        self.vision.process_next_frame()
        self.root.after(30, self._vision_loop)

    def start(self):
        """Start the orchestrator
        If we are in a simulation, we skip the vision system"""
        if self.simulation:
            logger.info("Simulation mode activated. Vision system is disabled.")
        else:
            if self.vision.start():
                self._vision_loop()
            else:
                logger.error("Failed to start the vision system. Interface launched without camera.")
        
        logger.info("Lancement de l'interface graphique.")
        self.root.mainloop()

    def shutdown(self):
        """Properly shutdown the application, stopping all the robots."""
        logger.info("Application shutdown requested...")
        try:
            for i in range(1, 6):
                self.mqtt.publish(f"Nemo{i}/state", float(ControlState.STOP.value))
        except Exception:
            pass
        self.vision.stop()
        self.mqtt.stop()
        logger.info("Complete shutdown.")

if __name__ == "__main__":
    simulation_mode = "--sim" in sys.argv
    app = SwarmOrchestrator(simulation=simulation_mode)
    app.start()