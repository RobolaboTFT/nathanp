import json
import os
import shutil
import logging
import tkinter as tk
import cv2
import time
import sys
import math                  
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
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
        self.swarm_states: Dict[int, RobotState] = {i: RobotState(robot_id=i) for i in self._robot_ids_from_config()}
        
        # 2. Initialization of subsystems
        self.root = tk.Tk()
        
        network_cfg = self.config.get("network", {"broker_ip": "localhost", "broker_port": 1883})
        self.mqtt = MQTTManager(
            broker_ip=network_cfg["broker_ip"],
            broker_port=network_cfg["broker_port"],
            robots_config=self.config.get("robots", {})
        )
        
        # Shared coordinate frame (16:9 like the camera): robot positions, targets and video use it
        frame_cfg = self.config.get("frame", {"width": 640, "height": 360})
        frame_size = (frame_cfg["width"], frame_cfg["height"])
        self.vision = VisionTracker(display_width=frame_size[0], display_height=frame_size[1])
        self.ui = DashboardUI(self.root, self.swarm_states, frame_size)
        self.ui.set_broker(network_cfg["broker_ip"], network_cfg["broker_port"])
        if self.simulation:
            self.ui.set_position_source("sim")

        self.is_recording_pictures = False
        self.snapshot_requested = False  # save only the next frame
        self.snapshot_saved = threading.Event()  # set once the requested frame is written
        self.last_snapshot_path = None

        # Remote snapshot trigger (e.g. iPhone Shortcut): GET http://<mac-ip>:<port>/snapshot
        self.snapshot_port = network_cfg.get("snapshot_port", 8080)
        self.http_server = None

        # 3. Wiring of events between subsystems (callbacks)
        self._wire_events()

    def _robot_ids_from_config(self) -> list:
        """Robot ids listed in config.json ("Nemo3" -> 3), or 1..5 when none is listed."""
        ids = set()
        for info in self.config.get("robots", {}).values():
            name = str(info.get("id", ""))
            if name.startswith("Nemo") and name[4:].isdigit():
                ids.add(int(name[4:]))
        return sorted(ids) or list(range(1, 6))

    def _load_config(self) -> Dict[str, Any]:
        """Charge le fichier de configuration avec une valeur par défaut sécurisée."""
        try:
            with open("config.json", "r") as f:
                logger.info("Configuration config.json chargée avec succès.")
                return json.load(f)
        except Exception as e:
            logger.error(f"Impossible de charger config.json: {e}. Utilisation des paramètres par défaut.")
            return {"network": {"broker_ip": "localhost", "broker_port": 1883}, "robots": {}}

    def _wire_events(self):
        """Wires all the callbacks from different subsystems"""
        
        # Network > UI
        self.mqtt.on_telemetry_received = self._handle_telemetry
        self.mqtt.on_connection_change = self.ui.set_connection_status
        self.mqtt.on_calibration_result = self._handle_calibration_result
        
        # UI > Network
        self.ui.on_command = self._handle_ui_command
        self.ui.on_connect_request = self._handle_connect_request
        self.ui.on_picture_toggle = self._handle_picture_toggle
        self.ui.on_snapshot_request = self._handle_snapshot_request
        self.ui.on_window_close = self.shutdown
        self.ui.on_optimized_shape_request = self._handle_optimized_shape_request
        
        # Vision > Network & UI
        self.vision.on_robot_detected = self._handle_robot_detected
        self.vision.on_frame_ready = self._handle_frame_ready

    # ==========================================
    # HANDLERS
    # ==========================================

    # Topics only a robot (or the simulator) publishes. We subscribe to Nemo{i}/#, so our own commands
    # (level, state, desired_*, gains...) come back here too and must not make a silent robot look alive.
    ROBOT_TELEMETRY = {"measured_orientation", "M1", "M2", "M3", "computed_direction", "pos_rejected", "calib_progress"}

    def _handle_telemetry(self, robot_id: int, param: str, value: float):
        """Receive info and update the local state."""
        if robot_id in self.swarm_states:
            state = self.swarm_states[robot_id]
            state.update_parameter(param, value)
            if param in self.ROBOT_TELEMETRY:
                state.last_telemetry = time.time()
            # In simulation the simulator publishes x_pos / y_pos in place of the camera.
            # (With the camera, these topics are only the echo of our own publications.)
            elif self.simulation and param in ("x_pos", "y_pos"):
                state.last_detection = time.time()

    def _handle_calibration_result(self, robot_id: int, payload: str):
        """A robot finished its compass auto-calibration. Save the new values in config.json.
        Called from the MQTT thread."""
        if payload.startswith("FAIL"):
            status = f"Failed: {payload.partition(',')[2]}"
            logger.warning(f"Nemo{robot_id} compass calibration {status}")
        else:
            try:
                calib = [int(round(float(v))) for v in payload.split(",")]
                if len(calib) != 4:
                    raise ValueError
            except ValueError:
                logger.error(f"Invalid calibration payload from Nemo{robot_id}: {payload}")
                return
            old = self.mqtt.update_calibration(f"Nemo{robot_id}", calib)
            if old is None:
                status = f"Done (not saved, unknown robot): {calib}"
            else:
                self._save_config()
                status = f"Done: {', '.join(map(str, calib))}"
                logger.info(f"Nemo{robot_id} compass calibration updated: {old} -> {calib}")

        if robot_id in self.swarm_states:
            self.swarm_states[robot_id].calib_status = status
            self.swarm_states[robot_id].state = ControlState.STOP  # the robot stops by itself at the end

    def _save_config(self):
        """Writes the config back to config.json (one robot per line), keeping a .bak of the previous file."""
        try:
            if os.path.exists("config.json"):
                shutil.copyfile("config.json", "config.json.bak")
            robots = self.config.get("robots", {})
            robot_lines = ",\n".join(f"    {json.dumps(mac)}: {json.dumps(info)}" for mac, info in robots.items())
            network = json.dumps(self.config.get("network", {}), indent=2).replace("\n", "\n  ")
            with open("config.json", "w") as f:
                frame = json.dumps(self.config.get("frame", {"width": 640, "height": 360}))
                f.write(f'{{\n  "network": {network},\n  "frame": {frame},\n  "robots": {{\n{robot_lines}\n  }}\n}}\n')
        except Exception as e:
            logger.error(f"Failed to save config.json: {e}")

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
            self.swarm_states[robot_id].last_detection = time.time()
            # 2. Send to the robot via MQTT for its own position control
            self.mqtt.publish(f"Nemo{robot_id}/x_pos", x)
            self.mqtt.publish(f"Nemo{robot_id}/y_pos", y)

    def _handle_frame_ready(self, rgb_frame, raw_frame):
        """New anotated frame from the vision system is ready.
        Send it to the UI and optionally save the raw camera frame
        (no bounding boxes, full resolution) so it can be used for training."""
        self.ui.update_video_frame(rgb_frame)
        if self.is_recording_pictures or self.snapshot_requested:
            self.snapshot_requested = False
            filename = f"Pic/img_{int(time.time() * 1000)}.png"
            cv2.imwrite(filename, raw_frame)
            self.last_snapshot_path = filename
            self.snapshot_saved.set()

    def _handle_optimized_shape_request(self, targets: list):
        """
        Calculates the optimal assignment of robots to targets to minimize total distance 
        (Hungarian Algorithm), then sends the positioning commands.
        Returns {robot_id: target_index} so the UI can show who goes where, or None on error.
        """
        robot_ids = list(self.swarm_states.keys())
        n = len(robot_ids)
        
        # Ensure we have the same number of targets and robots
        if len(targets) != n:
            logger.error(f"Target count ({len(targets)}) does not match robot count ({n}).")
            return None
            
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

        return {robot_ids[i]: int(j) for i, j in zip(row_ind, col_ind)}

    def _handle_picture_toggle(self, is_recording: bool):
        """Activate or deactivate the picture recording mode."""
        self.is_recording_pictures = is_recording
        if is_recording:
            os.makedirs("Pic", exist_ok=True)
        logger.info(f"Enregistrement d'images: {'ON' if is_recording else 'OFF'}")

    def _handle_snapshot_request(self):
        """Save only the next camera frame."""
        os.makedirs("Pic", exist_ok=True)
        self.snapshot_saved.clear()
        self.snapshot_requested = True
        logger.info("Snapshot: next frame will be saved")

    # ==========================================
    # REMOTE SNAPSHOT (HTTP)
    # ==========================================

    def _start_http_server(self):
        """Small HTTP server so a phone on the same Wi-Fi can trigger a snapshot."""
        orchestrator = self

        class SnapshotHandler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.rstrip("/") != "/snapshot":
                    self._reply(404, "Not found. Use /snapshot")
                    return
                orchestrator._handle_snapshot_request()
                # Wait for the vision loop to write the next frame (runs every ~30 ms)
                if orchestrator.snapshot_saved.wait(timeout=3):
                    self._reply(200, f"Snapshot saved: {orchestrator.last_snapshot_path}")
                else:
                    orchestrator.snapshot_requested = False
                    self._reply(503, "No camera frame received, snapshot not saved")

            def _reply(self, code: int, text: str):
                body = text.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, format, *args):
                logger.info(f"HTTP {self.client_address[0]} - {format % args}")

        try:
            self.http_server = ThreadingHTTPServer(("0.0.0.0", self.snapshot_port), SnapshotHandler)
        except OSError as e:
            logger.error(f"Remote snapshot server not started on port {self.snapshot_port}: {e}")
            return
        threading.Thread(target=self.http_server.serve_forever, daemon=True).start()
        logger.info(f"Remote snapshot ready: http://<this-mac-ip>:{self.snapshot_port}/snapshot")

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
            # Started even without camera so the phone gets an explicit error instead of a timeout
            self._start_http_server()
        
        logger.info("Lancement de l'interface graphique.")
        self.root.mainloop()

    def shutdown(self):
        """Properly shutdown the application, stopping all the robots."""
        logger.info("Application shutdown requested...")
        try:
            for i in self.swarm_states:
                self.mqtt.publish(f"Nemo{i}/state", float(ControlState.STOP.value))
        except Exception:
            pass
        if self.http_server:
            self.http_server.shutdown()
        self.vision.stop()
        self.mqtt.stop()
        logger.info("Complete shutdown.")

if __name__ == "__main__":
    simulation_mode = "--sim" in sys.argv
    app = SwarmOrchestrator(simulation=simulation_mode)
    app.start()