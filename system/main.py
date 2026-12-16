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
import signal
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np           
from scipy.optimize import linear_sum_assignment  
from typing import Dict, Any, Optional
from core.robot import RobotState, ControlState, robot_ids_from_config
from network.mqtt_manager import MQTTManager
from vision.tracker import VisionTracker
from ui.dashboard import DashboardUI
from core.helpers import Helper, HelperProcesses
from vision.swarm_map import SwarmMap
from vision.recorder import TrialRecorder, place_in_panel, PANEL_W, PANEL_H
from core.formation import check_path, make_template, shape_targets
from core.formation_runner import FormationRunner, POSITION_STALE_S

# Relative paths (config.json, best9.pt, ...) are resolved from this folder, whatever the launch directory
os.chdir(os.path.dirname(os.path.abspath(__file__)))

# Configuration du logging
logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(name)s - %(levelname)s - %(message)s')
logger = logging.getLogger("Main")

class SwarmOrchestrator:
    """
    Orchastrator : links vision, network, GUI, and in-memory robot states.
    """
    def __init__(self, simulation: bool = False, virtual_lidar_in_sim: bool = False,
                 swarm: bool = True, helpers: bool = True, walls: bool = True):
        self.simulation = simulation
        self.walls_enabled = walls   # False (--no-wall): no virtual wall, only the pool edges
        self.config = self._load_config()
        self.helpers = HelperProcesses(self._helper_list(simulation, virtual_lidar_in_sim, swarm) if helpers else [],
                                       workdir=os.path.dirname(os.path.abspath(__file__)))
        self._shut_down = False
        
        # 1. Initialization : stagte of the swarm robots
        self.swarm_states: Dict[int, RobotState] = {i: RobotState(robot_id=i) for i in robot_ids_from_config(self.config)}
        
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
        # Optional key "vision" of config.json: {"device": "auto" | "mps" | "cpu"}
        vision_cfg = self.config.get("vision", {})
        video = sys.argv[sys.argv.index("--video") + 1] if "--video" in sys.argv[:-1] else None
        self.vision = VisionTracker(display_width=frame_size[0], display_height=frame_size[1],
                                    device=vision_cfg.get("device", "auto"), source=video)
        self.ui = DashboardUI(self.root, self.swarm_states, frame_size)
        self.ui.set_broker(network_cfg["broker_ip"], network_cfg["broker_port"])
        if self.simulation:
            self.ui.set_position_source("sim")
        # Lidar swarm controls: always in simulation; with the real robots only once their firmware
        # knows state 5 (older firmware keeps its last motor command): set "swarm": {"real_robots": true}
        if self.simulation or self.config.get("swarm", {}).get("real_robots", False):
            self.ui.enable_swarm_mode()
        if not self.simulation:
            # Same free space between the hulls as the simulator's default (60 px for robots 33 px wide):
            # the real robots, thrusters included, are 53 px wide ("robot_radius" 40 in config.json)
            self.ui.swarm_spacing_var.set("80")
            self.ui.moving_formation.spacing_var.set("80")
            self.ui.fixed_shape.spacing_var.set("80")
        self.ui.set_helpers([h.name for h in self.helpers.helpers])
        # With the camera, the virtual lidar needs each robot's "Motor 1 up" reference of the session
        self.compass_up: Dict[int, float] = {}
        self.ui.require_compass_up = not simulation and any(h.script == "virtual_lidar.py" for h in self.helpers.helpers)

        # Lidar map (sim videos and right half of the real+sim video) and trial recorders
        vl_cfg, swarm_cfg = self.config.get("virtual_lidar", {}), self.config.get("swarm", {})
        k = swarm_cfg.get("brain_per_scan_unit", 960 / frame_size[0])
        # In simulation the walls of the simulator are shown even if config.json does not list them
        walls = list(vl_cfg.get("walls", []))
        if simulation and not walls:
            walls = [[313.33, 0, 326.67, 130], [313.33, 230, 326.67, 360]]
        if not self.walls_enabled:
            walls = []
        radius = 25.0 if simulation else swarm_cfg.get("robot_radius", 25.0)   # the simulated robots keep their size
        self.swarm_map = SwarmMap(list(self.swarm_states), frame_size, radius / k,
                                  pool=vl_cfg.get("pool"), walls=walls,
                                  heading_sign=1.0 if vl_cfg.get("heading_sign", 1) >= 0 else -1.0, sim=simulation)
        # Three independent recordings (they can run at the same time):
        # "swarm" = real + sim side by side, "sim" = map only, "real" = camera only; each with its .jsonl log
        self.recorders = {
            "swarm": TrialRecorder(prefix="swarm"),
            "sim": TrialRecorder(prefix="sim", size=(PANEL_W, PANEL_H)),
            "real": TrialRecorder(prefix="real", size=(PANEL_W, PANEL_H)),
        }
        self.recorder = self.recorders["swarm"]
        if not simulation:
            self._load_compass_up()

        # Moving formation (camera positions): same pool and walls as the lidar map, in camera px.
        # Margin around each robot center: its radius (camera px) + 10 px
        pool = vl_cfg.get("pool") or [0, 0, frame_size[0], frame_size[1]]
        self.formation = FormationRunner(self._formation_send, tuple(pool), [tuple(w) for w in walls],
                                         margin=radius / k + 10.0)
        self.ui.set_formation_area(tuple(pool), [tuple(w) for w in walls], radius / k + 10.0,
                                   self.formation.params)

        self.latest_raw_frame = None
        self.latest_ui_frame = None     # last annotated frame from the vision thread, for the interface
        self.latest_cnn_frame = None    # same with the CNN boxes, full resolution (BGR), for the videos
        self.video_cnn = False          # CNN vision checkbox: real videos show the CNN boxes
        self._shown_ui_frame = None

        self.is_recording_pictures = False
        self.snapshot_requested = False  # save only the next frame
        self.snapshot_saved = threading.Event()  # set once the requested frame is written
        self.last_snapshot_path = None

        # Remote snapshot trigger (e.g. iPhone Shortcut): GET http://<mac-ip>:<port>/snapshot
        self.snapshot_port = network_cfg.get("snapshot_port", 8080)
        self.http_server = None

        # 3. Wiring of events between subsystems (callbacks)
        self._wire_events()

    def _helper_list(self, simulation: bool, virtual_lidar_in_sim: bool, swarm: bool) -> list:
        """Programs to start with the dashboard (see the options at the end of this file)."""
        helpers = []
        no_wall = [] if self.walls_enabled else ["--no-wall"]
        if simulation:
            helpers.append(Helper("simulator", "simulation.py", (["--no-lidar"] if virtual_lidar_in_sim else []) + no_wall))
        if swarm:
            # No lidar on the real robots yet: their scans are built from the camera, unless
            # config.json says "virtual_lidar": {"enabled": false}
            real_virtual = self.config.get("virtual_lidar", {}).get("enabled", True)
            if (simulation and virtual_lidar_in_sim) or (not simulation and real_virtual):
                helpers.append(Helper("virtual lidar", "virtual_lidar.py", (["--sim"] if simulation else []) + no_wall))
            # --sim: the simulated robots push exactly along their heading (no thrust offset)
            helpers.append(Helper("swarm node", "swarm_node.py", ["--sim"] if simulation else []))
        return helpers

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
        self.mqtt.on_connection_change = self._handle_connection_change
        self.mqtt.on_robot_initialized = self._handle_robot_initialized
        self.mqtt.on_calibration_result = self._handle_calibration_result
        self.mqtt.on_json_received = lambda r, kind, data: self.swarm_map.on_json(r, kind, data)
        
        # UI > Network
        self.ui.on_command = self._handle_ui_command
        self.ui.on_connect_request = self._handle_connect_request
        self.ui.on_picture_toggle = self._handle_picture_toggle
        self.ui.on_snapshot_request = self._handle_snapshot_request
        self.ui.on_window_close = self.shutdown
        self.ui.on_compass_up = self._handle_compass_up
        self.ui.on_video_toggle = self._handle_video_toggle
        self.ui.on_lidar_toggle = self._handle_lidar_toggle
        self.ui.on_formation_toggle = self._handle_formation_toggle
        self.ui.on_cnn_toggle = self._handle_cnn_toggle
        self.ui.on_optimized_shape_request = self._handle_optimized_shape_request
        self.ui.on_formation_start = self.start_formation
        self.ui.on_formation_stop = self.stop_formation
        self.ui.on_shape_place = self.place_shape
        self.ui.on_formation_lenient = self.formation.set_lenient
        self.ui.formation_view = self.formation.view
        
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
            # Lidar map: compass, state and swarm settings (our own commands come back too), positions
            self.swarm_map.update_value(robot_id, param, value)
            if param == "y_pos":   # x_pos then y_pos: the pair is complete
                self.swarm_map.update_position(robot_id, state.x_pos, state.y_pos)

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
            frame = json.dumps(self.config.get("frame", {"width": 640, "height": 360}))
            # Any other key (swarm, virtual_lidar...) is written back unchanged, one per line
            others = "".join(f',\n  {json.dumps(k)}: {json.dumps(v)}' for k, v in self.config.items()
                             if k not in ("network", "frame", "robots"))
            with open("config.json", "w") as f:
                f.write(f'{{\n  "network": {network},\n  "frame": {frame},\n  "robots": {{\n{robot_lines}\n  }}{others}\n}}\n')
        except Exception as e:
            logger.error(f"Failed to save config.json: {e}")

    def _handle_ui_command(self, robot_id: int, param: str, value: float):
        """Receive a command from the UI and send it to the robot."""
        if robot_id in self.swarm_states:
            self.swarm_states[robot_id].update_parameter(param, value)
        self.mqtt.publish(f"Nemo{robot_id}/{param}", value)

    def _handle_compass_up(self, robot_id: int, value: float):
        """'Motor 1 up' clicked: the compass value of this robot with motor 1 to the top of the video.
        Sent to the virtual lidar and saved in config.json ("compass_up" of the robot, like its compass
        calibration "calib"), so the next session starts with it. Click again if it has drifted."""
        self._set_compass_up(robot_id, value)
        logger.info(f"Nemo{robot_id}: motor 1 up at compass {value:.1f}°")
        if self.simulation:
            return   # the simulated compass is not the real robot's: config.json keeps the real value
        info = self._robot_config(robot_id)
        if info is None:
            logger.warning(f"Nemo{robot_id} not in config.json: motor 1 up not saved")
            return
        old = info.get("compass_up")
        info["compass_up"] = round(value % 360, 1)
        self._save_config()
        logger.info(f"Nemo{robot_id} motor 1 up saved in config.json: {old} -> {info['compass_up']}")

    # The Cap (desired_orientation) follows compass_up: the robot keeps its motor 1 to the top of the
    # video, so the direction dial and the swarm push in the video's directions. Sent when compass_up
    # changes (the Motor 1 up button sends it itself), when a robot connects (its firmware starts at 0)
    # and when the dashboard connects to the broker (references loaded from config.json).
    CAP_AFTER_INIT_S = 1.0   # the robot subscribes to Nemo{i}/# only once it has its Init message

    def _send_cap(self, robot_id: int):
        value = self.compass_up.get(robot_id)
        if value is None:
            return
        self._handle_ui_command(robot_id, "desired_orientation", round(value % 360, 1))
        logger.info(f"Nemo{robot_id}: Cap set to motor 1 up ({value:.1f}°)")

    def _handle_robot_initialized(self, robot_id: int):
        """A robot (re)connected and got its Init message (MQTT thread)."""
        if robot_id in self.compass_up:
            threading.Timer(self.CAP_AFTER_INIT_S, self._send_cap, args=(robot_id,)).start()

    def _handle_connection_change(self, connected: bool):
        self.ui.set_connection_status(connected)
        if connected:
            for robot_id in list(self.compass_up):
                self._send_cap(robot_id)

    def _set_compass_up(self, robot_id: int, value: float):
        self.compass_up[robot_id] = value
        self.ui.compass_up[robot_id] = value
        self.swarm_map.set_compass_up(robot_id, value)
        self.mqtt.publish(f"Nemo{robot_id}/compass_up", value)

    def _robot_config(self, robot_id: int) -> Optional[dict]:
        """The entry of config.json's "robots" for Nemo{robot_id}, or None."""
        for info in self.config.get("robots", {}).values():
            if info.get("id") == f"Nemo{robot_id}":
                return info
        return None

    def _load_compass_up(self):
        """Motor 1 up references saved in config.json by an earlier session (real robots only)."""
        loaded = []
        for robot_id in self.swarm_states:
            info = self._robot_config(robot_id)
            value = info.get("compass_up") if info else None
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                self._set_compass_up(robot_id, float(value))
                loaded.append(f"Nemo{robot_id}: {value:.1f}°")
        if loaded:
            logger.info(f"Motor 1 up from config.json: {', '.join(loaded)} (click Motor 1 up again if it has drifted)")

    # ==========================================
    # TRIAL VIDEO AND LIDAR MAP
    # ==========================================

    def _handle_video_toggle(self, kind: str, start: bool) -> bool:
        """kind: "swarm" (real + sim + log), "sim" or "real"."""
        recorder = self.recorders[kind]
        if start:
            return recorder.start()
        summary = recorder.stop()
        if summary:
            self.ui.show_video_saved(summary)
        return True

    def _handle_cnn_toggle(self, show: bool):
        """CNN vision checkbox: CNN boxes in the real video and the real half of the real+sim video."""
        self.video_cnn = show

    def _handle_formation_toggle(self, show: bool):
        """Formation checkbox: desired formation drawn on the map of the videos or not."""
        self.swarm_map.show_formation = show

    def _handle_lidar_toggle(self, show: bool):
        """Lidar checkbox: lidar drawn on the map of the videos, or only the robots."""
        self.swarm_map.show_lidar = show

    def _real_frame(self):
        """Camera view only, scaled into 960x540. CNN vision ticked: as on the dashboard (CNN boxes,
        robot dots with their number, targets)."""
        frame = self.latest_raw_frame
        if self.video_cnn and self.latest_cnn_frame is not None:
            frame = self.latest_cnn_frame
        panel = place_in_panel(frame, PANEL_W, PANEL_H,
                               "No camera (simulation)" if self.simulation else "No camera image")
        if self.video_cnn and frame is not None:   # same overlay as the dashboard's video
            panel = self.swarm_map.draw_markers_on_camera(panel, self._camera_markers())
        return panel

    def _sim_frame(self, started=None):
        """Sim / lidar map only (960x540), with the time since `started`."""
        return self.swarm_map.render(PANEL_W, PANEL_H, started)

    def _camera_markers(self) -> dict:
        """What the dashboard draws over its video, for the CNN vision videos: robots seen (same
        rule as the dashboard: a position less than 5 s old) and their target in POSITION mode."""
        now, markers = time.time(), {}
        for r_id, st in self.swarm_states.items():
            seen = st.x_pos >= 0 and st.y_pos >= 0 and (st.last_detection == 0 or now - st.last_detection < 5.0)
            target = None
            if st.state == ControlState.POSITION and st.desired_x_pos >= 0 and st.desired_y_pos >= 0:
                target = (st.desired_x_pos, st.desired_y_pos)
            markers[r_id] = {"pos": (st.x_pos, st.y_pos) if seen else None, "target": target}
        return markers

    def _video_frame(self):
        """Camera with the virtual walls on the left, lidar map on the right (both 960x540, same framing)."""
        left = self._real_frame()
        if self.latest_raw_frame is not None:
            left = self.swarm_map.draw_walls_on_camera(left)
        right = self._sim_frame(self.recorder.started)
        return np.hstack((left, right))

    def _trial_log(self) -> dict:
        snap = self.swarm_map.snapshot()
        for r_id, robot in snap["robots"].items():
            if r_id in self.swarm_states:
                robot["state"] = self.swarm_states[r_id].state.name
        formation = self.formation.log_entry()
        if formation is not None:
            snap["formation"] = formation
        return snap

    def _media_loop(self):
        """Every 25 ms: frames due for the recordings."""
        try:
            self.swarm_map.set_formation(self.formation.view())
            self.recorder.tick(self._video_frame, self._trial_log)
            sim_rec = self.recorders["sim"]
            sim_rec.tick(lambda: self._sim_frame(sim_rec.started), self._trial_log)
            self.recorders["real"].tick(self._real_frame, self._trial_log)
        except Exception as e:
            logger.error(f"Lidar map / video: {e}")
        self.root.after(25, self._media_loop)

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
            self.swarm_map.update_position(robot_id, x, y)
            # 2. Send to the robot via MQTT for its own position control
            self.mqtt.publish(f"Nemo{robot_id}/x_pos", x)
            self.mqtt.publish(f"Nemo{robot_id}/y_pos", y)

    def _handle_frame_ready(self, rgb_frame, raw_frame, cnn_frame=None):
        """New annotated frame from the vision system (called in the vision thread).
        Kept for the interface, which shows it from its own thread (_video_display_loop: Tkinter
        must only be used from its thread), and optionally saves the raw camera frame
        (no bounding boxes, full resolution) so it can be used for training."""
        self.latest_ui_frame = rgb_frame
        self.latest_raw_frame = raw_frame   # left half of the trial video
        self.latest_cnn_frame = cnn_frame   # same with the CNN boxes (CNN vision checkbox)
        if self.is_recording_pictures or self.snapshot_requested:
            self.snapshot_requested = False
            filename = f"Pic/img_{int(time.time() * 1000)}.png"
            cv2.imwrite(filename, raw_frame)
            self.last_snapshot_path = filename
            self.snapshot_saved.set()

    def _handle_optimized_shape_request(self, targets: list):
        """
        Calculates the optimal assignment of robots to targets to minimize the sum of squared distances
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
                # Squared distance, not distance: with plain distances, robots and targets in a line
                # give every assignment almost the same total, and a robot at the back can be sent to a
                # front target, driving through the others. Squared distances keep the robots' order
                # (straight paths taken together do not run into each other) and shorten the longest trip.
                cost_matrix[i, j] = (rx - tx) ** 2 + (ry - ty) ** 2
                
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

    # ==========================================
    # MOVING FORMATION
    # ==========================================

    FORMATION_PERIOD_MS = 200   # 5 Hz: about every camera position (~7 Hz), no need to go faster

    def _detected_positions(self) -> Dict[int, Any]:
        """robot_id -> (x, y) on the video, or None if not detected for POSITION_STALE_S."""
        now = time.time()
        return {r: (s.x_pos, s.y_pos) if s.x_pos >= 0 and now - s.last_detection < POSITION_STALE_S else None
                for r, s in self.swarm_states.items()}

    def start_formation(self, shape: str, spacing: float, end, start=None, orientation_deg=None,
                        v_max=None) -> list:
        """Starts a moving formation with every robot detected now. end / start: (x, y) on the video
        (start: the robots' centroid if None). Returns the problems ([] = started)."""
        detected = {r: p for r, p in self._detected_positions().items() if p is not None}
        problems = self.formation.start(shape, spacing, tuple(end), detected,
                                        tuple(start) if start is not None else None, orientation_deg, v_max)
        if problems:
            logger.warning("Formation not started: " + "; ".join(problems))
        return problems

    def place_shape(self, shape: str, spacing: float, center, orientation_deg: float = 0.0):
        """Fixed shape tab: the detected robots go straight to the places of the shape centered on
        `center` (Hungarian assignment), in POSITION mode. A moving formation in progress is ended.
        Returns (problems, {robot_id: (x, y)}); nothing is sent if there is a problem."""
        detected = {r: p for r, p in self._detected_positions().items() if p is not None}
        if not detected:
            return ["no robot detected"], {}
        try:
            template = make_template(shape, len(detected), spacing)
        except ValueError as e:
            return [str(e)], {}
        center = (float(center[0]), float(center[1]))
        f = self.formation
        problems = list(dict.fromkeys(p.replace(" at the start", "").replace(" at the end", "")
                                      for p in check_path(template, center, center, orientation_deg,
                                                          f.pool, f.walls, f.margin)))
        if problems:
            return problems, {}
        if f.running:
            f.stop("fixed shape placed", keep=list(detected))   # they get new targets just below
        targets = shape_targets(shape, spacing, center, orientation_deg, detected)
        logger.info(f"Fixed shape {shape} x{len(targets)} (spacing {spacing:.0f}) at "
                    f"({center[0]:.0f}, {center[1]:.0f}), facing {orientation_deg:.0f}°:")
        for r, (x, y) in sorted(targets.items()):
            logger.info(f" -> Nemo{r} to ({x:.1f}, {y:.1f})")
            self._formation_send(r, "desired_x_pos", round(x, 1))
            self._formation_send(r, "desired_y_pos", round(y, 1))
            self._formation_send(r, "state", float(ControlState.POSITION.value))
        return [], targets

    def stop_formation(self):
        self.formation.stop("stopped from the interface")

    def _formation_send(self, robot_id: int, param: str, payload):
        """Commands of the formation runner, kept in the in-memory state like the interface's."""
        state = self.swarm_states.get(robot_id)
        if state is not None:
            if param == "desired_pos":
                x, y = (float(v) for v in str(payload).split(","))
                state.update_parameter("desired_x_pos", x)
                state.update_parameter("desired_y_pos", y)
            else:
                state.update_parameter(param, payload)
        self.mqtt.publish(f"Nemo{robot_id}/{param}", payload)

    def _formation_loop(self):
        """Every FORMATION_PERIOD_MS: one step of the running formation (nothing if none)."""
        try:
            if self.formation.running:
                # A robot put in another mode from the interface (Stop all, a click...) ends the run
                left = [r for r in self.formation.robot_ids
                        if self.swarm_states[r].state != ControlState.POSITION]
                if left:
                    self.formation.stop("mode changed for " + ", ".join(f"Nemo{r}" for r in left), keep=left)
                else:
                    self.formation.tick(self._detected_positions(), time.time())
        except Exception as e:
            logger.error(f"Formation: {e}")
            self.formation.stop(f"error: {e}")
        self.root.after(self.FORMATION_PERIOD_MS, self._formation_loop)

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

    def _video_display_loop(self):
        """Every 10 ms: shows the last camera frame if it is new, so each camera frame (30 per
        second) is shown within 10 ms. The capture and YOLO run in the vision thread (VisionTracker),
        so the positions do not wait for the interface."""
        frame = self.latest_ui_frame
        if frame is not None and frame is not self._shown_ui_frame:
            self._shown_ui_frame = frame
            self.ui.update_video_frame(frame)
        self.root.after(10, self._video_display_loop)

    # Keep-alive of the robots' watchdog: a robot that hears no command for 1 s stops (firmware). The camera
    # positions are not enough (none while a robot is not seen, e.g. in DIRECTION mode), so the dashboard
    # also sends Nemo{i}/heartbeat. It runs in the Tkinter loop: if the interface hangs, the robots stop.
    HEARTBEAT_PERIOD_MS = 250

    def _heartbeat_loop(self):
        if self._shut_down:
            return
        for robot_id in self.swarm_states:
            self.mqtt.publish(f"Nemo{robot_id}/heartbeat", 1)
        self.root.after(self.HEARTBEAT_PERIOD_MS, self._heartbeat_loop)

    def _helpers_loop(self):
        """Every second: shows which helper programs are running, and warns once when one stops."""
        status = self.helpers.status()
        self.ui.update_helpers(status)
        # Re-sent every second, so a virtual lidar that restarts gets the references back
        for robot_id, value in self.compass_up.items():
            self.mqtt.publish(f"Nemo{robot_id}/compass_up", value)
        for name, code in status.items():
            if code is not None and name not in self._reported_stops:
                self._reported_stops.add(name)
                self.ui.show_status(f"{name} stopped (exit code {code}), see logs/{name.replace(' ', '_')}.log", "error")
                logger.error(f"Helper '{name}' stopped with exit code {code}")
        self.root.after(1000, self._helpers_loop)

    def start(self):
        """Start the orchestrator
        If we are in a simulation, we skip the vision system"""
        # Ctrl+C or kill in the terminal: same clean shutdown as closing the window
        signal.signal(signal.SIGTERM, lambda *a: self.root.after(0, self.ui._handle_close))
        signal.signal(signal.SIGINT, lambda *a: self.root.after(0, self.ui._handle_close))

        self.helpers.start()
        self._reported_stops = set()
        self._helpers_loop()
        self._media_loop()
        self._formation_loop()
        self._heartbeat_loop()

        # Connect to the broker right away (the Connect button stays, to change broker)
        self.ui.show_status(f"Connecting to {self.mqtt.broker_ip}:{self.mqtt.broker_port}...")
        self._handle_connect_request(self.mqtt.broker_ip, self.mqtt.broker_port)

        if self.simulation:
            logger.info("Simulation mode activated. Vision system is disabled.")
        else:
            if self.vision.start():
                self._video_display_loop()
            else:
                logger.error("Failed to start the vision system. Interface launched without camera.")
            # Started even without camera so the phone gets an explicit error instead of a timeout
            self._start_http_server()
        
        logger.info("Lancement de l'interface graphique.")
        self._keep_signals_alive()
        try:
            self.root.mainloop()
        finally:
            self.shutdown()  # also if the main loop ends with an error

    def _keep_signals_alive(self):
        """Python only runs signal handlers between two bytecodes: a short timer keeps the Tk
        main loop returning to Python, so Ctrl+C is handled within 0.2 s."""
        self.root.after(200, self._keep_signals_alive)

    def shutdown(self):
        """Properly shutdown the application, stopping all the robots and the helper programs."""
        if self._shut_down:
            return
        self._shut_down = True
        logger.info("Application shutdown requested...")
        self.helpers.stop()  # first, so the swarm node sends no more commands
        self.formation.stop("shutdown")   # no more targets (every robot gets STOP just below anyway)
        for recorder in self.recorders.values():   # close the video files properly
            summary = recorder.stop()
            if summary:
                logger.info(f"Trial video saved: {summary['video']}")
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
    # python3 main.py                        real robots: dashboard + virtual lidar + swarm node
    # python3 main.py --sim                  + simulator with its own simulated lidar
    # python3 main.py --sim --virtual-lidar  simulator without lidar + virtual lidar (rehearsal of the pool)
    # --no-swarm    no virtual lidar / swarm node (normal control only)
    # --no-helpers  start nothing else (programs started by hand, as before)
    # --video FILE  a recorded video instead of the camera (test of the vision without the pool)
    # --wall        with the virtual walls (default): config.json "virtual_lidar.walls", the simulator's wall in --sim
    # --no-wall     without them: only the pool edges (simulator, virtual lidar, lidar map and video)
    app = SwarmOrchestrator(simulation="--sim" in sys.argv,
                            virtual_lidar_in_sim="--virtual-lidar" in sys.argv,
                            swarm="--no-swarm" not in sys.argv,
                            helpers="--no-helpers" not in sys.argv,
                            walls="--no-wall" not in sys.argv)
    app.start()