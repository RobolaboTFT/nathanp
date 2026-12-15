import paho.mqtt.client as mqtt
import json
import logging
from typing import Callable, Dict, Any, Optional

logger = logging.getLogger(__name__)

class MQTTManager:
    """Handles communication with the MQTT broker"""
    
    def __init__(self, broker_ip: str, broker_port: int, robots_config: Dict[str, Any]):
        self.broker_ip = broker_ip
        self.broker_port = broker_port
        self.robots_config = robots_config
        self.client = mqtt.Client()
        
        # Callbacks exposés pour découpler le réseau de la logique métier/UI
        self.on_telemetry_received: Optional[Callable[[int, str, float], None]] = None
        self.on_connection_change: Optional[Callable[[bool], None]] = None
        self.on_calibration_result: Optional[Callable[[int, str], None]] = None
        self.on_json_received: Optional[Callable[[int, str, dict], None]] = None  # scan / swarm_debug
        self.on_robot_initialized: Optional[Callable[[int], None]] = None   # robot id, after its Init message

        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    def start(self) -> None:
        """Starts MQTT listening loop in a separated thread"""
        try:
            self.client.connect(self.broker_ip, self.broker_port)
            self.client.loop_start()
        except Exception as e:
            logger.error(f"Failed to connect to MQTT {self.broker_ip}:{self.broker_port} - {e}")
            if self.on_connection_change:
                self.on_connection_change(False)

    def stop(self) -> None:
        """Properly stops comm."""
        self.client.loop_stop()
        self.client.disconnect()

    def publish(self, topic: str, payload: Any) -> None:
        """Publish an info on a given topic."""
        self.client.publish(topic, str(payload))

    def _on_connect(self, client, userdata, flags, rc) -> None:
        success = (rc == 0)
        if success:
            logger.info("MQTT connection successfully established")
            # Allows to initizalize the robot with the handshake 
            self.client.subscribe("Swarm/Hello")
            # One subscription per robot listed in config.json (Nemo1..Nemo5 if none is listed)
            names = {info["id"] for info in self.robots_config.values() if "id" in info} or {f"Nemo{i}" for i in range(1, 6)}
            for name in sorted(names):
                self.client.subscribe(f"{name}/#")
        else:
            logger.error(f"MQTT connection error, code: {rc}")
        
        if self.on_connection_change:
            self.on_connection_change(success)

    def _on_disconnect(self, client, userdata, rc) -> None:
        logger.warning("Disconnecting MQTT broker.")
        if self.on_connection_change:
            self.on_connection_change(False)

    def _on_message(self, client, userdata, msg) -> None:
        topic = msg.topic
        try:
            payload = msg.payload.decode('utf-8').strip()
        except UnicodeDecodeError:
            logger.warning(f"Can't decode payload from: {topic}")
            return

        # 1. Intercepting robot initialization
        if topic == "Swarm/Hello":
            self._handle_swarm_hello(payload)
            return

        # 2. Compass auto-calibration result (text payload: "xo,yo,xs,ys" or "FAIL,<reason>")
        if topic.startswith("Nemo") and topic.endswith("/calib_result"):
            if self.on_calibration_result:
                self.on_calibration_result(int(topic.split("/")[0][4:]), payload)
            return

        # 3. JSON messages of the lidar swarm (scans, swarm node's view), for the lidar map
        if topic.startswith("Nemo") and topic.rsplit("/", 1)[-1] in ("scan", "swarm_debug"):
            if self.on_json_received:
                try:
                    robot_id = int(topic.split("/")[0][4:])
                    self.on_json_received(robot_id, topic.rsplit("/", 1)[-1], json.loads(payload))
                except (ValueError, TypeError) as e:
                    logger.debug(f"Invalid JSON on {topic}: {e}")
            return

        # 4. Reading telemetry
        try:
            parts = topic.split("/")
            if len(parts) == 2 and parts[0].startswith("Nemo"):
                robot_id = int(parts[0][4:])
                param_name = parts[1]
                value = float(payload)
                
                # Propagation witht the external callback if defined
                if self.on_telemetry_received:
                    self.on_telemetry_received(robot_id, param_name, value)
        except ValueError:
            logger.debug(f"Payload ignored (non-float) -> Topic: {topic}, Payload: {payload}")
        except Exception as e:
            logger.error(f"Unexpected error from {topic} : {e}")

    def update_calibration(self, robot_name: str, calib: list) -> Optional[list]:
        """Replaces the calibration of a robot (by id) so the next handshake sends it.
        Returns the previous calibration, or None if the robot is unknown."""
        for robot_info in self.robots_config.values():
            if robot_info["id"] == robot_name:
                old = robot_info["calib"]
                robot_info["calib"] = calib
                return old
        logger.warning(f"Calibration received for unknown robot {robot_name}")
        return None

    @staticmethod
    def _esc_trim(robot_info: Dict[str, Any]) -> list:
        """ESC trims [t1, t2, t3] in us from config.json ("trim"): the shift that puts each motor's
        command on its ESC's real neutral (middle of the measured deadband). [0, 0, 0] if absent or invalid."""
        trim = robot_info.get("trim", [0, 0, 0])
        if (not isinstance(trim, (list, tuple)) or len(trim) != 3
                or not all(isinstance(t, (int, float)) and not isinstance(t, bool) for t in trim)):
            logger.warning(f"Invalid ESC trim for {robot_info.get('id')}: {trim!r}, using [0, 0, 0]")
            return [0, 0, 0]
        return list(trim)

    def _handle_swarm_hello(self, mac_address: str) -> None:
        """Answers a robot that responds to the handshake by giving its calibration and ID."""
        if mac_address in self.robots_config:
            robot_info = self.robots_config[mac_address]
            r_id = robot_info["id"]
            cal = robot_info["calib"]
            trim = self._esc_trim(robot_info)
            # Compass calibration, then the ESC trims in us (an older firmware ignores the trims)
            init_string = f"{r_id},{cal[0]},{cal[1]},{cal[2]},{cal[3]},{trim[0]},{trim[1]},{trim[2]}"
            self.publish(f"Init/{mac_address}", init_string)
            logger.info(f"Robot {mac_address} initialized as {r_id} with calibration {cal} and ESC trims {trim} us")
            if self.on_robot_initialized and str(r_id).startswith("Nemo") and str(r_id)[4:].isdigit():
                self.on_robot_initialized(int(str(r_id)[4:]))
        else:
            logger.warning(f"Unknown robot connection attempt (MAC: {mac_address})")