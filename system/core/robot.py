from dataclasses import dataclass
from enum import IntEnum

class ControlState(IntEnum):
    ##No need to remember what each number means, just use the name of the state (ie ControlState.ORIENTATION.value will return 1)
    DIRECTION = 0
    ORIENTATION = 1
    POSITION = 2
    STOP = 3
    CALIBRATE = 4
    SWARM = 5  # lidar + compass only, no camera position (simulator only: the firmware does not know it yet)

@dataclass
class RobotState:
    robot_id: int
    
    M1: float = 0.0
    M2: float = 0.0
    M3: float = 0.0
    measured_orientation: float = 0.0
    computed_direction: float = 0.0
    x_pos: float = -1.0
    y_pos: float = -1.0
    
    Kp1: float = 0.0
    Kd1: float = 0.0
    Ki1: float = 0.0
    Kp2: float = 0.0
    Kd2: float = 0.0
    Ki2: float = 0.0
    Kp3: float = 0.0
    Kd3: float = 0.0

    # Firmware safety parameters (see SAFETY_PARAMS): defaults are the firmware's own
    max_cmd: float = 70.0
    slew_rate: float = 200.0
    deadband: float = 3.0
    reverse_pause_ms: float = 200.0
    max_speed: float = 150.0
    jump_margin: float = 15.0
    relock_count: float = 5.0
    pos_timeout_ms: float = 1000.0
    min_move: float = 2.0
    i_term_max: float = 0.5
    d_filter: float = 0.2

    state: ControlState = ControlState.STOP
    desired_direction: float = 0.0
    desired_rotation: float = 0.0
    desired_orientation: float = 0.0
    desired_x_pos: float = -1.0
    desired_y_pos: float = -1.0
    level: float = 0.0
    calib_progress: float = 0.0
    calib_status: str = ""

    # time.time() of the last telemetry message / camera detection (0 = never)
    last_telemetry: float = 0.0
    last_detection: float = 0.0

    def update_parameter(self, param_name: str, value: float) -> None:
        """
        Updates the parameters of the robot with a safeguard
        """
        if hasattr(self, param_name):
            if param_name == "state":
                setattr(self, param_name, ControlState(int(value)))
            else:
                setattr(self, param_name, value)


# Safety parameters the firmware accepts over MQTT: topic -> (label, min, max, step, unit).
# min/max match the clamps in onMqttMessage() of the .ino file; defaults are the RobotState fields above.
SAFETY_PARAMS = {
    "max_cmd":          ("Max power",       0,    90,    1,    ""),
    "slew_rate":        ("Ramp speed",      10,   2000,  10,   "/s"),
    "deadband":         ("Deadband",        0,    20,    0.5,  ""),
    "reverse_pause_ms": ("Reverse pause",   0,    2000,  10,   "ms"),
    "max_speed":        ("Max robot speed", 10,   5000,  10,   "/s"),
    "jump_margin":      ("Jump margin",     0,    640,   1,    ""),
    "relock_count":     ("Relock count",    1,    100,   1,    ""),
    "pos_timeout_ms":   ("Camera timeout",  100,  10000, 100,  "ms"),
    "min_move":         ("Min move",        0,    50,    0.5,  ""),
    "i_term_max":       ("Integral cap",    0,    2,     0.05, ""),
    "d_filter":         ("D filter",        0.01, 1,     0.01, ""),
}


def robot_ids_from_config(config: dict) -> list:
    """Robot ids listed in config.json ("Nemo3" -> 3), or 1..5 when none is listed.
    Shared by the dashboard and the simulator so both run the same swarm."""
    ids = set()
    for info in config.get("robots", {}).values():
        name = str(info.get("id", ""))
        if name.startswith("Nemo") and name[4:].isdigit():
            ids.add(int(name[4:]))
    return sorted(ids) or list(range(1, 6))
