from dataclasses import dataclass
from enum import IntEnum

class ControlState(IntEnum):
    ##No need to remember what each number means, just use the name of the state (ie ControlState.ORIENTATION.value will return 1)
    DIRECTION = 0
    ORIENTATION = 1
    POSITION = 2
    STOP = 3
    CALIBRATE = 4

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


def robot_ids_from_config(config: dict) -> list:
    """Robot ids listed in config.json ("Nemo3" -> 3), or 1..5 when none is listed.
    Shared by the dashboard and the simulator so both run the same swarm."""
    ids = set()
    for info in config.get("robots", {}).values():
        name = str(info.get("id", ""))
        if name.startswith("Nemo") and name[4:].isdigit():
            ids.add(int(name[4:]))
    return sorted(ids) or list(range(1, 6))
