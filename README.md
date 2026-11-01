# NEMO Project

## Overview
The NEMO Project is a swarm robotics platform designed to control up to 5 omnidirectional, surface-floating robots. The system relies on a centralized Python orchestrator that captures video via a webcam, tracks the robots using a YOLO vision model, and sends control commands over an MQTT broker. The robots, powered by ESP32 microcontrollers, receive these commands and execute real-time PID control loops to drive their three servo motors and navigate to target positions. A 2D software simulator is also provided to test the control logic without requiring physical hardware.

## Architecture
The system follows a centralized, publish/subscribe architecture via an MQTT broker. The robots do not communicate directly with each other.

```mermaid
graph TD
    subgraph Dashboard/Orchestrator [Python Orchestrator]
        UI[Dashboard UI]
        Tracker[Vision Tracker YOLO]
        Orch[Swarm Orchestrator]
        State[In-Memory Robot States]
        
        UI <--> Orch
        Tracker -->|x, y coordinates| Orch
        Orch <--> State
    end

    Broker((MQTT Broker))
    
    Orch <-->|Commands / Telemetry| Broker

    subgraph Hardware [Physical Swarm]
        R1[Robot 1 ESP32]
        R2[Robot 2 ESP32]
    end
    
    subgraph Simulation [Simulator]
        Sim[Pygame Simulator]
    end

    Broker <-->|Commands / Telemetry| R1
    Broker <-->|Commands / Telemetry| R2
    Broker <-->|Commands / Telemetry| Sim
    
    Camera((Webcam)) -.->|Video Feed| Tracker
```

*   **Dashboard (`main.py`):** Acts as the central hub. It processes vision frames, updates the UI, and routes commands/telemetry to and from the network.
*   **Robots (`MQTT_Async_Nemo_...ino`):** ESP32-based hardware. They maintain a connection to the MQTT broker, read their onboard LSM303 compass, and compute the motor outputs locally based on the PID parameters provided by the dashboard.
*   **Simulator (`simulation.py`):** A Pygame script mimicking the physics of a single robot. It subscribes to the same MQTT topics as the real robot, bypassing the camera by directly publishing its virtual position.

## Project Structure
```text
Aetherius/
├── system/                         # Everything needed to run the swarm (run commands from here)
│   ├── main.py                     # Entry point for the orchestrator
│   ├── simulation.py               # 2D Pygame simulator
│   ├── config.json                 # Configuration file for network and robot identities
│   ├── best9.pt                    # Pre-trained YOLO model for robot tracking
│   ├── MQTT_Async_Nemo_Protected/  # Arduino/ESP32 firmware for the physical robots
│   ├── core/
│   │   └── robot.py                # Dataclasses defining ControlState and RobotState
│   ├── network/
│   │   └── mqtt_manager.py         # MQTT client wrapper and handshake logic
│   ├── vision/
│   │   └── tracker.py              # OpenCV and Ultralytics YOLO logic
│   └── ui/
│       └── dashboard.py            # Tkinter graphical interface
└── vision_training/                # Training of the YOLO model (scripts, models/, runs/)
```

## Requirements
*   **Python:** Python 3.x
*   **Hardware:** ESP32 development board, 3x servos per robot, LSM303 compass, Webcam.
*   **External Systems:** Mosquitto MQTT Broker running on the network.
*   **Python Packages:** `paho-mqtt`, `pygame`, `opencv-python`, `ultralytics`, `lap` (needed by ByteTrack), `Pillow`, `numpy`, `scipy` (listed in `system/requirements.txt`).
*   **Arduino Libraries:** `WiFi`, `AsyncMqttClient`, `Ticker`, `ESP32Servo`, `Wire`, `LSM303`, `ArduinoOTA`.

## Installation
1.  **Clone the repository and set up Python:**
    ```bash
    git clone <repository_url>
    cd <repository_directory>
    python -m venv venv
    source venv/bin/activate  # On Windows: venv\Scripts\activate
    pip install -r system/requirements.txt
    cd system                 # every command below is run from this folder
    ```
2.  **Install MQTT Broker:**
    Install Mosquitto (or another MQTT broker) on the machine that will host the server.
3.  **Prepare Arduino Environment:**
    Install the ESP32 board package in the Arduino IDE. Install the required libraries (`AsyncMqttClient`, `ESP32Servo`, `LSM303`) via the Library Manager.

## Configuration
### User-Configurable Parameters
*   **`config.json`:** Maps physical robot MAC addresses to logical IDs (e.g., `Nemo1`) and compass calibration arrays. You must update the MAC addresses to match your specific ESP32 boards.
*   **WiFi Credentials:** Stored in `system/MQTT_Async_Nemo_Protected/secrets.h`, which is ignored by Git. Copy `secrets.example.h` to `secrets.h` in the same folder and fill in `ssid`, `password` and `mqtt_server` for your local network.
*   **MQTT Broker IP:** Set in `config.json` for the dashboard. Must be manually updated in `simulation.py` (`MQTT_BROKER`) and the Arduino sketch (`mqtt_server` in `secrets.h`).

### Internal Parameters (Do Not Change)
*   **Coordinate Frame:** `config.json` → `"frame": {"width": 640, "height": 360}`. The vision tracker, the dashboard (video, where a click sets the selected robot's target, plus the Shape and Hungarian canvases) and the simulator all use this single 16:9 frame (same ratio as the camera, same scale on both axes: 1 unit = 2 camera px at 1280x720). Changing it changes the units sent to the robots, so the position gains (`Kp3`, `Kd3`), `max_speed` and the firmware's `JUMP_MARGIN` / `MIN_MOVE` must be retuned.
*   **Control States:** Hardcoded mapping (0=DIRECTION, 1=ORIENTATION, 2=POSITION, 3=STOP) used across Python and Arduino.

## Running the Project

### Dashboard
Run the main orchestrator script:
```bash
python main.py
```
This will launch the Tkinter UI, connect to the webcam (default index `0`), load `best9.pt`, and attempt to connect to the MQTT broker defined in the UI.
*   To run without the vision system (e.g., when testing exclusively with the simulator), pass the simulation flag:
    ```bash
    python main.py --sim
    ```
    This disables camera capture and YOLO inference.

### Simulator
Run the simulator in a separate terminal:
```bash
python simulation.py
```
*   The simulator spawns a Pygame window displaying a virtual pool.
*   It assumes the identity of `Nemo1` and will respond to commands sent from the dashboard targeting Robot 1.
*   Press `R` to reset the virtual robot to the center of the pool.

### Arduino / Physical Robot
1.  Open `MQTT_Async_Nemo_...ino` in the Arduino IDE.
2.  Update the `ssid`, `password`, and `mqtt_server` constants at the top of the file.
3.  Compile and upload to the ESP32.
4.  Once powered, the robot will emit a beep (servo attachment), connect to WiFi, and wait for the Dashboard to assign its identity via MQTT.

## Communication Protocol
The system uses MQTT. The dashboard acts as the controller, while the robots are actuators/sensors.

### Initialization (Handshake)
When a robot boots, it does not know its ID.
1.  **Robot:** Publishes its MAC address to `Swarm/Hello`.
2.  **Dashboard:** Looks up the MAC in `config.json` and publishes `ID,cal1,cal2,cal3,cal4` to `Init/<MAC>`.
3.  **Robot:** Receives the initialization string, adopts the ID (e.g., `Nemo1`), and subscribes to `Nemo1/#`.

### Telemetry & Commands
All standard communication occurs under the `NemoX/` prefix.

| Topic Sub-path | Direction | Type | Description |
| :--- | :--- | :--- | :--- |
| `Kp1`, `Ki1`, `Kd1` | Dash -> Robot | Float | PID gains for the Orientation loop. |
| `Kp2`, `Ki2`, `Kd2` | Dash -> Robot | Float | PID gains for the Direction loop. |
| `Kp3`, `Kd3` | Dash -> Robot | Float | PD gains for the Position/Distance loop. |
| `state` | Dash -> Robot | Integer | Sets control mode: 0 (Dir), 1 (Ori), 2 (Pos), 3 (Stop). |
| `level` | Dash -> Robot | Float | Overall power multiplier (0.0 to 1.0). |
| `desired_x_pos`, `desired_y_pos` | Dash -> Robot | Float | Target map coordinates (in the `config.json` frame, 640x360 by default). |
| `x_pos`, `y_pos` | Dash -> Robot | Float | Current position measured by the Vision Tracker. |
| `measured_orientation` | Robot -> Dash | Float | Telemetry: Raw compass heading (0-360). |
| `M1`, `M2`, `M3` | Robot -> Dash | Float | Telemetry: Current servo pulse commands (0-180). |
| `computed_direction` | Robot -> Dash | Float | Telemetry: Actual travel direction based on dx/dy. |

## Robot Control Logic
The ESP32 runs a high-frequency control loop computing motor outputs based on the current `state`. 
1.  **Dashboard Command:** User sets a target (e.g., `state = 2`, `desired_x_pos = 200`).
2.  **Sensor Read:** ESP32 reads the LSM303 compass and maps it to `measured_orientation`.
3.  **Position Update:** YOLO vision sends the current `x_pos` and `y_pos` via MQTT.
4.  **Error Calculation:** The ESP32 calculates `poserrorx` and `poserrory`, determines the required trajectory angle (`dir_theta`), and compares it against the `computed_direction`.
5.  **PID Application:** The angle error is fed into the orientation PID, while the distance error is fed into the speed PD controller.
6.  **Motor Mixing:** The resulting forces (`F1`, `F2`, `F3`) are translated using trigonometric matrices into servo values (0-180, where 90 is neutral).

## Simulation
The simulator (`simulation.py`) replicates the physical robot's behavior mathematically.
*   **Architecture:** It instantiates a `RobotPhysique` class containing the *exact same* PID algorithms and trigonometric mixing matrices as the Arduino code.
*   **Physics:** It simulates inertia, mass, linear viscosity, and angular viscosity.
*   **Limitations:** It is strictly hardcoded to simulate a single robot named `Nemo1`. It currently publishes its telemetry to the broker every 50ms.
*   **Integration:** When running the simulator, it publishes `x_pos` and `y_pos` to the broker, replacing the need for the physical camera and YOLO model.

## Code Architecture
*   **`SwarmOrchestrator` (`main.py`):** The primary entry point. It creates instances of the UI, Vision, and MQTT manager. It acts as the routing layer using callbacks (e.g., routing `vision.on_robot_detected` to `mqtt.publish`).
*   **`MQTTManager` (`network/mqtt_manager.py`):** Wraps `paho-mqtt` in a background thread. Manages the `Swarm/Hello` handshake protocol and triggers the `on_telemetry_received` callback.
*   **`DashboardUI` (`ui/dashboard.py`):** A passive Tkinter view. It contains no business logic. User interactions trigger callbacks like `self.on_command(robot_id, param, value)` which the orchestrator handles.
*   **`VisionTracker` (`vision/tracker.py`):** Wraps OpenCV and Ultralytics. Grabs frames, runs the `best9.pt` model, scales bounding boxes to the shared coordinate frame (640x360 by default, without distortion), and fires callbacks with the annotated image and robot coordinates.

## Typical Development Workflows
*   **Modify Robot Behavior:** Edit the state machine inside `loop()` in `MQTT_Async_Nemo_...ino`. To test safely without hardware, mirror your changes into the `update_PID()` method in `simulation.py` and run the simulation.
*   **Add a New Dashboard Command:** 
    1. Add a UI widget in `dashboard.py` and map it to `self.on_command`.
    2. Add the variable to the `RobotState` dataclass in `robot.py`.
    3. Update `MQTT_Async_Nemo_...ino` to parse the new topic string and store the payload.
*   **Test without Hardware:** Run `python main.py --sim` to launch the dashboard without turning on the webcam. In a second terminal, run `python simulation.py`. 

## Troubleshooting

| Symptom | Possible Cause | Solution |
| :--- | :--- | :--- |
| **Robot shows as "Unassigned"** | Handshake timing issue. The robot booted before the dashboard was listening. | Ensure `main.py` is running and connected to MQTT *before* powering on the physical robot. Reset the robot if necessary. |
| **Simulator connects but doesn't move** | Simulator uses `localhost`, but dashboard uses a different IP. | Ensure `MQTT_BROKER` in `simulation.py` matches the IP typed into the dashboard UI. |
| **Robots drive erratically / wrong direction** | Incorrect compass calibration. | Update the bounding arrays in `config.json` for the specific robot's MAC address. |
| **Vision tracking places robots in wrong spot on map** | Camera resolution scaling mismatch. | Verify the webcam output matches the expected resolution; `tracker.py` scales based on raw frame size vs `display_width` / `display_height` (the `config.json` frame). |
| **Motors do not stop when dashboard closes** | MQTT disconnect timeout. | The Arduino has a 1-second timeout. Wait 1 second, and it will force `state = 3` (STOP). |

## Development Guidelines
*   **Use Callbacks:** Do not tightly couple the UI to the Network. If you add a new feature to the Vision or UI module, expose a callback (e.g., `self.on_my_event`) and wire it inside `main.py`'s `_wire_events()` method.
*   **Simulator Parity:** If you change the PID math in the Arduino code, you must manually copy those changes into `simulation.py` to keep the simulator accurate.
*   **Float Conversion:** The Arduino parses all MQTT payloads as `float`. Do not send strings or complex JSON objects to the robot command topics.

## Training a New Vision Model
The YOLO model used by the tracker (`system/best9.pt`) is trained with the scripts in `vision_training/`. The trained models are in `vision_training/models/` and the training results in `vision_training/runs/`. See [vision_training/README.md](vision_training/README.md) for the step-by-step guide. The pictures and the dataset (`vision_training/data/`, about 2 GB) are not in the repository.

## Known Limitations
*   **Current implementation:** The Arduino `Swarm/Hello` handshake only triggers once upon MQTT connection. There is no retry loop if the dashboard misses the message.
*   **Current implementation:** `simulation.py` is hardcoded to simulate only `Nemo1`. It cannot simulate a full multi-robot swarm.
*   **Current implementation:** The ESP32 WiFi credentials (`ssid` and `password`) are compiled into the firmware (`secrets.h`), requiring a recompile to change networks.
*   **Current implementation:** The simulator artificially scales its coordinates back to the `config.json` frame to bypass the camera, which creates a slight scaling abstraction.

## Future Improvements
*   **Potential improvement:** Implement a retry mechanism in the Arduino code to request initialization data periodically if `robotName` remains "Unassigned".
*   **Potential improvement:** Modify `simulation.py` to accept command-line arguments for robot IDs, allowing multiple simulator instances to run simultaneously for swarm testing.
*   **Potential improvement:** Implement a WiFiManager portal on the ESP32 to allow dynamic configuration of network credentials without reflashing.

## Documentation Uncertainties
*   **OTA Implementation:** The Arduino code calls `ArduinoOTA.begin()`, but there is no corresponding tooling or instructions in the Python repository for pushing updates over the air. It is unclear how this is utilized by the current team.
*   **Camera Index:** `tracker.py` defaults to `camera_index = 0`. Depending on the host OS and connected devices, the external webcam might be index 1 or 2. This must be adjusted manually in the source code if `0` binds to a laptop's internal camera.
