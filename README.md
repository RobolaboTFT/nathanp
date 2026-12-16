# NEMO: a swarm of floating robots

<img src="images/flotte.jpg" width="280">

NEMO is a project to design and control a swarm of small omnidirectional robots that float on the water surface. The long-term goal is to use the swarm for tasks a single robot cannot do well, such as exploration and mapping. The swarm currently has 5 identical robots, each with its own color.

This repository holds the software that runs the swarm: a camera above the pool tracks every robot, a dashboard on a computer sends each one its position and target over Wi-Fi, and the robots run their own control loops to get there. It also includes a simulator to work without the hardware, the tools to train the vision model, a first version of a swarm that coordinates with lidar-like distance sensing instead of camera positions (see [10](#10-lidar-swarm)), and formations that keep their shape while they travel across the pool (see [13](#13-moving-formations)).

---

## Table of contents

1. [Why this project](#1-why-this-project)
2. [What the system does](#2-what-the-system-does)
3. [Architecture](#3-architecture)
4. [Setup](#4-setup)
5. [Using the dashboard](#5-using-the-dashboard)
6. [How it works](#6-how-it-works)
7. [Motion control](#7-motion-control)
8. [MQTT reference](#8-mqtt-reference)
9. [The simulator](#9-the-simulator)
10. [Lidar swarm](#10-lidar-swarm)
11. [Training a new vision model](#11-training-a-new-vision-model)
12. [Developer guide](#12-developer-guide)
13. [Moving formations](#13-moving-formations)

---

## 1. Why this project

NEMO studies swarm robotics on the water surface. The goal is to coordinate several small, identical robots so that together they can do things a single robot cannot: hold a formation, cover an area, and later explore or map it.

The swarm has 5 robots: Nemo 1 to Nemo 5. Each one has a different color so the camera can tell them apart. Each robot:

- floats, and is waterproof;
- has a round body with three arms 120° apart, each with a thruster, so it is omnidirectional: it can move in any direction and turn on the spot (3 degrees of freedom);
- carries an ESP32 (Wi-Fi), an LSM303 compass (heading) and three bidirectional ESCs.

The robots cannot see where they are. The overhead camera gives them their position, and the compass gives them their heading. The project combines the two: a central computer measures positions, and each robot does its own low-level control.

The mechanical design, the assembly manual and the full report of the previous team are in the previous team's repository (_Nemo project final report_, _Assembly manual_, _Compass calibration_). Read them to understand the hardware.

---

## 2. What the system does

Here is what happens when you click on the video to send Nemo 3 somewhere:

1. The webcam films the pool from above (1280×720).
2. YOLO + ByteTrack detect and track every robot and give each one its ID (1–5). Positions are expressed in a shared 640×360 frame.
3. The dashboard publishes `Nemo3/x_pos`, `Nemo3/y_pos` about 30 times per second, and on your click publishes `Nemo3/desired_x_pos`, `Nemo3/desired_y_pos` and `Nemo3/state = 2` (POSITION).
4. The robot receives these through the MQTT broker. Each time a new position arrives, it computes the direction and speed to use. Every 10 ms it holds its heading with the compass, mixes the result into three thruster commands, and sends them to the ESCs.
5. The robot publishes telemetry (heading, motor commands, direction of travel) every 50 ms, and the dashboard displays it.

If the robot hears nothing for 1 second (dashboard closed, Wi-Fi lost), it stops by itself.

---

## 3. Architecture

Everything goes through one MQTT broker (Mosquitto). Nothing talks to anything else directly: the dashboard, the robots and the simulator only publish and subscribe to topics.

```mermaid
graph TD
    Camera((Webcam)) -.->|video| Tracker

    subgraph Dashboard["Dashboard (system/main.py)"]
        Tracker["VisionTracker<br/>YOLO + ByteTrack"]
        Orch["SwarmOrchestrator"]
        UI["DashboardUI (Tkinter)"]
        State["RobotState x5"]
        Tracker -->|robot id, x, y| Orch
        UI <-->|callbacks| Orch
        Orch <--> State
    end

    Broker(("MQTT broker<br/>Mosquitto :1883"))
    Orch <-->|"commands / telemetry"| Broker

    Broker <--> R1["Nemo 1<br/>ESP32 firmware"]
    Broker <--> R2["Nemo 2 ... Nemo 5"]
    Broker <--> Sim["simulation.py<br/>(replaces camera + robots)"]
    Broker <--> Node["swarm_node.py<br/>(lidar swarm brain)"]
    Broker <--> VL["virtual_lidar.py<br/>(scans from camera positions)"]
```

`main.py` starts the simulator, the swarm node and the virtual lidar itself when they are needed (see [4.2](#42-try-it-in-simulation)), so the dashboard is the only command to type.

| Component      | File                                | Role                                                                                                                                                                      |
| :------------- | :---------------------------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Orchestrator   | `system/main.py`                    | Entry point. Creates the other parts and connects them with callbacks. Also runs the formation solver (Hungarian algorithm) and a small HTTP server for remote snapshots. |
| Vision tracker | `system/vision/tracker.py`          | Reads the camera, runs YOLO with ByteTrack, decides which track is which robot, and converts positions to the shared frame. Runs in its own thread, so positions do not wait for the interface (about 30 per second, the camera rate), and the dashboard shows every camera frame; every 5 s, `logs`/console show the positions per second and the time spent waiting for the camera, in YOLO and in the rest. YOLO runs on the Mac's GPU (MPS) when available: `"vision": {"device": "cpu"}` in `config.json` forces the CPU. `python3 main.py --video FILE` uses a recorded video instead of the camera. |
| MQTT manager   | `system/network/mqtt_manager.py`    | Wraps `paho-mqtt`. Handles the robot handshake and turns incoming messages into telemetry callbacks.                                                                      |
| Dashboard UI   | `system/ui/dashboard.py`            | Tkinter window. Contains no logic: each user action calls `on_command(robot_id, param, value)`.                                                                           |
| Robot state    | `system/core/robot.py`              | `RobotState` dataclass (what the dashboard knows about each robot) and `ControlState` enum (control modes).                                                               |
| Firmware       | `system/MQTT_Async_Nemo_Protected/` | Arduino sketch for the ESP32: Wi-Fi, MQTT, compass, control loops, ESC protection.                                                                                        |
| Simulator      | `system/simulation.py`              | Pygame copy of the pool and robots. It speaks the same MQTT topics, so the dashboard cannot tell the difference.                                                          |
| Swarm node     | `system/swarm_node.py`              | Lidar swarm brain of every robot in state 5: turns each robot's scan and compass into a direction and thrust (see [10](#10-lidar-swarm)).                                   |
| Virtual lidar  | `system/virtual_lidar.py`           | While the robots have no lidar: builds each robot's scan from the camera positions and its compass.                                                                       |
| Swarm logic    | `system/core/swarm.py`              | Robot recognition in a scan, neighbour tracking and the four swarm behaviours. Uses only a scan and a heading.                                                           |
| Ray casting    | `system/core/lidar.py`              | Lidar ray casting, shared by the simulator and the virtual lidar.                                                                                                         |
| Helper launcher | `system/core/helpers.py`           | Starts, watches and stops the programs that `main.py` launches.                                                                                                          |

---

## 4. Setup

Steps 4.1 and 4.2 run the whole software chain on one computer, with the simulator in place of the camera and robots. This takes about 5 minutes and needs no hardware, so it is the best way to start. Steps 4.3 to 4.6 add the real robots.

### 4.1 Install the software

Install the MQTT broker (macOS with Homebrew; on Linux use `sudo apt install mosquitto`):

```bash
brew install mosquitto
```

```bash
brew services start mosquitto
```

Then install the Python packages (Python 3.10 or newer):

```bash
cd Aetherius
python3 -m venv venv
source venv/bin/activate          # Windows: venv\Scripts\activate
pip install -r system/requirements.txt
cd system
```

### 4.2 Try it in simulation

1. Start the dashboard in simulation mode (from `system/`, with the venv activated):
   ```bash
   python main.py --sim
   ```
   `--sim` turns off the camera and YOLO and starts the simulator, which publishes the robot positions instead. The dashboard connects to the broker (`localhost:1883` by default) by itself.
2. Select a robot card, then raise the **Level** slider (motor power, 0–100).
3. Click somewhere on the video area: the robot goes there (POSITION mode).
4. Try the Formation tab: place targets and send a shape to the whole swarm.
5. Try the lidar swarm: in the **Lidar swarm** box, pick **Flock**, click **Go**, then change the heading and click **Go** again (see [10](#10-lidar-swarm)).

`main.py` starts other programs with the dashboard and stops them when you close it:

| Command                                  | Also starts                                                                 |
| :--------------------------------------- | :-------------------------------------------------------------------------- |
| `python main.py`                         | virtual lidar + swarm node (real robots, camera)                            |
| `python main.py --sim`                   | simulator (with its simulated lidar) + swarm node                           |
| `python main.py --sim --virtual-lidar`   | simulator without lidar + virtual lidar + swarm node (rehearsal of the pool) |
| `--no-swarm` (add to any command)        | no virtual lidar and no swarm node                                          |
| `--no-helpers` (add to any command)      | nothing: start the other programs by hand                                   |
| `--no-wall` (add to any command)         | no virtual wall: only the pool edges (simulator, virtual lidar, map, video). `--wall` (default) keeps them |

Their output goes to `system/logs/<name>.log`, and the status bar of the dashboard shows each of them in green while it runs, red when it stopped. Do not start a program by hand while `main.py` also starts it (use `--no-helpers`): two swarm nodes would both send commands.

> The robots only move well with tuned PID gains. If a robot does nothing or spins in circles, open **Advanced tuning (PID)** and set the gains (see [7.3](#73-control-modes)).

### 4.3 Network

All devices must be on the same Wi-Fi network: the computer running the broker and the dashboard, and the 5 robots.

1. Start Mosquitto on the computer, and allow connections from other machines. Mosquitto 2.x only listens on localhost by default. Add these two lines to its config file:
   ```text
   listener 1883
   allow_anonymous true
   ```
2. Find the computer's IP address (for example `192.168.0.100`). The robots need it.

### 4.4 Flash the robots

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and the ESP32 board package (Espressif).
2. Install the libraries: `AsyncMqttClient` (and its dependency `AsyncTCP`) and `LSM303` (Pololu). The firmware drives the ESCs with the ESP32's own PWM (LEDC, ESP32 package 2.0.x), not with `ESP32Servo` (see [6.4](#64-esc-trim-centring-each-esc)). `WiFi`, `Wire`, `Ticker` and `ArduinoOTA` come with the ESP32 package.
3. In `system/MQTT_Async_Nemo_Protected/`, copy `secrets.example.h` to `secrets.h` and fill in `ssid`, `password` and `mqtt_server` (the computer's IP).
4. Open `MQTT_Async_Nemo_Protected.ino`, select your ESP32 board and port, and upload.

The same firmware goes on every robot. A robot gets its identity at runtime, from its MAC address (see [6.1](#61-handshake-how-a-robot-gets-its-identity)).

Wiring used by the firmware: ESCs on GPIO 25, 26, 32; compass on I²C SDA 21 / SCL 22.

### 4.5 Register the robots in `config.json`

```json
{
  "network": { "broker_ip": "localhost", "broker_port": 1883 },
  "frame": { "width": 640, "height": 360 },
  "robots": {
    "EC:E3:34:79:A9:6C": { "id": "Nemo3", "calib": [-1359, 228, 3860, 3655], "trim": [0, 8, -5] }
  }
}
```

- `robots`: one line per robot, in the form MAC address → `id`, `calib` and `trim`. To find a board's MAC address, power it on with the dashboard running: an unknown robot is logged as `Unknown robot connection attempt (MAC: ...)`. You can also read it in the Arduino serial monitor.
- `calib`: compass calibration `[x_offset, y_offset, x_scale, y_scale]`. You do not need to compute it by hand: use **Calibrate compass** in the dashboard (see [5](#5-using-the-dashboard)). The result is saved in this file automatically, and the previous version is kept as `config.json.bak`.
- `trim` (optional, default `[0, 0, 0]`): ESC trims in µs, one per motor `[M1, M2, M3]`, so that each motor really stops at STOP. How to measure them: [6.4](#64-esc-trim-centring-each-esc).
- `network`: the dashboard and the simulator both read it. The dashboard runs on the same machine as the broker, so `localhost` is fine. You can also add `"snapshot_port"` (default 8080).
- `frame`: do not change it (see [6.2](#62-the-shared-coordinate-frame)).
- `swarm` and `virtual_lidar`: settings of the lidar swarm, all optional (see [10.5](#105-settings)):

```json
"swarm": {"real_robots": false, "robot_radius": 25, "brain_per_scan_unit": 1.5},
"virtual_lidar": {"enabled": true, "heading_sign": 1, "pool": [0, 0, 640, 360], "walls": [],
                  "rate_hz": 10, "rays": 360, "max_range": 266.67}
```

When the dashboard saves a compass calibration, it rewrites `config.json` and keeps every key.

### 4.6 Start a session with the real robots

1. Set up the camera above the pool, and make sure it is the computer's camera index 0. Otherwise, change `camera_index` in `system/vision/tracker.py`.
2. From `system/`, run `python main.py`. It connects to the broker by itself (the status bar says so), and also starts the virtual lidar and the swarm node (`--no-swarm` to skip them).
3. **Power on the robots after the dashboard is connected.** Each robot says hello once at boot. If the dashboard is not listening at that moment, the robot stays "Unassigned": power it off and on again.
4. Check that each robot card shows fresh telemetry and a camera detection.
5. Send the PID gains (**Advanced tuning**, with _Apply PID & Level to all robots_ checked), then raise **Level**.

Emergency stop: the red **STOP ALL** button, or the **Space** bar. Closing the dashboard (or Ctrl+C in its terminal) also stops every robot and the programs it started.

---

## 5. Using the dashboard

#### Main Dashboard tab

| Area                  | What it does                                                                                                                                                                                                                                                                                                                            |
| :-------------------- | :-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Robot cards           | One card per robot: current mode, whether the camera sees it, and whether telemetry is fresh. Click a card to select that robot.                                                                                                                                                                                                        |
| Robot Control         | Commands for the selected robot. The round dial sends a direction of travel (DIRECTION mode). The rotation slider turns the robot to a heading (ORIENTATION mode). **Cap control** sets the heading to hold while moving. **Level** sets motor power (0–100). **STOP** stops the robot, and **Calibrate compass** starts a calibration. |
| Telemetry             | Live values from the robot: heading, direction of travel, motor commands M1–M3, and position. Below, **Motor 1 up** sets the session's reference of the lidar swarm (see [10.4](#104-in-the-pool-without-lidar)).                                                                                                                       |
| Advanced tuning (PID) | The gains of the three loops, sent with **OK**. With _Apply PID & Level to all robots_ checked, they go to every robot.                                                                                                                                                                                                                 |
| Video & Targeting     | Annotated camera view. Green boxes are robots that are kept, grey boxes are detections that are ignored. Click to send the selected robot to that point (POSITION mode). **Record pictures** saves every frame and **Snapshot** saves the next one, both to `Pic/`. These pictures are used to train the model. **Record video** records a trial and **Lidar map** opens the lidar map in its own window (see [10.6](#106-recording-a-trial)). |
| Swarm                 | MQTT broker address. The dashboard connects at startup; **Connect** reconnects, for example to another broker. The **Lidar swarm** box sends a swarm behaviour, a spacing and a heading to every robot with **Go** (see [10](#10-lidar-swarm)). It is enabled in simulation, and with the real robots only when `config.json` says `"swarm": {"real_robots": true}`. |
| Status bar            | Last message on the left. On the right, one indicator per program started by `main.py`: green while it runs, red when it stopped.                                                                                                                                                                                                       |

#### Formation tab

- Manual Shape: drag each numbered robot to where it should go, then click **Send Shape**. Each robot goes to its own marker.
- Optimized Shape: click one target per robot, without saying which robot goes where, then click **Send Optimized Shape**. The dashboard picks the assignment with the Hungarian algorithm, using squared distances so that robots keep their order and do not cross paths. Right-click moves a target.

#### Moving Formation tab

The robots take a shape (triangle, line, column, V, circle, grid) and carry it from a start point A to an end point B, keeping the distances between them. Click sets B, right-click sets A (without A, the formation starts from the centroid of the robots). The **Assembly lenient** box relaxes the end of the assembly when a robot circles its place or stays a little off it (see [13.3](#133-speed-of-the-center)). See [13](#13-moving-formations).

#### Fixed Shape tab

Choose a shape (the same as in Moving Formation), a spacing and an orientation (degrees, 0 = pointing right), then click on the pool: the detected robots go straight to the shape centered on the click. Each robot is given one place with the Hungarian algorithm (squared distances, as in the Optimized Shape and in the moving formation), then gets POSITION mode and its target. A new click sends the shape again, with a new assignment; **Send again here** sends it to the same point with the shape, spacing or orientation now chosen.

- Under the mouse, dashed outlines show where the shape would go; they turn red, and the click is refused, when a place is too close to the pool edge or to a wall (same check as the moving formation).
- After a click, the places sent are drawn in black with the robot number, and each robot is linked to its place.
- Only the robots the camera sees at the click take part. A moving formation in progress is ended, without a STOP in between.
- Stop the robots with **STOP ALL** (Space).

#### Compass calibration

Calibrate the compass once per robot, on the water, whenever headings look wrong. The robot spins slowly on the spot for 20 s and records the compass minimum and maximum values. It then sends the result back, and the dashboard saves it in `config.json`. If the robot did not really turn, the calibration fails with a message.

#### Remote snapshot

A phone on the same Wi-Fi can open `http://<computer-ip>:8080/snapshot` to save a picture. This is handy to trigger shots while standing next to the pool, for example with an iPhone Shortcut.

---

## 6. How it works

### 6.1 Handshake: how a robot gets its identity

All robots run the same firmware, so a robot does not know its name when it boots:

```mermaid
sequenceDiagram
    participant R as Robot (ESP32)
    participant B as Broker
    participant D as Dashboard
    R->>B: Swarm/Hello  "EC:E3:34:79:A9:6C"
    B->>D: Swarm/Hello
    D->>D: look up MAC in config.json
    D->>B: Init/EC:E3:34:79:A9:6C  "Nemo3,-1359,228,3860,3655,0,8,-5"
    B->>R: Init/<MAC>
    R->>R: name = Nemo3, apply calibration and ESC trims, subscribe to Nemo3/#
```

### 6.2 The shared coordinate frame

All positions use one frame: 640×360 (`"frame"` in `config.json`). It has the same 16:9 ratio as the camera, and 1 unit equals 2 camera pixels. The tracker, the video click, the formation canvases and the simulator all use it. Robot positions and targets travel in these units.

Changing the frame changes what "1 unit" means for the robots. You would then have to retune the position gains (`Kp3`, `Kd3`), `max_speed`, `jump_margin` and `min_move`. Leave it at 640×360.

Angles: the compass heading is in degrees, 0–360. `computed_direction` is in radians.

### 6.3 Safety layers in the firmware

These protections exist because the hardware was damaged before. Do not remove them without a good reason.

- MQTT watchdog: no command for 1 s → STOP. Only the topics the firmware handles count, plus `heartbeat`, which the dashboard sends every 250 ms. The robot's own telemetry (it receives it back, since it subscribes to `<Name>/#`) and the lidar scans do not, so closing or freezing the dashboard stops the robots.
- ESC protection on every command: a maximum amplitude (`max_cmd`, default 70), a deadband near neutral (`deadband`, default 3), a reversal guard (ramp down to neutral and wait `reverse_pause_ms`, default 200 ms, before changing direction), and a slew-rate limit (`slew_rate`, default 200 units/s).
- Outlier rejection on camera positions: a jump larger than `jump_margin` + `max_speed` × time since the last position (defaults 15 units and 150 units/s) is ignored. After `relock_count` rejections in a row (default 5), the robot accepts the new position, for example when someone moved it by hand. The counter is published on `pos_rejected`.
- Camera loss: no new position for `pos_timeout_ms` (default 1000 ms) → the robot stops translating.
- PID hygiene: angle wrapping, anti-windup (`i_term_max`), filtered derivative (`d_filter`) and no derivative kick (see [7.9](#79-safety-rules-shared-by-all-the-pids)).
- Unknown state: any `state` the firmware does not know sets the thrusters to neutral (before, it kept the last command).
- Swarm commands (state 5): a `swarm_cmd` older than `swarm_cmd_timeout_ms` (default 1500 ms) → zero thrust, the heading hold keeps running.

All these parameters can be changed live by publishing on `<Name>/<param>` (see [8](#8-mqtt-reference)), without reflashing. In the dashboard, open **▸ Safety** under the PID panel, pick the parameter in the list, type its value and press OK ("Apply settings to all robots" sends it to every robot). Out-of-range values are refused there. Without the dashboard, send the message by hand, for example `mosquitto_pub -h <broker> -t Nemo1/deadband -m 5`. The firmware clamps each value to a safe range. Values are not saved: the robot returns to the defaults at every reboot, so change the default in the `.ino` file to keep a setting. Neutral (90) is fixed, because the control code writes it as a literal in many places.

### 6.4 ESC trim: centring each ESC

#### The problem

The robots were rebuilt with new ESCs: Aneegfpv bidirectional 40A. It is "plug and play" (no throttle calibration): 1500 µs is neutral, 1500–2000 µs forward, 1500–1000 µs reverse. With these ESCs, the motors did not stop cleanly at STOP (state 3). They moved a little, in jerks ("coughing"): sometimes one motor right after power-up, more often all of them after the robot had turned. The same firmware worked with the old ESCs.

There were two causes:

1. **The firmware did not send 1500 µs.** The old firmware used `ESP32Servo`, which drives the pin with a 10-bit timer at 50 Hz, so the pulse can only change in steps of 20000 / 1024 ≈ 19.5 µs, rounded down. `write(90)` therefore sent **1484 µs**, not 1500. The old ESCs ignored 16 µs. The new ones do not.
2. **Each new ESC has its own neutral.** Around neutral, every ESC has a deadband where the motor does not move. On the new ESCs it is narrow (about 44 µs) and not centred on 1500 µs: its middle lies between 1499 and 1519 µs depending on the ESC. With some ESCs, 1500 µs is only a few µs from the edge of the deadband. The ESC probably reacts to smaller commands right after a run than when it has just armed, which would explain why the motor coughs at STOP but not at power-up. The seller's own advice is to "fine-tune the trim" until the motor stops.

#### The solution

1. **16-bit PWM.** The firmware drives the ESCs with the ESP32's LEDC peripheral at 16 bits (class `EscPwm`): steps of 0.3 µs, and 90 gives exactly 1500 µs. Commands with decimals (91.7, say) are no longer truncated, and an invalid command (`NaN`) gives neutral.
2. **A trim per motor**, in µs, that shifts the whole command onto the real neutral of its ESC:

$$\text{pulse} = 1500 + \text{trim}_i + (M_i - 90)\cdot\frac{1000}{180}, \quad \text{limited to } 1000\text{–}2000\ \mu\text{s}$$

The control code is unchanged: it still writes 90 for neutral, and the ESC protection (see [6.3](#63-safety-layers-in-the-firmware)) still works on the 0–180 command. Only the last conversion to a pulse adds the trim. Forward and reverse stay symmetric around the real neutral.

The trims are stored on the computer, in `config.json`, like the compass calibration. The dashboard sends them in the `Init` message (see [6.1](#61-handshake-how-a-robot-gets-its-identity)), after the calibration: `Nemo3,492,-982,3489,3274,0,8,-5`. A firmware that does not know trims ignores the extra values, and a firmware that receives none keeps 0. A trim larger than ±100 µs is clamped: it is more likely a typo than a real ESC. Until the robot is initialized (a few seconds after power-up) the trims are 0. That is not a problem, since a robot always starts in STOP.

#### Measuring the trims

A trim belongs to an ESC, not to a robot: measure again when an ESC is replaced. Two test sketches are in `system/esc_tests/`. Both use the same 16-bit PWM as the firmware, without Wi-Fi or MQTT, and accept pulses from 1400 to 1600 µs:

- `test_neutre_esc/`: the three ESCs at once, on GPIO 25, 26 and 32 (M1, M2, M3);
- `test_esc/`: one ESC on GPIO 13, to test ESCs one at a time.

1. Keep the propellers clear of anything. Unplug the red wire of the ESC from VIN while the ESP32 is on USB: the ESP32 then takes its power from USB and the ESCs from the battery. Keep the black and signal wires connected.
2. Upload the sketch, then open the serial monitor

   ```bash
   arduino-cli monitor -p /dev/cu.usbserial-0001 --config baudrate=115200 --config dtr=off --config rts=off
   ```
   
   Type a pulse in µs and press Enter: the sketch answers `Signal : 1500 us`. What you type is not echoed.
3. Plug the battery: the ESCs beep when they arm.
4. Raise the pulse step by step from 1500: the **high** limit is the last value where the motor does not move or cough. Run it again in reverse (`1400`), and lower the pulse step by step from 1500: that gives the **low** limit.
5. Compute `trim = (low + high) / 2 − 1500` and round it to 0.5 µs.
6. Unplug the battery before stopping the monitor (Ctrl+C).

#### Putting them in `config.json`

Add `"trim": [M1, M2, M3]` to the robot's line, in µs, in the order of GPIO 25, 26 and 32:

```json
"B4:BF:E9:0E:2B:10": {"id": "Nemo1", "calib": [-600, 400, 4500, 4500], "trim": [5, 5, 12]},
```

---

## 7. Motion control

This part explains how a robot turns a command from the dashboard into thruster commands. All of it runs in the firmware (`loop()` and `updatePositionLoop()` in the `.ino` file), and `simulation.py` copies it.

### 7.1 The robot and its thrusters

A NEMO robot floats and moves with 3 degrees of freedom: 2 translations on the water surface and 1 rotation around its vertical axis. It has a round body and three arms 120° apart, with one thruster on each arm. Three thrusters are the minimum needed to control all 3 degrees of freedom independently.

The firmware builds every movement from two simple motions:

To rotate on the spot, all three thrusters push with the same force in the same direction. The forces cancel out as translation and only make a torque:

$$F_1 = F_2 = F_3 = u$$

To translate without rotating, in a direction $\theta$, measured in the robot's own frame (fixed to its arms, not to the pool), the forces are:

$$
\begin{cases}
F_1 = \dfrac{2}{\sqrt{3}} \cos\theta \\
F_2 = -\dfrac{1}{\sqrt{3}} \left( \cos\theta + \sqrt{3}\,\sin\theta \right) \\
F_3 = -\dfrac{1}{\sqrt{3}} \left( \cos\theta - \sqrt{3}\,\sin\theta \right)
\end{cases}
$$

These three forces always add up to zero ($F_1 + F_2 + F_3 = 0$), so they make no torque and the robot does not turn.

To do both at once, the firmware simply adds them, since the equations are linear: the translation forces for $\theta$, plus the same rotation term $u$ on each thruster. The heading controller produces $u$ (see below).

### 7.2 From forces to ESC commands

The ESCs take a servo-style command between 0 and 180, where 90 is neutral (1500 µs, shifted by the trim of each ESC, see [6.4](#64-esc-trim-centring-each-esc)). Each force goes through the same chain in every mode:

```mermaid
flowchart LR
    F["Force F<sub>i</sub>"] --> K["Scale<br/>90 + F<sub>i</sub> · 90·√3/2"]
    K --> L["× power<br/>level, or speed in POSITION"]
    L --> P["ESC protection<br/>see 6.3"]
    P --> M["ESC → thruster i"]
```

1. Scale: $M_i = 90 + F_i \cdot \frac{90\sqrt{3}}{2}$. A pure translation at full force reaches the full range (±90 around neutral).
2. Power: the offset from neutral is multiplied by `level` (0–1, sent by the dashboard as 0–100). In POSITION mode it is multiplied by the speed computed by the position loop instead.
3. ESC protection: amplitude limit (`max_cmd`), deadband, reversal guard and slew-rate limit, described in [6.3](#63-safety-layers-in-the-firmware). The values published on `M1` `M2` `M3` are the commands after this step, so the telemetry shows what the ESCs really receive.

The rotation term $u$ goes through the same multiplication by `level` (or speed). The heading correction is therefore weaker at low power, and disappears when the power is 0.

### 7.3 Control modes

The `state` topic selects the mode. Python uses the names (`ControlState` in `core/robot.py`), and the firmware uses the numbers.

| `state` | Name        | What the robot does                                                                                   | Sensors used     | Gains used                                                      |
| :-----: | :---------- | :---------------------------------------------------------------------------------------------------- | :--------------- | :-------------------------------------------------------------- |
|    0    | DIRECTION   | Moves in the direction `desired_direction` (degrees) while holding the heading `desired_orientation`. | Compass          | `Kp1 Ki1 Kd1`                                                   |
|    1    | ORIENTATION | Turns on the spot to the heading `desired_rotation`.                                                  | Compass          | `Kp1 Ki1 Kd1`                                                   |
|    2    | POSITION    | Goes to (`desired_x_pos`, `desired_y_pos`) while holding the heading `desired_orientation`.           | Compass + camera | Heading `Kp1 Ki1 Kd1`, direction `Kp2 Ki2 Kd2`, speed `Kp3 Kd3` |
|    3    | STOP        | All thrusters at neutral. This is the default at boot and after an MQTT timeout.                      | none             | none                                                            |
|    4    | CALIBRATE   | Spins and records the compass range (see [5](#5-using-the-dashboard)). Returns to STOP at the end.    | Compass          | none                                                            |
|    5    | SWARM       | Moves in the direction and with the thrust sent by the swarm node (`swarm_cmd`), while holding the heading `desired_orientation`. See [10](#10-lidar-swarm). | Compass (+ scans, used by the swarm node) | `Kp1 Ki1 Kd1` |

Any other value stops the robot.

The loop runs every 10 ms (100 Hz): read the compass, compute the commands for the current mode, apply the ESC protection, write the outputs.

### 7.4 ORIENTATION: turn on the spot (state 1)

The simplest loop. The compass measures the heading, a PID compares it with `desired_rotation`, and the output $u$ goes to all three thrusters equally, so the robot only turns.

<img src="images/loop_orientation.png" width="600">

$u$ is a force, on the same scale as in DIRECTION and POSITION, so `Kp1` has the same strength in all three modes.

### 7.5 DIRECTION: move without the camera (state 0)

The robot translates in the fixed direction $\theta$ = `desired_direction`, and the heading loop keeps it from turning while it moves. Without that loop, any small difference between the thrusters, or a wave, would slowly rotate the robot, and its whole frame (and so its direction of travel) would rotate with it.

<img src="images/loop_direction.png" width="600">

Only the heading is closed-loop. The direction is open-loop: nothing measures where the robot really goes. `desired_direction` is an angle in the robot's frame, so the direction in the pool depends on the heading being held. This mode is useful for tests and for tuning the heading gains, because it does not need the camera.

### 7.6 POSITION: go to a point (state 2)

This mode uses two nested loops running at different rates.

- The outer loop runs only when a new camera position arrives (about 30 Hz). It decides which way to push ($\theta$) and how hard (speed).
- The inner loop runs every 10 ms. It is the heading loop of DIRECTION mode: it holds `desired_orientation` while the robot pushes in the direction chosen by the outer loop.

<img src="images/loop_position.png" width="800">

This diagram comes from the previous team. The current firmware differs in three details, described in the steps below: the output of the direction PID is added to the bearing instead of replacing it, the speed controller (PID<sub>3</sub>) is a PD clamped between 0 and `level`, and the outer loop only runs when a new camera position arrives.

On each new camera position, the outer loop does four steps:

1. Bearing to the target: the angle from the robot to the target, in the camera frame: `target_bearing = −atan2(Δy, Δx)`. The minus sign is there because the image's y axis points down.
2. Measured direction of travel: the angle of the robot's own displacement since the last anchor position, published as `computed_direction`. It is only updated once the robot has moved at least `MIN_MOVE` (2 units). Below that, camera noise would give a random angle, so the previous $\theta$ is kept. On the very first sample, the robot simply pushes straight towards the target.
3. Direction PID: the error is the angle between where the robot should go (the bearing) and where it really goes. The PID output is added to the bearing to give the push direction: `θ = bearing + PID(error)`.
4. Speed PD: the distance to the target gives the speed: `speed = level · clamp(Kp3·distance + Kd3·d(distance)/dt, 0, 1)`. Far from the target, the robot goes at full `level`. Close to it, the robot slows down. While the robot approaches, the derivative is negative, so `Kd3` brakes before the target and limits overshoot.

#### When the camera loses the robot

If no new position arrives for 1 s, the speed drops to 0 and the robot stops translating. The next position restarts the outer loop cleanly, without a derivative step. Positions that jump impossibly far are rejected first (see [6.3](#63-safety-layers-in-the-firmware)).

#### Heading hold at the target

The heading correction is multiplied by the speed like everything else (see [7.2](#72-from-forces-to-esc-commands)). When the robot reaches the target, or loses the camera, the speed goes to 0 and the heading is no longer held.

### 7.7 STOP and CALIBRATE (states 3 and 4)

- STOP sets the three commands to neutral (90). The ESC protection still applies, so the thrusters ramp down instead of stopping instantly. The robot enters STOP at boot, after an MQTT timeout of 1 s, and at the end of a calibration.
- CALIBRATE is not a control loop. All three thrusters push at `90 + calib_spin`, so the robot spins at a constant speed while the firmware records the compass minimum and maximum. After `calib_duration` seconds, it computes the offsets and scales, sends them on `calib_result`, and returns to STOP.

### 7.8 Tuning the gains

Start with every gain at 0 and tune one loop at a time, from the inside out. On the earlier version of the robots, real tests showed that the proportional gains have by far the largest effect, so begin with P only and add I or D only if a clear problem remains.

1. Heading (`Kp1`) in DIRECTION mode, at a moderate `level`. Raise `Kp1` until the robot holds its heading while moving, then back off if it starts to wobble. Watch `measured_orientation` in the telemetry.
2. Direction of travel (`Kp2`, then `Ki2`) in POSITION mode. Send the robot to points in different directions. If it reaches them along a curve, or always misses on the same side, raise `Kp2` and then add a little `Ki2`.
3. Speed (`Kp3`, `Kd3`) in POSITION mode. `Kp3` sets the distance at which the robot starts slowing down (full speed when `Kp3 · distance ≥ 1`). Add `Kd3` if it overshoots the target.

Tune in the simulator first. Its gains are not exactly the gains of the real robots, but it shows how each one acts.

#### Measuring a step response (`step_test.py`)

For the heading PID, `step_test.py` replaces "tuning by eye" with measured, comparable tests. It switches on the robot's [PID telemetry](#pid-telemetry-on-request), holds the current heading in ORIENTATION (state 1), sends a step of `desired_rotation`, records, then always ends with STOP, even after Ctrl-C.

```bash
cd system
# one test: +90° from the current heading, 8 s recorded after the step, level 40 %
../venv/bin/python step_test.py run --robot 3 --kp 0.03 --ki 0.01 --kd 0.01 --step 90 --note "battery full"
# several tests on one figure, with their metrics
../venv/bin/python step_test.py compare pid_tests/*Nemo3* --out kp_sweep.png
# recompute the metrics and the figure of saved tests
../venv/bin/python step_test.py analyse pid_tests/<folder>
```

Each test is saved in `system/pid_tests/<date>_<robot>_<gains>/`: `data.csv` (one row per telemetry line), `meta.json` (settings and metrics) and `response.png` (heading and setpoint, the P, I and D terms, the three motor commands). The metrics are the rise time (10 → 90 %), the overshoot, the settling time (±5 % of the step, at least ±2°), the steady-state error over the last second, the IAE (integral of the absolute error, one number to rank gains), the share of time with a motor at `max_cmd`, and the number of lost messages. Angles are unwrapped, so a step across north (350° → 80°) is measured correctly.

Good practice: same water, same battery level and same starting conditions for the tests you compare, and at least 3 tests per set of gains, because the compass is noisy. Run it on a robot that no other program (formation, swarm node) is driving, with the dashboard open to press STOP. It also works with the simulator (`--robot 1` with `simulation.py` running). The simulator runs the same controller as the firmware (anti-windup, derivative filter, ESC protection), but its water and thrusters are only approximate, so its responses show the trends, not the gains to flash.

### 7.9 Safety rules shared by all the PIDs

- Angle wrapping: every angle error takes the shortest way round (−180° to +180°). Going from 355° to 5° is a +10° error, not −350°.
- Anti-windup: each integral is bounded so that its contribution stays small: 0.5 force units for the heading (in ORIENTATION, DIRECTION and POSITION), 90° for the direction of travel.
- Reset on change: a new gain, setpoint or mode clears the integrals and previous errors. The derivative is skipped on the next step, so a new setpoint does not cause a kick.
- Filtered derivative on the heading, because the compass is noisy.

---

## 8. MQTT reference

All robot topics have the form `<Name>/<param>`, for example `Nemo3/Kp1`. Every payload is a number sent as text, except the handshake, `calib_result`, `swarm_cmd` and `desired_pos` (two numbers), `telemetry` (one line of numbers, see [PID telemetry](#pid-telemetry-on-request)) and `scan` (JSON).

#### Dashboard → robot

| Topic                             | Value                                                                                    |
| :-------------------------------- | :--------------------------------------------------------------------------------------- |
| `state`                           | 0–5, see [7.3](#73-control-modes)                                                        |
| `level`                           | Motor power, 0–100                                                                       |
| `Kp1` `Ki1` `Kd1`                 | Heading PID                                                                              |
| `Kp2` `Ki2` `Kd2`                 | Direction-of-travel PID (POSITION)                                                       |
| `Kp3` `Kd3`                       | Distance → speed PD (POSITION)                                                           |
| `desired_direction`               | Degrees (DIRECTION)                                                                      |
| `desired_rotation`                | Degrees (ORIENTATION)                                                                    |
| `desired_orientation`             | Heading to hold while moving, degrees                                                    |
| `desired_x_pos` `desired_y_pos`   | Target, in the 640×360 frame                                                             |
| `x_pos` `y_pos`                   | Current position from the camera. Always send `x` then `y`: a pair counts as one sample. |
| `desired_pos`                     | Moving target `"x,y"` (moving formations): both coordinates at once, and the PIDs are reset only if it jumps by more than `target_jump` |
| `target_jump`                     | Camera px, default 30, 0–640: a larger move of `desired_pos` is treated as a new goal (PIDs reset) |
| `max_cmd` `slew_rate` `deadband` `reverse_pause_ms` | ESC protection (see [6.3](#63-safety-layers-in-the-firmware)). Ranges: 0–90, 10–2000 units/s, 0–20, 0–2000 ms |
| `max_speed` `jump_margin` `relock_count` | Outlier rejection on camera positions. Ranges: 10–5000 units/s, 0–640 units, 1–100 |
| `pos_timeout_ms` `min_move`       | Camera loss timeout (100–10000 ms) and minimum move to update the direction of travel (0–50 units) |
| `i_term_max` `d_filter`           | Heading PID: integral cap (0–2 force units) and derivative filter (0.01–1)               |
| `calib_duration` `calib_spin`     | Calibration length (s) and spin power                                                    |
| `swarm_cmd`                       | Sent by the swarm node, 20 times per second in state 5: `"direction_deg,thrust"`, direction in the robot frame (0 = heading, counterclockwise), thrust 0–1 |
| `swarm_cmd_timeout_ms`            | Age after which a swarm command is dropped (100–5000 ms, default 1500)                   |
| `telemetry_on`                    | Seconds of [PID telemetry](#pid-telemetry-on-request), 0–600 (0 = off). Off at boot      |
| `heartbeat`                       | Sent by the dashboard every 250 ms. Only keeps the 1 s watchdog alive                    |

#### Dashboard → swarm node and virtual lidar

The firmware ignores these topics.

| Topic             | Value                                                                    |
| :---------------- | :----------------------------------------------------------------------- |
| `swarm_behaviour` | 0 Avoid, 1 Aggregate, 2 Disperse, 3 Flock                                |
| `swarm_spacing`   | Wanted distance between neighbours, in the 640×360 frame                |
| `swarm_heading`   | Flock heading, degrees on the video (0 = right, counterclockwise). The swarm node needs `compass_up` to use it on the real robots |
| `compass_up`      | Read by the virtual lidar and the swarm node: the robot's compass value with motor 1 to the top of the video (**Motor 1 up**), re-sent every second |

#### Robot → dashboard (every 50 ms)

| Topic                  | Value                                             |
| :--------------------- | :------------------------------------------------ |
| `measured_orientation` | Compass heading, degrees 0–360                    |
| `computed_direction`   | Measured direction of travel, radians             |
| `M1` `M2` `M3`         | Commands actually sent to the ESCs (90 = neutral) |
| `pos_rejected`         | Total camera positions rejected as outliers       |
| `calib_progress`       | 0–100 %, during calibration only                  |
| `calib_result`         | `"xo,yo,xs,ys"` or `"FAIL,<reason>"`              |

#### PID telemetry (on request)

For tuning (`step_test.py`, see [7.8](#78-tuning-the-gains)). `telemetry_on = N` makes the robot publish on `telemetry` every 20 ms for N seconds, then it stops by itself, so a script that crashes does not leave it running. Off at boot. The simulator offers the same topic.

Payload, one line of 13 comma-separated values, all from the same control step:

```text
1,t_ms,state,setpoint,measured,error,p,i,d,M1,M2,M3,level
```

| Field          | Meaning                                                                                       |
| :------------- | :-------------------------------------------------------------------------------------------- |
| `1`            | Format version. A change of fields gets a new number, so old scripts refuse it instead of misreading it |
| `t_ms`         | Robot clock (`millis()`), ms. Not synchronised with the PC: use it for durations only        |
| `state`        | 0–5                                                                                           |
| `setpoint`     | Heading the PID aims at: `desired_rotation` in state 1, `desired_orientation` in states 0, 2 and 5. `nan` in states 3 and 4 (no heading PID) |
| `measured`     | Compass heading, degrees 0–360                                                                |
| `error`        | `setpoint − measured`, the short way round (−180 to 180), degrees                             |
| `p` `i` `d`    | The three terms of the heading PID (`Kp1`, `Ki1`, `Kd1`), in force units. Their sum is the turning force. `nan` like `setpoint` |
| `M1` `M2` `M3` | Commands actually sent to the ESCs, after the protection (90 = neutral)                       |
| `level`        | Motor level, 0–1                                                                              |

The other programs ignore this topic: the dashboard, the swarm node, the virtual lidar and the ROS 2 adapter only read single numbers, and the firmware ignores its own echo. The usual telemetry topics above are unchanged.

#### Lidar scans (10 times per second)

`scan` is published by the simulator, by the virtual lidar, or later by a robot with a real lidar. JSON, with the fields of a ROS 2 `LaserScan`:

```json
{"angle_min": 0.0, "angle_increment": 0.0174533, "range_max": 266.7, "ranges": [179.3, 179.5, null, ...]}
```

360 ranges, in the 640×360 frame, measured from the robot's center. Ray `k` points `k` degrees counterclockwise from the robot's heading. `null` means no echo.

`swarm_debug` is published by the swarm node, 10 times per second, for each robot in state 5: what the robot believes, for the lidar map and the trial log. JSON: `{"neighbours": [[distance, bearing_deg], ...], "cmd": [direction_deg, thrust]}`, in the robot frame, same units as `scan`.

The handshake uses `Swarm/Hello` (robot → dashboard, payload = MAC) and `Init/<MAC>` (dashboard → robot, payload = `NemoX,cal1,cal2,cal3,cal4`).

---

## 9. The simulator

`simulation.py` simulates every robot listed in `config.json` in a 960×540 pool, with a wall in the middle that has an opening.

- It uses the same control code as the firmware. `RobotPhysique.update_PID()` copies the robot's loops and motor mixing: heading PID with anti-windup, filtered derivative and no derivative kick after a reset, position loop run once per camera position (every 50 ms) in camera units, and ESC protection (amplitude limit, deadband, reversal guard, slew rate) in every state, STOP included. The firmware settings `max_cmd`, `slew_rate`, `deadband`, `reverse_pause_ms`, `i_term_max`, `d_filter`, `min_move`, `pos_timeout_ms` and `target_jump` are accepted on the same topics, with the same defaults and bounds, and the gains start at the firmware's values. `update_physics()` adds mass, inertia, and linear and angular water drag. It also handles collisions between robots and with the walls.
- What it does not copy: the camera outlier filter and re-lock (the simulated positions are exact), the 1 s MQTT watchdog, and the compass calibration (state 4).
- It replaces the camera: it publishes `x_pos` / `y_pos` in the 640×360 frame. Run the dashboard with `--sim` so the two do not conflict.
- It simulates a 2D lidar on each robot (360 rays, 10 Hz, 1 px of noise, 1 % of missing echoes) and publishes the scans on `scan`. In state 5 it applies `swarm_cmd` exactly like the firmware, with the same timeout.
- With `--no-lidar` it has no lidar, like the real robots today: the virtual lidar builds the scans from its positions (`python main.py --sim --virtual-lidar` starts both).
- Controls: drag a robot with the mouse to move it (it keeps some speed when you let go). Click the `R1`, `R2`… buttons to turn a robot on or off. Press R to reset all positions. Press L to show what each robot's lidar sees and where it thinks its neighbours are.

The simulator copies the firmware by hand. If you change the control code in the `.ino` file, make the same change in `simulation.py`, otherwise the simulator stops being reliable.

---

## 10. Lidar swarm

In every mode above, the robots are blind: the camera gives each one its absolute position. The lidar swarm is a step toward robots that see for themselves. Each robot gets a 2D lidar (a spinning distance sensor, for example an LDROBOT LD06), and coordinates with its neighbours using only its scan and its compass, **never its absolute position**. Most swarm tasks do not need one: avoiding collisions, staying together, spreading out or travelling as a group are all relative to the neighbours and the walls.

The robots have no lidar yet. Until they do, the **virtual lidar** builds each robot's scan from the camera positions, so the swarm can already be tested in the pool. The full description, with the equations and the measurements, is section 8 of `Documentation/nemo_documentation.tex`.

### 10.1 How it works

```text
robot (or simulator) ── scan + measured_orientation ──► swarm_node.py
robot (or simulator) ◄── swarm_cmd = "direction_deg,thrust" ── swarm_node.py
dashboard ── swarm_behaviour, swarm_spacing, swarm_heading, state = 5 ──► robots + swarm node
dashboard ── compass_up (Motor 1 up, real robots) ──► swarm node + virtual lidar
```

- In state 5 (SWARM) the firmware only applies `swarm_cmd`: a direction in its own frame and a thrust, with the usual motor mixing and heading hold. It does not know which behaviour is running.
- The behaviours run in `swarm_node.py` on the computer, with the logic of `core/swarm.py`. The node only receives what a robot can measure (its scan and its compass), so the logic could later move onto the robots. With the real robots it turns the compass into the heading on the video with the session's **Motor 1 up** reference, so that every robot shares the same fixed frame (flock heading 0° = right of the pool), and it subtracts `thrust_offset_deg` from each command.
- For each scan, the node:
  1. groups the echoes into objects and recognises the other robots: about the size of a robot, round (not a flat wall), and on a circle of the robot radius (not a wall corner). In tests, 98.5 % of the detections are robots, 99.8 % of the visible robots are found, with 0.4 px of error on their center;
  2. follows each neighbour from one scan to the next, in a frame turned by the compass, which gives its speed relative to the robot;
  3. measures how fast each wall gets closer, in 24 directions: a wall does not move, so this is the robot's own speed toward it.

### 10.2 Behaviours

| Behaviour     | What the robots do                                                                                       |
| :------------ | :------------------------------------------------------------------------------------------------------- |
| **Avoid**     | Stay still, only move away from anything closer than 30 simulator px to the hull.                       |
| **Aggregate** | Gather and keep the spacing with their direct neighbours (spring + damper).                              |
| **Disperse**  | Push each other away up to the spacing, to cover the area.                                               |
| **Flock**     | Aggregate, match the speed of the neighbours, travel together toward the heading, and stop before a wall. When a wall blocks the heading, each robot looks in its scan for the closest direction that leads past the wall (a door) and goes that way; a robot too far to the side of the door to fit through at an angle first slides along the wall until it faces it. A flat wall offers no opening, so the flock still stops. Neighbours may slow a robot down but not pull it backwards against the heading, so a group stuck behind a wall does not hold back the robot already in the door. |

In every behaviour, a robot brakes when a wall gets closer, and pushes away from a neighbour or an obstacle that is too close. In the simulator, the four behaviours run with 0 collisions. Spacing and heading are set in the **Lidar swarm** box; the speed is the **Level** slider.

### 10.3 Try it

- Simulator with its own lidar: `python main.py --sim`.
- Rehearsal of the pool, scans built from positions: `python main.py --sim --virtual-lidar`. `main.py` starts the virtual lidar with `--sim`: the simulated compass already gives the heading on the video (no **Motor 1 up** needed), and the simulator's wall is added if `config.json` does not have it.

In the dashboard: tick **Apply settings to all robots**, raise **Level**, pick a behaviour in the **Lidar swarm** box and click **Go**. To steer a flock, change the heading and click **Go** again.

### 10.4 In the pool, without lidar

1. Flash the new firmware on every robot (an older firmware keeps its last motor command in state 5).
2. Set `"swarm": {"real_robots": true}` in `config.json`, so the **Lidar swarm** box is enabled.
3. Set `robot_radius` (see [10.5](#105-settings)), and `pool` if the pool does not fill the image.
4. **Once, with one robot:** check the two assumptions of the heading below.
   - In ORIENTATION mode, raise the setpoint by 90°: the robot must turn counterclockwise on the video. Otherwise set `heading_sign` to `-1`.
   - In DIRECTION mode with direction 0° and motor 1 to the top of the video, the robot must move toward the right of the video: the robot frame (direction 0, lidar ray 0) is 90° clockwise from motor 1. If not, change `FRONT_WITH_MOTOR1_UP` in `core/lidar.py`.
5. Run `python main.py`.
6. **At the start of every session:** place each robot with its **motor 1 to the top of the video**, select it and click **Motor 1 up** (or place them all, tick **Apply settings to all robots** and click once). For each robot, the current compass value becomes its **Cap** (it keeps that orientation) and its reference for the virtual lidar. It is not saved: the compass reading with motor 1 up changes between sessions, because the parts inside the robots move.
7. Check: every 5 s, `logs/virtual_lidar.log` gives each robot's heading on the video. It must read about 0° when motor 1 is up (direction 0 then goes to the right) and 90° when motor 1 points to the right. A robot without a reference shows `no motor-1-up reference`: it gets no scan and does not move in swarm mode, and **Go** warns about it.
8. Start with **Avoid**, one robot and Level 20–30, then two robots, then **Aggregate**, **Disperse** and **Flock**.

The virtual lidar needs each robot's heading on the video, because a lidar turns with its robot, while the compass gives a magnetic heading. With the reference, `heading on the video = heading_sign × (compass − reference)` (0° = right: with motor 1 up, direction 0 pushes to the right). A wrong heading turns the whole scan, and a robot can then move toward the walls instead of away from them.

Watch the robot IDs on the video: if YOLO swaps two robots, the virtual lidar puts the wrong robot at the wrong place.

### 10.5 Settings

In `config.json`, all optional:

| Key                               | Meaning                                                                                                                                       |
| :-------------------------------- | :-------------------------------------------------------------------------------------------------------------------------------------------- |
| `swarm.real_robots`               | `true` enables the **Lidar swarm** box with the real robots. Only once they run the firmware with state 5.                                    |
| `swarm.robot_radius`              | Radius of the real robots, thrusters included, in brain units: radius on the video in frame units × 1.5. `40` for the Nemos (YOLO boxes about 55 frame units wide). Ignored in simulation, where the robots keep their own size (25). With it, the dashboard's default spacing for the real robots is 80. |
| `swarm.brain_per_scan_unit`       | Conversion from frame units (scans, spacing) to the units the gains are tuned in. Leave 1.5.                                                  |
| `swarm.thrust_offset_deg`         | Real robots only: small per-robot correction (degrees, counterclockwise) between the direction the swarm asks for and the one the robot really travels, left after the 90° convention of `core/lidar.py` (thruster asymmetry, imprecise **Motor 1 up**). One number, or `{"Nemo3": -10, "default": -20}`. Measure it with `python3 estimate_thrust_offset.py Videos/swarm_*.jsonl` after a trial. Ignored in simulation. |
| `virtual_lidar.enabled`           | `false` once the robots have a real lidar: `main.py` stops starting the virtual lidar.                                                        |
| `virtual_lidar.heading_sign`      | `1` if the compass value increases when the robot turns counterclockwise on the video, `-1` otherwise. The per-robot reference is set with **Motor 1 up** at each session, not here. |
| `virtual_lidar.pool`              | Pool edges in the image, `[left, top, right, bottom]`, frame units. Default: the whole image.                                                 |
| `virtual_lidar.walls`             | Obstacles in the pool, list of `[left, top, right, bottom]`. Keep `[]` unless there is a real one.                                            |
| `virtual_lidar.rate_hz` `rays` `max_range` | 10 scans per second at most, 360 rays, 266.67 frame units (the simulated lidar's range). Leave them. A scan is only sent from a new camera position, within 20 ms of its arrival, and at most `rate_hz` times per second per robot, so the swarm node measures speeds over the real interval. |

The gains of the behaviours (safety distance, spring, braking...) are constants at the top of the behaviour part of `core/swarm.py`. They were first tuned for the simulator, then adjusted after the pool trials of 2026-11-23 (filtered speeds, filtered command, stronger migration); expect to adjust them in the pool, then restart the dashboard.

### 10.6 Recording a trial

**Record video** (under the video) starts and stops the recording of a trial. It writes two files in `system/Videos/`:

- `swarm_<date>_<time>.mp4`: a 1920×540 video, 20 frames per second, that plays at real speed. On the left, the camera image (without YOLO boxes) with the walls of the virtual lidar drawn over it in translucent orange (they do not exist in the real pool); on the right, the **lidar map**, with the same framing: a robot at the top left of the video is at the top left of the map. The map shows the pool edges and walls of the virtual lidar, each robot with its heading (red line), what its lidar sees (colored area and echoes), the neighbours it believes it sees (rings), the command of the swarm node (arrow: direction and thrust), and at the top the time, the behaviour, the spacing, the flock heading and the recording time.
- `swarm_<date>_<time>.jsonl`: one line per 0.1 s with the swarm settings and, for each robot, its position, compass, heading on the video, mode, command and neighbours. During a moving formation, a `formation` entry is added (phase, center, speed, shape error per robot, assignment; see [13.6](#136-measuring-a-trial)). Use it to measure the trial afterwards (distances, collisions, alignment).

**Record pictures** is a different thing: separate raw PNG frames at full resolution, to train YOLO.

The **Lidar map** box opens the same map in a separate window, to follow the trial live. The map needs the **Motor 1 up** references to orient the scans. In simulation there is no camera image, so the left half is empty and the map shows the simulator. Closing the dashboard closes the video file properly.

### 10.7 Safety

- The robot drops a swarm command after 1.5 s (`swarm_cmd_timeout_ms`): if the swarm node or the Wi-Fi stops, the robot stops.
- The swarm node sends nothing to a robot whose scan is older than 0.8 s or whose heading is older than 0.5 s, and the virtual lidar sends no scan for a robot the camera has not seen for 0.5 s: a robot that YOLO loses stops within about 2 s.
- **STOP ALL** and **Space** work as in every mode. Closing the dashboard stops the swarm node first, then every robot.

---

## 11. Training a new vision model

The dashboard uses `system/best9.pt`, a YOLO11-nano model trained to recognise the 5 robots (`Nemo_Y`, `Nemo_T`, `Nemo_R`, `Nemo_B`, `Nemo_N`). Retrain it when you change the robots' look, the camera, or the lighting, or when detections become unreliable.

The full guide, written for beginners, is in [vision_training/README.md](vision_training/README.md). In short:

1. Take pictures with **Record pictures** / **Snapshot**. They are saved in `system/Pic/`.
2. Pre-label them with the current model, then fix the labels by hand.
3. Split them into train / valid / test, then train (`4_train.py`).
4. Check the score (`5_test.py`, `evaluate.py`).
5. Copy the new `.pt` into `system/` and change `model_path` in `system/vision/tracker.py`.

The dataset (`vision_training/data/`, about 2 GB) is not in Git. Ask for a copy, or rebuild it.

---

## 12. Developer guide

#### Rules of the codebase

- Callbacks, not direct calls: the UI, vision and network modules do not know about each other. When you add a feature, expose a callback (`self.on_something`) and connect it in `SwarmOrchestrator._wire_events()` in `main.py`.
- Numbers only on the robot topics the firmware reads with `toFloat()`. The exceptions (`swarm_cmd`, `desired_pos`, the handshake) are parsed before that, in `onMqttMessage()`.
- Pure logic stays free of transport: `core/formation.py` and `core/swarm.py` import neither MQTT nor Tkinter, so they can move behind ROS 2 later without changes.
- Keep the simulator in sync with the firmware (see [9](#9-the-simulator)), state 5 and its timeout included.
- The swarm logic (`core/swarm.py`, `swarm_node.py`) must only use a scan and a heading, never a position: this is what keeps it valid for robots with a real lidar.
- Run everything from `system/`: `config.json` and `best9.pt` are opened with relative paths.

#### Common tasks

- Add a new command for the robots
  1. Add a widget in `ui/dashboard.py` that calls `self.on_command(robot_id, "my_param", value)`.
  2. Add `my_param` to `RobotState` in `core/robot.py` so the dashboard remembers it.
  3. In the firmware, add an `else if (String(topic) == robotName + "/my_param")` branch in `onMqttMessage()`.
  4. If it changes behaviour, add it to `simulation.py` as well.

- Change robot behaviour: edit `loop()` / `updatePositionLoop()` in the `.ino` file, copy the change into `update_PID()` in `simulation.py`, and test in the simulator before flashing.

- Change or add a swarm behaviour: edit `core/swarm.py` (constants at the top of the behaviour part, forces in `SwarmBrain`), then test it with `python main.py --sim`. The firmware does not change: it only applies `swarm_cmd`.

- Add a robot: give it a new class in the vision model, then add one line in `config.json` (`"NemoN"`). The dashboard, the formation tools and the simulator create one entry per robot found in `config.json`.

- Update a robot without a cable: the firmware supports Arduino OTA, so a robot appears in the Arduino IDE port list under its name (`Nemo3`…). This has not been used much yet.

---

## 13. Moving formations

The robots take a shape and travel with it: _"make a triangle of 5 and go to the other end of the pool while keeping the shape and the distances between robots"_. This first version is **centralized**: the dashboard knows every position from the camera and gives each robot a moving target. The robots only use their usual POSITION control (state 2).

<img src="images/formation_compilation.gif" width="640">

_Pool trials of 2026-12-16 (×10): a triangle and a line cross the pool, then the robots change shape on the spot._

### 13.1 Principle: a virtual structure

<img src="images/formation_principle.png" width="800">

1. The shape is a **template**: the place $o_i$ of each robot around a center, written in the frame of the formation (forward, left).
2. At the start, each robot is given one place with the Hungarian algorithm (squared distances, so the paths do not cross). This assignment is **frozen** for the whole run: robots never swap places on the way.
3. A **virtual center** $c(t)$ travels on the straight line from A to B. The target of robot $i$ is $c(t) + o_i$, sent 5 times per second.
4. The speed of the center depends on how well the robots keep up (13.3). If one robot falls behind, the whole formation waits for it, so the shape and the distances hold.

A run goes through three phases:

```mermaid
stateDiagram-v2
    direction LR
    [*] --> ASSEMBLE: Go
    ASSEMBLE --> MOVE: every robot within assemble_tol of its place for assemble_hold_s (lenient: see 13.3)
    MOVE --> DONE: center at B
    DONE --> [*]: Stop (the places are held until then)
    ASSEMBLE --> Stopped: Stop / robot lost > 3 s / mode changed
    MOVE --> Stopped: Stop / robot lost > 3 s / mode changed
```

### 13.2 The shapes

<img src="images/formation_templates.png" width="900">

`spacing` is the distance between neighbouring robots along the shape. For the triangle with 5 robots, the 3 corners hold 3 robots and the 2 others sit in the middle of the back side and of one other side, so a side is 2 × spacing. When the sides do not hold the same number of robots (4, 5, 7 robots), the steps on the emptier sides are longer than `spacing`. The line is across the travel direction, the column along it. The orientation of the shape is the travel direction by default, or a fixed angle (degrees on the video, 0 = right, counterclockwise).

In the pool, the 5 robots go from one shape to the next in 7 to 13 s (column, column across, V, grid, line; spacing 60 px). The video is ×8 between shapes and real time when a shape is formed (shape error 4 to 11 px):

<img src="images/formation_changements_forme.gif" width="640">

### 13.3 Speed of the center

<img src="images/formation_speed_law.png" width="900">

The **shape error** $e$ is the largest distance between a robot and its place. The center goes at full speed `v_max` while $e \le$ `error_ok`, slows down linearly, and stops when $e \ge$ `error_stop`. It speeds up by at most `accel` px/s², and brakes with $\sqrt{2 \cdot accel \cdot d_{left}}$ to stop exactly on B. It is never limited when slowing down: a robot that falls behind stops the center at once. On the right, robot 4 stalls for 8 s: the center slows down, waits, and starts again when it is back. A robot that the camera does not see freezes the center; after 3 s the formation stops (STOP to every robot).

| Parameter (`FormationParams`, `core/formation.py`) | Default | Role |
| :-- | :-- | :-- |
| `v_max` | 6 px/s (also in the tab) | Top speed of the center |
| `accel` | 3 px/s² | Speeding up and braking of the center |
| `error_ok` / `error_stop` | 15 / 40 px | Shape error for full speed / stop |
| `assemble_tol` / `assemble_hold_s` | 15 px / 3 s | End of the assembly |
| `lenient` | off (**Assembly lenient** box) | Lenient end of the assembly, see below |
| `assemble_filter_s` | 2 s | Lenient: each robot's error is smoothed over about this long |
| `assemble_timeout_s` / `assemble_tol_late` | 45 s / 25 px | Lenient: after this long assembling, this looser tolerance is enough |
| `lead_s` | 0 s | Targets published this far ahead along the travel, to compensate the lag of the position control |

**End of the assembly.** By default (strict), the travel starts when the raw error of every robot stays within `assemble_tol` for `assemble_hold_s` in a row. In the pool this can block the start for ever: on 2026-12-15, two robots circled 5 to 20 px around their places and a third stopped 16 px from its own, so the 5 were never all within 15 px for 3 s (2.6 s at best in 2 minutes). The **Assembly lenient** box of the Moving Formation tab, which can be ticked during a run, relaxes three rules:

1. each robot is judged on its error smoothed over `assemble_filter_s` (a first-order low-pass), so a robot circling its place counts as there;
2. after `assemble_timeout_s` of assembly, `assemble_tol_late` is enough, so a robot a little off its place does not block the run (the center then slows down on the error, see above);
3. a robot far from its place (more than `assemble_tol_late`) or not detected still blocks the start.

The time of assembly counts from Go: ticking the box after a minute stuck starts the travel about `assemble_hold_s` later. Replayed on the blocked trial of 2026-12-15, the lenient assembly ends after 8.5 s. The trial log says which mode was on (`"lenient"` in the `formation` entry).

### 13.4 Checking the path before Go

<img src="images/formation_door_check.png" width="900">

Before **Go** is enabled, the dashboard checks that every place stays inside the pool at A and at B, and that the straight segment of every place does not cross a wall inflated by the robot radius + 10 px. With the central door (100 px), a triangle of 5 does not fit, a column does. Passing obstacles by changing shape on the way ("fluid" formations) is the next step.

### 13.5 Using the tab

<img src="images/formation_dashboard.png" width="900">

1. Choose the shape, the spacing (60 px in simulation, 80 with the real robots) and the speed.
2. Click the end point B, and right-click the start point A if needed. The gray outlines show the shape at A and at B; the text under the buttons says if the path is OK or lists the problems.
3. **Record video**, then **Go**: the robots go to POSITION, assemble, then travel. If the assembly never ends (a robot circling its place), tick **Assembly lenient** without stopping (see [13.3](#133-speed-of-the-center)). During the run, the outlines show where the places are now, and each robot is linked to its place; phase, progress, speed and shape error are shown on the right.
4. **Stop** sends STOP to the robots of the formation. **STOP ALL** works as usual. Changing the mode of a robot from another tab stops the formation (the other robots are stopped).

In simulation: `python3 main.py --sim --no-wall --no-swarm` (with `--no-wall`, the central door is removed).

To put the robots in a shape without moving it, use the **Fixed Shape** tab (see [5](#5-using-the-dashboard)): one click, the shape is centered there.

### 13.6 Measuring a trial

```bash
cd system
../venv/bin/python analyse_formation.py Videos/swarm_<date>.jsonl --plot Videos/swarm_<date>_formation.png
```

For each run found in the log: assembly and travel durations, shape error during the travel (mean, 95th percentile, max), robots lost, how it ended, and the distance between every pair of robots at the end against the template. The PNG shows the shape error and the speed of the center over time, and the trajectories.

Result in simulation (dashboard + simulator, triangle of 5, spacing 60, 15 px/s, 150 px): assembly about 20 s, travel 14 s, shape error at most 13.5 px during the travel (always below `error_ok`, so the center never slowed down), final distances 59–63 px for 60 wanted, 104–107 for 104, 119–123 for 120.

<img src="images/formation_sim_results.png" width="900">

#### In the pool (2026-12-16)

5 robots, spacing 60 px, `v_max` 6 px/s, strict assembly, KP3 raised (see [7.8](#78-tuning-the-gains)). Measured with `analyse_formation.py`:

| Run | Travel | Shape error during the travel (mean / p95 / max) | Distances at the end vs template (mean / max gap) |
| :-- | :-- | :-- | :-- |
| Triangle (`real_2026-12-16_12-00-06`) | 389 px in 66 s | 10.5 / 14.8 / 19.2 px | 4.2 / 7.9 px |
| Line (`real_2026-12-16_12-10-53`) | 500 px in 93 s | 14.5 / 25.6 / 28.9 px | 4.4 / 10.3 px |

<img src="images/formation_triangle.gif" width="640">

<img src="images/formation_ligne.gif" width="640">

_Triangle and line, ×8, from the start of the travel to the arrival._

With the gain KP3 too low, the robots at the back fall behind: on the same triangle path the mean shape error was 21.5 px and the center only averaged 3.9 px/s. The center goes at `v_max` 80 to 92 % of the travel and the robots trail it by only 2 to 4 px, so the speed set in the tab, not the robots, limits how fast a formation goes: the robots reach 14 to 18 px/s when far from their place.

The circle (`real_2026-12-16_11-46-50`) held its shape (error at most 15 px) for the first 230 px, shown below (×8, the CNN boxes were on during that trial). Then the error grew to 62 px and the center stopped at 86 % of the path.

<img src="images/formation_cercle.gif" width="640">

The pool test plan, with what to tune for each symptom, is in [system/ESSAI_BASSIN_FORMATION.md](system/ESSAI_BASSIN_FORMATION.md) (in French).

### 13.7 Firmware: a target that moves

Before, a new target (`desired_x_pos`, `desired_y_pos`) always reset the PIDs and paused the outer loop until the next camera position. With a target that moves 5 times per second, the integrals would be cleared and the outer loop paused 5 times per second. The topic `desired_pos` (`"x,y"`) now sends both coordinates at once, and resets the PIDs only when the target jumps by more than `target_jump` (30 px): a small step of the formation is the same goal moving on, a big jump is a new goal. The target is read and written under the same lock as the camera position. `desired_x_pos` / `desired_y_pos` work as before, and the simulator does the same.

```mermaid
sequenceDiagram
    participant D as Dashboard (FormationRunner, every 200 ms)
    participant R as Nemo i (firmware)
    D->>R: state = 2 (POSITION), once at Go
    loop every 200 ms
        D->>R: desired_pos = "x,y" (center + place)
        alt jump > target_jump
            R->>R: new goal: reset the PIDs
        else small step
            R->>R: same goal moving: keep the PIDs
        end
    end
    D->>R: state = 3 (STOP) at Stop, end of run or robot lost > 3 s
```

### 13.8 Code

| File | Role |
| :-- | :-- |
| `core/formation.py` | Pure logic: templates, placing, assignment, path check, `FormationController` (phases, strict or lenient assembly, speed of the center), `shape_targets` (fixed shape). No MQTT, no Tkinter. |
| `core/formation_runner.py` | One run on the dashboard side: starts it, sends the targets, stops the robots (lost robot, Stop), `set_lenient`, state for the UI and the log. |
| `ui/formation_panel.py` | The **Moving Formation** tab, with the **Assembly lenient** box. |
| `ui/shape_panel.py` | The **Fixed Shape** tab. |
| `main.py` | `start_formation` / `stop_formation`, the 200 ms loop `_formation_loop`, the `formation` entry of the trial log, `place_shape` (Fixed Shape tab). |
| `analyse_formation.py` | Summary and plots of the runs of a trial log. |
| `tests/test_formation*.py`, `tests/test_sim_desired_pos.py`, `tests/test_analyse_formation.py` | 44 tests: `../venv/bin/python -m unittest discover tests` from `system/`. |
| `Documentation/figures/formation_figures.py` | Draws the figures of this section with the real code. |

Limits: the path is a straight line, the shape is rigid (it does not adapt to obstacles), the assignment is never changed during a run, and everything depends on the camera. The firmware with `desired_pos` must be flashed on every robot before the pool tests.
