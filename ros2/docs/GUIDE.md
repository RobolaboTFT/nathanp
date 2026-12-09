# Connecting the Nemo robots to a central ROS 2 platform: beginner's guide

**Goal.** Your coworker's platform (or their Isaac Sim simulator) and your Nemos must talk through the same two ROS 2 topics. The platform must be able to drive a real Nemo or a simulated one without knowing which it is.

**The reference.** The contract itself (message fields, frames, units, shared parameters) is the document *NEMO ↔ Simulator — ROS 2 interface contract*. This guide tells you how to run it.

**What you need to know first.** How to open a terminal and paste a command. You do not need to know ROS 2.

| Part | Steps | Tested? |
| :--- | :--- | :--- |
| Understand | 1 | nothing to run |
| On your Mac, no robot | 2 to 5 | Yes, on 2026-12-01 in the `ros2` container: adapter against MQTT messages, `fake_robot` + `go_to` |
| Coworker's computer | 6 and 7 | No, it needs their machine |
| Real robots | 8 and 9 | No, it needs the pool |

---

## Step 1. Understand the idea (5 minutes, nothing to type)

### 1.1 The vocabulary

| Word | Meaning | In this project |
| :--- | :--- | :--- |
| **ROS 2** | A set of tools that lets programs for robots talk to each other | The common language of the whole project |
| **Node** | One running ROS 2 program | The adapter of Nemo 1 is a node |
| **Topic** | A named channel. Some nodes *publish* (write) on it, others *subscribe* (read) | `/nemo1/odom` carries the position of Nemo 1 |
| **Message type** | The fixed shape of the data on a topic | `NemoCommand` is a command, `Odometry` is a position |
| **Namespace** | A prefix that separates the robots | `/nemo1/...` and `/nemo2/...` |
| **Package** | A folder of ROS 2 code | `nemo_interfaces`, `nemo_adapter` |
| **Workspace** | A folder of packages that you build together | `ros2_ws` |
| **Launch file** | A script that starts several nodes at once | `fleet.launch.py` starts 5 adapters |
| **MQTT / broker** | Another message system, and the server that passes its messages on | What your Nemos already use (Mosquitto) |
| **Docker container** | A small Linux computer running inside your Mac | Your container `ros2`, because ROS 2 is much easier on Linux |

### 1.2 The contract

Think of a wall socket. Your lamp does not know where the electricity comes from: it only needs the right plug. Our plug is two topics per robot, the same for a real Nemo and a simulated one.

| Name | Type | Direction | Meaning |
| :--- | :--- | :--- | :--- |
| `/<robot>/cmd` | `nemo_interfaces/msg/NemoCommand` | platform to robot | `direction`: where to move, in radians, in the `map` frame. `thrust`: how hard to push, 0 to 1 |
| `/<robot>/odom` | `nav_msgs/msg/Odometry` | robot to platform | Position in metres and heading, in the `map` frame |

`<robot>` is `nemo1` to `nemo5`. `NemoCommand` is our own message type: it lives in the package `nemo_interfaces`, which **both sides must build**.

The rules that go with it:

- **Frame `map`:** origin at the bottom left of the camera image, x to the right, y **up**, in metres (1 camera pixel = 5 mm). Angles are counterclockwise and 0 points to the right: `direction` = 0 means "go right", π/2 means "go up".
- **The body never turns.** Motor 1 always points to the top of the pool, and the robot's heading PID holds it there. The robot is holonomic: it moves in any direction without turning.
- **If no `cmd` arrives for 0.5 s, the robot stops pushing.** The platform must repeat its command, 10 to 20 times per second.
- **No start or stop button in ROS 2.** The adapter takes the robot over by itself as soon as it knows the robot's heading, and stops it when the adapter shuts down.

### 1.3 The adapter

Your Nemos do not speak ROS 2. They speak MQTT, in pixels and degrees. So we put a **translator** in between: the *adapter*, one per robot.

```text
        Platform (coworker)
                 |                     speaks only the contract: cmd, odom
         +-------+--------+
         |                |
      adapter         Isaac Sim bridge
     (our code)       (coworker's code)
         |
         |  MQTT
  Mosquitto (your Mac)
         |
         +--- real Nemos + camera (main.py)
         +--- or simulation.py
```

**The firmware and `main.py` do not change.** The adapter translates like this:

| The platform says (ROS 2) | The robot receives (MQTT) | Translation |
| :--- | :--- | :--- |
| `cmd`: `direction`, `thrust` | `swarm_cmd` = `"direction,thrust"` | The direction goes from the pool's frame to the robot's frame (minus the measured heading, minus the robot's thrust offset), in degrees. Sent 20 times per second |
| (when the adapter starts) | gains, `level`, ESC limits, `desired_orientation`, then `state = 5` | Values from `nemo_params.yaml`; the heading to hold is "motor 1 up" |
| (when the adapter stops) | `state = 3` | |

| The robot says (MQTT) | The platform receives (ROS 2) | Translation |
| :--- | :--- | :--- |
| `x_pos`, `y_pos` | `odom` position | Pixels become metres, and y is flipped because an image counts y downwards |
| `measured_orientation` | `odom` heading | Compass degrees, minus the "Motor 1 up" reference, become radians |

We use state 5 because the firmware already drops a push command that is older than 1.5 s. If the adapter crashes, the robot stops pushing by itself.

---

## Step 2. Prepare your Mac

**Safety first: switch off the real Nemos for steps 2 to 5.** The simulator and the real robots listen to the same MQTT topics, so a real robot that is on would obey too.

**2.1.** Start Docker Desktop and wait until it says it is running.

```bash
open -a Docker
```

**2.2.** Copy the two packages into your ROS 2 workspace (skip this if they are already in `ros2_ws/src`).

```bash
cp -R ~/Documents/Stage_1_Cesure/Documentation/ros2_guide/nemo_interfaces ~/Documents/Stage_1_Cesure/Documentation/ros2_guide/nemo_adapter ~/Documents/Stage_1_Cesure/ros2_ws/src/
```

**2.3.** Start your ROS 2 container, then enter it. Your prompt changes: you are now "inside Linux". Your project folder is visible there as `/work`.

```bash
docker start ros2
```

```bash
docker exec -it ros2 bash
```

**2.4.** Inside the container, build the two packages. *Building* prepares the code so that ROS 2 can find it. `nemo_interfaces` must be built first: `colcon` does it in the right order by itself.

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
cd /work/ros2_ws && colcon build --packages-select nemo_interfaces nemo_adapter
```

You should see `Summary: 2 packages finished`.

> **If it fails with "No module named paho" later:** run `apt update && apt install -y python3-paho-mqtt`. Your container already has it, a new one does not.

**What is in the packages?**

| File | Role |
| :--- | :--- |
| `nemo_interfaces/msg/NemoCommand.msg` | The command message: `direction`, `thrust` |
| `nemo_interfaces/config/nemo_params.yaml` | The control parameters (gains, `level`, ESC limits, offsets), shared with the simulator |
| `nemo_adapter/nemo_adapter/adapter.py` | The translator for one robot |
| `nemo_adapter/nemo_adapter/fake_robot.py` | A pretend robot that speaks the contract: the smallest example of what the Isaac bridge must do |
| `nemo_adapter/nemo_adapter/go_to.py` | A mini platform: sends any robot to a point |
| `nemo_adapter/launch/fleet.launch.py` | Starts the five adapters |

---

## Step 3. Start the simulator and the adapters

You need three terminals. Keep them open.

**Terminal A, on the Mac: the simulator and the dashboard.**

```bash
cd ~/Documents/Stage_1_Cesure/Aetherius && source venv/bin/activate && cd system && python main.py --sim --no-swarm
```

`--no-swarm` is **essential**. Without it, `swarm_node.py` runs too, and it also sends `swarm_cmd` to every robot in state 5. Two programs would fight over the same robot.

**Terminal B, inside the container: the five adapters.**

```bash
docker exec -it ros2 bash
```

```bash
source /opt/ros/jazzy/setup.bash && source /work/ros2_ws/install/setup.bash
```

```bash
ros2 launch nemo_adapter fleet.launch.py
```

You should see five lines `Connected to the MQTT broker, adapter ready for Nemo...`, then, as soon as each simulated robot sends its heading, `Nemo... taken over, following cmd`.

> **You must run the two `source` commands in every new container terminal.** They tell the terminal where ROS 2 and your packages are. Without them you get `ros2: command not found` or `package not found`.

> **`Connection refused`?** Mosquitto is not running. On the Mac: `brew services start mosquitto`.

**Do not run the old `nemo_bridge` at the same time.** The adapter replaces it.

---

## Step 4. Look at a robot, then drive it by hand

**Terminal C, inside the container** (enter it and run the two `source` commands again).

**4.1.** List the topics. For each robot you should see exactly `/nemo1/cmd` and `/nemo1/odom`.

```bash
ros2 topic list
```

**4.2.** Read a position, in metres. Press Ctrl+C to stop.

```bash
ros2 topic echo /nemo1/odom --field pose.pose.position
```

**4.3.** Drag robot 1 with the mouse in the simulator window. The numbers change: the robot-to-ROS direction works.

**4.4.** Push it up at 30 % thrust. `-r 10` repeats the command 10 times per second; 1.5708 is π/2, "up".

```bash
ros2 topic pub -r 10 /nemo1/cmd nemo_interfaces/msg/NemoCommand "{direction: 1.5708, thrust: 0.3}"
```

**4.5.** Press Ctrl+C. The commands stop, so after 0.5 s the robot stops pushing (it can still drift a little, because it floats).

**If you press STOP ALL in the dashboard**, the adapter sees it, lets go of the robot and ignores `cmd` from then on (it says `taken back` in terminal B). To give the robot back to ROS 2, restart the adapters (Ctrl+C in terminal B, then launch again).

---

## Step 5. Prove the "no difference" idea

This is the heart of the project. `go_to` only uses the contract. Let us give it two very different robots.

**5.1.** Open **terminal D** in the container (with the two `source` commands) and start a pretend robot named `fake1`. It has no MQTT and no pixels.

```bash
ros2 run nemo_adapter fake_robot --ros-args -r __ns:=/fake1
```

**5.2.** In terminal C, send Nemo 1 to a point.

```bash
ros2 run nemo_adapter go_to --ros-args -p robot:=nemo1 -p x:=1.0 -p y:=1.4
```

**5.3.** Now the other robot. Only the **name** changes.

```bash
ros2 run nemo_adapter go_to --ros-args -p robot:=fake1 -p x:=1.0 -p y:=1.4
```

Both must print `arrived`. Your coworker's platform will do exactly the same thing: same code, different name.

> **Coordinates.** Always write decimals (`1.0`, not `1`), or ROS 2 refuses the number. The map is 3.2 m by 1.8 m. `go_to` goes straight ahead: it does not avoid the wall in the middle of the simulated pool, so choose a point on the robot's own side.

**How does `go_to` work?** Twenty times per second, it does this:

1. Read the robot's position in `odom`.
2. Compute the direction from the robot to the target, in the `map` frame: that is directly the `direction` of the command.
3. Push with `thrust` 0.6, less when closer than 0.5 m. It stops within 10 cm, or after 60 s, and sends a zero thrust at the end.

---

## Step 6. Agree with your coworker

Send them the contract document and the folder `nemo_interfaces`. Check these points together:

1. **ROS 2 version:** you use Jazzy. Different versions may not communicate correctly.
2. **`nemo_interfaces` built on their side.** Without it, their bridge can neither read `cmd` nor be read by the platform. Any change to `NemoCommand.msg` must be copied to both sides.
3. **Names:** each simulated robot gets a namespace (`nemo1`…) and offers `cmd` and `odom`, with `child_frame_id` = `nemo1/base_link`. `fake_robot.py` is a complete, tiny example.
4. **Frame `map`:** same origin, same axes, metres. A different origin in Isaac means every position is shifted.
5. **Motor 1 up:** the simulated robot holds that orientation too, with a replica of your heading PID reading `nemo_params.yaml`.
6. **Network:** same Wi-Fi, same `ROS_DOMAIN_ID` (step 7).

**If the simulator uses other topic names, no code is needed.** ROS 2 can rename a topic when starting a node, for example `--ros-args -r /sim/robot1/pose:=/nemo1/odom`. This works only if the **type** is the same.

**How to choose between real and simulated:** start *either* the adapters *or* the coworker's simulator for a given robot name. Two sources must never use the same name.

| You want | Start |
| :--- | :--- |
| Your pygame simulator | `main.py --sim --no-swarm` + adapters |
| Coworker's simulator | Only their simulator and bridge |
| Real Nemos | `main.py --no-swarm` + adapters with `sim:=false` (step 8) |
| A mix | Adapters for the real ones, simulator with **different names** (for example `sim_nemo1`), running in real time |

---

## Step 7. Put it on your coworker's computer (Linux recommended)

ROS 2 computers find each other with a network system called DDS, and Docker on a Mac blocks it easily. The simple solution is to run the **adapters on the Linux computer**. They only need to reach your Mac's MQTT broker, which is an ordinary network connection.

**7.1.** Put both computers on the same Wi-Fi. Find your Mac's address:

```bash
ipconfig getifaddr en0
```

**7.2.** On the Linux computer, with ROS 2 Jazzy installed:

```bash
sudo apt install python3-paho-mqtt python3-colcon-common-extensions
```

**7.3.** Copy the folders `nemo_interfaces` and `nemo_adapter` into `~/ros2_ws/src/` there, then:

```bash
source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && colcon build --packages-select nemo_interfaces nemo_adapter && source install/setup.bash
```

**7.4.** Start the adapters. Replace the address with your Mac's.

```bash
ros2 launch nemo_adapter fleet.launch.py broker_host:=192.168.0.100
```

Mosquitto must accept other computers: see section 4.3 of the Aetherius README. If several ROS 2 projects share the network, set the same `export ROS_DOMAIN_ID=42` on all your machines, in every terminal, so you do not mix with the others.

> **The broker has no password** (`allow_anonymous true`), and neither does ROS 2 by default. Anyone on the network can move the robots. Use a private Wi-Fi.

---

## Step 8. First real Nemo

> **Before you start.** Use **one** robot, low power, and a person next to the pool. Keep the dashboard open: **STOP ALL** and **Space** stay your emergency stop.
>
> **Flash the firmware of 1 December 2026 or later.** Before it, each robot received its own telemetry back, which kept resetting its 1 s watchdog: if the control program died while the broker was alive, the robot did not stop by itself. The watchdog now counts only commands (`swarm_cmd` from the adapter included) and the dashboard's `heartbeat`. Check it once: with the robot in state 5, stop the adapters and close the dashboard; the robot must stop within about 1 s.

**8.1. Check the scale.** The adapter uses 1 camera pixel = 5 mm (`metres_per_unit` = 0.005). Measure, with a tape, the real length of something straight that the camera sees, and compare with its length in pixels (640 wide). If it differs, pass `metres_per_unit:=...` at launch. This is right only if the camera looks straight down.

**8.2. Set the parameters.** Open `ros2_ws/src/nemo_interfaces/config/nemo_params.yaml` and put the gains (`kp1`, `ki1`, `kd1`) and the `level` you tuned on the real robots. `0.01` is only the value used in simulation; start with a low `level`, for example 20. Then rebuild (step 2.4). The thrust offsets of Nemos 3, 4 and 5 are in the same file, copied from `config.json`: if you change one, change the other.

**8.3. Start the dashboard** with the camera, without the swarm node, then switch the robot on:

```bash
cd ~/Documents/Stage_1_Cesure/Aetherius && source venv/bin/activate && cd system && python main.py --no-swarm
```

**8.4. Set the heading reference.** Place the robot with its **motor 1 toward the top of the video**, select its card and click **Motor 1 up**. Do this at **every session**. Without it, the adapter does not know where the robot points: it publishes no position and does not take the robot over.

**8.5. Start the adapters in real mode.** The robot is taken over at once: it starts holding "motor 1 up", with zero thrust.

```bash
ros2 launch nemo_adapter fleet.launch.py sim:=false
```

**8.6. Check before moving.** Read `/nemo3/odom` and push the robot by hand: x must grow to the right and y must grow upwards. With motor 1 up, the heading must be 0 (`z` = 0 and `w` = 1). **If one is wrong, stop here.**

**8.7. Check the direction (first real test of the contract).** Repeat step 4.4 with `direction: 0.0` and a small thrust: the robot must move to the **right** of the video, without turning. Then `1.5708`: it must move **up**. If not, check **Motor 1 up**, `heading_sign` and the thrust offset.

**8.8. Measure the speed** for the simulator: for a few thrusts (0.3, 0.6, 1.0) at your `level`, time a known distance once the speed is stable. Your coworker needs these numbers to tune the thrusters in Isaac.

**8.9.** Try `go_to` with a close target, then a second robot, then five.

---

## Step 9. What comes next

1. Check the watchdog fix on a real robot (step 8 warning).
2. Connect the coworker's simulator (steps 6 and 7), and test with `go_to` by changing only the name.
3. Decide who commands: the dashboard **or** the platform, never both for the same robot.
4. Later, if needed: a way to start and stop a robot from ROS 2, the motor commands as a topic to compare real and simulated runs, the lidar.

---

## If something goes wrong

| Symptom | Likely cause | What to do |
| :--- | :--- | :--- |
| `ros2: command not found` or `Package 'nemo_adapter' not found` | Forgotten `source` | Run the two `source` commands of step 3 |
| `Package 'nemo_interfaces' not found`, or `NemoCommand` unknown | `nemo_interfaces` not built, or not sourced | Build both packages (step 2.4), then `source` again |
| `Connection refused` at launch | Mosquitto is off, or wrong address | `brew services start mosquitto`, check `broker_host` |
| `No module named 'paho'` | Missing library | `apt install -y python3-paho-mqtt` |
| No `taken over` line, `odom` is silent | No heading: robot or simulator off, or no **Motor 1 up** on a real robot | Check that the robot or simulator is on. Real robot: step 8.4 |
| Taken over, but does not move | `cmd` is not repeated, or `level` is too low | Use `-r 10`, raise `level` in `nemo_params.yaml` |
| It stops and says `taken back` | **STOP ALL**, or the dashboard sent another mode | Restart the adapters |
| It stops pushing by itself | No `cmd` for 0.5 s | Keep publishing, 10 to 20 times per second |
| It moves the wrong way | Wrong **Motor 1 up**, wrong `heading_sign` or thrust offset | Redo 8.4, then check section 10.4 of the Aetherius README |
| It shakes or is pulled two ways | Two programs command it | Use `--no-swarm`, and do not run `nemo_bridge` |
| `go_to`: `Too long, giving up` | A wall, a weak push, or a lost camera | Choose a closer target, raise `thrust` or `level` |
| Platform sees no topics | DDS blocked, or a different `ROS_DOMAIN_ID` | Run everything on Linux (step 7), same domain number |

**To stop everything:** Ctrl+C in terminal B. Each adapter that holds a robot sends it a stop. Then close the dashboard.
