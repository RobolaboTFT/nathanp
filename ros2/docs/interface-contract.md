## Summary

Each Nemo, real or simulated, is commanded with only two values: a **direction of travel** and a **thrust** between 0 and 1. The central platform sends these; the robot (or the simulator) does everything below that level.

In return, each robot publishes its position and orientation (`odom`). The platform must not be able to tell a real Nemo from a simulated one: same topics, same messages, same units.

## Architecture

The same command feeds both chains, and they only split at the motors.

&#91;embedded content: System architecture · 2 chains, 2 ROS 2 bridges\]

The platform only talks to the ROS 2 contract. The two bridges (highlighted) translate it: `nemo_adapter` into MQTT for the real robot, the Isaac bridge into the simulator. Below them, the ESP32 and its replica produce the same three motor commands from the same parameters.

## Conventions

| Item               | Convention                                                                                                                                       |
| ------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| ROS 2 distribution | Jazzy                                                                                                                                            |
| Namespaces         | One per robot: `/nemo1` … `/nemo5`. All topics below are relative to it                                                                          |
| World frame        | `map`: fixed frame of the pool, origin at the bottom-left corner of the overhead camera image, x to the right, y up, z up; 1 camera pixel = 5 mm |
| Robot frame        | `nemoN/base_link`: aligned with map (X to the right, Y to the top of the pool), because motor 1 always points to the top                         |
| Units              | SI: metres, seconds, radians                                                                                                                     |
| Angles             | Counterclockwise, 0 = along +x of `map`, wrapped to (-π, π\]                                                                                     |
| Motion             | Planar only: z is always 0, orientation is yaw only                                                                                              |

## Command: `/nemoN/cmd`

The platform publishes a custom message, `nemo_interfaces/msg/NemoCommand`, defined in a small interface package that both of us build:

```
std_msgs/Header header   # stamp = when the command was issued, frame_id = "map"
float32 direction        # direction of travel, rad, in the map frame
float32 thrust           # 0.0 = no thrust, 1.0 = full thrust
```

| Field       | Meaning                                                                                                                                                         | Range    |
| ----------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------- |
| `direction` | Direction the robot must move towards, in the `map` frame. This is **not** the orientation of the robot's body: a Nemo is omnidirectional and can move sideways | (-π, π\] |
| `thrust`    | Fraction of full thrust. Values outside the range are clipped                                                                                                   | \[0, 1\] |

Rules every robot, real or simulated, must follow:

- **Rate**: the platform publishes at 10 to 20 Hz, even when the command does not change.
- **Timeout**: no command for 0.5 s → the robot sets thrust to 0.
- **Body orientation**: fixed, not commanded. Motor 1 always points to the top of the pool (yaw = 0 in map), held by the on-board heading PID. The robot is holonomic: it moves in any direction without turning, so its frame stays aligned with the pool.

Not yet checked on a real Nemo: that `direction` = 0 moves the robot towards the right of the pool, and π/2 towards the top. It works in the pygame simulation; it is the first test to run in the pool.

## Feedback: `/nemoN/odom`

**`/nemoN/odom` — `nav_msgs/Odometry`** (required)

| Field                   | Content                                                                                 |
| ----------------------- | --------------------------------------------------------------------------------------- |
| `header.stamp`          | Time the bridge received the position (camera latency not included)                     |
| `header.frame_id`       | `map`                                                                                   |
| `child_frame_id`        | `nemoN/base_link`                                                                       |
| `pose.pose.position`    | x, y in metres; z = 0                                                                   |
| `pose.pose.orientation` | Yaw only: x = y = 0, z = sin(yaw/2), w = cos(yaw/2)                                     |
| `twist`                 | All zeros: the real robots do not measure velocity, so the platform must not rely on it |
| covariances             | All zeros for now                                                                       |

On the real robots, position comes from an overhead camera and yaw from an on-board compass. Nothing else is measured, so the simulator should not publish more.

## Shared parameters

The control parameters live in one ROS 2 parameter file, `nemo_interfaces/config/nemo_params.yaml`. `nemo_adapter` reads it and sends every value to the ESP32 when it starts; the simulator's PID replica must read the same file. A `/**` block holds the fleet values, and `/nemoN/**` blocks override them per robot.

| Parameter                                              | Value                                     | Scope                       |
| ------------------------------------------------------ | ----------------------------------------- | --------------------------- |
| `kp1`, `ki1`, `kd1`                                    | 0.01, 0, 0                                | Heading PID, all robots     |
| `i_term_max`, `d_filter`                               | 0.5, 0.2                                  | Heading PID, all robots     |
| `level`                                                | 30 (motor power, 0–100)                   | All robots                  |
| `max_cmd`, `slew_rate`, `deadband`, `reverse_pause_ms` | 70, 200 /s, 3, 200 ms                     | ESC protection, all robots  |
| `heading_sign`                                         | 1.0                                       | Per robot                   |
| `thrust_offset_deg`                                    | Nemo3 −10, Nemo4 −27, Nemo5 −23, others 0 | Per robot, real robots only |
| Control loop rate                                      | 100 Hz (fixed in the firmware)            | All robots                  |

Mixing in the firmware's command state: Mi = 90 + Fi × 90 × √3/2, then (Mi − 90) × level + 90, then the ESC protection above.

## What the simulator must reproduce

The simulator runs a replica of the Nemo's on-board control, so that for the same `cmd` it sends the same three motor commands as the real ESP32. Isaac Sim then turns them into motion. To stay faithful, it must:

1. **Run the same control code**, not a rewrite of it: gains, `level`, loop rate, saturations and anti-windup, mixing into M1–M3, and the PID reset on each new heading. Best: the firmware's control code built for the PC and called by the simulator. Otherwise: a shared test set (inputs → expected M1–M3), rerun at every firmware change. The per-robot thrust offset is not reproduced: it corrects how a real robot's thrusters are mounted.
2. **Run that control inside Isaac's physics loop**, at the ESP32's loop rate, not as a separate ROS node: the real PID sees no ROS delay.
3. **Feed the PID a simulated compass**, with noise and delay, not Isaac's exact orientation.
4. **Model the thrusters as measured on a real Nemo**: force per motor command, dead zone, saturation, differences between motors, plus water drag. The same motor commands only give the same motion if this model is right.
5. **Publish `odom` like the camera does**: a continuous stream at the camera's rate, stamped when the position is published, with a similar delay and noise. It is never triggered by a command.
6. **Exchange data only through ROS 2**: no shared memory between robots, so the platform sees the same delays as with real hardware.
