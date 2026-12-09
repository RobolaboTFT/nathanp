# nemo-ros2

ROS 2 (Jazzy) interface for the Nemo robots: one command topic and one odometry topic per robot.

- `src/nemo_interfaces`: `NemoCommand` message and shared control parameters
- `src/nemo_adapter`: ROS 2 to MQTT adapter, one per robot (`/nemo1` ... `/nemo5`)
- `docs/interface-contract.md`: the contract (topics, frames, units, rules)
- `docs/GUIDE.md`: how to build and run

```bash
colcon build
source install/setup.bash
ros2 launch nemo_adapter fleet.launch.py sim:=true
```
