"""Measures, from a swarm trial log (Videos/swarm_*.jsonl), how far each real robot's travel direction
is from the direction the swarm node asked for, and suggests "swarm": {"thrust_offset_deg"} for config.json.

For every 0.5 s of a robot in SWARM state with a strong command (thrust >= 0.6) that really moved,
compares its displacement on the video with heading_on_video + wanted direction (the log holds the
wanted direction, before the offset is applied). The circular mean of the error is the residual offset;
R (0..1) says how consistent it is (above ~0.7: a real offset, not noise).

Logs recorded before 2026-11-20 17:00 used the old heading convention (heading_video 90° more,
motor 1 direction instead of the robot frame): their residual is 90° too negative.

Usage:  python3 estimate_thrust_offset.py Videos/swarm_2026-11-20_16-14-13.jsonl [more logs...]
"""
import json
import math
import sys
from collections import defaultdict

from core.robot import robot_ids_from_config
from swarm_node import thrust_offsets_from_config

WINDOW = 5         # log lines (0.1 s each) over which the displacement is measured
LAG = 3            # log lines between the command and the start of the motion (camera + MQTT + motors)
MIN_THRUST = 0.6
MIN_MOVE_PX = 6.0  # well above the camera jitter (~1 px)


def wrap(a: float) -> float:
    return (a + 180) % 360 - 180


def errors_from_log(path: str):
    lines = [json.loads(line) for line in open(path)]
    out = defaultdict(list)
    for i in range(len(lines) - WINDOW - LAG):
        for key, r in lines[i]["robots"].items():
            a, b = lines[i + LAG]["robots"][key], lines[i + LAG + WINDOW]["robots"][key]
            if r["state"] != "SWARM" or not r["cmd"] or r["cmd"][1] < MIN_THRUST:
                continue
            if None in (r["heading_video"], a["x"], b["x"]):
                continue
            dx, dy = b["x"] - a["x"], b["y"] - a["y"]   # image y points down
            if math.hypot(dx, dy) < MIN_MOVE_PX:
                continue
            actual = math.degrees(math.atan2(-dy, dx))
            out[int(key)].append(wrap(actual - (r["heading_video"] + r["cmd"][0])))
    return out


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    errors = defaultdict(list)
    for path in sys.argv[1:]:
        for robot, e in errors_from_log(path).items():
            errors[robot] += e
    with open("config.json") as f:
        config = json.load(f)
    current = thrust_offsets_from_config(config.get("swarm", {}), robot_ids_from_config(config))
    suggested = {}
    for robot in sorted(errors):
        e = errors[robot]
        c = sum(math.cos(math.radians(x)) for x in e) / len(e)
        s = sum(math.sin(math.radians(x)) for x in e) / len(e)
        mean, consistency = math.degrees(math.atan2(s, c)), math.hypot(c, s)
        new = wrap(current.get(robot, 0.0) + mean)
        print(f"Nemo{robot}: {len(e):4d} samples, residual {mean:+6.1f}°, R = {consistency:.2f}"
              f"  (offset now {current.get(robot, 0.0):+.0f}° -> {new:+.0f}°)")
        if len(e) >= 20 and consistency >= 0.5:
            suggested[f"Nemo{robot}"] = round(new)
    if suggested:
        print('\nconfig.json, key "swarm":  "thrust_offset_deg": ' + json.dumps(suggested))
    else:
        print("\nNot enough consistent samples for a suggestion.")


if __name__ == "__main__":
    main()
