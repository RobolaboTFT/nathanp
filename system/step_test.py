"""Step response of the heading PID of a Nemo (real robot or simulator), for tuning Kp1 / Ki1 / Kd1.

Run from Aetherius/system:

    # one test: rotation state (1), gains, +90 deg step from the current heading, 8 s of recording
    ../venv/bin/python step_test.py run --robot 1 --kp 0.03 --ki 0.01 --kd 0.01 --step 90

    # recompute the metrics and the figure of a saved test
    ../venv/bin/python step_test.py analyse pid_tests/2026-12-01_10-00-00_Nemo1_kp0.03_ki0.01_kd0.01

    # overlay several tests (e.g. Kp = 0.02, 0.03, 0.05) on one figure, with a table of the metrics
    ../venv/bin/python step_test.py compare pid_tests/*Nemo1* --out kp_sweep.png

What "run" does, over MQTT (broker of config.json):
  1. switches the robot's telemetry on (Nemo{i}/telemetry_on) and waits for its first line;
  2. sends the gains and the level, holds the current heading in state 1 for --before seconds;
  3. sends the step (desired_rotation), records for --duration seconds;
  4. always ends with state 3 (STOP) and telemetry off, even after Ctrl-C or an error.
It saves data.csv (one line per telemetry message), meta.json (settings and metrics) and response.png
in pid_tests/<date>_<robot>_<gains>/. The telemetry format is described in the README ("PID telemetry").

Safety: the robot really turns. Put it in the water, away from the edges, with the dashboard open to
press STOP if needed. Do not run it on a robot that another program (formation, swarm) is driving.
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from datetime import datetime
from typing import Dict, List, Optional

import numpy as np

# Relative paths (config.json, pid_tests/) are resolved from this folder, whatever the launch directory
HERE = os.path.dirname(os.path.abspath(__file__))

TELEMETRY_VERSION = "1"
FIELDS = ["t_ms", "state", "setpoint", "measured", "error", "p", "i", "d", "M1", "M2", "M3", "level"]
STATE_ROTATION, STATE_STOP = 1, 3
NEUTRAL = 90.0
DEFAULT_MAX_CMD = 70.0          # firmware default of max_cmd: |M - 90| at this value = saturated


# ---------------------------------------------------------------------------------------------
# Telemetry line
# ---------------------------------------------------------------------------------------------
def parse_line(payload: str) -> Optional[Dict[str, float]]:
    """One Nemo{i}/telemetry message -> dict of FIELDS, or None if it is not a version 1 line."""
    parts = payload.strip().split(",")
    if len(parts) != len(FIELDS) + 1 or parts[0] != TELEMETRY_VERSION:
        return None
    try:
        values = [float(v) for v in parts[1:]]       # float() reads "nan" too
    except ValueError:
        return None
    row = dict(zip(FIELDS, values))
    row["t_ms"] = int(row["t_ms"])
    row["state"] = int(row["state"])
    return row


def wrap180(a):
    """Angle(s) in degrees wrapped to [-180, 180)."""
    return (np.asarray(a, dtype=float) + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------------------------
def step_metrics(rows: List[dict], max_cmd: float = DEFAULT_MAX_CMD, band_pct: float = 5.0,
                 band_min_deg: float = 2.0, target: Optional[float] = None) -> dict:
    """Metrics of the step found in rows (first change of the setpoint).

    Angles are taken relative to the setpoint before the step and unwrapped, so a step across
    0/360 deg is handled. Times are in seconds from the step, measured with the robot clock."""
    t = np.array([r["t_ms"] for r in rows], dtype=float) / 1000.0
    sp = np.array([r["setpoint"] for r in rows], dtype=float)
    meas = np.array([r["measured"] for r in rows], dtype=float)

    if np.isnan(sp).all():
        return {"error": "no heading PID in the data (setpoint is nan everywhere)"}
    k0 = step_index(rows, target)
    if k0 == 0:
        return {"error": "no step found (the setpoint never changes)"}
    sp_before = sp[k0 - 1]
    amplitude = float(wrap180(sp[k0] - sp_before))

    # Response after the step, relative to the old setpoint, continuous across 0/360
    # (np.unwrap keeps the first sample, already in [-180, 180), and removes the later jumps of 360)
    ts = t[k0:] - t[k0]
    rel = np.degrees(np.unwrap(np.radians(wrap180(meas[k0:] - sp_before))))
    err = amplitude - rel                       # signed error toward the new setpoint
    s = rel / amplitude                         # normalized response, 1 = on target

    m = {"amplitude_deg": round(amplitude, 2), "samples": int(len(rows)), "duration_after_step_s": round(float(ts[-1]), 2)}

    # Rise time 10 % -> 90 %
    def first_cross(level):
        idx = np.where(s >= level)[0]
        return float(ts[idx[0]]) if len(idx) else None
    t10, t90 = first_cross(0.1), first_cross(0.9)
    m["rise_time_s"] = round(t90 - t10, 3) if t10 is not None and t90 is not None else None

    # Overshoot, in % of the step and in degrees
    peak = float(np.max(s))
    m["overshoot_pct"] = round(max(0.0, peak - 1.0) * 100.0, 1)
    m["overshoot_deg"] = round(max(0.0, peak - 1.0) * abs(amplitude), 2)

    # Settling time: last time the error is outside the band (None if it never settles)
    band = max(abs(amplitude) * band_pct / 100.0, band_min_deg)
    outside = np.where(np.abs(err) > band)[0]
    if len(outside) == 0:
        m["settling_time_s"] = 0.0
    elif outside[-1] == len(err) - 1:
        m["settling_time_s"] = None
    else:
        m["settling_time_s"] = round(float(ts[outside[-1] + 1]), 3)
    m["settling_band_deg"] = round(band, 2)

    # Steady-state error: mean over the last second (or the last 20 % if the test is shorter)
    tail = ts >= max(ts[-1] - 1.0, ts[-1] * 0.8)
    m["steady_state_error_deg"] = round(float(np.mean(err[tail])), 2)
    m["steady_state_std_deg"] = round(float(np.std(err[tail])), 2)

    # Integral of the absolute error (deg.s), a single number to rank gains
    trapezoid = getattr(np, "trapezoid", None) or np.trapz     # renamed in numpy 2
    m["iae_deg_s"] = round(float(trapezoid(np.abs(err), ts)), 2)

    # Motor saturation after the step: share of samples with one motor at |M - 90| >= max_cmd
    motors = np.array([[r["M1"], r["M2"], r["M3"]] for r in rows[k0:]], dtype=float)
    saturated = np.any(np.abs(motors - NEUTRAL) >= max_cmd - 0.5, axis=1)
    m["saturation_pct"] = round(100.0 * float(np.mean(saturated)), 1)

    # Lost messages: gaps longer than 2.5 x the median period
    dts = np.diff(t)
    if len(dts):
        period = float(np.median(dts))
        m["period_ms"] = round(period * 1000.0, 1)
        m["gaps"] = int(np.sum(dts > 2.5 * period))
    return m


def step_index(rows: List[dict], target: Optional[float] = None) -> int:
    """Index of the row where the setpoint jumps to the step target (0 if no step).

    With target, the first jump onto it; without, the last jump of the setpoint. (The setpoint may
    already change once before the step, when the test takes over a robot that was in state 1.)"""
    sp = np.array([r["setpoint"] for r in rows], dtype=float)
    valid = np.where(~np.isnan(sp))[0]
    jumps = [int(b) for a, b in zip(valid[:-1], valid[1:])
             if b == a + 1 and abs(float(wrap180(sp[b] - sp[a]))) > 0.5]
    if target is not None:
        jumps = [k for k in jumps if abs(float(wrap180(sp[k] - target))) <= 0.5]
        return jumps[0] if jumps else 0
    return jumps[-1] if jumps else 0


# ---------------------------------------------------------------------------------------------
# Files
# ---------------------------------------------------------------------------------------------
def save_csv(path: str, rows: List[dict]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS + ["pc_time"])
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in FIELDS + ["pc_time"]})


def load_csv(path: str) -> List[dict]:
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            row = {k: float(r[k]) if r.get(k) not in (None, "") else math.nan for k in FIELDS + ["pc_time"]}
            row["t_ms"], row["state"] = int(row["t_ms"]), int(row["state"])
            rows.append(row)
    return rows


def load_test(folder: str):
    rows = load_csv(os.path.join(folder, "data.csv"))
    meta_path = os.path.join(folder, "meta.json")
    meta = json.load(open(meta_path)) if os.path.exists(meta_path) else {}
    return rows, meta


def label_of(meta: dict, folder: str) -> str:
    g = meta.get("gains")
    if g:
        return f"Kp={g['kp']:g} Ki={g['ki']:g} Kd={g['kd']:g}"
    return os.path.basename(os.path.normpath(folder))


# ---------------------------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------------------------
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def relative_series(rows: List[dict], target: Optional[float] = None):
    """Time from the step (s), setpoint and measure relative to the setpoint before the step (deg)."""
    k0 = step_index(rows, target)
    t = (np.array([r["t_ms"] for r in rows], dtype=float) - rows[k0]["t_ms"]) / 1000.0
    sp = np.array([r["setpoint"] for r in rows], dtype=float)
    meas = np.array([r["measured"] for r in rows], dtype=float)
    ref = sp[k0 - 1] if k0 > 0 and not np.isnan(sp[k0 - 1]) else meas[0]
    rel_meas = np.degrees(np.unwrap(np.radians(wrap180(meas - ref))))
    return t, wrap180(sp - ref), rel_meas


def plot_test(rows: List[dict], meta: dict, metrics: dict, out: str, max_cmd: float) -> None:
    plt = _plt()
    t, sp, meas = relative_series(rows, meta.get("target"))
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 9), sharex=True,
                                        gridspec_kw={"height_ratios": [3, 2, 2]})
    title = f"{meta.get('robot', '')}  {label_of(meta, '')}  level {meta.get('level', '?')} %"
    fig.suptitle(title.strip())

    ax1.plot(t, sp, "--", color="0.3", label="consigne")
    ax1.plot(t, meas, color="tab:blue", label="mesure (boussole)")
    if "settling_band_deg" in metrics and "amplitude_deg" in metrics:
        a, b = metrics["amplitude_deg"], metrics["settling_band_deg"]
        ax1.axhspan(a - b, a + b, color="tab:green", alpha=0.12, label=f"bande ±{b:g}°")
    ax1.axvline(0, color="0.6", lw=0.8)
    ax1.set_ylabel("cap relatif (°)")
    ax1.legend(loc="lower right")
    ax1.grid(alpha=0.3)

    keys = [("rise_time_s", "montée", "s"), ("overshoot_pct", "dépassement", "%"),
            ("settling_time_s", "établissement", "s"), ("steady_state_error_deg", "erreur statique", "°"),
            ("iae_deg_s", "IAE", "°·s"), ("saturation_pct", "saturation", "%")]
    text = "\n".join(f"{name}: {'—' if metrics.get(k) is None else metrics[k]} {unit}"
                     for k, name, unit in keys if k in metrics)
    ax1.text(0.01, 0.97, text, transform=ax1.transAxes, va="top", family="monospace", fontsize=9,
             bbox=dict(boxstyle="round", fc="white", alpha=0.85))

    for k, color in (("p", "tab:red"), ("i", "tab:green"), ("d", "tab:purple")):
        ax2.plot(t, [r[k] for r in rows], color=color, label=k.upper())
    ax2.plot(t, [r["p"] + r["i"] + r["d"] for r in rows], color="black", lw=1, alpha=0.6, label="somme")
    ax2.set_ylabel("termes PID\n(force normalisée)")
    ax2.legend(loc="upper right", ncol=4)
    ax2.grid(alpha=0.3)

    for k, color in (("M1", "tab:orange"), ("M2", "tab:cyan"), ("M3", "tab:olive")):
        ax3.plot(t, [r[k] for r in rows], color=color, label=k)
    for lim in (NEUTRAL - max_cmd, NEUTRAL + max_cmd):
        ax3.axhline(lim, color="tab:red", ls=":", lw=0.8)
    ax3.axhline(NEUTRAL, color="0.6", lw=0.8)
    ax3.set_ylabel("commande moteur")
    ax3.set_xlabel("temps depuis l'échelon (s, horloge du robot)")
    ax3.legend(loc="upper right", ncol=3)
    ax3.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def plot_compare(tests, out: str) -> None:
    plt = _plt()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True, gridspec_kw={"height_ratios": [3, 2]})
    for folder, rows, meta in tests:
        t, sp, meas = relative_series(rows, meta.get("target"))
        a = sp[step_index(rows, meta.get("target"))] or 1.0
        line, = ax1.plot(t, meas / a, label=label_of(meta, folder))
        ax2.plot(t, [r["p"] + r["i"] + r["d"] for r in rows], color=line.get_color())
    ax1.axhline(1.0, color="0.3", ls="--", lw=0.8)
    ax1.axvline(0, color="0.6", lw=0.8)
    ax1.set_ylabel("réponse normalisée (1 = consigne)")
    ax1.legend()
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("sortie PID")
    ax2.set_xlabel("temps depuis l'échelon (s)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


# ---------------------------------------------------------------------------------------------
# Running a test over MQTT
# ---------------------------------------------------------------------------------------------
class Recorder:
    """Collects the Nemo{i}/telemetry lines of one robot."""

    def __init__(self, robot: str):
        self.topic = f"{robot}/telemetry"
        self.rows: List[dict] = []
        self.bad = 0
        self.lock = threading.Lock()
        self.first = threading.Event()

    def on_message(self, client, userdata, msg):
        row = parse_line(msg.payload.decode("utf-8", "replace"))
        if row is None:
            self.bad += 1
            return
        row["pc_time"] = round(time.time(), 3)
        with self.lock:
            self.rows.append(row)
        self.first.set()

    def latest(self) -> Optional[dict]:
        with self.lock:
            return self.rows[-1] if self.rows else None

    def snapshot(self) -> List[dict]:
        with self.lock:
            return list(self.rows)


def robot_name(value: str) -> str:
    return value if value.startswith("Nemo") else f"Nemo{int(value)}"


def broker_from_config() -> tuple:
    try:
        with open(os.path.join(HERE, "config.json")) as f:
            net = json.load(f).get("network", {})
    except (OSError, ValueError):
        net = {}
    return net.get("broker_ip", "localhost"), int(net.get("broker_port", 1883))


def run_test(args) -> int:
    import paho.mqtt.client as mqtt

    robot = robot_name(args.robot)
    host, port = broker_from_config()
    host, port = args.broker or host, args.port or port
    rec = Recorder(robot)

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_message = rec.on_message
    client.on_connect = lambda c, u, f, rc, p: c.subscribe(rec.topic)
    try:
        client.connect(host, port, 60)
    except OSError as e:
        print(f"Cannot reach the MQTT broker {host}:{port}: {e}")
        return 1
    client.loop_start()

    def send(name, value):
        client.publish(f"{robot}/{name}", str(value)).wait_for_publish(2)

    started = False
    try:
        # 1. Telemetry on, for the whole test plus a margin (it stops by itself if we die)
        total = args.before + args.duration
        send("telemetry_on", round(total + 10))
        if not rec.first.wait(3.0):
            print(f"No message on {rec.topic} after 3 s. Is {robot} on, connected to {host}:{port}, "
                  f"and flashed with a firmware that has the PID telemetry (or is the simulator running)?")
            return 1
        start_heading = rec.latest()["measured"]

        # 2. Gains, level, hold the current heading (each gain resets the integral, as in the firmware)
        if args.target is not None:
            target = args.target % 360
        else:
            target = (start_heading + args.step) % 360
        print(f"{robot}: heading {start_heading:.1f}°, step to {target:.1f}° "
              f"(Kp={args.kp:g} Ki={args.ki:g} Kd={args.kd:g}, level {args.level:g} %)")
        for name, value in (("Kp1", args.kp), ("Ki1", args.ki), ("Kd1", args.kd), ("level", args.level),
                            ("desired_rotation", round(start_heading, 2))):
            send(name, value)
        started = True
        send("state", STATE_ROTATION)
        time.sleep(args.before)

        # 3. Step, then record
        send("desired_rotation", round(target, 2))
        t_end = time.time() + args.duration
        while time.time() < t_end:
            time.sleep(0.25)
            print(f"\r  {t_end - time.time():4.1f} s left, {len(rec.rows)} lines", end="", flush=True)
        print()
    except KeyboardInterrupt:
        print("\nInterrupted: stopping the robot.")
    finally:
        # 4. Always stop the robot and the telemetry
        if started:          # never stop a robot this script did not start
            send("state", STATE_STOP)
        send("telemetry_on", 0)
        time.sleep(0.2)
        client.loop_stop()
        client.disconnect()

    rows = rec.snapshot()
    if len(rows) < 5:
        print("Too few lines recorded, nothing saved.")
        return 1

    stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    folder = os.path.join(args.out_dir, f"{stamp}_{robot}_kp{args.kp:g}_ki{args.ki:g}_kd{args.kd:g}")
    os.makedirs(folder, exist_ok=True)
    meta = {
        "robot": robot, "date": stamp, "broker": f"{host}:{port}",
        "gains": {"kp": args.kp, "ki": args.ki, "kd": args.kd}, "level": args.level,
        "state": STATE_ROTATION, "start_heading": round(start_heading, 2), "target": round(target, 2),
        "before_s": args.before, "duration_s": args.duration, "max_cmd": args.max_cmd,
        "note": args.note, "bad_lines": rec.bad,
    }
    finish(folder, rows, meta, args.max_cmd, plot=not args.no_plot)
    return 0


def finish(folder: str, rows: List[dict], meta: dict, max_cmd: float, plot: bool = True) -> dict:
    save_csv(os.path.join(folder, "data.csv"), rows)
    metrics = step_metrics(rows, max_cmd=max_cmd, target=meta.get("target"))
    meta["metrics"] = metrics
    with open(os.path.join(folder, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    if plot and "error" not in metrics:
        plot_test(rows, meta, metrics, os.path.join(folder, "response.png"), max_cmd)
    print_metrics(folder, metrics)
    return metrics


def print_metrics(folder: str, metrics: dict) -> None:
    print(f"Saved in {folder}")
    if "error" in metrics:
        print(f"  {metrics['error']}")
        return
    for k, v in metrics.items():
        print(f"  {k:24s} {'—' if v is None else v}")


# ---------------------------------------------------------------------------------------------
def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("run", help="run one step test on a robot or the simulator")
    r.add_argument("--robot", required=True, help="robot number or name (1 or Nemo1)")
    r.add_argument("--kp", type=float, required=True)
    r.add_argument("--ki", type=float, required=True)
    r.add_argument("--kd", type=float, required=True)
    g = r.add_mutually_exclusive_group()
    g.add_argument("--step", type=float, default=90.0, help="step from the current heading, degrees (default 90)")
    g.add_argument("--target", type=float, help="absolute target heading, degrees (instead of --step)")
    r.add_argument("--level", type=float, default=40.0, help="motor level, %% (default 40)")
    r.add_argument("--before", type=float, default=1.5, help="seconds holding the current heading before the step")
    r.add_argument("--duration", type=float, default=8.0, help="seconds recorded after the step")
    r.add_argument("--max-cmd", type=float, default=DEFAULT_MAX_CMD, help="max_cmd of the robot, for the saturation")
    r.add_argument("--note", default="", help="free text saved in meta.json (battery, water, ...)")
    r.add_argument("--out-dir", default=os.path.join(HERE, "pid_tests"))
    r.add_argument("--broker", help="MQTT broker (default: config.json)")
    r.add_argument("--port", type=int, help="MQTT port (default: config.json)")
    r.add_argument("--no-plot", action="store_true")

    a = sub.add_parser("analyse", help="recompute the metrics and the figure of saved tests")
    a.add_argument("folders", nargs="+")

    c = sub.add_parser("compare", help="overlay several saved tests")
    c.add_argument("folders", nargs="+")
    c.add_argument("--out", default="compare.png")

    args = p.parse_args(argv)
    if args.cmd == "run":
        if args.duration <= 0 or args.before < 0:
            p.error("--duration must be > 0 and --before >= 0")
        return run_test(args)

    if args.cmd == "analyse":
        for folder in args.folders:
            rows, meta = load_test(folder)
            finish(folder, rows, meta, meta.get("max_cmd", DEFAULT_MAX_CMD))
        return 0

    tests = []
    for folder in args.folders:
        rows, meta = load_test(folder)
        tests.append((folder, rows, meta))
        m = meta.get("metrics") or step_metrics(rows, max_cmd=meta.get("max_cmd", DEFAULT_MAX_CMD),
                                                target=meta.get("target"))
        v = lambda k: "—" if m.get(k) is None else m[k]   # noqa: E731
        print(f"{label_of(meta, folder):32s} montée {v('rise_time_s')} s, dépassement {v('overshoot_pct')} %, "
              f"établissement {v('settling_time_s')} s, erreur statique {v('steady_state_error_deg')}°, "
              f"IAE {v('iae_deg_s')}")
    plot_compare(tests, args.out)
    print(f"Figure: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
