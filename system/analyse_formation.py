"""Summary of the moving-formation runs found in a trial log (Videos/swarm_*.jsonl).

    ../venv/bin/python analyse_formation.py Videos/swarm_2026-12-01_10-00-00.jsonl [--plot out.png]

For each run (a stretch of rows that carry a "formation" entry): shape, spacing, assembly and move
durations, shape error during the move (mean / 95th percentile / max), robots lost, how it ended,
and at the end the distance between every pair of robots against the template one.
"""
import argparse
import json
import math
import sys
from typing import Dict, List

import numpy as np

from core.formation import make_template


def load_runs(path: str) -> List[List[dict]]:
    """Rows grouped by run. A run starts with the first row carrying a formation entry with a phase,
    and ends with the row that says how it ended (or with the log)."""
    runs, current = [], None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            form = row.get("formation")
            if form is None:
                if current:
                    runs.append(current)
                current = None
                continue
            if "phase" in form:
                if current is None:
                    current = []
                elif current and "ended" in current[-1]["formation"]:
                    runs.append(current)
                    current = []
                # a new run with another assignment or shape
                elif current and (current[-1]["formation"].get("assignment") != form.get("assignment")
                                  or current[-1]["formation"].get("shape") != form.get("shape")):
                    runs.append(current)
                    current = []
                current.append(row)
            elif current is not None:            # {"ended": reason}
                current.append(row)
                runs.append(current)
                current = None
    if current:
        runs.append(current)
    return runs


def _phase_span(rows: List[dict], phase: str):
    ts = [r["t"] for r in rows if r["formation"].get("phase") == phase]
    return (min(ts), max(ts)) if ts else None


def summarize(rows: List[dict]) -> dict:
    live = [r for r in rows if "phase" in r["formation"]]
    first = live[0]["formation"]
    ended = rows[-1]["formation"].get("ended") if "ended" in rows[-1]["formation"] else None
    assignment = {int(k): v for k, v in first["assignment"].items()}
    template = make_template(first["shape"], len(assignment), first["spacing"])

    out = {"shape": first["shape"], "spacing": first["spacing"], "robots": sorted(assignment),
           "t_start": live[0]["t"], "ended": ended or ("DONE" if live[-1]["formation"]["phase"] == "done"
                                                         else "log ends while running")}
    for phase in ("assemble", "move"):
        span = _phase_span(live, phase)
        out[f"{phase}_s"] = None if span is None else round(span[1] - span[0], 1)

    move_err = [r["formation"]["error"] for r in live
                if r["formation"]["phase"] == "move" and r["formation"]["error"] is not None]
    if move_err:
        e = np.array(move_err)
        out["move_error"] = {"mean": round(float(e.mean()), 1), "p95": round(float(np.percentile(e, 95)), 1),
                             "max": round(float(e.max()), 1)}
    out["missing_rows"] = sum(1 for r in live if r["formation"]["missing"])
    lost = sorted({m for r in live for m in r["formation"]["missing"]})
    out["robots_lost"] = lost

    # Pairwise distances on the last row where every robot is seen
    pairs = []
    for r in reversed(live):
        pos = {}
        for rid in assignment:
            rob = r["robots"].get(str(rid), {})
            if rob.get("x") is None:
                break
            pos[rid] = (rob["x"], rob["y"])
        else:
            ids = sorted(assignment)
            for i, a in enumerate(ids):
                for b in ids[i + 1:]:
                    want = math.dist(template[assignment[a]], template[assignment[b]])
                    got = math.dist(pos[a], pos[b])
                    pairs.append({"pair": f"{a}-{b}", "template": round(want, 1), "measured": round(got, 1),
                                  "diff": round(got - want, 1) + 0.0})
            out["pairs_at_t"] = r["t"]
            break
    out["pairs"] = pairs
    return out


def print_summary(i: int, s: dict) -> None:
    print(f"=== Run {i}: {s['shape']} of {len(s['robots'])} (robots {s['robots']}), spacing {s['spacing']} px,"
          f" t = {s['t_start']:.1f} s")
    print(f"  assembly {s['assemble_s']} s, move {s['move_s']} s, ended: {s['ended']}")
    if "move_error" in s:
        e = s["move_error"]
        print(f"  shape error during the move: mean {e['mean']} px, p95 {e['p95']} px, max {e['max']} px")
    if s["robots_lost"]:
        print(f"  robots lost at some point: {s['robots_lost']} ({s['missing_rows']} rows)")
    if s["pairs"]:
        diffs = [abs(p["diff"]) for p in s["pairs"]]
        print(f"  distances at t = {s['pairs_at_t']:.1f} s: mean |diff| {np.mean(diffs):.1f} px,"
              f" max {max(diffs):.1f} px")
        for p in s["pairs"]:
            print(f"    {p['pair']:>5}: template {p['template']:6.1f}  measured {p['measured']:6.1f}"
                  f"  ({p['diff']:+.1f})")


def plot(runs: List[List[dict]], out: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(runs), 2, figsize=(11, 3.6 * len(runs)), squeeze=False)
    for (ax_t, ax_xy), rows in zip(axes, runs):
        live = [r for r in rows if "phase" in r["formation"]]
        t = [r["t"] for r in live]
        err = [r["formation"]["error"] if r["formation"]["error"] is not None else np.nan for r in live]
        speed = [r["formation"]["speed"] for r in live]
        ax_t.plot(t, err, label="shape error (px)")
        ax_t.plot(t, speed, label="center speed (px/s)")
        for r0, r1 in zip(live, live[1:]):
            if r0["formation"]["phase"] != r1["formation"]["phase"]:
                ax_t.axvline(r1["t"], color="grey", ls=":")
        ax_t.set_xlabel("t (s)")
        ax_t.legend(loc="upper right")
        ax_t.set_title(f"{live[0]['formation']['shape']}, spacing {live[0]['formation']['spacing']}")
        cx = [r["formation"]["center"][0] for r in live]
        cy = [r["formation"]["center"][1] for r in live]
        ax_xy.plot(cx, cy, "k--", lw=1, label="center")
        for rid in live[0]["formation"]["assignment"]:
            xs = [r["robots"].get(rid, {}).get("x") for r in live]
            ys = [r["robots"].get(rid, {}).get("y") for r in live]
            xs = [np.nan if v is None else v for v in xs]
            ys = [np.nan if v is None else v for v in ys]
            ax_xy.plot(xs, ys, lw=1, label=f"Nemo {rid}")
        ax_xy.set_xlim(0, 640)
        ax_xy.set_ylim(360, 0)       # video frame, y down
        ax_xy.set_aspect("equal")
        ax_xy.legend(fontsize=7, loc="lower right")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"plot written to {out}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--plot", help="PNG file for the error/speed curves and the trajectories")
    ap.add_argument("--json", action="store_true", help="print the summaries as JSON")
    args = ap.parse_args(argv)
    runs = load_runs(args.log)
    if not runs:
        print("no formation run in this log")
        return 1
    summaries = [summarize(r) for r in runs]
    if args.json:
        print(json.dumps(summaries, indent=1))
    else:
        for i, s in enumerate(summaries, 1):
            print_summary(i, s)
    if args.plot:
        plot(runs, args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
