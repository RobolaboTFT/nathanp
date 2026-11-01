"""Create improved label proposals for the images that are not labeled yet.

best5.pt places the boxes well but makes systematic name mistakes (it calls
the pink robot "Nemo_R", misses robots hidden behind others, sometimes puts
two boxes on one robot). This script fixes what it can:

  1. best5.pt detects the robots (boxes);
  2. a box covering two robots is dropped; two boxes on the same robot ->
     only the most confident is kept;
  3. each robot's name is re-checked from its body color (median hue; red
     vs pink by saturation, compared within the image);
  4. a robot that is still missing is searched for by its color, and a box
     the size of the other robots is added around it.

Proposals are written to data/proposals/ (never to data/frames/), with
notes.json listing what was changed for each image. Review them with:
    python 2_prelabel.py --proposals data/proposals

Run from the Vision folder:
    python tools/propose_labels.py

COLOR_RANGES were measured under the lab lighting. If the lighting or the
robots change, measure again (median hue/saturation inside the boxes).
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import config  # noqa: E402

# OpenCV HSV: hue 0-179 (red wraps around 0). Ranges (hue_min, hue_max, sat_min, sat_max),
# used to search for a missing robot by its color.
COLOR_RANGES = {
    "Nemo_R": [(160, 179, 115, 255), (0, 10, 115, 255)],  # red: saturated
    "Nemo_T": [(160, 179, 35, 114), (0, 10, 35, 114)],    # pink: less saturated
    "Nemo_Y": [(11, 38, 30, 255)],                        # yellow (water hue is 41+)
    "Nemo_B": [(90, 129, 80, 255)],                       # blue
    "Nemo_N": [(130, 159, 35, 255)],                      # dark purple / black
}
# Red and pink have the same hue. Within one image, red is always more saturated
# than pink; across lighting sessions the absolute values overlap (pink 40-110,
# red 105-200), so a lone red/pink robot near the threshold is flagged.
RED_PINK_SAT = 115
RED_PINK_UNSURE = (95, 125)
MAX_SIZE_RATIO = 1.4   # boxes bigger than this x the median robot are merged robots
MIN_BLOB_AREA = 800    # pixels, to search for a missing robot
MAX_BLOB_ASPECT = 1.8  # a robot is roughly round (rejects the wooden post)
MIN_BLOB_FILL = 0.35


def in_ranges(h, s, ranges):
    return np.logical_or.reduce([(h >= h1) & (h <= h2) & (s >= s1) & (s <= s2) for h1, h2, s1, s2 in ranges])


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)


def core_pixels(hsv, box):
    """HSV pixels of the central half of a box (the robot body, without water)."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    p = hsv[int(y1 + h / 4):int(y2 - h / 4), int(x1 + w / 4):int(x2 - w / 4)].reshape(-1, 3)
    colored = p[p[:, 1] > 40]
    return colored if len(colored) > 30 else p


YELLOW_MIN_FRACTION = 0.3  # share of pale-yellow pixels in the body to call it Nemo_Y


def body_color(hsv, box):
    """(family, median saturation) of the robot body. family: red, Y, B or N."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    allp = hsv[int(y1 + h / 4):int(y2 - h / 4), int(x1 + w / 4):int(x2 - w / 4)].reshape(-1, 3)
    # Yellow first: under bright light its body is so pale (saturation < 40) that
    # only its red parts would remain after the saturation filter below.
    yellow = (allp[:, 0] >= 11) & (allp[:, 0] <= 38) & (allp[:, 1] >= 15) & (allp[:, 2] >= 120)
    if yellow.mean() >= YELLOW_MIN_FRACTION:
        return "Nemo_Y", float(np.median(allp[yellow, 1]))
    p = core_pixels(hsv, box)
    hue = np.median((p[:, 0].astype(int) + 20) % 180) - 20  # red hues become contiguous around 0
    sat = float(np.median(p[:, 1]))
    if hue <= 10:
        family = "red"  # Nemo_R or Nemo_T, decided by saturation
    elif hue <= 40:
        family = "Nemo_Y"
    elif 90 <= hue < 130:
        family = "Nemo_B"
    elif 130 <= hue < 160:
        family = "Nemo_N"
    else:
        family = None
    return family, sat


def color_blobs(mask, min_area, min_fill, max_area=None, hsv=None, min_val=0, max_hue=179):
    """Roughly round blobs of a mask, biggest first: list of (area, cx, cy).
    With hsv: also require the blob's median brightness >= min_val and median hue <= max_hue."""
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    blobs = []
    for i in range(1, n):
        bw, bh, area = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT], stats[i, cv2.CC_STAT_AREA]
        if not (area >= min_area and (max_area is None or area <= max_area)
                and max(bw, bh) / min(bw, bh) <= MAX_BLOB_ASPECT and area / (bw * bh) >= min_fill):
            continue
        if hsv is not None:
            px = hsv[labels == i]
            if np.median(px[:, 2]) < min_val or np.median(px[:, 0]) > max_hue:
                continue
        blobs.append((area, *centroids[i]))
    return sorted(blobs, reverse=True)


def find_missing(hsv, name, boxes, size):
    """Look for a robot by its color outside the existing boxes; return a box or None."""
    outside = np.ones(hsv.shape[:2], bool)
    for x1, y1, x2, y2 in boxes:  # ignore the robots already found (their core)
        w, h = x2 - x1, y2 - y1
        outside[int(y1 + h / 4):int(y2 - h / 4), int(x1 + w / 4):int(x2 - w / 4)] = False
    hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    # the yellow robot is bright; yellowish floor stains are darker and greener (hue ~35, value ~160)
    extra = dict(hsv=hsv, min_val=190, max_hue=31) if name == "Nemo_Y" else {}
    blobs = color_blobs(in_ranges(hue, sat, COLOR_RANGES[name]) & (val > 80) & outside,
                        MIN_BLOB_AREA, MIN_BLOB_FILL, **extra)
    if not blobs and name == "Nemo_Y":
        # Very pale yellow (bright light): stricter, since faded water looks similar
        robot_area = size[0] * size[1]
        pale = (hue >= 11) & (hue <= 38) & (sat >= 15) & (val >= 150) & outside
        blobs = color_blobs(pale, 0.25 * robot_area, 0.5, 1.2 * robot_area, hsv=hsv, min_val=190, max_hue=31)
    if not blobs:
        return None
    _, cx, cy = blobs[0]
    bw, bh = size
    H, W = hsv.shape[:2]
    return (max(cx - bw / 2, 0), max(cy - bh / 2, 0), min(cx + bw / 2, W), min(cy + bh / 2, H))


def propose(model, img_path):
    img = cv2.imread(str(img_path))
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    H, W = img.shape[:2]
    res = model(img, conf=0.25, verbose=False)[0]
    dets = sorted(((tuple(b.xyxy[0].tolist()), model.names[int(b.cls)], float(b.conf)) for b in res.boxes),
                  key=lambda d: -d[2])
    notes, kept = [], []

    # 2a. a box much bigger than the others covers two robots: drop it
    if len(dets) >= 3:
        mw = np.median([d[0][2] - d[0][0] for d in dets])
        mh = np.median([d[0][3] - d[0][1] for d in dets])
        big = [d for d in dets if (d[0][2] - d[0][0]) > MAX_SIZE_RATIO * mw or (d[0][3] - d[0][1]) > MAX_SIZE_RATIO * mh]
        for d in big:
            notes.append(f"removed oversized box {d[1]} ({d[2]:.2f})")
        dets = [d for d in dets if d not in big]

    for box, name, conf in dets:  # 2b. one box per robot
        if any(iou(box, k["box"]) > 0.45 for k in kept):
            notes.append(f"removed duplicate box {name} ({conf:.2f})")
            continue
        kept.append({"box": box, "name": name, "conf": conf, "source": "best5"})

    # 3. name from the body color
    reds = []
    for k in kept:
        family, sat = body_color(hsv, k["box"])
        k["sat"] = sat
        if family == "red":
            reds.append(k)
        elif family:
            k["new"] = family
    if len(reds) == 2:  # the more saturated one is red, the other pink
        a, b = sorted(reds, key=lambda k: -k["sat"])
        a["new"], b["new"] = "Nemo_R", "Nemo_T"
    else:
        for k in reds:
            k["new"] = "Nemo_R" if k["sat"] >= RED_PINK_SAT else "Nemo_T"
            if RED_PINK_UNSURE[0] <= k["sat"] <= RED_PINK_UNSURE[1]:
                notes.append(f"CHECK: red or pink unsure for {k['new']} (saturation {k['sat']:.0f})")
    for k in kept:
        if k.get("new") and k["new"] != k["name"]:
            notes.append(f"renamed {k['name']} -> {k['new']}")
            k["name"] = k["new"]
            k["source"] = "renamed"

    names = [k["name"] for k in kept]
    for n in set(names):
        if names.count(n) > 1:
            notes.append(f"CHECK: {names.count(n)} boxes named {n}")

    if kept:  # 4. missing robots
        size = (np.median([k["box"][2] - k["box"][0] for k in kept]),
                np.median([k["box"][3] - k["box"][1] for k in kept]))
        for n in config.CLASSES:
            if n in names:
                continue
            box = find_missing(hsv, n, [k["box"] for k in kept], size)
            if box:
                kept.append({"box": box, "name": n, "conf": 0.0, "source": "added"})
                notes.append(f"CHECK: added {n} from its color (box size estimated)")
            else:
                notes.append(f"CHECK: {n} not found")

    lines = []
    for k in kept:
        x1, y1, x2, y2 = k["box"]
        lines.append(f"{config.CLASSES.index(k['name'])} {(x1 + x2) / 2 / W:.6f} {(y1 + y2) / 2 / H:.6f} "
                     f"{(x2 - x1) / W:.6f} {(y2 - y1) / H:.6f}")
    return lines, [k["source"] for k in kept], notes


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--folder", type=Path, default=config.FRAMES_DIR)
    p.add_argument("--out", type=Path, default=config.VISION_DIR / "data" / "proposals")
    p.add_argument("--model", type=Path, default=config.PRELABEL_MODEL)
    args = p.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(args.model))
    images = sorted(f for f in args.folder.iterdir()
                    if f.suffix.lower() in config.IMAGE_EXTENSIONS and not f.with_suffix(".txt").exists())

    all_notes = {}
    for i, img in enumerate(images, 1):
        lines, sources, notes = propose(model, img)
        (args.out / f"{img.stem}.txt").write_text("\n".join(lines))
        all_notes[img.name] = {"sources": sources, "notes": notes}
        print(f"\r{i}/{len(images)}", end="", flush=True)
    print()
    (args.out / "notes.json").write_text(json.dumps(all_notes, indent=1))

    flagged = sum(any(n.startswith("CHECK") for n in v["notes"]) for v in all_notes.values())
    print(f"{len(images)} proposals written to {args.out} ({flagged} to check closely)")


if __name__ == "__main__":
    main()
