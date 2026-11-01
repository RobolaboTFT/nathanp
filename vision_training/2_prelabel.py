"""Step 2: pre-label images with best9.pt (equivalent of "labeling.ipynb").

For each image, best9.pt predicts the robots and shows the boxes.
    s = save the .txt and go to the next image
    n = skip without saving (label it manually later with labelImg)
    q = quit

Images that already have a .txt are skipped, so you can stop
and resume later.

With --proposals, the boxes shown are the ones prepared in advance by
tools/propose_labels.py (best5.pt + color corrections) instead of best5.pt:
    green = best5 box, orange = name corrected, magenta = robot added from its color
The notes at the bottom say what was changed and why.

Examples:
    python 2_prelabel.py
    python 2_prelabel.py --proposals data/proposals
    python 2_prelabel.py --folder other/folder --model models/best9.pt
"""
import argparse
import json
from pathlib import Path

import cv2
from ultralytics import YOLO

import config


def predict(model, img, min_conf):
    """Return the YOLO results and the lines in YOLO format (cls cx cy w h, normalized)."""
    # conf=min_conf so the boxes shown on screen are exactly the ones saved
    results = model(img, conf=min_conf, verbose=False)
    lines = []
    for box in results[0].boxes:
        cx, cy, w, h = box.xywhn[0].tolist()
        lines.append(f"{int(box.cls)} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
    return results, lines


SOURCE_COLORS = {"best5": (0, 220, 0), "renamed": (0, 140, 255), "added": (255, 0, 255)}


def draw_proposal(img, lines, info):
    """Draw proposal boxes (colored by source) and the notes."""
    H, W = img.shape[:2]
    sources = info.get("sources", ["best5"] * len(lines))
    for line, src in zip(lines, sources):
        c, cx, cy, w, h = line.split()
        cx, cy, w, h = float(cx) * W, float(cy) * H, float(w) * W, float(h) * H
        x1, y1, x2, y2 = int(cx - w / 2), int(cy - h / 2), int(cx + w / 2), int(cy + h / 2)
        color = SOURCE_COLORS.get(src, (0, 220, 0))
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
        name = config.CLASSES[int(c)]
        cv2.putText(img, name, (x1, max(y1 - 8, 20)), 0, 0.8, (0, 0, 0), 5)
        cv2.putText(img, name, (x1, max(y1 - 8, 20)), 0, 0.8, color, 2)
    notes = [n for n in info.get("notes", []) if n.startswith("CHECK") or n.startswith("CLAUDE")]
    for k, note in enumerate(notes):
        y = H - 20 - 32 * k
        cv2.putText(img, note, (10, y), 0, 0.8, (0, 0, 0), 5)
        cv2.putText(img, note, (10, y), 0, 0.8, (0, 255, 255), 2)
    return img


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--folder", type=Path, default=config.FRAMES_DIR, help="image folder (the .txt files are written there)")
    p.add_argument("--model", type=Path, default=config.PRELABEL_MODEL)
    p.add_argument("--conf", type=float, default=config.PRELABEL_CONF, help="confidence threshold")
    p.add_argument("--proposals", type=Path, default=None,
                   help="folder of proposals made by tools/propose_labels.py (instead of running the model)")
    args = p.parse_args()

    notes = {}
    if args.proposals:
        notes_file = args.proposals / "notes.json"
        notes = json.loads(notes_file.read_text()) if notes_file.exists() else {}
    else:
        model = YOLO(str(args.model))
        if list(model.names.values()) != config.CLASSES:
            print(f"WARNING: model classes {list(model.names.values())} != config.CLASSES {config.CLASSES}")

    # classes.txt (used by labelImg to keep the same ID order)
    (args.folder / "classes.txt").write_text("\n".join(config.CLASSES) + "\n")

    images = sorted(f for f in args.folder.iterdir()
                    if f.suffix.lower() in config.IMAGE_EXTENSIONS
                    and not f.with_suffix(".txt").exists()
                    and (not args.proposals or (args.proposals / f"{f.stem}.txt").exists()))
    print(f"{len(images)} images to label in {args.folder}")

    for i, img_path in enumerate(images, 1):
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        if args.proposals:
            text = (args.proposals / f"{img_path.stem}.txt").read_text()
            lines = [l for l in text.splitlines() if l.strip()]
            info = notes.get(img_path.name, {})
            annotated = draw_proposal(img.copy(), lines, info)
        else:
            results, lines = predict(model, img, args.conf)
            info = {}
            annotated = results[0].plot()

        print(f"\n[{i}/{len(images)}] {img_path.name}")
        for line in lines:
            print("  ", line)
        for note in info.get("notes", []):
            print("   note:", note)

        annotated = cv2.resize(annotated, (960, 540))
        cv2.imshow("Pre-labeling  [s]=save  [n]=next  [q]=quit", annotated)

        key = cv2.waitKey(0) & 0xFF
        if key == ord("s"):
            img_path.with_suffix(".txt").write_text("\n".join(lines))
            print("  -> saved")
        elif key == ord("q"):
            break

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
