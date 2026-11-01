"""Move near-duplicate images out of data/frames.

With continuous recording ("Save Picture"), the camera saves several images
per second: most of them are identical, which does not help training and
makes the test score look better than it really is (the same scene ends up
in both train and test).

Two images are considered duplicates when:
  - they contain the same robots (same names, same count),
  - every robot moved less than --max-move pixels,
  - and the pixels inside each robot box barely changed (--max-diff),
    so a robot that turns on itself is NOT a duplicate.
Images with no robot are compared on the whole picture (--max-diff-empty).

Robot positions come from the .txt label when it exists, otherwise from
best5.pt. Labeled images are kept first, so your labeling work is preserved.
Duplicates (with their .txt) are moved to data/frames_duplicates/, nothing
is deleted: move them back to data/frames/ if needed.

Run from the Vision folder:
    python tools/remove_duplicates.py --dry-run   # only show what would be moved
    python tools/remove_duplicates.py
"""
import argparse
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import config  # noqa: E402


def read_boxes(img_path: Path, model, conf):
    """(class, cx, cy, w, h) in pixels, from the label if any, else from the model."""
    gray = cv2.GaussianBlur(cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE), (5, 5), 0).astype(np.float32)
    h, w = gray.shape
    txt = img_path.with_suffix(".txt")
    if txt.exists():
        rows = [tuple(map(float, l.split())) for l in txt.read_text().splitlines() if l.strip()]
    else:
        res = model(str(img_path), conf=conf, verbose=False)[0]
        rows = [(int(b.cls), *b.xywhn[0].tolist()) for b in res.boxes]
    boxes = sorted((int(c), cx * w, cy * h, bw * w, bh * h) for c, cx, cy, bw, bh in rows)
    return boxes, gray


def is_duplicate(a, b, max_move, max_diff, max_diff_empty):
    boxes_a, gray_a = a
    boxes_b, gray_b = b
    if [x[0] for x in boxes_a] != [x[0] for x in boxes_b]:
        return False  # not the same robots
    if not boxes_a:  # no robot: compare the whole image
        small_a = cv2.resize(gray_a, (160, 90))
        small_b = cv2.resize(gray_b, (160, 90))
        return float(np.abs(small_a - small_b).mean()) < max_diff_empty

    h, w = gray_a.shape
    for (_, ax, ay, aw, ah), (_, bx, by, _, _) in zip(boxes_a, boxes_b):
        if np.hypot(ax - bx, ay - by) > max_move:
            return False
        x1, y1 = max(int(ax - aw / 2), 0), max(int(ay - ah / 2), 0)
        x2, y2 = min(int(ax + aw / 2), w), min(int(ay + ah / 2), h)
        if float(np.abs(gray_a[y1:y2, x1:x2] - gray_b[y1:y2, x1:x2]).mean()) > max_diff:
            return False
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--folder", type=Path, default=config.FRAMES_DIR)
    p.add_argument("--model", type=Path, default=config.PRELABEL_MODEL)
    p.add_argument("--max-move", type=float, default=15, help="max robot movement in pixels to count as duplicate")
    p.add_argument("--max-diff", type=float, default=16,
                   help="max pixel change inside a robot box (water ripples alone give ~7-15)")
    p.add_argument("--max-diff-empty", type=float, default=6, help="max pixel change for images with no robot")
    p.add_argument("--dry-run", action="store_true", help="only list the duplicates, move nothing")
    args = p.parse_args()

    images = sorted(f for f in args.folder.iterdir() if f.suffix.lower() in config.IMAGE_EXTENSIONS)
    # Labeled images first, so they are the ones kept; then chronological order (file name)
    images.sort(key=lambda f: (not f.with_suffix(".txt").exists(), f.name))

    model = YOLO(str(args.model))
    kept, duplicates = [], []
    for i, img in enumerate(images, 1):
        info = read_boxes(img, model, config.PRELABEL_CONF)
        match = next((k for k, k_info in kept if is_duplicate(info, k_info, args.max_move,
                                                             args.max_diff, args.max_diff_empty)), None)
        if match:
            duplicates.append((img, match))
        else:
            kept.append((img, info))
        print(f"\r{i}/{len(images)} checked", end="", flush=True)
    print()

    dest = args.folder.parent / f"{args.folder.name}_duplicates"
    for img, match in duplicates:
        labeled = " (labeled)" if img.with_suffix(".txt").exists() else ""
        if args.dry_run:
            print(f"  {img.name}{labeled}  ~  {match.name}")
            continue
        dest.mkdir(exist_ok=True)
        shutil.move(str(img), dest / img.name)
        if img.with_suffix(".txt").exists():
            shutil.move(str(img.with_suffix(".txt")), dest / img.with_suffix(".txt").name)

    n_lab = sum(f.with_suffix(".txt").exists() for f, _ in kept)
    action = "found" if args.dry_run else f"moved to {dest}"
    print(f"{len(duplicates)} duplicates {action}")
    print(f"{len(kept)} images kept ({n_lab} labeled, {len(kept) - n_lab} to label)")


if __name__ == "__main__":
    main()
