"""Move the not-yet-labeled images that contain no robot out of data/frames.

best5.pt looks at every image that has no .txt yet. If it finds no robot
(even with a low confidence threshold), the image is moved to
data/frames_empty/. You then only have images with robots left to label.

Images that already have a .txt are never touched.
Have a quick look at data/frames_empty/ afterwards: if an image there does
contain a robot, just move it back to data/frames/.

Run from the Vision folder:
    python tools/move_empty_frames.py
    python tools/move_empty_frames.py --dry-run    # only list, move nothing
"""
import argparse
import shutil
import sys
from pathlib import Path

from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import config  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--folder", type=Path, default=config.FRAMES_DIR)
    p.add_argument("--model", type=Path, default=config.PRELABEL_MODEL)
    p.add_argument("--conf", type=float, default=0.25,
                   help="an image is 'empty' if nothing is detected above this confidence "
                        "(lower = safer, fewer images moved)")
    p.add_argument("--dry-run", action="store_true", help="list the empty images without moving them")
    args = p.parse_args()

    dest = args.folder.parent / f"{args.folder.name}_empty"
    model = YOLO(str(args.model))

    images = sorted(f for f in args.folder.iterdir()
                    if f.suffix.lower() in config.IMAGE_EXTENSIONS
                    and not f.with_suffix(".txt").exists()
                    and not f.with_suffix(".xml").exists())
    print(f"{len(images)} unlabeled images to check")

    n_empty = 0
    for img in images:
        if len(model(str(img), conf=args.conf, verbose=False)[0].boxes) == 0:
            n_empty += 1
            if args.dry_run:
                print(f"  empty: {img.name}")
            else:
                dest.mkdir(exist_ok=True)
                shutil.move(str(img), dest / img.name)

    action = "found" if args.dry_run else f"moved to {dest}"
    print(f"{n_empty} empty images {action}, {len(images) - n_empty} images with robots left to label")


if __name__ == "__main__":
    main()
