"""Step 3: split the labeled images into train / valid / test (60 / 20 / 20).

Only images that have a .txt are used. Files are copied
(data/frames is left untouched) into:

    data/dataset/
        train/  classes.txt, image1.jpg, image1.txt, ...
        valid/  ...
        test/   ...

The split is made by BLOCKS OF TIME, not picture by picture. Consecutive camera
frames are nearly identical: with a picture-by-picture random split, the test set
ends up full of near-copies of training pictures and the score looks better than
it really is. Here, pictures taken less than --gap seconds apart form one block,
and a whole block goes to the same group. So no valid/test picture is closer than
--gap seconds to a training picture.

Capture time is read from the file name: img_<milliseconds>.png (Aetherius) or
<video>_<frame number>.jpg (1_extract_frames.py, 30 fps assumed). For any other
name, the file's modification time is used.

Examples:
    python 3_split_dataset.py
    python 3_split_dataset.py --gap 30        # bigger blocks, stricter separation
    python 3_split_dataset.py --seed 1        # another random choice of blocks
"""
import argparse
import random
import re
import shutil
from pathlib import Path

import config

VIDEO_FPS = 30  # assumed frame rate of videos passed to 1_extract_frames.py


def capture_time(img: Path):
    """(source, time in seconds) of a picture. Pictures from different sources
    (different videos, camera pictures) are never in the same block."""
    m = re.fullmatch(r"img_(\d{12,})", img.stem)
    if m:
        return "camera", int(m.group(1)) / 1000
    m = re.fullmatch(r"(.+)_(\d+)", img.stem)
    if m:
        return m.group(1), int(m.group(2)) / VIDEO_FPS
    return "other", img.stat().st_mtime


def time_blocks(images, gap):
    """Groups of pictures taken less than `gap` seconds apart."""
    timed = sorted((capture_time(img), img) for img in images)
    blocks = []
    prev = None
    for (source, t), img in timed:
        if prev is None or source != prev[0] or t - prev[1] > gap:
            blocks.append([])
        blocks[-1].append(img)
        prev = (source, t)
    return blocks


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--source", type=Path, default=config.FRAMES_DIR)
    p.add_argument("--dataset", type=Path, default=config.DATASET_DIR)
    p.add_argument("--gap", type=float, default=10.0,
                   help="pictures taken less than this many seconds apart stay in the same group (default 10)")
    p.add_argument("--seed", type=int, default=0, help="random seed (reproducible split)")
    args = p.parse_args()

    images = sorted(f for f in args.source.iterdir()
                    if f.suffix.lower() in config.IMAGE_EXTENSIONS and f.with_suffix(".txt").exists())
    if not images:
        raise SystemExit(f"No labeled images (image + .txt) in {args.source}")

    # Check that class IDs are valid
    for img in images:
        for line in img.with_suffix(".txt").read_text().splitlines():
            if line.strip() and not 0 <= int(line.split()[0]) < len(config.CLASSES):
                raise SystemExit(f"Invalid class ID in {img.with_suffix('.txt').name}: {line}")

    # Shuffle the blocks, then give each one to the group that is furthest below its target size
    blocks = time_blocks(images, args.gap)
    random.Random(args.seed).shuffle(blocks)
    n = len(images)
    splits = {name: [] for name in config.SPLIT}
    for block in sorted(blocks, key=len, reverse=True):
        name = max(splits, key=lambda s: config.SPLIT[s] * n - len(splits[s]))
        splits[name].extend(block)

    if args.dataset.exists():
        shutil.rmtree(args.dataset)
    print(f"{len(blocks)} blocks of pictures (gap > {args.gap:g} s between blocks)")
    for name, files in splits.items():
        d = args.dataset / name
        d.mkdir(parents=True)
        (d / "classes.txt").write_text("\n".join(config.CLASSES) + "\n")
        for img in files:
            shutil.copy2(img, d / img.name)
            shutil.copy2(img.with_suffix(".txt"), d / img.with_suffix(".txt").name)
        share = len(files) / n
        warn = "   <- far from the target: try another --seed or a smaller --gap" \
            if abs(share - config.SPLIT[name]) > 0.05 else ""
        print(f"{name:5s}: {len(files)} images ({share:.0%}){warn}")


if __name__ == "__main__":
    main()
