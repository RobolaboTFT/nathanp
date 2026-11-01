"""Step 1: split a video into images (equivalent of "Code frame.ipynb").

Examples:
    python 1_extract_frames.py data/videos/vid5rob.mp4
    python 1_extract_frames.py data/videos/vid5rob.mp4 --step 5 --prefix sessionA
"""
import argparse
from pathlib import Path

import cv2

import config


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("video", type=Path, help="path to the video")
    p.add_argument("--output", type=Path, default=config.FRAMES_DIR, help="output folder for the images")
    p.add_argument("--step", type=int, default=1,
                   help="keep 1 frame out of N (1 = all). Consecutive frames add little information.")
    p.add_argument("--prefix", default=None,
                   help="file name prefix (default: video name). "
                        "Must be unique so older frames are not overwritten.")
    args = p.parse_args()

    prefix = args.prefix or args.video.stem
    args.output.mkdir(parents=True, exist_ok=True)

    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise SystemExit(f"Cannot open video: {args.video}")

    n_read = n_saved = 0
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        if n_read % args.step == 0:
            cv2.imwrite(str(args.output / f"{prefix}_{n_read:05d}.jpg"), frame)
            n_saved += 1
        n_read += 1
    cap.release()

    print(f"{n_saved} images saved to {args.output} ({n_read} read)")


if __name__ == "__main__":
    main()
