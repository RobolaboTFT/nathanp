"""Step 5: test a model with video tracking (equivalent of the "Tracking" part of "Model.ipynb").

Same tracking as the dashboard: model.track(..., persist=True, tracker="bytetrack.yaml").
Press q to quit.

Examples:
    python 5_test.py models/best7.pt data/videos/test.mp4
    python 5_test.py models/best7.pt 0          # webcam 0
"""
import argparse

import cv2
from ultralytics import YOLO


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("model")
    p.add_argument("source", help="video, or webcam number (0, 1...)")
    args = p.parse_args()

    model = YOLO(args.model)
    source = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open: {args.source}")

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        results = model.track(frame, persist=True, tracker="bytetrack.yaml", verbose=False)

        for box in results[0].boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2   # robot position in pixels
            print(f"{model.names[int(box.cls)]:7s} conf={float(box.conf):.2f}  center=({cx:.0f}, {cy:.0f})")

        cv2.imshow("Tracking Robot", cv2.resize(results[0].plot(), (960, 540)))
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
