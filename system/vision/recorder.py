"""Recording of a swarm trial in Videos/. Three kinds, each with its own TrialRecorder:
- "swarm": side-by-side video (camera with the virtual walls on the left, sim / lidar map on the right);
- "sim": the sim / lidar map only;
- "real": the camera view only.
Each video comes with a log of the swarm state (<prefix>_<date>.jsonl), in step with its frames.

The dashboard calls tick() regularly (from the Tk loop). The recorder writes FPS frames per second of
real time, repeating the last frame if the dashboard was late, so the video always plays at real speed.
Encoding and writing happen in a separate thread, so the dashboard does not slow down.
"""
import json
import logging
import os
import queue
import threading
import time
from typing import Callable, Optional

import cv2
import numpy as np

logger = logging.getLogger("Recorder")

FPS = 20
PANEL_W, PANEL_H = 960, 540        # each half of the video
LOG_EVERY = 2                      # one log line every 2 frames (10 per second)
MAX_CATCH_UP = 10                  # at most this many repeated frames per tick (after a long freeze)


def place_in_panel(frame: Optional[np.ndarray], width: int, height: int, label: str) -> np.ndarray:
    """The camera frame scaled into width x height without distortion, centred like in the dashboard
    (same transformation as the tracker, so positions match the map). Dark panel with a label if none."""
    panel = np.zeros((height, width, 3), np.uint8)
    if frame is None:
        (tw, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        cv2.putText(panel, label, ((width - tw) // 2, height // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (160, 160, 160), 2, cv2.LINE_AA)
        return panel
    h, w = frame.shape[:2]
    s = min(width / w, height / h)
    nw, nh = round(w * s), round(h * s)
    x0, y0 = (width - nw) // 2, (height - nh) // 2
    panel[y0:y0 + nh, x0:x0 + nw] = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_AREA)
    return panel


class TrialRecorder:
    def __init__(self, folder: str = "Videos", prefix: str = "swarm",
                 size: tuple = (2 * PANEL_W, PANEL_H), with_log: bool = True):
        self.folder = folder
        self.prefix = prefix        # file name: <prefix>_<date>.mp4
        self.size = size            # (width, height) of the video
        self.with_log = with_log    # also write <prefix>_<date>.jsonl
        self.active = False
        self.started: Optional[float] = None    # time.monotonic() of the start
        self.video_path = self.log_path = ""
        self._queue: "queue.Queue" = queue.Queue(maxsize=FPS * 3)
        self._thread: Optional[threading.Thread] = None
        self._frames = 0          # frames handed to the writer
        self._dropped = 0         # frames the writer was too slow to take (written as repeats instead)
        self._repeat = 0          # repeats still to write, so the video keeps its real duration
        self._repeat_lock = threading.Lock()

    def start(self) -> bool:
        os.makedirs(self.folder, exist_ok=True)
        stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
        self.video_path = os.path.join(self.folder, f"{self.prefix}_{stamp}.mp4")
        self.log_path = os.path.join(self.folder, f"{self.prefix}_{stamp}.jsonl") if self.with_log else ""
        writer = None
        for codec in ("avc1", "mp4v"):   # H.264 plays everywhere; mp4v as a fallback
            writer = cv2.VideoWriter(self.video_path, cv2.VideoWriter_fourcc(*codec), FPS, self.size)
            if writer.isOpened():
                logger.info(f"Recording {self.video_path} ({codec}, {FPS} fps)")
                break
            writer.release()
            writer = None
        if writer is None:
            logger.error("No video codec available: recording not started")
            return False
        log = open(self.log_path, "w") if self.with_log else None
        self._frames = self._dropped = self._repeat = 0
        self.started = time.monotonic()
        self.active = True
        self._thread = threading.Thread(target=self._write_loop, args=(writer, log), daemon=True)
        self._thread.start()
        return True

    def tick(self, make_frame: Callable[[], np.ndarray], make_log: Optional[Callable[[], dict]] = None):
        """Writes the frames due since the last tick (0, 1, or more if the dashboard was late)."""
        if not self.active:
            return
        due = int((time.monotonic() - self.started) * FPS) + 1 - self._frames
        if due <= 0:
            return
        frame = make_frame()
        for _ in range(min(due, MAX_CATCH_UP)):
            record = None
            if self.with_log and make_log is not None and self._frames % LOG_EVERY == 0:
                record = dict(make_log(), t=round(self._frames / FPS, 2), time=time.strftime("%H:%M:%S"))
            try:
                self._queue.put_nowait((frame, record))
            except queue.Full:
                self._dropped += 1
                with self._repeat_lock:
                    self._repeat += 1
            self._frames += 1
        self._frames += max(0, due - MAX_CATCH_UP)   # long freeze: skip ahead instead of a burst

    def stop(self) -> Optional[dict]:
        """Finishes writing and closes the files. Returns a summary, or None if not recording."""
        if not self.active:
            return None
        self.active = False
        self._queue.put(None)
        self._thread.join(timeout=30)
        duration = time.monotonic() - self.started
        summary = {"video": self.video_path, "log": self.log_path, "duration_s": round(duration, 1),
                   "frames": self._frames, "dropped": self._dropped}
        logger.info(f"Recording stopped: {summary}")
        return summary

    def _write_loop(self, writer, log):
        last = None
        while True:
            item = self._queue.get()
            if item is None:
                break
            frame, record = item
            if frame is None:
                frame = last
            if frame is not None:
                writer.write(frame)
                last = frame
                with self._repeat_lock:
                    repeat, self._repeat = self._repeat, 0
                for _ in range(repeat):
                    writer.write(last)
            if record is not None and log is not None:
                log.write(json.dumps(record) + "\n")
        writer.release()
        if log is not None:
            log.close()
