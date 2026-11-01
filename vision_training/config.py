"""Settings shared by every script in the Vision folder.

The training values are the ones that produced best5.pt
(read from the checkpoint: train_args).
"""
from pathlib import Path

VISION_DIR = Path(__file__).resolve().parent

# Classes: the order defines the IDs (0, 1, 2...). It must match
# best5.pt and the order used by the dashboard.
CLASSES = ["Nemo_Y", "Nemo_T", "Nemo_R", "Nemo_B", "Nemo_N"]

# Folders
MODELS_DIR = VISION_DIR / "models"
VIDEOS_DIR = VISION_DIR / "data" / "videos"
FRAMES_DIR = VISION_DIR / "data" / "frames"     # images + labeled .txt files
DATASET_DIR = VISION_DIR / "data" / "dataset"   # train / valid / test
RUNS_DIR = VISION_DIR / "runs"                  # training results
HOLDOUT_DIR = VISION_DIR / "data" / "holdout"   # labeled pictures never used for training

# Models
PRELABEL_MODEL = MODELS_DIR / "best9.pt"        # used for pre-labeling
BASE_MODEL = MODELS_DIR / "yolo11n.pt"          # starting point of best5

# Training hyperparameters. best5/best7 used 40 epochs and batch 8, but best7's
# validation loss was still going down at epoch 40: train longer and let
# PATIENCE stop the run once validation mAP has not improved for that many epochs.
EPOCHS = 100
PATIENCE = 25
IMGSZ = 640
BATCH = 16

# Data augmentation (changed from the Ultralytics defaults used for best5/best7).
# The robots are told apart mainly by colour: strong saturation/brightness jitter made
# Nemo_T look like Nemo_Y (washed out) or Nemo_N (darkened). The camera is fixed and
# looks straight down, so a vertical flip is realistic and a x0.5 zoom is not.
# Hue is what separates a washed-out Nemo_Y from Nemo_T under strong light, so
# hue jitter is reduced too. Brightness jitter is kept high instead: best8 (hsv_v
# 0.25) confused Nemo_N and Nemo_T in mvmt_2_robots_10fps.mp4, filmed with another
# exposure. Varying brightness while keeping hue stable teaches the model to rely on
# hue rather than on how light or dark a robot looks.
AUGMENT = {
    "hsv_h": 0.005,  # hue jitter (default 0.015)
    "hsv_s": 0.3,    # saturation jitter (default 0.7)
    "hsv_v": 0.5,    # brightness jitter (default 0.4)
    "flipud": 0.5,   # vertical flip probability (default 0.0)
    "scale": 0.25,   # random zoom +/- 25 % (default 0.5)
}

# Dataset split (original README: 60 / 20 / 20)
SPLIT = {"train": 0.6, "valid": 0.2, "test": 0.2}

# Confidence threshold for pre-labeling (labeling.ipynb)
PRELABEL_CONF = 0.4

IMAGE_EXTENSIONS = (".jpg", ".jpeg", ".png", ".bmp")
