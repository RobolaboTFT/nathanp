"""Step 4: train the model (equivalent of the training cell in "Model.ipynb").

By default, starts from yolo11n.pt like best5.pt:
    YOLO("yolo11n.pt").train(data=..., epochs=100, patience=25, imgsz=640, batch=16)
Epochs, patience, batch and data augmentation are set in config.py.

The best model is copied into models/ under the name given by --name.

Examples:
    python 4_train.py --name best7
    python 4_train.py --name best7 --start models/best5.pt   # start from best5 weights
    python 4_train.py --name best7 --device mps              # Apple GPU (faster)
"""
import argparse
import shutil
from pathlib import Path

from ultralytics import YOLO

import config
from evaluate import evaluate, write_data_yaml


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--name", required=True, help="name of the new model, e.g. best7")
    p.add_argument("--start", type=Path, default=config.BASE_MODEL,
                   help="starting weights (default: yolo11n.pt, as for best5)")
    p.add_argument("--dataset", type=Path, default=config.DATASET_DIR)
    p.add_argument("--epochs", type=int, default=config.EPOCHS)
    p.add_argument("--patience", type=int, default=config.PATIENCE,
                   help="stop when validation mAP has not improved for this many epochs")
    p.add_argument("--imgsz", type=int, default=config.IMGSZ)
    p.add_argument("--batch", type=int, default=config.BATCH)
    p.add_argument("--device", default=None, help="cpu (default, as for best5), mps (Mac) or 0 (NVIDIA GPU)")
    args = p.parse_args()

    for split in ("train", "valid", "test"):
        if not (args.dataset / split).is_dir():
            raise SystemExit(f"Missing folder: {args.dataset / split}  (run 3_split_dataset.py)")

    data_yaml = write_data_yaml(args.dataset)

    model = YOLO(str(args.start))
    model.train(
        data=str(data_yaml),
        epochs=args.epochs,
        patience=args.patience,
        imgsz=args.imgsz,
        batch=args.batch,
        device=args.device,
        project=str(config.RUNS_DIR),
        name=args.name,
        **config.AUGMENT,
    )

    best = Path(model.trainer.best)
    dest = config.MODELS_DIR / f"{args.name}.pt"
    shutil.copy2(best, dest)
    print(f"\nFinal model: {dest}")
    print(f"Curves and metrics: {best.parent.parent}")

    # Evaluation on the test set (images never seen during training)
    evaluate(dest, data_yaml, "test", args.imgsz, args.device)


if __name__ == "__main__":
    main()
