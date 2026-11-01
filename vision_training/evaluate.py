"""Evaluate one or more models on the dataset, without training.

Scores each model on a group of data/dataset (test by default) and prints, for
all robots and for each robot: precision, recall, mAP50 and mAP50-95. With
several models, a side-by-side comparison is printed at the end. Graphs
(confusion matrix, curves, example predictions) are saved in runs/<model>_<split>/.

A model must be evaluated on pictures it was NOT trained on. After running
3_split_dataset.py again, an older model may have learned from some of the new
test pictures: its score is then too optimistic.

Examples:
    python evaluate.py models/best7.pt
    python evaluate.py models/best7.pt models/best8.pt     # compare
    python evaluate.py models/best8.pt --split valid
    python evaluate.py models/best8.pt --split holdout   # data/holdout (other lighting)
"""
import argparse
from pathlib import Path

import yaml
from ultralytics import YOLO

import config


def write_data_yaml(dataset_dir: Path) -> Path:
    """data.yaml with an absolute path (a relative path would be resolved
    inside Ultralytics' "datasets" folder, not here)."""
    data = {
        "path": str(dataset_dir.resolve()),
        "train": "train",
        "val": "valid",
        "test": "test",
        "holdout": str(config.HOLDOUT_DIR.resolve()),
        "nc": len(config.CLASSES),
        "names": config.CLASSES,
    }
    path = dataset_dir / "data.yaml"
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def evaluate(model_path: Path, data_yaml: Path, split: str = "test", imgsz: int = config.IMGSZ, device=None):
    """Score a model on one group and print the per-robot summary. Returns
    {"all" or robot name: (precision, recall, mAP50, mAP50-95)}."""
    model_path = Path(model_path)
    metrics = YOLO(str(model_path)).val(data=str(data_yaml), split=split, imgsz=imgsz, device=device,
                                        project=str(config.RUNS_DIR), name=f"{model_path.stem}_{split}",
                                        exist_ok=True)
    box = metrics.box
    scores = {"all": (box.mp, box.mr, box.map50, box.map)}
    # class_result only knows the classes present in this group
    present = set(int(c) for c in box.ap_class_index)
    for i, name in enumerate(config.CLASSES):
        if i in present:
            scores[name] = tuple(box.class_result(list(box.ap_class_index).index(i)))

    print(f"\n{model_path.name} on '{split}':")
    print(f"  {'Robot':8s} {'Precision':>9s} {'Recall':>7s} {'mAP50':>7s} {'mAP50-95':>9s}")
    for name, (p, r, m50, m) in scores.items():
        print(f"  {name:8s} {p:9.1%} {r:7.1%} {m50:7.1%} {m:9.1%}")
    print(f"  Graphs: {Path(metrics.save_dir)}")
    return scores


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("models", type=Path, nargs="+", help="model file(s), e.g. models/best7.pt")
    p.add_argument("--dataset", type=Path, default=config.DATASET_DIR)
    p.add_argument("--split", default="test", choices=["test", "valid", "train", "holdout"])
    p.add_argument("--imgsz", type=int, default=config.IMGSZ)
    p.add_argument("--device", default=None, help="cpu (default), mps (Mac) or 0 (NVIDIA GPU)")
    args = p.parse_args()

    split_dir = config.HOLDOUT_DIR if args.split == "holdout" else args.dataset / args.split
    if not split_dir.is_dir():
        raise SystemExit(f"Missing folder: {split_dir}  (run 3_split_dataset.py)")
    for m in args.models:
        if not m.is_file():
            raise SystemExit(f"Model not found: {m}")

    data_yaml = write_data_yaml(args.dataset)
    results = {m.name: evaluate(m, data_yaml, args.split, args.imgsz, args.device) for m in args.models}

    if len(results) > 1:
        print(f"\nComparison on '{args.split}' (mAP50 / recall):")
        print(f"  {'Robot':8s}" + "".join(f" {name:>18s}" for name in results))
        for robot in ["all"] + config.CLASSES:
            row = ""
            for scores in results.values():
                cell = f"{scores[robot][2]:.1%} / {scores[robot][1]:.1%}" if robot in scores else "-"
                row += f" {cell:>18s}"
            print(f"  {robot:8s}{row}")


if __name__ == "__main__":
    main()
