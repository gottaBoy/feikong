#!/usr/bin/env python3
"""Train YOLOv8 model on steel coil detection dataset.

Usage:
  python data/yolo/train.py [--epochs 100] [--imgsz 640] [--batch 16]

Expects dataset in data/yolo/dataset/ with YOLO format:
  dataset/
    images/
      train/  val/
    labels/
      train/  val/
"""

from __future__ import annotations

import argparse
from pathlib import Path

DATASET_DIR = Path(__file__).resolve().parent / "dataset"
DATA_YAML = DATASET_DIR / "data.yaml"


def create_data_yaml() -> None:
    """Generate data.yaml for YOLO training if it doesn't exist."""
    if DATA_YAML.exists():
        return

    content = f"""
path: {DATASET_DIR}
train: images/train
val: images/val

names:
  0: steel_coil
  1: hook
  2: trolley

nc: 3
"""
    DATA_YAML.parent.mkdir(parents=True, exist_ok=True)
    DATA_YAML.write_text(content.strip())
    print(f"Created {DATA_YAML}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train YOLOv8 on steel coil dataset")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--model", type=str, default="yolov8n.pt", help="Base model")
    args = parser.parse_args()

    create_data_yaml()

    from ultralytics import YOLO

    model = YOLO(args.model)
    results = model.train(
        data=str(DATA_YAML),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        project=str(DATASET_DIR.parent / "runs"),
        name="coil_detect",
        exist_ok=True,
    )
    print(f"Training complete. Best model: {results.save_dir / 'weights' / 'best.pt'}")

    best_pt = results.save_dir / "weights" / "best.pt"
    target = DATASET_DIR.parent / "best.pt"
    if best_pt.exists():
        import shutil
        shutil.copy2(best_pt, target)
        print(f"Copied best.pt to {target}")


if __name__ == "__main__":
    main()
