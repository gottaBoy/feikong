#!/usr/bin/env python3
"""OCR benchmark — test coil number recognition accuracy at various distances/angles.

Captures (or loads) images from different viewpoints and measures:
  - OCR accuracy (exact match rate)
  - Character-level accuracy
  - Average confidence
  - Processing latency

Usage:
  # From simulation (requires running Gazebo + drone):
  python scripts/benchmark_ocr.py --mode sim --topic /drone/camera/image_raw

  # From saved test images:
  python scripts/benchmark_ocr.py --mode offline --data-dir data/ocr_samples
"""

from __future__ import annotations

import argparse
import glob
import json
import logging
import os
import time
from pathlib import Path

import cv2
import numpy as np

logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _char_accuracy(predicted: str, ground_truth: str) -> float:
    if not ground_truth:
        return 0.0
    matches = sum(1 for a, b in zip(predicted, ground_truth) if a == b)
    return matches / len(ground_truth)


def run_offline_benchmark(data_dir: Path, output_path: Path) -> dict:
    """Run OCR on saved test images with known ground-truth coil IDs."""
    from feikong.vision.detector import CoilDetector
    from feikong.vision.ocr import CoilOcr

    detector = CoilDetector()
    detector.load()
    ocr = CoilOcr()
    ocr.load()

    results = {
        "total": 0,
        "exact_match": 0,
        "char_accuracy_sum": 0.0,
        "confidence_sum": 0.0,
        "latency_sum": 0.0,
        "details": [],
    }

    for subdir in sorted(data_dir.iterdir()):
        if not subdir.is_dir():
            continue
        condition = subdir.name  # e.g. "distance_2m", "angle_45deg"

        for img_path in sorted(glob.glob(str(subdir / "*.png")) + glob.glob(str(subdir / "*.jpg"))):
            filename = os.path.basename(img_path)
            # Ground truth from filename: e.g. "SG240101_d2m_a0.png"
            gt_id = filename.split("_")[0] if "_" in filename else filename.rsplit(".", 1)[0]

            img = cv2.imread(img_path)
            if img is None:
                continue

            t0 = time.time()
            coils = detector.detect_coils(img)
            if coils:
                crop = coils[0].crop(img)
                ocr_result = ocr.read(crop)
            else:
                # Try OCR on full image
                ocr_result = ocr.read(img)
            latency = time.time() - t0

            predicted = ocr_result.text
            exact = predicted == gt_id
            char_acc = _char_accuracy(predicted, gt_id)

            results["total"] += 1
            results["exact_match"] += int(exact)
            results["char_accuracy_sum"] += char_acc
            results["confidence_sum"] += ocr_result.confidence
            results["latency_sum"] += latency

            results["details"].append({
                "file": str(img_path),
                "condition": condition,
                "ground_truth": gt_id,
                "predicted": predicted,
                "exact_match": exact,
                "char_accuracy": round(char_acc, 3),
                "confidence": round(ocr_result.confidence, 3),
                "latency_ms": round(latency * 1000, 1),
            })

    n = max(results["total"], 1)
    summary = {
        "total_images": results["total"],
        "exact_match_rate": round(results["exact_match"] / n, 3),
        "avg_char_accuracy": round(results["char_accuracy_sum"] / n, 3),
        "avg_confidence": round(results["confidence_sum"] / n, 3),
        "avg_latency_ms": round(results["latency_sum"] / n * 1000, 1),
        "details": results["details"],
    }

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w") as f:
        json.dump(summary, f, indent=2)

    logger.info("=== OCR Benchmark Results ===")
    logger.info("Total images:       %d", summary["total_images"])
    logger.info("Exact match rate:   %.1f%%", summary["exact_match_rate"] * 100)
    logger.info("Avg char accuracy:  %.1f%%", summary["avg_char_accuracy"] * 100)
    logger.info("Avg confidence:     %.3f", summary["avg_confidence"])
    logger.info("Avg latency:        %.1f ms", summary["avg_latency_ms"])
    logger.info("Results saved to:   %s", output_path)

    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="OCR Benchmark for steel coil numbers")
    parser.add_argument("--mode", choices=["offline", "sim"], default="offline")
    parser.add_argument("--data-dir", type=Path, default=PROJECT_ROOT / "data" / "ocr_samples")
    parser.add_argument("--output", type=Path, default=PROJECT_ROOT / "data" / "ocr_benchmark_results.json")
    args = parser.parse_args()

    if args.mode == "offline":
        run_offline_benchmark(args.data_dir, args.output)
    else:
        logger.info("Simulation mode: requires running Gazebo environment")
        logger.info("Use run_single_test.sh to capture images first, then run in offline mode")


if __name__ == "__main__":
    main()
