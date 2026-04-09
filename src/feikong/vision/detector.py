"""YOLOv8-based steel coil detector.

Detects steel coils, hooks, and crane trolleys in camera frames.
Returns bounding boxes with class labels and confidence scores.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

logger = logging.getLogger(__name__)

CLASS_NAMES = {0: "steel_coil", 1: "hook", 2: "trolley"}
DEFAULT_MODEL = Path(__file__).resolve().parent.parent.parent.parent / "data" / "yolo" / "best.pt"


@dataclass
class Detection:
    class_id: int
    class_name: str
    confidence: float
    bbox: tuple[int, int, int, int]  # x1, y1, x2, y2

    @property
    def center(self) -> tuple[int, int]:
        x1, y1, x2, y2 = self.bbox
        return ((x1 + x2) // 2, (y1 + y2) // 2)

    @property
    def area(self) -> int:
        x1, y1, x2, y2 = self.bbox
        return (x2 - x1) * (y2 - y1)

    def crop(self, image: np.ndarray) -> np.ndarray:
        x1, y1, x2, y2 = self.bbox
        return image[y1:y2, x1:x2]


class CoilDetector:
    """Wraps YOLOv8 for detecting steel coils in frames."""

    def __init__(self, model_path: Optional[str | Path] = None, confidence: float = 0.5) -> None:
        self._model_path = Path(model_path) if model_path else DEFAULT_MODEL
        self._confidence = confidence
        self._model = None

    def load(self) -> None:
        from ultralytics import YOLO
        if self._model_path.exists():
            self._model = YOLO(str(self._model_path))
            logger.info("Loaded YOLO model from %s", self._model_path)
        else:
            self._model = YOLO("yolov8n.pt")
            logger.warning("Model %s not found, using pretrained yolov8n (will need fine-tuning)", self._model_path)

    def detect(self, frame: np.ndarray) -> list[Detection]:
        if self._model is None:
            self.load()

        results = self._model(frame, conf=self._confidence, verbose=False)
        detections: list[Detection] = []

        for r in results:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                cls_name = CLASS_NAMES.get(cls_id, f"class_{cls_id}")
                detections.append(Detection(
                    class_id=cls_id,
                    class_name=cls_name,
                    confidence=conf,
                    bbox=(x1, y1, x2, y2),
                ))

        return detections

    def detect_coils(self, frame: np.ndarray) -> list[Detection]:
        """Convenience: only return steel_coil detections."""
        return [d for d in self.detect(frame) if d.class_name == "steel_coil"]
