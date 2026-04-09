"""Object tracker for maintaining crane/hook identity across frames.

Uses a simple IoU-based tracker (ByteTrack-style) for SITL simulation.
Real deployment can swap in a more sophisticated tracker.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field

import numpy as np

from feikong.vision.detector import Detection

logger = logging.getLogger(__name__)


@dataclass
class Track:
    track_id: int
    class_name: str
    bbox: tuple[int, int, int, int]
    confidence: float
    age: int = 0
    hits: int = 1
    missed: int = 0

    @property
    def center(self) -> tuple[int, int]:
        x1, y1, x2, y2 = self.bbox
        return ((x1 + x2) // 2, (y1 + y2) // 2)


def _iou(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    area_a = (ax2 - ax1) * (ay2 - ay1)
    area_b = (bx2 - bx1) * (by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


class SimpleTracker:
    """IoU-based multi-object tracker."""

    def __init__(self, iou_threshold: float = 0.3, max_missed: int = 10) -> None:
        self._iou_threshold = iou_threshold
        self._max_missed = max_missed
        self._tracks: list[Track] = []
        self._next_id = 1

    @property
    def active_tracks(self) -> list[Track]:
        return [t for t in self._tracks if t.missed <= self._max_missed]

    def update(self, detections: list[Detection]) -> list[Track]:
        """Match detections to existing tracks; create new tracks for unmatched."""
        matched_det = set()
        matched_trk = set()

        for ti, track in enumerate(self._tracks):
            best_iou = 0.0
            best_di = -1
            for di, det in enumerate(detections):
                if di in matched_det:
                    continue
                score = _iou(track.bbox, det.bbox)
                if score > best_iou:
                    best_iou = score
                    best_di = di

            if best_iou >= self._iou_threshold and best_di >= 0:
                matched_det.add(best_di)
                matched_trk.add(ti)
                det = detections[best_di]
                track.bbox = det.bbox
                track.confidence = det.confidence
                track.class_name = det.class_name
                track.hits += 1
                track.missed = 0
                track.age += 1

        for ti, track in enumerate(self._tracks):
            if ti not in matched_trk:
                track.missed += 1
                track.age += 1

        for di, det in enumerate(detections):
            if di not in matched_det:
                self._tracks.append(Track(
                    track_id=self._next_id,
                    class_name=det.class_name,
                    bbox=det.bbox,
                    confidence=det.confidence,
                ))
                self._next_id += 1

        self._tracks = [t for t in self._tracks if t.missed <= self._max_missed]
        return self.active_tracks
