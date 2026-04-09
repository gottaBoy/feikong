"""Yard map — translates Gazebo world coordinates to yard/layer identifiers.

Example: (5.0, 7.0, 1.2) -> "A01-L2"  (Row A, yard 01, layer 2)
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Optional

from feikong.config import get_warehouse_config

logger = logging.getLogger(__name__)


@dataclass
class YardLocation:
    yard_id: str     # e.g. "A01"
    layer: int       # 1-based (bottom=1)
    row: str         # e.g. "A"
    position: tuple[float, float]  # (x, y) center

    @property
    def full_id(self) -> str:
        return f"{self.yard_id}-L{self.layer}"

    def __str__(self) -> str:
        return self.full_id


class YardMap:
    """Maps 3D coordinates to logical yard locations."""

    def __init__(self) -> None:
        cfg = get_warehouse_config()
        self._yards: list[dict] = []
        self._coil_height = cfg["stacking_yards"]["coil_height"]

        for row_cfg in cfg["stacking_yards"]["layout"]:
            row_name = row_cfg["row"]
            y = row_cfg["y"]
            for yard in row_cfg["yards"]:
                self._yards.append({
                    "id": yard["id"],
                    "row": row_name,
                    "x": yard["x"],
                    "y": y,
                    "layers": yard["layers"],
                })

    def lookup(self, x: float, y: float, z: float, tolerance: float = 2.0) -> Optional[YardLocation]:
        """Find the yard closest to (x, y) within tolerance, and compute layer from z."""
        best = None
        best_dist = tolerance

        for yard in self._yards:
            dx = x - yard["x"]
            dy = y - yard["y"]
            dist = (dx**2 + dy**2) ** 0.5
            if dist < best_dist:
                best_dist = dist
                best = yard

        if best is None:
            return None

        layer = int(z / self._coil_height) + 1
        return YardLocation(
            yard_id=best["id"],
            layer=layer,
            row=best["row"],
            position=(best["x"], best["y"]),
        )

    def get_all_yards(self) -> list[dict]:
        return list(self._yards)

    def get_yard_center(self, yard_id: str) -> Optional[tuple[float, float]]:
        for y in self._yards:
            if y["id"] == yard_id:
                return (y["x"], y["y"])
        return None
