"""Safety rules for drone flight within the warehouse.

Enforces geofencing, crane avoidance, altitude limits, and wire exclusion zones.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from enum import Enum, auto

from feikong.config import get_safety_config, get_warehouse_config

logger = logging.getLogger(__name__)


class SafetyViolation(Enum):
    NONE = auto()
    GEOFENCE = auto()
    ALTITUDE_HIGH = auto()
    ALTITUDE_LOW = auto()
    CRANE_TOO_CLOSE = auto()
    WIRE_TOO_CLOSE = auto()


@dataclass
class SafetyCheck:
    ok: bool
    violation: SafetyViolation = SafetyViolation.NONE
    message: str = ""
    distance: float = float("inf")


class SafetyMonitor:
    """Evaluates whether a proposed drone position is safe."""

    def __init__(self) -> None:
        self._safety_cfg = get_safety_config()
        self._wh_cfg = get_warehouse_config()["warehouse"]
        self._crane_positions: dict[str, tuple[float, float, float]] = {}
        self._crane_moving: dict[str, bool] = {}

    @property
    def max_altitude(self) -> float:
        return self._safety_cfg.get("max_altitude", 9.0)

    @property
    def min_altitude(self) -> float:
        return self._safety_cfg.get("min_altitude", 1.5) if "min_altitude" not in self._safety_cfg else self._safety_cfg["min_altitude"]

    @property
    def min_crane_distance(self) -> float:
        return self._safety_cfg.get("min_crane_distance", 5.0)

    @property
    def min_wire_distance(self) -> float:
        return self._safety_cfg.get("min_wire_distance", 2.0)

    @property
    def geofence_margin(self) -> float:
        return self._safety_cfg.get("geofence_margin", 1.0)

    def update_crane_state(self, crane_id: str, position: tuple[float, float, float], moving: bool) -> None:
        self._crane_positions[crane_id] = position
        self._crane_moving[crane_id] = moving

    def check_position(self, x: float, y: float, z: float) -> SafetyCheck:
        """Check if a drone position (ENU / Gazebo frame) is safe.

        Warehouse is centered at (25, 15) in world, size 50x30.
        Drone must stay within walls minus margin, below max alt, above min alt,
        and far enough from cranes and wires.
        """
        wh_l = self._wh_cfg["length"]
        wh_w = self._wh_cfg["width"]
        margin = self.geofence_margin

        if x < margin or x > wh_l - margin or y < margin or y > wh_w - margin:
            return SafetyCheck(ok=False, violation=SafetyViolation.GEOFENCE,
                               message=f"Position ({x:.1f},{y:.1f}) outside geofence")

        if z > self.max_altitude:
            return SafetyCheck(ok=False, violation=SafetyViolation.ALTITUDE_HIGH,
                               message=f"Altitude {z:.1f} exceeds max {self.max_altitude}")

        if z < self.min_altitude:
            return SafetyCheck(ok=False, violation=SafetyViolation.ALTITUDE_LOW,
                               message=f"Altitude {z:.1f} below min {self.min_altitude}")

        for cid, cpos in self._crane_positions.items():
            is_moving = self._crane_moving.get(cid, False)
            min_dist = self.min_crane_distance if is_moving else self.min_wire_distance
            dx = x - cpos[0]
            dy = y - cpos[1]
            dist_horiz = math.sqrt(dx**2 + dy**2)
            if dist_horiz < min_dist:
                vtype = SafetyViolation.CRANE_TOO_CLOSE if is_moving else SafetyViolation.WIRE_TOO_CLOSE
                return SafetyCheck(ok=False, violation=vtype, distance=dist_horiz,
                                   message=f"Too close to crane {cid}: {dist_horiz:.1f} m (min {min_dist})")

        return SafetyCheck(ok=True)

    def check_low_battery(self, battery_pct: float) -> bool:
        threshold = self._safety_cfg.get("low_battery_threshold", 20)
        return battery_pct <= threshold

    def check_critical_battery(self, battery_pct: float) -> bool:
        threshold = self._safety_cfg.get("critical_battery_threshold", 10)
        return battery_pct <= threshold
