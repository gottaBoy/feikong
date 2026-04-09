"""Battery management and drone rotation strategy (3 flying + 3 charging).

Simulates battery drain during flight and charge while docked.
Triggers automatic drone swap when battery drops below threshold.
"""

from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass
from typing import Optional

from feikong.config import get_battery_config

logger = logging.getLogger(__name__)


@dataclass
class BatteryState:
    drone_id: int
    percent: float = 100.0
    is_charging: bool = False
    last_update: float = 0.0

    @property
    def is_flight_ready(self) -> bool:
        return self.percent >= 80.0 and not self.is_charging


class BatteryManager:
    """Simulates and manages battery levels for a fleet of drones."""

    def __init__(self) -> None:
        cfg = get_battery_config()
        self._capacity_wh = cfg.get("capacity_wh", 22.2)
        self._flight_power = cfg.get("flight_power_w", 45.0)
        self._hover_power = cfg.get("hover_power_w", 50.0)
        self._charge_rate = cfg.get("charge_rate_w", 22.2)
        self._low_threshold = 20.0
        self._batteries: dict[int, BatteryState] = {}

    def register_drone(self, drone_id: int, initial_pct: float = 100.0) -> None:
        self._batteries[drone_id] = BatteryState(
            drone_id=drone_id, percent=initial_pct, last_update=time.time()
        )

    def get_state(self, drone_id: int) -> Optional[BatteryState]:
        return self._batteries.get(drone_id)

    def update_flying(self, drone_id: int, dt_seconds: float) -> float:
        """Simulate battery drain for dt_seconds of flight. Returns new percent."""
        batt = self._batteries.get(drone_id)
        if not batt:
            return 0.0
        energy_used = self._flight_power * (dt_seconds / 3600)
        pct_used = (energy_used / self._capacity_wh) * 100
        batt.percent = max(0.0, batt.percent - pct_used)
        batt.last_update = time.time()
        return batt.percent

    def update_charging(self, drone_id: int, dt_seconds: float) -> float:
        """Simulate battery charge for dt_seconds. Returns new percent."""
        batt = self._batteries.get(drone_id)
        if not batt:
            return 0.0
        energy_added = self._charge_rate * (dt_seconds / 3600)
        pct_added = (energy_added / self._capacity_wh) * 100
        batt.percent = min(100.0, batt.percent + pct_added)
        batt.is_charging = True
        batt.last_update = time.time()
        return batt.percent

    def start_charging(self, drone_id: int) -> None:
        batt = self._batteries.get(drone_id)
        if batt:
            batt.is_charging = True

    def stop_charging(self, drone_id: int) -> None:
        batt = self._batteries.get(drone_id)
        if batt:
            batt.is_charging = False

    def needs_swap(self, drone_id: int) -> bool:
        batt = self._batteries.get(drone_id)
        return batt is not None and batt.percent <= self._low_threshold

    def find_replacement(self, exclude: set[int] | None = None) -> Optional[int]:
        """Find a fully charged drone not currently in the excluded set."""
        exclude = exclude or set()
        candidates = [
            b for b in self._batteries.values()
            if b.drone_id not in exclude and b.is_flight_ready
        ]
        if not candidates:
            return None
        return max(candidates, key=lambda b: b.percent).drone_id

    async def run_simulation_loop(self, interval: float = 1.0) -> None:
        """Continuously update battery levels for all drones."""
        while True:
            now = time.time()
            for batt in self._batteries.values():
                dt = now - batt.last_update if batt.last_update else interval
                if batt.is_charging:
                    self.update_charging(batt.drone_id, dt)
                batt.last_update = now
            await asyncio.sleep(interval)
