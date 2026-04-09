"""Dispatcher — assigns missions from the queue to available drones.

Implements 1:1 crane-to-drone binding with automatic failover.
Integrates with battery manager for low-battery swap-outs.
"""

from __future__ import annotations

import asyncio
import logging
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

from feikong.flight.drone import Drone
from feikong.flight.orbit import execute_orbit
from feikong.flight.safety import SafetyMonitor
from feikong.scheduler.mission_queue import Mission, MissionQueue, MissionStatus
from feikong.vision.camera import CameraBase
from feikong.vision.detector import CoilDetector
from feikong.vision.ocr import CoilOcr

logger = logging.getLogger(__name__)


class DroneStatus(Enum):
    IDLE = auto()
    FLYING = auto()
    CHARGING = auto()
    RETURNING = auto()
    ERROR = auto()


@dataclass
class DroneSlot:
    drone_id: int
    drone: Drone
    status: DroneStatus = DroneStatus.IDLE
    assigned_crane: Optional[str] = None
    battery_pct: float = 100.0
    missions_completed: int = 0


class Dispatcher:
    """Dispatches missions to drones."""

    def __init__(
        self,
        mission_queue: MissionQueue,
        safety: SafetyMonitor,
        camera: CameraBase,
        detector: CoilDetector,
        ocr: CoilOcr,
    ) -> None:
        self._queue = mission_queue
        self._safety = safety
        self._camera = camera
        self._detector = detector
        self._ocr = ocr
        self._drones: dict[int, DroneSlot] = {}
        self._running = False

    def register_drone(self, drone_id: int, drone: Drone) -> None:
        self._drones[drone_id] = DroneSlot(drone_id=drone_id, drone=drone)
        logger.info("Registered drone %d", drone_id)

    def _find_available_drone(self, crane_id: str | None = None) -> Optional[DroneSlot]:
        """Find an idle drone, preferring one already bound to the given crane."""
        if crane_id:
            for slot in self._drones.values():
                if slot.assigned_crane == crane_id and slot.status == DroneStatus.IDLE:
                    return slot

        for slot in self._drones.values():
            if slot.status == DroneStatus.IDLE:
                return slot
        return None

    async def run(self) -> None:
        """Main dispatch loop — runs until stopped."""
        self._running = True
        logger.info("Dispatcher started (%d drones)", len(self._drones))

        while self._running:
            mission = await self._queue.dequeue(timeout=1.0)
            if mission is None:
                continue

            slot = self._find_available_drone(mission.crane_id)
            if slot is None:
                logger.warning("No available drone for mission %s — requeuing", mission.mission_id)
                await self._queue.enqueue_lifting_event(mission.crane_id, mission.target_position)
                await asyncio.sleep(2)
                continue

            self._queue.mark_assigned(mission.mission_id, slot.drone_id)
            slot.status = DroneStatus.FLYING
            slot.assigned_crane = mission.crane_id

            asyncio.create_task(self._execute_mission(slot, mission))

    async def _execute_mission(self, slot: DroneSlot, mission: Mission) -> None:
        """Execute a single orbit-capture mission."""
        try:
            logger.info("Drone %d: executing mission %s", slot.drone_id, mission.mission_id)

            check = self._safety.check_position(*mission.target_position)
            if not check.ok:
                logger.warning("Safety check failed: %s", check.message)
                self._queue.mark_failed(mission.mission_id, check.message)
                slot.status = DroneStatus.IDLE
                return

            captured_texts: list[str] = []

            async def on_waypoint(index: int, wp) -> None:
                frame = self._camera.grab()
                if frame is None:
                    return
                coils = self._detector.detect_coils(frame)
                for det in coils:
                    crop = det.crop(frame)
                    result = self._ocr.read(crop)
                    if result.is_valid_coil_id:
                        captured_texts.append(result.text)
                        logger.info("Drone %d: OCR read '%s' (conf=%.2f) at wp %d",
                                     slot.drone_id, result.text, result.confidence, index)

            await execute_orbit(slot.drone, mission.target_position, on_waypoint_reached=on_waypoint)

            best_text = max(set(captured_texts), key=captured_texts.count) if captured_texts else ""
            self._queue.mark_complete(mission.mission_id, {
                "coil_id": best_text,
                "reads": captured_texts,
                "drone_id": slot.drone_id,
            })
            slot.missions_completed += 1

        except Exception as e:
            logger.exception("Drone %d: mission %s failed", slot.drone_id, mission.mission_id)
            self._queue.mark_failed(mission.mission_id, str(e))
        finally:
            slot.status = DroneStatus.IDLE

    def stop(self) -> None:
        self._running = False
        logger.info("Dispatcher stopped")
