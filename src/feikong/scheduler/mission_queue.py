"""Mission queue — converts crane lifting events into drone capture missions.

Listens for LIFTING state from crane monitors and enqueues orbit-capture missions.
"""

from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional

logger = logging.getLogger(__name__)


class MissionType(Enum):
    ORBIT_CAPTURE = auto()
    PERIODIC_SCAN = auto()
    RETURN_TO_BASE = auto()


class MissionStatus(Enum):
    PENDING = auto()
    ASSIGNED = auto()
    IN_PROGRESS = auto()
    COMPLETED = auto()
    FAILED = auto()


@dataclass
class Mission:
    mission_id: str
    mission_type: MissionType
    crane_id: str
    target_position: tuple[float, float, float]  # ENU
    status: MissionStatus = MissionStatus.PENDING
    assigned_drone: Optional[int] = None
    created_at: float = field(default_factory=time.time)
    completed_at: Optional[float] = None
    result: Optional[dict] = None


class MissionQueue:
    """Thread-safe async mission queue."""

    def __init__(self, max_size: int = 100) -> None:
        self._queue: asyncio.Queue[Mission] = asyncio.Queue(maxsize=max_size)
        self._all_missions: dict[str, Mission] = {}
        self._mission_counter = 0

    def _next_id(self) -> str:
        self._mission_counter += 1
        return f"M{self._mission_counter:04d}"

    async def enqueue_lifting_event(
        self, crane_id: str, coil_position: tuple[float, float, float]
    ) -> Mission:
        """Called when a crane starts lifting — creates an ORBIT_CAPTURE mission."""
        mission = Mission(
            mission_id=self._next_id(),
            mission_type=MissionType.ORBIT_CAPTURE,
            crane_id=crane_id,
            target_position=coil_position,
        )
        self._all_missions[mission.mission_id] = mission
        await self._queue.put(mission)
        logger.info("Enqueued %s for crane %s at (%.1f,%.1f,%.1f)",
                     mission.mission_id, crane_id, *coil_position)
        return mission

    async def dequeue(self, timeout: float = 1.0) -> Optional[Mission]:
        try:
            return await asyncio.wait_for(self._queue.get(), timeout=timeout)
        except asyncio.TimeoutError:
            return None

    def mark_assigned(self, mission_id: str, drone_id: int) -> None:
        m = self._all_missions.get(mission_id)
        if m:
            m.status = MissionStatus.ASSIGNED
            m.assigned_drone = drone_id

    def mark_complete(self, mission_id: str, result: dict | None = None) -> None:
        m = self._all_missions.get(mission_id)
        if m:
            m.status = MissionStatus.COMPLETED
            m.completed_at = time.time()
            m.result = result
            logger.info("Mission %s completed (drone %d)", mission_id, m.assigned_drone or -1)

    def mark_failed(self, mission_id: str, reason: str = "") -> None:
        m = self._all_missions.get(mission_id)
        if m:
            m.status = MissionStatus.FAILED
            m.completed_at = time.time()
            m.result = {"error": reason}
            logger.warning("Mission %s failed: %s", mission_id, reason)

    @property
    def pending_count(self) -> int:
        return self._queue.qsize()

    @property
    def all_missions(self) -> list[Mission]:
        return list(self._all_missions.values())
