"""Crane state machine.

States: IDLE -> POSITIONING -> LIFTING -> MOVING -> LOWERING -> IDLE

Transitions are triggered by PLC signals (simulation: ROS topics, real: Modbus).
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Callable, Optional

logger = logging.getLogger(__name__)


class CraneState(Enum):
    IDLE = auto()
    POSITIONING = auto()
    LIFTING = auto()
    MOVING = auto()
    LOWERING = auto()


VALID_TRANSITIONS: dict[CraneState, set[CraneState]] = {
    CraneState.IDLE: {CraneState.POSITIONING},
    CraneState.POSITIONING: {CraneState.LIFTING, CraneState.IDLE},
    CraneState.LIFTING: {CraneState.MOVING},
    CraneState.MOVING: {CraneState.LOWERING},
    CraneState.LOWERING: {CraneState.IDLE},
}


@dataclass
class CraneInfo:
    crane_id: str
    state: CraneState = CraneState.IDLE
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)  # bridge_x, trolley_y, hoist_z
    hook_altitude: float = 10.0
    coil_attached: bool = False
    last_transition: float = field(default_factory=time.time)


class CraneStateMachine:
    """Manages state transitions for one crane."""

    def __init__(self, crane_id: str) -> None:
        self.info = CraneInfo(crane_id=crane_id)
        self._listeners: list[Callable[[CraneInfo, CraneState, CraneState], None]] = []

    @property
    def state(self) -> CraneState:
        return self.info.state

    @property
    def crane_id(self) -> str:
        return self.info.crane_id

    def on_transition(self, callback: Callable[[CraneInfo, CraneState, CraneState], None]) -> None:
        """Register a callback for state transitions.

        callback(crane_info, old_state, new_state)
        """
        self._listeners.append(callback)

    def transition_to(self, new_state: CraneState) -> bool:
        old = self.info.state
        if new_state not in VALID_TRANSITIONS.get(old, set()):
            logger.warning("Crane %s: invalid transition %s -> %s", self.crane_id, old.name, new_state.name)
            return False

        logger.info("Crane %s: %s -> %s", self.crane_id, old.name, new_state.name)
        self.info.state = new_state
        self.info.last_transition = time.time()

        for cb in self._listeners:
            try:
                cb(self.info, old, new_state)
            except Exception:
                logger.exception("Crane %s: listener error", self.crane_id)

        return True

    def update_position(self, x: float, y: float, z: float) -> None:
        self.info.position = (x, y, z)

    def set_coil_attached(self, attached: bool) -> None:
        self.info.coil_attached = attached
        logger.info("Crane %s: coil %s", self.crane_id, "attached" if attached else "released")
