"""Coil ledger — records every OCR identification event.

Stores: coil_id, source yard, destination yard, timestamp, confidence, drone_id.
Provides query methods for audit trails and current inventory state.
"""

from __future__ import annotations

import json
import logging
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Optional

logger = logging.getLogger(__name__)


@dataclass
class LedgerEntry:
    coil_id: str
    from_yard: str
    to_yard: str
    timestamp: float = field(default_factory=time.time)
    confidence: float = 0.0
    drone_id: int = -1
    crane_id: str = ""
    mission_id: str = ""

    def to_dict(self) -> dict:
        return asdict(self)


class CoilLedger:
    """In-memory coil tracking ledger with optional persistence."""

    def __init__(self, persist_path: Optional[str | Path] = None) -> None:
        self._entries: list[LedgerEntry] = []
        self._current_locations: dict[str, str] = {}  # coil_id -> yard_id
        self._persist_path = Path(persist_path) if persist_path else None

        if self._persist_path and self._persist_path.exists():
            self._load()

    def record(
        self,
        coil_id: str,
        yard: str,
        confidence: float = 0.0,
        drone_id: int = -1,
        crane_id: str = "",
        mission_id: str = "",
    ) -> LedgerEntry:
        """Record a coil identification event."""
        from_yard = self._current_locations.get(coil_id, "UNKNOWN")
        entry = LedgerEntry(
            coil_id=coil_id,
            from_yard=from_yard,
            to_yard=yard,
            confidence=confidence,
            drone_id=drone_id,
            crane_id=crane_id,
            mission_id=mission_id,
        )
        self._entries.append(entry)
        self._current_locations[coil_id] = yard

        logger.info("Ledger: %s  %s -> %s  (conf=%.2f, drone=%d)",
                     coil_id, from_yard, yard, confidence, drone_id)

        if self._persist_path:
            self._save()

        return entry

    def get_history(self, coil_id: str) -> list[LedgerEntry]:
        return [e for e in self._entries if e.coil_id == coil_id]

    def get_current_location(self, coil_id: str) -> Optional[str]:
        return self._current_locations.get(coil_id)

    def get_all_entries(self) -> list[LedgerEntry]:
        return list(self._entries)

    def get_inventory(self) -> dict[str, str]:
        """Current inventory: {coil_id: yard_location}."""
        return dict(self._current_locations)

    @property
    def total_records(self) -> int:
        return len(self._entries)

    def _save(self) -> None:
        if not self._persist_path:
            return
        self._persist_path.parent.mkdir(parents=True, exist_ok=True)
        data = [e.to_dict() for e in self._entries]
        with open(self._persist_path, "w") as f:
            json.dump(data, f, indent=2)

    def _load(self) -> None:
        if not self._persist_path or not self._persist_path.exists():
            return
        with open(self._persist_path) as f:
            data = json.load(f)
        for item in data:
            entry = LedgerEntry(**item)
            self._entries.append(entry)
            self._current_locations[entry.coil_id] = entry.to_yard
        logger.info("Loaded %d ledger entries from %s", len(data), self._persist_path)
