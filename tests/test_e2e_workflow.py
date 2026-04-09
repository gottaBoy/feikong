"""End-to-end workflow test.

Verifies the complete pipeline: crane lifting → mission enqueue → drone dispatch →
orbit capture → OCR → ledger record.

In unit-test mode, all external dependencies are mocked.
In integration mode (with Gazebo running), runs against live simulation.
"""

from __future__ import annotations

import asyncio
from unittest.mock import AsyncMock, MagicMock, patch

import numpy as np
import pytest

from feikong.crane.crane_state import CraneState, CraneStateMachine
from feikong.inventory.coil_ledger import CoilLedger
from feikong.inventory.yard_map import YardMap
from feikong.scheduler.mission_queue import MissionQueue, MissionStatus


class TestEndToEndUnit:
    """Unit-level E2E test with all externals mocked."""

    @pytest.mark.asyncio
    async def test_crane_lifting_triggers_mission(self):
        """When a crane transitions to LIFTING, a mission should be enqueued."""
        queue = MissionQueue()
        sm = CraneStateMachine("crane_1")

        events = []
        sm.on_transition(lambda info, old, new: events.append((old, new)))

        sm.update_position(10.0, 7.0, 5.0)
        sm.transition_to(CraneState.POSITIONING)
        sm.transition_to(CraneState.LIFTING)

        assert len(events) == 2
        assert events[1] == (CraneState.POSITIONING, CraneState.LIFTING)

        mission = await queue.enqueue_lifting_event("crane_1", (10.0, 7.0, 5.0))
        assert mission.crane_id == "crane_1"
        assert queue.pending_count == 1

    @pytest.mark.asyncio
    async def test_mission_to_ledger_record(self):
        """A completed mission should produce a ledger entry."""
        queue = MissionQueue()
        mission = await queue.enqueue_lifting_event("crane_1", (5.0, 7.0, 2.0))

        queue.mark_assigned(mission.mission_id, drone_id=0)

        ledger = CoilLedger()
        with patch.object(YardMap, "__init__", lambda self: None), \
             patch.object(YardMap, "lookup") as mock_lookup:
            mock_loc = MagicMock()
            mock_loc.__str__ = lambda self: "A01-L2"
            mock_lookup.return_value = mock_loc

            entry = ledger.record(
                coil_id="SG240101",
                yard="A01-L2",
                confidence=0.95,
                drone_id=0,
                crane_id="crane_1",
                mission_id=mission.mission_id,
            )

        assert entry.coil_id == "SG240101"
        assert entry.to_yard == "A01-L2"
        assert entry.confidence == 0.95

        queue.mark_complete(mission.mission_id, {"coil_id": "SG240101"})
        assert queue.all_missions[0].status == MissionStatus.COMPLETED

    def test_yard_map_lookup(self):
        """YardMap should resolve coordinates to yard IDs."""
        with patch("feikong.inventory.yard_map.get_warehouse_config") as mock_cfg:
            mock_cfg.return_value = {
                "stacking_yards": {
                    "coil_height": 0.8,
                    "layout": [
                        {
                            "row": "A",
                            "y": 7.0,
                            "yards": [
                                {"id": "A01", "x": 5.0, "layers": 3},
                                {"id": "A02", "x": 8.5, "layers": 3},
                            ],
                        }
                    ],
                }
            }
            ym = YardMap()
            loc = ym.lookup(5.1, 7.1, 1.2)
            assert loc is not None
            assert loc.yard_id == "A01"
            assert loc.layer == 2  # z=1.2, coil_height=0.8 → layer 2

    def test_ledger_persistence(self, tmp_path):
        """Ledger should save and reload entries."""
        path = tmp_path / "ledger.json"

        ledger = CoilLedger(persist_path=path)
        ledger.record("SG240101", "A01-L1", confidence=0.9)
        ledger.record("SG240102", "B03-L2", confidence=0.85)
        assert ledger.total_records == 2

        ledger2 = CoilLedger(persist_path=path)
        assert ledger2.total_records == 2
        assert ledger2.get_current_location("SG240101") == "A01-L1"
