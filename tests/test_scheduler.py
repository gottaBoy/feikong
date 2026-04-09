"""Tests for mission queue, dispatcher logic, and battery management."""

from __future__ import annotations

import asyncio
from unittest.mock import patch

import pytest

from feikong.scheduler.battery import BatteryManager, BatteryState
from feikong.scheduler.mission_queue import Mission, MissionQueue, MissionStatus, MissionType


class TestMissionQueue:
    @pytest.mark.asyncio
    async def test_enqueue_dequeue(self):
        q = MissionQueue()
        m = await q.enqueue_lifting_event("crane_1", (10.0, 7.0, 5.0))
        assert m.mission_type == MissionType.ORBIT_CAPTURE
        assert m.status == MissionStatus.PENDING
        assert q.pending_count == 1

        dequeued = await q.dequeue(timeout=1.0)
        assert dequeued is not None
        assert dequeued.mission_id == m.mission_id

    @pytest.mark.asyncio
    async def test_dequeue_timeout(self):
        q = MissionQueue()
        result = await q.dequeue(timeout=0.1)
        assert result is None

    @pytest.mark.asyncio
    async def test_mark_complete(self):
        q = MissionQueue()
        m = await q.enqueue_lifting_event("crane_2", (15.0, 20.0, 6.0))
        q.mark_assigned(m.mission_id, drone_id=1)
        q.mark_complete(m.mission_id, {"coil_id": "SG240101"})

        stored = q.all_missions[0]
        assert stored.status == MissionStatus.COMPLETED
        assert stored.result["coil_id"] == "SG240101"

    @pytest.mark.asyncio
    async def test_mark_failed(self):
        q = MissionQueue()
        m = await q.enqueue_lifting_event("crane_1", (5.0, 7.0, 3.0))
        q.mark_failed(m.mission_id, "safety violation")
        assert q.all_missions[0].status == MissionStatus.FAILED


class TestBatteryManager:
    @patch("feikong.scheduler.battery.get_battery_config")
    def test_register_and_drain(self, mock_cfg):
        mock_cfg.return_value = {
            "capacity_wh": 22.2,
            "flight_power_w": 45.0,
            "hover_power_w": 50.0,
            "charge_rate_w": 22.2,
        }
        bm = BatteryManager()
        bm.register_drone(0, initial_pct=100.0)

        new_pct = bm.update_flying(0, dt_seconds=60)
        assert new_pct < 100.0
        assert new_pct > 90.0  # 45W * (60/3600) / 22.2Wh * 100 ≈ 3.4%

    @patch("feikong.scheduler.battery.get_battery_config")
    def test_charge(self, mock_cfg):
        mock_cfg.return_value = {
            "capacity_wh": 22.2,
            "flight_power_w": 45.0,
            "hover_power_w": 50.0,
            "charge_rate_w": 22.2,
        }
        bm = BatteryManager()
        bm.register_drone(0, initial_pct=50.0)

        new_pct = bm.update_charging(0, dt_seconds=600)
        assert new_pct > 50.0  # should gain ~16.7%

    @patch("feikong.scheduler.battery.get_battery_config")
    def test_needs_swap(self, mock_cfg):
        mock_cfg.return_value = {
            "capacity_wh": 22.2,
            "flight_power_w": 45.0,
            "hover_power_w": 50.0,
            "charge_rate_w": 22.2,
        }
        bm = BatteryManager()
        bm.register_drone(0, initial_pct=15.0)
        assert bm.needs_swap(0)

    @patch("feikong.scheduler.battery.get_battery_config")
    def test_find_replacement(self, mock_cfg):
        mock_cfg.return_value = {
            "capacity_wh": 22.2,
            "flight_power_w": 45.0,
            "hover_power_w": 50.0,
            "charge_rate_w": 22.2,
        }
        bm = BatteryManager()
        bm.register_drone(0, initial_pct=15.0)
        bm.register_drone(1, initial_pct=95.0)

        replacement = bm.find_replacement(exclude={0})
        assert replacement == 1
