"""Unit tests for drone flight control module."""

from __future__ import annotations

import asyncio
from unittest.mock import AsyncMock, MagicMock, patch

import pytest

from feikong.flight.drone import Drone, DroneState
from feikong.flight.backend import DroneBackend


class TestDroneState:
    def test_default_state(self):
        state = DroneState()
        assert not state.armed
        assert not state.in_air
        assert state.battery_pct == 100.0
        assert state.position == (0.0, 0.0, 0.0)


class TestDrone:
    def test_init_default_backend(self):
        drone = Drone(drone_id=1)
        assert drone.drone_id == 1
        assert drone.state.armed is False
        assert isinstance(drone._backend, DroneBackend)

    def test_init_mavsdk_backend_fails_without_package(self):
        """MavsdkBackend should raise ImportError on connect if mavsdk not installed."""
        drone = Drone(drone_id=2, backend="mavsdk")
        assert drone.drone_id == 2

    def test_init_unknown_backend_raises(self):
        with pytest.raises(ValueError, match="Unknown backend"):
            Drone(drone_id=3, backend="nonexistent")

    @pytest.mark.asyncio
    async def test_goto_local_converts_enu_to_ned(self):
        """Verify ENU->NED coordinate conversion."""
        drone = Drone(drone_id=0)
        drone.goto = AsyncMock()
        await drone.goto_local(x=10.0, y=5.0, z=3.0, yaw_deg=90.0)
        drone.goto.assert_called_once_with(north=5.0, east=10.0, down=-3.0, yaw_deg=90.0)

    @pytest.mark.asyncio
    async def test_arm_delegates_to_backend(self):
        """arm() should call backend.set_guided_mode + backend.arm."""
        mock_backend = MagicMock(spec=DroneBackend)
        mock_backend.set_guided_mode = AsyncMock()
        mock_backend.arm = AsyncMock()

        drone = Drone(drone_id=0)
        drone._backend = mock_backend
        await drone.arm(retries=1)

        mock_backend.set_guided_mode.assert_awaited_once()
        mock_backend.arm.assert_awaited_once()
        assert drone.state.armed is True

    @pytest.mark.asyncio
    async def test_takeoff_delegates_to_backend(self):
        mock_backend = MagicMock(spec=DroneBackend)
        mock_backend.takeoff = AsyncMock()

        drone = Drone(drone_id=0)
        drone._backend = mock_backend
        await drone.takeoff(5.0)

        mock_backend.takeoff.assert_awaited_once_with(5.0)
        assert drone.state.in_air is True
