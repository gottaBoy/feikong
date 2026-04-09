"""MAVSDK backend — PX4-native, ArduPilot partially supported.

This is a placeholder.  Install `pip install mavsdk` and flesh out
the methods when switching to a PX4-based flight controller.
"""

from __future__ import annotations

import asyncio
import logging

logger = logging.getLogger(__name__)


class MavsdkBackend:
    """DroneBackend implementation using MAVSDK-Python (PX4-first)."""

    def __init__(self, grpc_port: int = 50051) -> None:
        self._grpc_port = grpc_port
        self._system = None

    def _ensure_system(self):
        if self._system is None:
            try:
                from mavsdk import System
            except ImportError:
                raise ImportError(
                    "mavsdk is not installed. "
                    "Run: pip install mavsdk   (only needed for PX4 backend)"
                )
            self._system = System(port=self._grpc_port)
        return self._system

    async def connect(self, address: str) -> None:
        system = self._ensure_system()
        logger.info("mavsdk: connecting to %s (gRPC port %d)", address, self._grpc_port)
        await system.connect(system_address=address)
        async for state in system.core.connection_state():
            if state.is_connected:
                logger.info("mavsdk: connected")
                break

    async def wait_until_ready(self, timeout: float) -> None:
        system = self._ensure_system()
        logger.info("mavsdk: waiting for vehicle ready (%.0fs)...", timeout)
        deadline = asyncio.get_event_loop().time() + timeout
        async for health in system.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                logger.info("mavsdk: vehicle ready")
                return
            if asyncio.get_event_loop().time() > deadline:
                break
            await asyncio.sleep(1)
        logger.warning("mavsdk: ready timeout")

    async def set_guided_mode(self) -> None:
        # PX4 uses offboard mode; for ArduPilot this is a no-op via MAVSDK
        logger.info("mavsdk: set_guided_mode (no-op for PX4, use offboard)")

    async def arm(self) -> None:
        await self._ensure_system().action.arm()
        logger.info("mavsdk: armed")

    async def takeoff(self, altitude: float) -> None:
        system = self._ensure_system()
        await system.action.set_takeoff_altitude(altitude)
        await system.action.takeoff()
        logger.info("mavsdk: takeoff to %.1f m", altitude)
        await asyncio.sleep(max(5, altitude * 2))

    async def goto_ned(self, north: float, east: float, down: float, yaw_deg: float) -> None:
        from mavsdk.offboard import PositionNedYaw, OffboardError
        system = self._ensure_system()
        pos = PositionNedYaw(north, east, down, yaw_deg)
        await system.offboard.set_position_ned(pos)
        try:
            await system.offboard.start()
        except OffboardError:
            pass
        await system.offboard.set_position_ned(pos)

    async def land(self) -> None:
        system = self._ensure_system()
        try:
            await system.offboard.stop()
        except Exception:
            pass
        await system.action.land()
        logger.info("mavsdk: landing")

    async def return_home(self) -> None:
        await self._ensure_system().action.return_to_launch()
        logger.info("mavsdk: RTL")

    async def get_position_ned(self) -> tuple[float, float, float] | None:
        system = self._ensure_system()
        async for pos in system.telemetry.position_velocity_ned():
            return (pos.position.north_m, pos.position.east_m, pos.position.down_m)
        return None

    async def get_battery_percent(self) -> float:
        async for batt in self._ensure_system().telemetry.battery():
            return batt.remaining_percent * 100
        return 0.0

    async def disconnect(self) -> None:
        logger.info("mavsdk: disconnected")
