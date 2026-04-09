"""Drone facade — high-level async API with pluggable backend.

Usage:
    # ArduPilot (default)
    drone = Drone(drone_id=0)
    await drone.connect("tcp:127.0.0.1:5760")

    # PX4 via MAVSDK
    drone = Drone(drone_id=0, backend="mavsdk")
    await drone.connect("udp://:14540")
"""

from __future__ import annotations

import asyncio
import logging
from dataclasses import dataclass
from typing import Literal, Optional

from feikong.flight.backend import DroneBackend

logger = logging.getLogger(__name__)


@dataclass
class DroneState:
    armed: bool = False
    in_air: bool = False
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_pct: float = 100.0
    gps_fix: bool = False


def _create_backend(name: str, **kwargs) -> DroneBackend:
    if name == "pymavlink":
        from feikong.flight.backend_pymavlink import PymavlinkBackend
        return PymavlinkBackend()
    elif name == "mavsdk":
        from feikong.flight.backend_mavsdk import MavsdkBackend
        return MavsdkBackend(**kwargs)
    else:
        raise ValueError(f"Unknown backend: {name!r}  (choose 'pymavlink' or 'mavsdk')")


class Drone:
    """Async controller for a single drone.

    The public API is backend-agnostic.  Pass ``backend="pymavlink"``
    (default, ArduPilot-native) or ``backend="mavsdk"`` (PX4-native).
    """

    def __init__(
        self,
        drone_id: int,
        backend: Literal["pymavlink", "mavsdk"] = "pymavlink",
        **backend_kwargs,
    ) -> None:
        self.drone_id = drone_id
        self._backend: DroneBackend = _create_backend(backend, **backend_kwargs)
        self.state = DroneState()

    # ── connection ───────────────────────────────────────────────

    async def connect(self, address: str = "tcp:127.0.0.1:5760") -> None:
        logger.info("Drone %d: connecting to %s", self.drone_id, address)
        await self._backend.connect(address)
        logger.info("Drone %d: connected", self.drone_id)

    async def wait_until_ready(self, timeout: float = 30.0) -> None:
        logger.info("Drone %d: waiting for ready (%.0fs)...", self.drone_id, timeout)
        await self._backend.wait_until_ready(timeout)

    # ── flight commands ──────────────────────────────────────────

    async def arm(self, retries: int = 5, interval: float = 3.0) -> None:
        await self._backend.set_guided_mode()
        for attempt in range(1, retries + 1):
            try:
                logger.info("Drone %d: arming (attempt %d/%d)", self.drone_id, attempt, retries)
                await self._backend.arm()
                self.state.armed = True
                logger.info("Drone %d: armed!", self.drone_id)
                return
            except Exception as e:
                logger.warning("Drone %d: arm failed: %s", self.drone_id, e)
                if attempt == retries:
                    raise
                await asyncio.sleep(interval)

    async def takeoff(self, altitude: float = 3.0) -> None:
        logger.info("Drone %d: takeoff to %.1f m", self.drone_id, altitude)
        await self._backend.takeoff(altitude)
        self.state.in_air = True

    async def goto(self, north: float, east: float, down: float, yaw_deg: float = 0.0) -> None:
        """Fly to a local NED position and wait until reached."""
        logger.info("Drone %d: goto NED(%.1f, %.1f, %.1f) yaw=%.0f",
                     self.drone_id, north, east, down, yaw_deg)
        await self._backend.goto_ned(north, east, down, yaw_deg)
        await self._wait_until_reached(north, east, down, yaw_deg=yaw_deg)

    async def goto_local(self, x: float, y: float, z: float, yaw_deg: float = 0.0) -> None:
        """Fly to local ENU coordinates (Gazebo frame). Converts ENU → NED."""
        await self.goto(north=y, east=x, down=-z, yaw_deg=yaw_deg)

    async def land(self) -> None:
        logger.info("Drone %d: landing", self.drone_id)
        await self._backend.land()
        self.state.in_air = False
        await asyncio.sleep(8)

    async def return_home(self) -> None:
        logger.info("Drone %d: return to launch", self.drone_id)
        await self._backend.return_home()

    # ── telemetry ────────────────────────────────────────────────

    async def get_battery_percent(self) -> float:
        pct = await self._backend.get_battery_percent()
        self.state.battery_pct = pct
        return pct

    # ── helpers ──────────────────────────────────────────────────

    async def _wait_until_reached(
        self, north: float, east: float, down: float,
        yaw_deg: float = 0.0, tolerance: float = 2.0, timeout: float = 30.0,
    ) -> bool:
        loop = asyncio.get_event_loop()
        deadline = loop.time() + timeout
        checks = 0
        while loop.time() < deadline:
            # Resend target every iteration to keep ArduPilot GUIDED active
            await self._backend.goto_ned(north, east, down, yaw_deg)
            pos = await self._backend.get_position_ned()
            checks += 1
            if pos:
                dn, de, dd = pos[0] - north, pos[1] - east, pos[2] - down
                dist = (dn**2 + de**2 + dd**2) ** 0.5
                if checks <= 3 or checks % 5 == 0:
                    print(f"    pos=({pos[0]:.1f},{pos[1]:.1f},{pos[2]:.1f})"
                          f" target=({north:.1f},{east:.1f},{down:.1f}) dist={dist:.1f}m")
                if dist < tolerance:
                    print(f"    Reached target! (dist={dist:.1f}m)")
                    return True
            else:
                if checks <= 2:
                    print(f"    [no position data, check {checks}]")
            await asyncio.sleep(1)
        print(f"    timeout after {checks} checks")
        return False

    async def disconnect(self) -> None:
        await self._backend.disconnect()
        logger.info("Drone %d: disconnected", self.drone_id)
