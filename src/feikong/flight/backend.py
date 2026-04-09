"""DroneBackend protocol — defines the contract all flight backends must implement.

To add a new backend (e.g. DJI SDK, ROS 2 action client):
  1. Create a new file  flight/backend_xxx.py
  2. Implement a class satisfying DroneBackend
  3. Register it in Drone.__init__ via the `backend` parameter
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable


@runtime_checkable
class DroneBackend(Protocol):
    """Async interface for controlling a single drone."""

    async def connect(self, address: str) -> None:
        """Establish link with the flight controller."""
        ...

    async def wait_until_ready(self, timeout: float) -> None:
        """Block until vehicle is flight-ready (GPS, EKF, etc.)."""
        ...

    async def set_guided_mode(self) -> None:
        """Switch to autonomous/guided mode."""
        ...

    async def arm(self) -> None:
        """Arm motors (single attempt, raise on failure)."""
        ...

    async def takeoff(self, altitude: float) -> None:
        """Take off to *altitude* meters AGL."""
        ...

    async def goto_ned(self, north: float, east: float, down: float, yaw_deg: float) -> None:
        """Fly to a local NED position."""
        ...

    async def land(self) -> None:
        """Switch to landing mode."""
        ...

    async def return_home(self) -> None:
        """Return to launch position."""
        ...

    async def get_position_ned(self) -> tuple[float, float, float] | None:
        """Current position as (north, east, down) or None."""
        ...

    async def get_battery_percent(self) -> float:
        """Battery remaining 0-100."""
        ...

    async def disconnect(self) -> None:
        """Release connection resources."""
        ...
