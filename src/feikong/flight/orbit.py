"""Orbit flight strategy — fly around a suspended steel coil to capture images.

Computes waypoints on a circle around the coil center, at the same altitude,
then commands the drone to visit each waypoint while pausing for a photo.
"""

from __future__ import annotations

import asyncio
import logging
import math
from dataclasses import dataclass

from feikong.config import get_orbit_config
from feikong.flight.drone import Drone

logger = logging.getLogger(__name__)


@dataclass
class OrbitWaypoint:
    x: float  # ENU east (Gazebo X)
    y: float  # ENU north (Gazebo Y)
    z: float  # ENU up (Gazebo Z)
    yaw_deg: float  # facing toward coil center


def compute_orbit_waypoints(
    coil_center: tuple[float, float, float],
    radius: float | None = None,
    num_points: int | None = None,
    altitude_offset: float | None = None,
) -> list[OrbitWaypoint]:
    """Generate waypoints on a circle around coil_center (ENU frame).

    The drone faces inward (toward the coil) at each point.
    """
    cfg = get_orbit_config()
    radius = radius or cfg.get("radius", 2.5)
    num_points = num_points or cfg.get("num_waypoints", 4)
    altitude_offset = altitude_offset or cfg.get("altitude_offset", 0.0)

    cx, cy, cz = coil_center
    z = cz + altitude_offset

    waypoints: list[OrbitWaypoint] = []
    for i in range(num_points):
        angle = 2 * math.pi * i / num_points
        wx = cx + radius * math.cos(angle)
        wy = cy + radius * math.sin(angle)
        yaw = math.degrees(math.atan2(cy - wy, cx - wx))
        waypoints.append(OrbitWaypoint(x=wx, y=wy, z=z, yaw_deg=yaw))

    return waypoints


async def execute_orbit(
    drone: Drone,
    coil_center: tuple[float, float, float],
    on_waypoint_reached: callable | None = None,
) -> list[OrbitWaypoint]:
    """Execute an orbit mission around a coil.

    At each waypoint, pauses for hover_time seconds and calls
    on_waypoint_reached(waypoint_index, waypoint) if provided.

    Returns the list of waypoints visited.
    """
    cfg = get_orbit_config()
    hover_time = cfg.get("hover_time", 2.0)

    waypoints = compute_orbit_waypoints(coil_center)
    logger.info("Orbit: %d waypoints around (%.1f, %.1f, %.1f), radius=%.1f m",
                len(waypoints), *coil_center, cfg.get("radius", 2.5))

    for i, wp in enumerate(waypoints):
        logger.info("Orbit wp %d/%d: goto (%.1f, %.1f, %.1f) yaw=%.0f",
                     i + 1, len(waypoints), wp.x, wp.y, wp.z, wp.yaw_deg)
        await drone.goto_local(wp.x, wp.y, wp.z, wp.yaw_deg)
        await asyncio.sleep(hover_time)
        if on_waypoint_reached:
            await on_waypoint_reached(i, wp)

    logger.info("Orbit complete")
    return waypoints
