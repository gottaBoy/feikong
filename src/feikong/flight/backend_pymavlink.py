"""pymavlink backend — native ArduPilot support (SITL + real hardware)."""

from __future__ import annotations

import asyncio
import logging
import math
import time

logger = logging.getLogger(__name__)

GUIDED_MODE = 4
LAND_MODE = 9
RTL_MODE = 6

_SITL_PARAMS = {
    "ARMING_CHECK":    0,
    "FS_THR_ENABLE":   0,
    "FS_BATT_ENABLE":  0,
    "FS_GCS_ENABLE":   0,
    "BATT_MONITOR":    0,
    "BATT_FS_LOW_ACT": 0,
    "BATT_FS_CRT_ACT": 0,
    "EK3_IMU_MASK":    1,
    "INS_USE2":        0,
    "INS_USE3":        0,
    "INS_GYR_CAL":     0,
    "EK3_SRC1_POSXY":  3,
    "EK3_SRC1_POSZ":   1,
    "EK3_SRC1_VELXY":  3,
    "EK3_SRC1_VELZ":   3,
    "EK3_SRC1_YAW":    1,
}


def _mavutil():
    from pymavlink import mavutil
    return mavutil


class PymavlinkBackend:
    """DroneBackend implementation using pymavlink."""

    def __init__(self) -> None:
        self._conn = None
        self._home_lat = None
        self._home_lon = None

    async def connect(self, address: str) -> None:
        mavutil = _mavutil()
        self._conn = mavutil.mavlink_connection(address)
        loop = asyncio.get_event_loop()
        await loop.run_in_executor(None, self._conn.wait_heartbeat)
        logger.info(
            "pymavlink: connected (sysid=%d compid=%d)",
            self._conn.target_system, self._conn.target_component,
        )
        self._request_data_streams()
        self._set_sitl_params()

    def _request_data_streams(self) -> None:
        mavutil = _mavutil()
        self._conn.mav.request_data_stream_send(
            self._conn.target_system, self._conn.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1,
        )

    def _set_sitl_params(self) -> None:
        """Push critical SITL params at runtime (belt-and-suspenders with copter.parm)."""
        mavutil = _mavutil()
        for name, value in _SITL_PARAMS.items():
            self._conn.mav.param_set_send(
                self._conn.target_system,
                self._conn.target_component,
                name.encode("ascii"),
                float(value),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            self._conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        time.sleep(0.5)
        logger.info("pymavlink: SITL params pushed (%d params)", len(_SITL_PARAMS))

    async def wait_until_ready(self, timeout: float) -> None:
        loop = asyncio.get_event_loop()
        deadline = loop.time() + timeout

        # Phase 1: wait for valid GPS
        while loop.time() < deadline:
            msg = await loop.run_in_executor(
                None,
                lambda: self._conn.recv_match(
                    type="GLOBAL_POSITION_INT", blocking=True, timeout=3
                ),
            )
            if msg and self._try_set_home(msg):
                break
            await asyncio.sleep(1)

        # Phase 2: wait for EKF convergence + home position
        EKF_GOOD = 0x3F
        mavutil = _mavutil()
        while loop.time() < deadline:
            ekf = await loop.run_in_executor(
                None,
                lambda: self._conn.recv_match(
                    type="EKF_STATUS_REPORT", blocking=True, timeout=3
                ),
            )
            if ekf and (ekf.flags & EKF_GOOD) == EKF_GOOD:
                self._conn.mav.command_long_send(
                    self._conn.target_system, self._conn.target_component,
                    mavutil.mavlink.MAV_CMD_GET_HOME_POSITION, 0,
                    0, 0, 0, 0, 0, 0, 0,
                )
                hp = await loop.run_in_executor(
                    None,
                    lambda: self._conn.recv_match(
                        type="HOME_POSITION", blocking=True, timeout=2
                    ),
                )
                if hp and abs(hp.latitude) > 1000:
                    print(f"  [pymavlink] EKF converged, flags=0x{ekf.flags:04X}")
                    return
            await asyncio.sleep(1)

        print("  [pymavlink] WARNING: EKF not converged within timeout, trying anyway")

    def _try_set_home(self, msg) -> bool:
        """Set home from GLOBAL_POSITION_INT if GPS is valid and home not yet set."""
        if self._home_lat is not None:
            return True
        if msg and abs(msg.lat) > 1000 and abs(msg.lon) > 1000:
            self._home_lat = msg.lat / 1e7
            self._home_lon = msg.lon / 1e7
            print(f"  [pymavlink] home=({self._home_lat:.6f}, {self._home_lon:.6f})")
            return True
        return False

    async def set_guided_mode(self) -> None:
        self._conn.set_mode_apm(GUIDED_MODE)
        await asyncio.sleep(2)

    async def arm(self) -> None:
        mavutil = _mavutil()
        loop = asyncio.get_event_loop()

        # Drain stale ACKs
        while self._conn.recv_match(type="COMMAND_ACK", blocking=False):
            pass

        # Try normal arm first
        self._conn.arducopter_arm()
        await asyncio.sleep(2)
        ack = await loop.run_in_executor(
            None,
            lambda: self._conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3),
        )
        if ack and ack.command == 400 and ack.result == 0:
            print("  [pymavlink] armed (normal)")
            return

        # Fallback: force arm (param2=21196)
        while self._conn.recv_match(type="COMMAND_ACK", blocking=False):
            pass
        self._conn.mav.command_long_send(
            self._conn.target_system, self._conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 21196, 0, 0, 0, 0, 0,
        )
        await asyncio.sleep(2)
        ack = await loop.run_in_executor(
            None,
            lambda: self._conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3),
        )
        if ack and ack.result == 0:
            print("  [pymavlink] armed (force)")
            return

        result = ack.result if ack else "no ACK"
        raise RuntimeError(f"pymavlink: arm rejected ({result})")

    async def takeoff(self, altitude: float) -> None:
        loop = asyncio.get_event_loop()
        for attempt in range(3):
            self._conn.mav.command_long_send(
                self._conn.target_system, self._conn.target_component,
                22, 0,  # MAV_CMD_NAV_TAKEOFF
                0, 0, 0, 0, 0, 0, altitude,
            )
            ack = await loop.run_in_executor(
                None,
                lambda: self._conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=3),
            )
            if ack and ack.result == 0:
                print(f"    [takeoff] accepted (alt={altitude}m)")
                await asyncio.sleep(max(5, altitude * 2))
                return
            print(f"    [takeoff] attempt {attempt+1} rejected, retrying in 3s...")
            await asyncio.sleep(3)
        print("    [takeoff] WARNING: no ACK, proceeding anyway")
        await asyncio.sleep(max(5, altitude * 2))

    async def goto_ned(self, north: float, east: float, down: float, yaw_deg: float) -> None:
        """Convert NED offset to GPS global and send via SET_POSITION_TARGET_GLOBAL_INT."""
        if self._home_lat is None:
            print("    [goto] waiting for GPS home fix...")
            for _ in range(10):
                await self.get_position_ned()
                if self._home_lat is not None:
                    break
                await asyncio.sleep(1)
        if self._home_lat is None:
            logger.warning("pymavlink: no home position, cannot goto")
            return
        mavutil = _mavutil()
        target_lat, target_lon = _ned_to_gps(self._home_lat, self._home_lon, north, east)
        alt_rel = -down  # NED down is negative up
        lat_int = int(target_lat * 1e7)
        lon_int = int(target_lon * 1e7)

        self._conn.mav.set_position_target_global_int_send(
            0,
            self._conn.target_system, self._conn.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000111111111000,  # position only
            lat_int, lon_int, alt_rel,
            0, 0, 0,
            0, 0, 0,
            yaw_deg * math.pi / 180, 0,
        )
        print(f"    [goto] NED({north:.1f},{east:.1f},{down:.1f}) → "
              f"GPS({target_lat:.6f},{target_lon:.6f}) alt={alt_rel:.1f}m")

    async def land(self) -> None:
        self._conn.set_mode_apm(LAND_MODE)

    async def return_home(self) -> None:
        self._conn.set_mode_apm(RTL_MODE)

    async def get_position_ned(self) -> tuple[float, float, float] | None:
        """Read latest position from GLOBAL_POSITION_INT and convert to local NED.

        Drains all buffered messages to avoid stale reads.
        """
        loop = asyncio.get_event_loop()

        def _get_latest():
            latest = None
            while True:
                m = self._conn.recv_match(
                    type="GLOBAL_POSITION_INT", blocking=(latest is None), timeout=3
                )
                if m is None:
                    break
                latest = m
            return latest

        msg = await loop.run_in_executor(None, _get_latest)
        if msg is None:
            return None

        self._try_set_home(msg)

        lat = msg.lat / 1e7
        lon = msg.lon / 1e7
        alt_rel = msg.relative_alt / 1000.0

        if self._home_lat is not None:
            north, east = _gps_to_ned(self._home_lat, self._home_lon, lat, lon)
            return (north, east, -alt_rel)

        return None

    async def get_battery_percent(self) -> float:
        loop = asyncio.get_event_loop()
        msg = await loop.run_in_executor(
            None,
            lambda: self._conn.recv_match(type="SYS_STATUS", blocking=True, timeout=3),
        )
        return float(msg.battery_remaining) if msg else 0.0

    async def disconnect(self) -> None:
        if self._conn:
            self._conn.close()


_R_EARTH = 6371000.0


def _gps_to_ned(
    home_lat: float, home_lon: float,
    lat: float, lon: float,
) -> tuple[float, float]:
    """Convert GPS delta to local NED (north, east) in meters."""
    d_lat = math.radians(lat - home_lat)
    d_lon = math.radians(lon - home_lon)
    north = d_lat * _R_EARTH
    east = d_lon * _R_EARTH * math.cos(math.radians(home_lat))
    return (north, east)


def _ned_to_gps(
    home_lat: float, home_lon: float,
    north: float, east: float,
) -> tuple[float, float]:
    """Convert local NED offset (meters) back to GPS coordinates."""
    d_lat = north / _R_EARTH
    d_lon = east / (_R_EARTH * math.cos(math.radians(home_lat)))
    return (home_lat + math.degrees(d_lat), home_lon + math.degrees(d_lon))
