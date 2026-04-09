"""Tests for orbit trajectory computation and safety checks."""

from __future__ import annotations

import math
from unittest.mock import patch

import pytest

from feikong.flight.orbit import OrbitWaypoint, compute_orbit_waypoints
from feikong.flight.safety import SafetyCheck, SafetyMonitor, SafetyViolation


class TestOrbitWaypoints:
    @patch("feikong.flight.orbit.get_orbit_config")
    def test_waypoint_count(self, mock_cfg):
        mock_cfg.return_value = {"radius": 2.5, "num_waypoints": 4, "altitude_offset": 0.0}
        wps = compute_orbit_waypoints((10.0, 10.0, 5.0))
        assert len(wps) == 4

    @patch("feikong.flight.orbit.get_orbit_config")
    def test_waypoints_form_circle(self, mock_cfg):
        mock_cfg.return_value = {"radius": 3.0, "num_waypoints": 8, "altitude_offset": 0.0}
        center = (10.0, 10.0, 5.0)
        wps = compute_orbit_waypoints(center)

        for wp in wps:
            dx = wp.x - center[0]
            dy = wp.y - center[1]
            dist = math.sqrt(dx**2 + dy**2)
            assert abs(dist - 3.0) < 0.01, f"Waypoint dist={dist}, expected 3.0"
            assert wp.z == center[2]

    @patch("feikong.flight.orbit.get_orbit_config")
    def test_yaw_faces_center(self, mock_cfg):
        mock_cfg.return_value = {"radius": 2.5, "num_waypoints": 4, "altitude_offset": 0.0}
        center = (10.0, 10.0, 5.0)
        wps = compute_orbit_waypoints(center)

        for wp in wps:
            expected_yaw = math.degrees(math.atan2(center[1] - wp.y, center[0] - wp.x))
            assert abs(wp.yaw_deg - expected_yaw) < 0.01


class TestSafetyMonitor:
    def _make_monitor(self):
        with patch("feikong.flight.safety.get_safety_config") as mock_safety, \
             patch("feikong.flight.safety.get_warehouse_config") as mock_wh:
            mock_safety.return_value = {
                "max_altitude": 9.0,
                "min_altitude": 1.5,
                "min_crane_distance": 5.0,
                "min_wire_distance": 2.0,
                "geofence_margin": 1.0,
                "low_battery_threshold": 20,
                "critical_battery_threshold": 10,
            }
            mock_wh.return_value = {"warehouse": {"length": 50, "width": 30, "height": 12}}
            return SafetyMonitor()

    def test_safe_position(self):
        sm = self._make_monitor()
        check = sm.check_position(10.0, 10.0, 5.0)
        assert check.ok
        assert check.violation == SafetyViolation.NONE

    def test_geofence_violation(self):
        sm = self._make_monitor()
        check = sm.check_position(0.5, 10.0, 5.0)
        assert not check.ok
        assert check.violation == SafetyViolation.GEOFENCE

    def test_altitude_high(self):
        sm = self._make_monitor()
        check = sm.check_position(10.0, 10.0, 10.0)
        assert not check.ok
        assert check.violation == SafetyViolation.ALTITUDE_HIGH

    def test_crane_proximity(self):
        sm = self._make_monitor()
        sm.update_crane_state("1", (10.0, 10.0, 8.0), moving=True)
        check = sm.check_position(12.0, 10.0, 5.0)
        assert not check.ok
        assert check.violation == SafetyViolation.CRANE_TOO_CLOSE

    def test_low_battery(self):
        sm = self._make_monitor()
        assert sm.check_low_battery(15.0)
        assert not sm.check_low_battery(50.0)
