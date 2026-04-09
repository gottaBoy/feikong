"""Global configuration loader (reads YAML config files)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

_CONFIG_DIR = Path(__file__).resolve().parent.parent.parent / "simulation" / "config"


def _load_yaml(name: str) -> dict[str, Any]:
    path = _CONFIG_DIR / name
    with open(path) as f:
        return yaml.safe_load(f)


_warehouse_cfg: dict[str, Any] | None = None
_drone_cfg: dict[str, Any] | None = None


def get_warehouse_config() -> dict[str, Any]:
    global _warehouse_cfg
    if _warehouse_cfg is None:
        _warehouse_cfg = _load_yaml("warehouse_layout.yaml")
    return _warehouse_cfg


def get_drone_config() -> dict[str, Any]:
    global _drone_cfg
    if _drone_cfg is None:
        _drone_cfg = _load_yaml("drone_params.yaml")
    return _drone_cfg


def get_safety_config() -> dict[str, Any]:
    return get_drone_config().get("safety", {})


def get_orbit_config() -> dict[str, Any]:
    return get_drone_config().get("orbit", {})


def get_battery_config() -> dict[str, Any]:
    return get_drone_config().get("battery", {})
