"""Settings loader for RescueSwarm YAML configurations."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

DEFAULT_CONFIG_DIR = Path(__file__).resolve().parent.parent / "config"
_DRONE_CONFIG_FILES = (
    "drone_9inch.yaml",
    "drone_7inch.yaml",
    "drone_x8.yaml",
)


def load_settings(file: str | Path) -> dict[str, Any]:
    """Load a YAML settings file and return its top-level mapping."""
    path = Path(file)
    if not path.is_file():
        raise FileNotFoundError(f"Settings file not found: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping in {path}, got {type(data).__name__}")
    return data


def load_drones(config_dir: str | Path | None = None) -> dict[str, dict[str, Any]]:
    """Load all drone YAML configs keyed by string MAVLink system ID ('1', '2', '3')."""
    base = Path(config_dir) if config_dir is not None else DEFAULT_CONFIG_DIR
    drones: dict[str, dict[str, Any]] = {}
    for filename in _DRONE_CONFIG_FILES:
        cfg = load_settings(base / filename)
        if "mavlink_id" not in cfg:
            raise ValueError(f"Missing mavlink_id in {base / filename}")
        drones[str(int(cfg["mavlink_id"]))] = cfg
    return drones


def load_mission_bundle(
    config_dir: str | Path | None = None,
) -> tuple[dict[str, Any], dict[str, dict[str, Any]]]:
    """Load (mission_settings, drones_by_id) from `config_dir`."""
    base = Path(config_dir) if config_dir is not None else DEFAULT_CONFIG_DIR
    mission = load_settings(base / "mission.yaml")
    drones = load_drones(base)
    return mission, drones
