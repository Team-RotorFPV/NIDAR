"""Tests for generated simulator config and simulated ArduCopter parameters."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

from shared.settings import load_mission_bundle
from sim.arducopter import settings

ROOT = Path(__file__).resolve().parent.parent
START_PS1 = ROOT / "sim" / "start.ps1"
CONFIG_DIR = ROOT / "config"


def _generation_block() -> str:
    lines = START_PS1.read_text(encoding="utf-8").splitlines()
    start = lines.index("# Generate sim\\config_lan from config\\ so simulator settings never drift.")
    end = lines.index("}", start + 1)
    # Find the final foreach loop closing brace.
    for idx in range(start, len(lines)):
        if lines[idx] == "foreach ($item in $rendered) {":
            end = lines.index("}", idx)
            break
    return "\n".join(lines[start : end + 1])


def _run_generation(repo_dir: Path, cwd: Path) -> subprocess.CompletedProcess[str]:
    sim_dir = repo_dir / "sim"
    script = (
        "$ErrorActionPreference = 'Stop'\n"
        f"$PSScriptRoot = '{str(sim_dir).replace(chr(39), chr(39) * 2)}'\n"
        f"$root = '{str(repo_dir).replace(chr(39), chr(39) * 2)}'\n"
        f"{_generation_block()}\n"
    )
    return subprocess.run(
        ["powershell.exe", "-NoProfile", "-Command", script],
        cwd=cwd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )


def test_start_ps1_parses_cleanly() -> None:
    ps_path = str(START_PS1).replace("'", "''")
    cmd = (
        "$tokens = $null; $errors = $null; "
        f"[void][System.Management.Automation.Language.Parser]::ParseFile('{ps_path}', [ref]$tokens, [ref]$errors); "
        "if ($errors.Count -gt 0) { $errors | ForEach-Object { $_.ToString() }; exit 1 }"
    )
    result = subprocess.run(
        ["powershell.exe", "-NoProfile", "-Command", cmd],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr


def test_generate_config_lan_from_clean_checkout(tmp_path: Path) -> None:
    repo_dir = tmp_path / "repo"
    cfg_dir = repo_dir / "config"
    lan_dir = repo_dir / "sim" / "config_lan"
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    shutil.copytree(CONFIG_DIR, cfg_dir)

    drone_9 = cfg_dir / "drone_9inch.yaml"
    drone_9_text = drone_9.read_text(encoding="utf-8")
    marker = " # café — 9″"
    drone_9.write_bytes(
        drone_9_text.replace("wifi_ip: 192.168.10.11", "wifi_ip: 192.168.10.11" + marker, 1).encode("utf-8")
    )

    assert not lan_dir.exists()
    result = _run_generation(repo_dir, elsewhere)
    assert result.returncode == 0, result.stdout + result.stderr

    src_files = sorted(p.name for p in cfg_dir.glob("*.yaml"))
    gen_files = sorted(p.name for p in lan_dir.glob("*.yaml"))
    assert gen_files == src_files

    for name in src_files:
        raw = (lan_dir / name).read_bytes()
        assert not raw.startswith(b"\xef\xbb\xbf"), f"BOM found in {name}"
        raw.decode("utf-8")

    generated_9 = (lan_dir / "drone_9inch.yaml").read_text(encoding="utf-8")
    assert "wifi_ip: null" in generated_9
    assert marker in generated_9
    assert (lan_dir / "map.yaml").read_bytes() == (cfg_dir / "map.yaml").read_bytes()
    assert (lan_dir / "mission.yaml").read_bytes() == (cfg_dir / "mission.yaml").read_bytes()

    mission, drones = load_mission_bundle(lan_dir)
    orig_mission, _ = load_mission_bundle(cfg_dir)
    assert mission == orig_mission
    assert set(drones) == {"1", "2", "3"}
    assert all(drones[k]["wifi_ip"] is None for k in ("1", "2", "3"))

    stale = lan_dir / "stale.yaml"
    stale.write_text("old: true\n", encoding="utf-8")
    rerun = _run_generation(repo_dir, elsewhere)
    assert rerun.returncode == 0, rerun.stdout + rerun.stderr
    assert not stale.exists()


def test_generate_config_lan_fails_without_wifi_ip(tmp_path: Path) -> None:
    repo_dir = tmp_path / "repo"
    cfg_dir = repo_dir / "config"
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    shutil.copytree(CONFIG_DIR, cfg_dir)

    drone_7 = cfg_dir / "drone_7inch.yaml"
    lines = [
        "# " + line if line.startswith("wifi_ip:") else line
        for line in drone_7.read_text(encoding="utf-8").splitlines(keepends=True)
    ]
    drone_7.write_bytes("".join(lines).encode("utf-8"))

    result = _run_generation(repo_dir, elsewhere)
    assert result.returncode != 0
    assert "wifi_ip" in (result.stdout + result.stderr)


def test_arducopter_settings_come_from_gcs_rules() -> None:
    _, drones = load_mission_bundle(CONFIG_DIR)
    for drone_id in (1, 2, 3):
        params = dict(line.split() for line in settings(drone_id).splitlines())
        assert params["PLND_ENABLED"] == "1"
        assert params["PLND_TYPE"] == "1"
        assert params["PLND_STRICT"] == "1"
        assert params["PLND_RET_MAX"] == "2"
        if drone_id == 3:
            assert params["WPNAV_SPEED"] == f"{float(drones['3']['speed_mps']) * 100:g}"
            assert params["WP_SPD"] == f"{float(drones['3']['speed_mps']):g}"
            assert params["SIM_FLOW_ENABLE"] == "1"
            assert params["FLOW_TYPE"] == "10"
            assert params["RNGFND1_TYPE"] == "0"
        else:
            assert "WPNAV_SPEED" not in params
            assert "SIM_FLOW_ENABLE" not in params
