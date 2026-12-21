# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller spec for RescueSwarmBackend.exe (frozen gcs.main + FastAPI + MAVLink + LoRa + YOLO/Qwen)."""

from pathlib import Path
from PyInstaller.utils.hooks import collect_data_files

REPO = Path(SPECPATH).resolve().parent

datas = [
    (str(REPO / "config"), "config"),
    (str(REPO / "gcs" / "screen" / "dist"), "gcs/screen/dist"),
    # shared/messages.py:program_version() hashes *.py source files on disk to match drone Pis
    (str(REPO / "shared" / "*.py"), "shared"),
]
datas += collect_data_files("pymavlink")
datas += collect_data_files("ultralytics")

hiddenimports = [
    "uvicorn.logging",
    "uvicorn.loops",
    "uvicorn.loops.auto",
    "uvicorn.protocols",
    "uvicorn.protocols.http",
    "uvicorn.protocols.http.auto",
    "uvicorn.protocols.websockets",
    "uvicorn.protocols.websockets.auto",
    "uvicorn.lifespan",
    "uvicorn.lifespan.on",
    "serial.tools.list_ports",
    "serial.urlhandler.protocol_socket",
    "pymavlink.dialects.v20.ardupilotmega",
    "pymavlink.dialects.v20.common",
    "pymavlink.dialects.v20.minimal",
    "gcs.qwen_model",
    "gcs.screen.server",
]

a = Analysis(
    [str(REPO / "gcs" / "main.py")],
    pathex=[str(REPO)],
    binaries=[],
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=["playwright", "pytest", "ruff", "radon", "vulture", "coverage", "tkinter"],
    noarchive=False,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="RescueSwarmBackend",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    name="RescueSwarmBackend",
)
