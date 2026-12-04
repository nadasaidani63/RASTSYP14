"""The Arduino IDE needs every file of a sketch in one folder, so the shared radio files are
copied into firmware/robot_esp32/ and firmware/lora_network/ready_to_upload/<program>/.
These tests fail if a copy drifts from its source in firmware/lora_network/lib or
firmware/lora_network/firmware (fix: copy the file again, or run tools/bundle_sketch.py --all).
"""
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
NET = ROOT / "firmware" / "lora_network"
SOURCES = [NET / "lib", NET / "firmware"]


def _source_of(name: str, program: str | None = None) -> Path | None:
    roots = [NET / "firmware" / program] if program else []
    roots += SOURCES
    for root in roots:
        hits = sorted(root.rglob(name))
        if hits:
            return hits[0]
    return None


def _norm(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


ROBOT_FILES = [p for p in sorted((ROOT / "firmware" / "robot_esp32").iterdir())
               if p.suffix in (".h", ".cpp") and _source_of(p.name) is not None]


@pytest.mark.parametrize("copy", ROBOT_FILES, ids=lambda p: p.name)
def test_robot_esp32_copy_matches_source(copy: Path) -> None:
    assert _norm(copy) == _norm(_source_of(copy.name)), f"{copy.name} differs from its source"


READY = [p for p in sorted((NET / "ready_to_upload").glob("*/*"))
         if p.suffix in (".h", ".cpp", ".ino") and _source_of(p.name, p.parent.name) is not None]


@pytest.mark.parametrize("copy", READY, ids=lambda p: f"{p.parent.name}/{p.name}")
def test_ready_to_upload_copy_matches_source(copy: Path) -> None:
    assert _norm(copy) == _norm(_source_of(copy.name, copy.parent.name)), (
        f"ready_to_upload/{copy.parent.name}/{copy.name} is stale: run tools/bundle_sketch.py --all")


def test_every_lora_board_uses_the_same_radio_settings() -> None:
    reference = _norm(NET / "lib" / "config" / "livingmap_config.h")
    copies = list((NET / "ready_to_upload").glob("*/livingmap_config.h"))
    copies.append(ROOT / "firmware" / "robot_esp32" / "livingmap_config.h")
    assert copies
    for copy in copies:
        assert _norm(copy) == reference, f"{copy.relative_to(ROOT)} has different radio settings"
