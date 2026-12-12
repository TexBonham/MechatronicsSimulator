"""The emulated runtime's firmware image (CTL-008, ADR 0019 decision 1; brief M4-R2d item 1): the design's bus index,
I2C clock and frame channel reach the H7 board layer as CMake cache variables, so the `stm32h7` preset's CPU flags
(its toolchain file's CMAKE_C_FLAGS_INIT, which a command-line CMAKE_C_FLAGS replaces) stay in the build."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from mechsim.testing.core_driver import core_builder
from mechsim.testing.core_wiring import _target_image, target_settings
from mechsim.testing.runner import prepare
from mechsim.testing.schema import ROOT

G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
CPU_FLAGS = "-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard"


def _cache(build_dir: Path) -> dict[str, str]:
    entries: dict[str, str] = {}
    for line in (build_dir / "CMakeCache.txt").read_text(encoding="utf-8").splitlines():
        if ":" in line and "=" in line and not line.startswith(("#", "//")):
            key, value = line.split("=", 1)
            entries[key.split(":", 1)[0]] = value
    return entries


@pytest.mark.req("CTL-008")
def test_the_gantry_settings_are_cache_variables_from_its_bindings() -> None:
    """The gantry binds I2C1 as bus 0 at 400 kHz and the load amplifier on frame channel 0 (K3, `designs/gantry`)."""
    build = core_builder(prepare(G1).design)
    assert build.chip is not None
    settings = target_settings(build)
    assert settings == ["-DMECHSIM_H7_I2C_BUS=0", "-DMECHSIM_H7_I2C_HZ=400000", "-DMECHSIM_H7_FRAME_CHANNEL=0"]
    assert not any("CMAKE_C_FLAGS" in item for item in settings)
    pins = [binding.pin for binding in build.chip.bindings]
    assert len(pins) == len(set(pins))
    frame = build.wiring.frame_devices[0]
    assert {frame.clock_pin, frame.data_pin}.isdisjoint(pins)


@pytest.mark.req("CTL-008")
@pytest.mark.renode
def test_the_gantry_image_keeps_the_preset_cpu_flags_and_takes_the_settings() -> None:
    """Built as an emulated run builds it: the cache holds the preset's CPU flags and the three settings, every board
    layer compile line carries both, and the ELF's build attributes are the Cortex-M7's with the hard-float ABI."""
    if shutil.which("arm-none-eabi-readelf") is None:
        pytest.fail("the stm32h7 preset's toolchain (arm-none-eabi) is not on PATH")
    image = _target_image(core_builder(prepare(G1).design), 1000)
    cache = _cache(image.parent)
    assert cache["CMAKE_C_FLAGS"] == CPU_FLAGS
    assert cache["CMAKE_C_FLAGS_RELWITHDEBINFO"] == "-O2 -g"
    assert (cache["MECHSIM_H7_I2C_BUS"], cache["MECHSIM_H7_I2C_HZ"], cache["MECHSIM_H7_FRAME_CHANNEL"]) == (
        "0",
        "400000",
        "0",
    )
    commands = subprocess.run(
        ["ninja", "-C", str(image.parent), "-t", "commands", f"{image.stem}_image"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.splitlines()
    board = [line for line in commands if "/board/stm32h7/board.c" in line and " -c " in line]
    assert len(board) == 1
    for flag in [*CPU_FLAGS.split(), "-DMECHSIM_H7_I2C_BUS=0u", "-DMECHSIM_H7_I2C_HZ=400000u"]:
        assert f" {flag} " in board[0], flag
    attributes = subprocess.run(
        ["arm-none-eabi-readelf", "-A", str(image)], capture_output=True, text=True, check=True
    ).stdout
    assert 'Tag_CPU_name: "7E-M"' in attributes
    assert "Tag_FP_arch: FPv5/FP-D16 for ARMv8" in attributes
    assert "Tag_ABI_VFP_args: VFP registers" in attributes
