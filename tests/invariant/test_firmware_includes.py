"""INV-008: the board interface is the only coupling to firmware. The check is the firmware host build's
(`firmware/cmake/include_check.cmake`, FW-005 and FW-006), run here on the shipped application sources and on copies of
them with one crossing include each, so the row holds in the Python tier too."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT

FIRMWARE = ROOT / "firmware"
CHECK = FIRMWARE / "cmake" / "include_check.cmake"
APPLICATION = "gantry/gantry.c"


def include_check(app: Path) -> subprocess.CompletedProcess[str]:
    cmake = shutil.which("cmake")
    assert cmake is not None, "cmake is needed to run the include check"
    arguments = [
        f"-DAPP_ROOT={app.as_posix()}",
        f"-DBOARD_ROOT={(FIRMWARE / 'board').as_posix()}",
        f"-DBOARD_HEADER={(ROOT / 'board_interface' / 'mechsim_board.h').as_posix()}",
    ]
    return subprocess.run([cmake, *arguments, "-P", str(CHECK)], capture_output=True, text=True, check=False)


@pytest.mark.req("INV-008")
def test_application_code_includes_the_board_interface_and_nothing_else_from_outside() -> None:
    files = [path for path in (FIRMWARE / "app").rglob("*") if path.is_file()]
    assert {path.parent.name for path in files} >= {"arm", "gantry"}
    texts = [path.read_text(encoding="utf-8") for path in files]
    assert any('#include "mechsim_board.h"' in text for text in texts)
    result = include_check(FIRMWARE / "app")
    assert result.returncode == 0, result.stderr


@pytest.mark.req("INV-008")
def test_the_host_build_runs_the_check() -> None:
    text = (FIRMWARE / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "include_check.cmake" in text
    assert "firmware_include_check" in text


@pytest.mark.req("INV-008")
@pytest.mark.parametrize(
    "directive",
    [
        '#include "mechsim/kernel/physics_types.hpp"',
        '#include "stm32h7xx_hal.h"',
        '#include "../../board/stm32h7/board.h"',
        '#include "../../../core/pins/include/mechsim/pins/pins.hpp"',
        "#include <stdio.h>",
        "#include HEADER",
    ],
)
def test_an_include_of_the_simulator_or_a_vendor_library_is_rejected(directive: str, tmp_path: Path) -> None:
    app = tmp_path / "app"
    shutil.copytree(FIRMWARE / "app", app)
    assert include_check(app).returncode == 0
    source = app / APPLICATION
    source.write_text(f"{directive}\n" + source.read_text(encoding="utf-8"), encoding="utf-8")
    result = include_check(app)
    assert result.returncode != 0
    assert source.name in result.stderr


@pytest.mark.req("INV-008")
@pytest.mark.parametrize("name", ["gantry/table.inc", "gantry/late.hpp", "arm/deep/notes", "table.C"])
def test_a_file_of_any_suffix_under_the_application_is_read(name: str, tmp_path: Path) -> None:
    app = tmp_path / "app"
    shutil.copytree(FIRMWARE / "app", app)
    (app / name).parent.mkdir(parents=True, exist_ok=True)
    (app / name).write_text('#include "mechsim_board.h"\n', encoding="utf-8")
    assert include_check(app).returncode == 0
    (app / name).write_text('#include "stm32h7xx_hal.h"\n', encoding="utf-8")
    result = include_check(app)
    assert result.returncode != 0
    assert Path(name).name in result.stderr
