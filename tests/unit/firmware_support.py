"""The firmware tree as its own presets build it: a preset configured into a temporary directory, and the compile
database CMake writes there read back as one line per application target and source (FW-001, FW-005 to FW-008, FW-012).

The tests read what a preset passes to the compiler from the database, never from the CMake text."""

from __future__ import annotations

import json
import os
import re
import shlex
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT

FIRMWARE = ROOT / "firmware"
# What the simulator and the reference stub ship: the stub, and one target per design with firmware (DES-040).
SHIPPED_APPS = ("mechsim_fw_app", "mechsim_fw_gantry", "mechsim_fw_arm")
# Built for the emulated runtime's own tests only (firmware/CMakeLists.txt): no host target compiles it.
PROBE = "app/probe/renode_probe.c"
OBJECT = re.compile(r"CMakeFiles[/\\](?P<target>[^/\\]+)\.dir[/\\]")


@dataclass(frozen=True)
class CompileLine:
    """One compile command: its CMake target, its source under the firmware tree and its arguments."""

    target: str
    source: str
    arguments: tuple[str, ...]

    def is_application(self) -> bool:
        return self.source.startswith("app/")

    def warnings(self) -> frozenset[str]:
        """The options that choose, relax or silence a warning (GCC's -W, -w and -pedantic, MSVC's /W, /w and /WX;
        -Wl, -Wa and -Wp pass text on to another tool and choose none)."""
        found: set[str] = set()
        for argument in self.arguments:
            if argument.startswith(("-Wl,", "-Wa,", "-Wp,")):
                continue
            if re.match(r"(-W|-w$|-pedantic|[-/]W[X0-9]|[-/]Wall|[-/]w[0-9d])", argument):
                found.add(argument)
        return frozenset(found)

    def standards(self) -> tuple[str, ...]:
        """The language standard options in order, GCC's `-std=` and MSVC's `-std:` or `/std:`."""
        return tuple(argument for argument in self.arguments if re.match(r"([-/]std[:=]|-ansi$)", argument))

    def include_directories(self) -> frozenset[Path]:
        """Every directory a -I, /I or -isystem option adds, resolved."""
        found: set[Path] = set()
        for index, argument in enumerate(self.arguments):
            if argument in ("-I", "/I", "-isystem", "-iquote", "-idirafter"):
                found.add(Path(self.arguments[index + 1]).resolve())
            elif re.match(r"[-/]I.", argument) and argument != "-I":
                found.add(Path(argument[2:]).resolve())
        return frozenset(found)


def copy_tree(directory: Path) -> Path:
    """The firmware tree without its tests and build output, beside the board interface, as a checkout holds them."""
    tree = directory / "firmware"
    shutil.copytree(FIRMWARE, tree, ignore=shutil.ignore_patterns("build", "tests", "__pycache__"))
    shutil.copytree(ROOT / "board_interface", directory / "board_interface")
    return tree


def _cmake(arguments: list[str]) -> subprocess.CompletedProcess[str]:
    environment = {name: value for name, value in os.environ.items() if name not in ("CFLAGS", "CPPFLAGS")}
    return subprocess.run(
        ["cmake", *arguments],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=environment,
        check=False,
    )


def configure(tree: Path, preset: str, out: Path) -> subprocess.CompletedProcess[str]:
    """The preset configured into `out`, its compile database written; the C++ host tests left out (they fetch Catch2
    and add no application source)."""
    options = ["-DMECHSIM_FW_BUILD_TESTS=OFF", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    return _cmake(["--preset", preset, "-S", str(tree), "-B", str(out), *options])


def build(out: Path, target: str = "all") -> subprocess.CompletedProcess[str]:
    return _cmake(["--build", str(out), "--target", target, "-j", "2"])


def _split(command: str) -> tuple[str, ...]:
    if os.name == "nt":
        return tuple(part.strip('"') for part in shlex.split(command, posix=False))
    return tuple(shlex.split(command))


def compile_lines(tree: Path, out: Path) -> list[CompileLine]:
    """Every entry of the compile database in `out`; an empty or missing database is an error."""
    entries = json.loads((out / "compile_commands.json").read_text(encoding="utf-8"))
    lines: list[CompileLine] = []
    for entry in entries:
        found = OBJECT.search(str(entry.get("output", entry["command"])))
        assert found is not None, entry
        source = Path(entry["file"]).resolve().relative_to(tree.resolve()).as_posix()
        lines.append(CompileLine(found.group("target"), source, _split(str(entry["command"]))))
    assert lines
    return lines


def configured(tree: Path, preset: str, out: Path) -> list[CompileLine]:
    result = configure(tree, preset, out)
    assert result.returncode == 0, result.stdout
    return compile_lines(tree, out)


def application_sources(lines: list[CompileLine], target: str) -> set[str]:
    return {line.source for line in lines if line.target == target}


def require_cross_compiler() -> None:
    """The existing rule for a test that needs the cross toolchain (marker `renode`): where the marker runs, a missing
    toolchain is a failure, never a skip."""
    if shutil.which("arm-none-eabi-gcc") is None:
        pytest.fail("the target presets' toolchain (arm-none-eabi) is not on PATH")
