"""The host and target presets against each other: the same application sources (FW-007) and the same warning options,
warnings as errors (FW-008). Both sides are read from the compile databases the presets write.

The comparison needs the cross toolchain, so it carries the existing marker `renode` (the CI job that installs
`gcc-arm-none-eabi` runs it); the host's half and the comparison itself are checked without it. Under MSVC the host
preset has no GCC options to share (open ruling 3: FW-008 reads as the GCC host build against arm-none-eabi)."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest

from tests.unit.firmware_support import (
    FIRMWARE,
    SHIPPED_APPS,
    CompileLine,
    application_sources,
    build,
    compile_lines,
    configured,
    copy_tree,
    require_cross_compiler,
)

TARGET_PRESETS = ("arm-none-eabi", "stm32h7")
WARNINGS_AS_ERRORS = frozenset({"-Werror", "/WX", "-WX"})


# ===== The comparison ===================================================
def source_differences(host: list[CompileLine], target: list[CompileLine]) -> list[str]:
    """Each shipped application a preset does not build, and each whose sources differ between the presets."""
    problems: list[str] = []
    for app in SHIPPED_APPS:
        ours = application_sources(host, app)
        theirs = application_sources(target, app)
        if not ours or not theirs:
            problems.append(f"{app}: {len(ours)} host sources, {len(theirs)} target sources")
        elif ours != theirs:
            problems.append(f"{app}: only in one preset {sorted(ours ^ theirs)}")
    return problems


def _by_source(lines: list[CompileLine]) -> dict[tuple[str, str], CompileLine]:
    found = {(line.target, line.source): line for line in lines if line.target in SHIPPED_APPS}
    assert found
    return found


def warning_differences(host: list[CompileLine], target: list[CompileLine]) -> list[str]:
    """Each application source compiled by both presets with unequal sets of warning options, and each compiled
    without warnings as errors by either."""
    ours, theirs = _by_source(host), _by_source(target)
    problems: list[str] = []
    for key in sorted(ours.keys() & theirs.keys()):
        if ours[key].warnings() != theirs[key].warnings():
            unequal = sorted(ours[key].warnings() ^ theirs[key].warnings())
            problems.append(f"{key[0]}: {key[1]}: only in one preset {unequal}")
    for name, lines in (("host", ours), ("target", theirs)):
        problems.extend(f"{key[0]}: {key[1]}: {name} {lack}" for key, lack in sorted(_lenient(lines).items()))
    return problems


def _lenient(lines: dict[tuple[str, str], CompileLine]) -> dict[tuple[str, str], str]:
    found: dict[tuple[str, str], str] = {}
    for key, line in lines.items():
        warnings = line.warnings()
        excepted = sorted(option for option in warnings if option.startswith("-Wno-error="))
        if not warnings & WARNINGS_AS_ERRORS or "-Wno-error" in warnings:
            found[key] = "without warnings as errors"
        elif excepted:
            found[key] = f"with {excepted} no error"
        elif "-w" in warnings:
            found[key] = "with every warning silenced"
    return found


def _line(app: str, source: str, *options: str) -> CompileLine:
    return CompileLine(app, source, ("cc", *options, "-std=c11", "-c", source))


def _database(*options: str) -> list[CompileLine]:
    sources = {
        "mechsim_fw_app": ("app/main_tick.c",),
        "mechsim_fw_gantry": ("app/gantry/gantry.c", "app/gantry/imu.c"),
        "mechsim_fw_arm": ("app/arm/arm.c",),
    }
    return [_line(app, source, *options) for app in SHIPPED_APPS for source in sources[app]]


# ===== Without the cross toolchain ======================================
@pytest.fixture(scope="module")
def host(tmp_path_factory: pytest.TempPathFactory) -> tuple[Path, Path]:
    directory = tmp_path_factory.mktemp("presets")
    tree = copy_tree(directory)
    out = directory / "host"
    configured(tree, "host", out)
    return tree, out


@pytest.mark.req("FW-007")
def test_fw_007_the_tree_offers_both_presets_to_configure_and_build() -> None:
    presets = json.loads((FIRMWARE / "CMakePresets.json").read_text(encoding="utf-8"))
    builds = {entry["name"]: entry["configurePreset"] for entry in presets["buildPresets"]}
    listed = subprocess.run(
        ["cmake", "--list-presets=configure"], cwd=FIRMWARE, capture_output=True, text=True, check=True
    ).stdout
    for name in ("host", *TARGET_PRESETS):
        assert f'"{name}"' in listed
        assert builds[name] == name


@pytest.mark.req("FW-007")
def test_fw_007_a_source_in_one_preset_only_is_found() -> None:
    both = _database("-Wall")
    assert source_differences(both, _database("-Werror")) == []
    assert source_differences(both, [line for line in both if line.source != "app/gantry/imu.c"]) == [
        "mechsim_fw_gantry: only in one preset ['app/gantry/imu.c']"
    ]
    swapped = [*both, _line("mechsim_fw_arm", "app/arm/arm_target.c")]
    assert source_differences(both, swapped) == ["mechsim_fw_arm: only in one preset ['app/arm/arm_target.c']"]
    assert source_differences([], both) == [
        "mechsim_fw_app: 0 host sources, 1 target sources",
        "mechsim_fw_gantry: 0 host sources, 2 target sources",
        "mechsim_fw_arm: 0 host sources, 1 target sources",
    ]


@pytest.mark.req("FW-008")
def test_fw_008_an_option_one_preset_lacks_is_found() -> None:
    shared = ("-Wall", "-Wextra", "-Werror")
    assert warning_differences(_database(*shared, "-O0"), _database(*shared, "-O2", "-mthumb")) == []
    for host_options, target_options, expected in (
        (shared, ("-Wall", "-Werror"), "only in one preset ['-Wextra']"),
        (shared, (*shared, "-Wno-conversion"), "only in one preset ['-Wno-conversion']"),
        (shared, (*shared, "-w"), "only in one preset ['-w']"),
        (("-Wall",), ("-Wall",), "without warnings as errors"),
        ((*shared, "-w"), (*shared, "-w"), "with every warning silenced"),
        ((*shared, "-Wno-error"), (*shared, "-Wno-error"), "without warnings as errors"),
        ((*shared, "-Wno-error=shadow"), (*shared, "-Wno-error=shadow"), "with ['-Wno-error=shadow'] no error"),
    ):
        problems = warning_differences(_database(*host_options), _database(*target_options))
        assert sum(expected in problem for problem in problems) in (4, 8), problems


@pytest.mark.req("FW-008")
def test_fw_008_the_host_preset_makes_every_warning_an_error(host: tuple[Path, Path]) -> None:
    """Every application source carries the option, and it acts: a narrowing the compiler only warns about fails."""
    tree, out = host
    lines = compile_lines(tree, out)
    assert _lenient(_by_source(lines)) == {}
    result = build(out, "mechsim_fw_app")
    assert result.returncode == 0, result.stdout
    source = tree / "app" / "main_tick.c"
    original = source.read_bytes()
    source.write_bytes(original + b"\nuint8_t mechsim_narrow(int32_t value) {\n    return value;\n}\n")
    result = build(out, "mechsim_fw_app")
    source.write_bytes(original)
    assert result.returncode != 0
    assert "main_tick.c" in result.stdout
    assert "firmware_include_check failed" not in result.stdout


# ===== With the cross toolchain =========================================
@pytest.mark.req("FW-007")
@pytest.mark.req("FW-008")
@pytest.mark.renode
@pytest.mark.parametrize("preset", TARGET_PRESETS)
def test_fw_007_fw_008_the_presets_build_the_same_sources_with_the_same_warnings(
    preset: str, host: tuple[Path, Path], tmp_path: Path
) -> None:
    require_cross_compiler()
    tree, out = host
    target_out = tmp_path / preset
    target = configured(tree, preset, target_out)
    ours = compile_lines(tree, out)
    assert source_differences(ours, target) == []
    assert warning_differences(ours, target) == []
    for directory in (out, target_out):
        result = build(directory)
        assert result.returncode == 0, result.stdout


@pytest.mark.req("FW-007")
@pytest.mark.req("FW-008")
@pytest.mark.renode
def test_fw_007_fw_008_a_tree_whose_presets_differ_is_found(tmp_path: Path) -> None:
    """The guard on real databases: a copy whose target build adds a gantry source and drops one warning."""
    require_cross_compiler()
    tree = copy_tree(tmp_path)
    (tree / "app" / "gantry" / "target_only.c").write_text('#include "mechsim_board.h"\n', encoding="utf-8")
    text = (tree / "CMakeLists.txt").read_text(encoding="utf-8")
    anchor = "mechsim_fw_add_app(mechsim_fw_gantry ${MECHSIM_FW_GANTRY_SOURCES})\n"
    assert anchor in text
    changed = (
        "if(CMAKE_CROSSCOMPILING)\n"
        "    list(APPEND MECHSIM_FW_GANTRY_SOURCES ${MECHSIM_FW_APP_ROOT}/gantry/target_only.c)\n"
        "    list(REMOVE_ITEM MECHSIM_FW_WARNINGS -Wsign-conversion)\n"
        "endif()\n" + anchor
    )
    (tree / "CMakeLists.txt").write_text(text.replace(anchor, changed), encoding="utf-8")
    ours = configured(tree, "host", tmp_path / "host")
    target = configured(tree, "arm-none-eabi", tmp_path / "arm")
    assert source_differences(ours, target) == ["mechsim_fw_gantry: only in one preset ['app/gantry/target_only.c']"]
    assert warning_differences(ours, target) == [
        f"{app}: {source}: only in one preset ['-Wsign-conversion']"
        for app, source in (
            ("mechsim_fw_arm", "app/arm/arm.c"),
            ("mechsim_fw_gantry", "app/gantry/gantry.c"),
            ("mechsim_fw_gantry", "app/gantry/imu.c"),
        )
    ]
