"""`designs/GUIDE.md` taken at its word (DES-058, DES-059, FAC-010, TST-027): its files put together from the page's own
code blocks in a folder outside the repository, its commands run in order, and each line of its table of mistakes
printed and the design refused by a run. The same machine without a folder of its own then takes the other ways a
firmware tree may name its application, and firmware that does not build."""

from __future__ import annotations

import io
import platform
import re
import shlex
import shutil
import tempfile
from collections.abc import Callable, Iterator
from pathlib import Path

import pytest

from mechsim.builder.preflight import builds_application, design_problems
from mechsim.cli import EXIT_ERROR, EXIT_PASS, main
from mechsim.design.chip import load_chip
from mechsim.design.schema import load_design
from mechsim.library.registry import default_registry
from mechsim.testing import core_wiring
from tests.unit.firmware_support import copy_tree

ROOT = Path(__file__).resolve().parents[2]
GUIDE = (ROOT / "designs" / "GUIDE.md").read_text(encoding="utf-8")
FENCED = re.compile(r"^```(\w+)\n(.*?)^```$", re.MULTILINE | re.DOTALL)
NAMED = re.compile(r"^`([^`\n]+)`:\n\n```\w+\n(.*?)^```$", re.MULTILINE | re.DOTALL)
ROW = re.compile(r"^\| `([^`]+)` \| [^|]+ \| [^|]+ \|$", re.MULTILINE)
FILES: dict[str, str] = dict(NAMED.findall(GUIDE))
DESIGN = "lever/design.yaml"
CASE = "lever/cases/L1.yaml"
SOURCE = "lever/firmware/lever.c"
HEADER = "lever/firmware/channels.h"
APPLICATION = "  application: firmware\n"


def _blocks(language: str) -> list[str]:
    return [text for kind, text in FENCED.findall(GUIDE) if kind == language]


def _commands() -> list[list[str]]:
    """The page's commands in order, each without its `uv run mechsim`."""
    lines = [shlex.split(line) for block in _blocks("sh") for line in block.splitlines()]
    assert all(words[:3] == ["uv", "run", "mechsim"] for words in lines)
    return [words[3:] for words in lines]


def _files_of(*roots: Path) -> dict[str, bytes]:
    """What a run could write into: every file below, but for what a build or an interpreter of another test leaves."""
    found: dict[str, bytes] = {}
    for root in roots:
        for path in sorted(root.rglob("*")):
            if path.is_file() and not {"build", "__pycache__"} & set(path.parts):
                found[path.as_posix()] = path.read_bytes()
    return found


@pytest.fixture(scope="module")
def machine(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Path]:
    """The guide's files in a folder `lever` outside the repository, beside the folder the commands are given from,
    which stands for the repository's: the shipped firmware tree is the one that builds."""
    root = tmp_path_factory.mktemp("guide")
    for path, text in FILES.items():
        (root / path).parent.mkdir(parents=True, exist_ok=True)
        (root / path).write_text(text, encoding="utf-8")
    (root / "simulator").mkdir()
    # Not below the test's folder: with CMake's own the path comes near the 260 characters a Windows compiler takes.
    builds = Path(tempfile.mkdtemp(prefix="fw-"))
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(root / "simulator")
        patch.setattr(core_wiring, "NATIVE_BUILD_DIR", builds)
        code, out, err = _call(next(words for words in _commands() if words[0] == "channels"))
        assert (code, err) == (EXIT_PASS, ""), out
        assert out == f"{Path('../lever/firmware/channels.h').as_posix()}: written, a new file\n"
        yield root
    shutil.rmtree(builds, ignore_errors=True)


def _call(argv: list[str]) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main(argv, None, out, err)
    return code, out.getvalue(), err.getvalue()


@pytest.mark.req("DES-058", "DES-059", "FW-072", "TST-031")
def test_the_guides_files_and_commands_take_an_empty_folder_to_a_pass(machine: Path) -> None:
    assert sorted(FILES) == [CASE, DESIGN, SOURCE]
    before = _files_of(*(ROOT / name for name in ("firmware", "board_interface", "designs", "test_cases")))
    commands = _commands()
    assert [words[0] for words in commands] == ["channels", "validate", "run", "suite", "suite"]
    said = ""
    for words in commands:
        code, out, err = _call(words)
        assert (code, err) == (EXIT_PASS, ""), f"{words}\n{out}{err}"
        said += out
    assert "Case L1: PASS" in said
    assert (machine / "lever" / "runs" / "L1-seed1.h5").is_file()
    assert "status: pass" in (machine / "lever" / "cases" / "baseline.yaml").read_text(encoding="utf-8")
    after = _files_of(*(ROOT / name for name in ("firmware", "board_interface", "designs", "test_cases")))
    assert after == before
    assert list((machine / "simulator").iterdir()) == []


def _dropped(*lines: str) -> Callable[[str], str]:
    def edit(text: str) -> str:
        for line in lines:
            assert text.count(line) == 1, line
            text = text.replace(line, "")
        return text

    return edit


def _changed(old: str, new: str) -> Callable[[str], str]:
    def edit(text: str) -> str:
        assert text.count(old) == 1, old
        return text.replace(old, new)

    return edit


def _no_power(text: str) -> str:
    return re.sub(r"^power:\n(?:  .*\n)+", "", text, flags=re.MULTILINE)


def _no_gear(text: str) -> str:
    return re.sub(r"^  - name: lever_gear\n(?:    .*\n)+", "", text, flags=re.MULTILINE)


VMOT = "  - {source: motor_supply.v_out, destination: lever_driver.vmot}\n"
COILS = tuple(
    f"  - {{source: lever_driver.{coil}, destination: lever_motor.{coil}}}\n" for coil in ("coil_a", "coil_b")
)
NO_CONSUMER = _changed("consumers: [lever_driver]", "consumers: []")
MISTAKES: dict[str, Callable[[str], str]] = {
    "power: missing": _no_power,
    "driver 'lever_driver': no supply": lambda text: NO_CONSUMER(_dropped(VMOT)(text)),
    "driver 'lever_driver': wired": NO_CONSUMER,
    "motor 'lever_motor': nothing": _dropped(*COILS),
    "motor 'lever_motor': no belt": _no_gear,
    "motor 'lever_motor': its shaft": _dropped("      - {mount: shaft, joint: motor_spin}\n"),
    "driver 'lever_driver': the controller": _dropped(
        "      - {name: lever_driver.enable, pin: enable, direction: consumes}\n",
        "  - {signal: lever_driver.enable, pin: PJ1, mode: digital_output}\n",
    ),
    "firmware.state_codes": _dropped("  state_codes: {1: turning, 2: done}\n"),
    "firmware.application: 'firmware' is no folder": _changed(APPLICATION, "  application: missing\n"),
    "firmware.application: 'firmware': no C file": _changed(APPLICATION, "  application: empty\n"),
    "firmware.path": _changed("  path: firmware\n", "  path: myfw\n"),
    "firmware: 'firmware/CMakeLists.txt'": _dropped(APPLICATION),
}


@pytest.mark.req("DES-058", "DES-059")
def test_every_line_of_the_table_of_mistakes_is_what_validate_prints_and_a_run_refuses(
    machine: Path, tmp_path: Path
) -> None:
    rows = ROW.findall(GUIDE)
    assert len(rows) == len(MISTAKES)
    folder = tmp_path / "lever"
    shutil.copytree(machine / "lever" / "firmware", folder / "firmware")
    (folder / "empty").mkdir()
    path = folder / "design.yaml"
    for row in rows:
        (edit,) = [edit for opening, edit in MISTAKES.items() if row.startswith(opening)]
        text = edit(FILES[DESIGN])
        path.write_text(text, encoding="utf-8")
        _call(["channels", str(path), "--out", str(folder / "firmware" / "channels.h")])
        lines = design_problems(load_design(path, default_registry()), default_registry())
        assert len(lines) == 1, lines
        named = re.sub(r"application: '(missing|empty)'", "application: 'firmware'", lines[0])
        assert named.startswith(row)
        code, out, _ = _call(["run", f"../{CASE}", "--design", str(path), "--out", str(tmp_path / "runs")])
        assert code == EXIT_ERROR, f"{row}: a run takes this\n{out}"


@pytest.mark.req("DES-058")
def test_the_paths_the_guide_names_exist() -> None:
    """Every path in the page that is not of the example itself."""
    named = set(re.findall(r"`((?:mechsim|firmware|chips|board_interface|tests|test_cases)/[\w./]*)`", GUIDE))
    assert len(named) >= 7
    missing = {path for path in named if "lever" not in path and not (ROOT / path).exists()}
    assert missing == set()


@pytest.mark.req("DES-058")
def test_the_pins_the_guide_names_have_the_mode_it_says() -> None:
    chip = load_chip(ROOT / "chips" / "stm32h7" / "chip.yaml")
    assert chip.emulation is not None
    modes = {pin.name: pin.modes for pin in chip.pins}
    section = GUIDE.split("## Sensors and other inputs")[1].split("\n## ")[0]
    pairs = re.findall(r"`(P[A-K]\d+)` and `(P[A-K]\d+)`", section)
    inputs = chip.emulation.channels["counter_input"]
    assert pairs == [(inputs[pair.a], inputs[pair.b]) for pair in chip.emulation.encoders]
    assert re.findall(r"`(P[A-K]\d+)` to `(P[A-K]\d+)`", section) == [("PK0", "PK7")]
    assert [name for name, held in modes.items() if "pulse_output" in held] == [f"PK{index}" for index in range(8)]


# ===== Other ways a tree names its application ==========================


ADD = "mechsim_fw_add_app(mechsim_fw_lever ${MECHSIM_FW_APP_ROOT}/lever/lever.c)\n"
AFTER = "mechsim_fw_add_app(mechsim_fw_arm ${MECHSIM_FW_APP_ROOT}/arm/arm.c)\n"


def _in_the_tree(machine: Path, root: Path) -> tuple[Path, Path]:
    """The machine without a folder of its own, its controller an application of a copy of the firmware tree, added by a
    line there (DES-040): the tree and the design file."""
    tree = copy_tree(root)
    shutil.copytree(machine / "lever" / "firmware", tree / "app" / "lever")
    lists = tree / "CMakeLists.txt"
    text = lists.read_text(encoding="utf-8")
    assert text.count(AFTER) == 1
    lists.write_text(text.replace(AFTER, AFTER + ADD), encoding="utf-8")
    design = root / "lever" / "design.yaml"
    design.parent.mkdir()
    design.write_text(_dropped(APPLICATION)(FILES[DESIGN]), encoding="utf-8")
    return tree, design


ADDS_START = (
    "function(mechsim_fw_add_design design)\n    mechsim_fw_add_app(mechsim_fw_${design} ${ARGN})\nendfunction()\n"
)
SHORT = "lever ${MECHSIM_FW_APP_ROOT}/lever/lever.c)\n"


def _a_function_of_its_own(tree: Path, text: str) -> str:
    return text.replace(ADD, f"{ADDS_START}mechsim_fw_add_design({SHORT}")


def _the_shipped_function_changed(tree: Path, text: str) -> str:
    start = text.index("function(mechsim_fw_add_app name)")
    end = text.index("endfunction()", start)
    body = text[start:end].replace("${name}", "mechsim_fw_${name}")
    return text[:start] + body + text[end:].replace("mechsim_fw_add_app(mechsim_fw_", "mechsim_fw_add_app(")


def _a_path_changed_after_it_is_set(tree: Path, text: str) -> str:
    (tree / "app" / "apps.cmake").write_text(ADD, encoding="utf-8")
    return text.replace(ADD, "set(APPS ${MECHSIM_FW_APP_ROOT}/apps)\nstring(APPEND APPS .cmake)\ninclude(${APPS})\n")


def _every_folder(tree: Path, text: str) -> str:
    return text.replace(
        ADD,
        "function(mechsim_fw_add_all)\n    file(GLOB found ${MECHSIM_FW_APP_ROOT}/lev*)\n    foreach(folder ${found})\n"
        "        get_filename_component(design ${folder} NAME)\n"
        "        mechsim_fw_add_app(mechsim_fw_${design} ${folder}/${design}.c)\n    endforeach()\nendfunction()\n"
        "mechsim_fw_add_all()\n",
    )


def _a_module_the_preset_finds(tree: Path, text: str) -> str:
    presets = tree / "CMakePresets.json"
    held = presets.read_text(encoding="utf-8")
    build_type = '"CMAKE_BUILD_TYPE": "Debug"'
    assert held.count(build_type) == 1
    folder = '"CMAKE_MODULE_PATH": "${sourceDir}/own"'
    presets.write_text(held.replace(build_type, f"{build_type}, {folder}"), encoding="utf-8")
    (tree / "own").mkdir()
    (tree / "own" / "Apps.cmake").write_text(f"{ADDS_START}mechsim_fw_add_design({SHORT}", encoding="utf-8")
    return text.replace(ADD, "include(Apps)\n")


def _after_a_hash_in_a_bracket(tree: Path, text: str) -> str:
    return text.replace(ADD, f"message(STATUS [==[ #[[ ]==])\n{ADD}message(STATUS [[ ]])\n")


@pytest.mark.req("DES-058", "DES-040")
@pytest.mark.parametrize(
    "form",
    [
        _a_function_of_its_own,
        _the_shipped_function_changed,
        _a_path_changed_after_it_is_set,
        pytest.param(_every_folder, marks=pytest.mark.long_run),
        pytest.param(_a_module_the_preset_finds, marks=pytest.mark.long_run),
        pytest.param(_after_a_hash_in_a_bracket, marks=pytest.mark.long_run),
    ],
)
def test_a_tree_that_builds_the_application_in_its_own_way_passes_and_runs(
    machine: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, form: Callable[[Path, str], str]
) -> None:
    tree, path = _in_the_tree(machine, tmp_path)
    lists = tree / "CMakeLists.txt"
    before = lists.read_text(encoding="utf-8")
    after = form(tree, before)
    assert after != before
    lists.write_text(after, encoding="utf-8")
    assert builds_application(tree, "mechsim_fw_lever")
    assert design_problems(load_design(path, default_registry()), default_registry(), tmp_path) == []
    monkeypatch.setattr(core_wiring, "ROOT", tmp_path)
    code, out, err = _call(["run", f"../{CASE}", "--design", str(path), "--out", str(tmp_path / "runs")])
    assert (code, err) == (EXIT_PASS, ""), out


# ===== Firmware that does not build =====================================


@pytest.mark.req("TST-027")
@pytest.mark.parametrize(
    ("mode", "wrong", "said"),
    [
        ("native", "#error not written yet\n", "firmware host build failed"),
        pytest.param(
            "emulated",
            "#ifdef __arm__\n#error not written yet\n#endif\n",
            "target firmware build failed",
            marks=pytest.mark.skipif(platform.system() != "Linux", reason="emulated mode: Linux only (ADR 0019)"),
        ),
    ],
)
def test_firmware_that_does_not_compile_leaves_the_baseline_as_it_is(
    machine: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mode: str, wrong: str, said: str
) -> None:
    """The error the runner itself makes: found before the run for the host, and in it for the chip, whose compiler
    alone sees the second mistake."""
    shutil.copytree(machine / "lever" / "firmware", tmp_path / "lever" / "firmware")
    (tmp_path / DESIGN).write_text(FILES[DESIGN], encoding="utf-8")
    (tmp_path / SOURCE).write_text(wrong + FILES[SOURCE], encoding="utf-8")
    suite = tmp_path / "cases"
    suite.mkdir()
    (suite / "L1.yaml").write_text(
        FILES[CASE].replace("controller_mode: native", f"controller_mode: {mode}"), encoding="utf-8"
    )
    baseline = tmp_path / "next.yaml"
    # Any path does: the chip's image is built before Renode is started.
    monkeypatch.setenv("MECHSIM_RENODE_PATH", str(tmp_path / "renode"))
    argv = ["suite", str(suite), "--design", str(tmp_path / DESIGN), "--out", str(tmp_path / "runs")]
    code, out, err = _call([*argv, "--write-baseline", str(baseline)])
    assert code == EXIT_ERROR
    assert err.startswith(f"--write-baseline: nothing written: L1 did not run: its design does not build: {said}: "), (
        out
    )
    assert not baseline.exists()


@pytest.mark.req("TST-027")
def test_a_state_the_design_does_not_name_leaves_the_baseline_as_it_is(machine: Path, tmp_path: Path) -> None:
    """The run alone finds it: the firmware reports 1, and the design names other numbers."""
    named = re.search(r"state_codes: *\{([^}]*)\}", FILES[DESIGN])
    assert named is not None
    assert "1:" in named.group(1)
    design = tmp_path / DESIGN
    shutil.copytree(machine / "lever" / "firmware", design.parent / "firmware")
    design.write_text(FILES[DESIGN].replace(named.group(1), named.group(1).replace("1:", "7:")), encoding="utf-8")
    suite = design.parent / "cases"
    suite.mkdir()
    (suite / "L1.yaml").write_text(FILES[CASE], encoding="utf-8")
    baseline = tmp_path / "next.yaml"
    code, out, err = _call(["validate", str(design)])
    assert (code, err) == (EXIT_PASS, ""), out
    argv = ["suite", str(suite), "--out", str(tmp_path / "runs"), "--write-baseline", str(baseline)]
    code, out, err = _call([*argv, "--design", str(design)])
    assert code == EXIT_ERROR
    assert err.startswith(
        "--write-baseline: nothing written: L1 did not run: its design does not fit its firmware or chip: "
        "firmware state code 1 has no name in firmware.state_codes"
    ), out
    assert not baseline.exists()
