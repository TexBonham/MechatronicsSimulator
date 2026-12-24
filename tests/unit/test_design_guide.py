"""`designs/GUIDE.md` taken at its word (DES-058, FAC-010, TST-027): its files put together from the page's own code
blocks in a copy of the firmware tree, its commands run in order, and each line of its table of mistakes printed and the
design refused by a run. The same machine then takes the other ways a tree may name its application, and firmware that
does not build."""

from __future__ import annotations

import io
import platform
import re
import shlex
import shutil
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path

import pytest

from mechsim.builder import preflight
from mechsim.builder.preflight import builds_application, design_problems
from mechsim.cli import EXIT_ERROR, EXIT_PASS, main
from mechsim.design.chip import load_chip
from mechsim.design.schema import load_design
from mechsim.facade.service import FacadeServices, default_services
from mechsim.library.registry import default_registry
from mechsim.testing import core_wiring
from tests.unit.firmware_support import copy_tree

ROOT = Path(__file__).resolve().parents[2]
GUIDE = (ROOT / "designs" / "GUIDE.md").read_text(encoding="utf-8")
FENCED = re.compile(r"^```(\w+)\n(.*?)^```$", re.MULTILINE | re.DOTALL)
NAMED = re.compile(r"^`([^`\n]+)`:\n\n```\w+\n(.*?)^```$", re.MULTILINE | re.DOTALL)
ROW = re.compile(r"^\| `([^`]+)` \| [^|]+ \| [^|]+ \|$", re.MULTILINE)
FILES: dict[str, str] = dict(NAMED.findall(GUIDE))
DESIGN = "designs/lever/design.yaml"
CASE = "test_cases/lever/L1.yaml"
SOURCE = "firmware/app/lever/lever.c"


def _blocks(language: str) -> list[str]:
    return [text for kind, text in FENCED.findall(GUIDE) if kind == language]


@pytest.fixture(scope="module")
def machine(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Path]:
    """The guide's files in a folder laid out as the repository, its firmware a copy of the shipped tree with the
    guide's application and line added, and the simulator reading and building there."""
    root = tmp_path_factory.mktemp("guide")
    tree = copy_tree(root)
    for path, text in FILES.items():
        (root / path).parent.mkdir(parents=True, exist_ok=True)
        (root / path).write_text(text, encoding="utf-8")
    lists = tree / "CMakeLists.txt"
    after = "mechsim_fw_add_app(mechsim_fw_arm ${MECHSIM_FW_APP_ROOT}/arm/arm.c)\n"
    text = lists.read_text(encoding="utf-8")
    assert text.count(after) == 1
    (line,) = _blocks("cmake")
    lists.write_text(text.replace(after, after + line), encoding="utf-8")
    builds = tmp_path_factory.mktemp("builds")
    with pytest.MonkeyPatch.context() as patch:
        patch.chdir(root)
        patch.setattr(core_wiring, "ROOT", root)
        patch.setattr(preflight, "ROOT", root)
        patch.setattr(core_wiring, "NATIVE_BUILD_DIR", builds)
        (script,) = _blocks("python")
        exec(compile(script, "channels.py", "exec"), {})
        yield root
    shutil.rmtree(builds)


def _services(root: Path) -> FacadeServices:
    services = default_services()
    assert services.runner is not None
    designs = root / "designs"
    return replace(services, runner=replace(services.runner, designs_root=designs), designs_root=designs)


def _call(argv: list[str], root: Path) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main(argv, _services(root), out, err)
    return code, out.getvalue(), err.getvalue()


@pytest.mark.req("DES-058", "TST-031")
def test_the_guides_files_and_commands_take_an_empty_folder_to_a_pass(machine: Path) -> None:
    assert sorted(FILES) == [DESIGN, SOURCE, CASE]
    commands = [line for block in _blocks("sh") for line in block.splitlines()]
    assert [shlex.split(line)[3] for line in commands] == ["validate", "run", "suite", "suite"]
    said = ""
    for line in commands:
        words = shlex.split(line)
        assert words[:3] == ["uv", "run", "mechsim"]
        code, out, err = _call(words[3:], machine)
        assert (code, err) == (EXIT_PASS, ""), f"{line}\n{out}{err}"
        said += out
    assert "Case L1: PASS" in said
    assert (machine / "runs" / "L1-seed1.h5").is_file()
    assert "status: pass" in (machine / "test_cases" / "lever" / "baseline.yaml").read_text(encoding="utf-8")


@pytest.mark.req("DES-058")
def test_the_guides_example_leaves_the_repository_as_it_is(machine: Path) -> None:
    for path in (*FILES, "firmware/app/lever/channels.h"):
        assert (machine / path).is_file()
        assert not (ROOT / path).exists()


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
    "firmware.path": _changed("  path: firmware\n", "  path: myfw\n"),
}


@pytest.mark.req("DES-058")
def test_every_line_of_the_table_of_mistakes_is_what_validate_prints_and_a_run_refuses(
    machine: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    rows = ROW.findall(GUIDE)
    assert len(rows) == len(MISTAKES) + 1
    folder = tmp_path / "lever"
    folder.mkdir()
    unwritten = tmp_path / "root"
    # The copy leaves out the tests' folder, which the tree's CMakeLists.txt reads: a folder not found is no answer.
    tests = copy_tree(unwritten) / "tests"
    tests.mkdir()
    (tests / "CMakeLists.txt").write_text("", encoding="utf-8")
    for row in rows:
        root, edit = machine, next((edit for opening, edit in MISTAKES.items() if row.startswith(opening)), None)
        if edit is None:
            assert row.startswith("firmware: 'firmware/CMakeLists.txt'")
            root, edit = unwritten, str
        path = folder / "design.yaml"
        path.write_text(edit(FILES[DESIGN]), encoding="utf-8")
        lines = design_problems(load_design(path, default_registry()), default_registry(), root)
        assert len(lines) == 1, lines
        assert lines[0].startswith(row)
        with monkeypatch.context() as patch:
            patch.setattr(core_wiring, "ROOT", root)
            code, out, _ = _call(["run", CASE, "--design", str(path), "--out", str(tmp_path / "runs")], machine)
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
    for folder in ("firmware", "board_interface"):
        shutil.copytree(machine / folder, tmp_path / folder)
    tree = tmp_path / "firmware"
    lists = tree / "CMakeLists.txt"
    before = lists.read_text(encoding="utf-8")
    after = form(tree, before)
    assert after != before
    lists.write_text(after, encoding="utf-8")
    assert builds_application(tree, "mechsim_fw_lever")
    design = load_design(machine / DESIGN, default_registry())
    assert design_problems(design, default_registry(), tmp_path) == []
    monkeypatch.setattr(core_wiring, "ROOT", tmp_path)
    code, out, err = _call(["run", CASE, "--out", str(tmp_path / "runs")], machine)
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
    for folder in ("firmware", "board_interface"):
        shutil.copytree(machine / folder, tmp_path / folder)
    (tmp_path / SOURCE).write_text(wrong + FILES[SOURCE], encoding="utf-8")
    suite = tmp_path / "lever"
    suite.mkdir()
    (suite / "L1.yaml").write_text(
        FILES[CASE].replace("controller_mode: native", f"controller_mode: {mode}"), encoding="utf-8"
    )
    baseline = tmp_path / "next.yaml"
    monkeypatch.setattr(core_wiring, "ROOT", tmp_path)
    # Any path does: the chip's image is built before Renode is started.
    monkeypatch.setenv("MECHSIM_RENODE_PATH", str(tmp_path / "renode"))
    argv = ["suite", str(suite), "--out", str(tmp_path / "runs"), "--write-baseline", str(baseline)]
    code, out, err = _call(argv, machine)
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
    design = tmp_path / "designs" / "lever" / "design.yaml"
    design.parent.mkdir(parents=True)
    design.write_text(FILES[DESIGN].replace(named.group(1), named.group(1).replace("1:", "7:")), encoding="utf-8")
    suite = tmp_path / "test_cases" / "lever"
    suite.mkdir(parents=True)
    (suite / "L1.yaml").write_text(FILES[CASE], encoding="utf-8")
    baseline = tmp_path / "next.yaml"
    code, out, err = _call(["validate", str(design)], tmp_path)
    assert (code, err) == (EXIT_PASS, ""), out
    argv = ["suite", str(suite), "--out", str(tmp_path / "runs"), "--write-baseline", str(baseline)]
    code, out, err = _call([*argv, "--design", str(design)], tmp_path)
    assert code == EXIT_ERROR
    assert err.startswith(
        "--write-baseline: nothing written: L1 did not run: its design does not fit its firmware or chip: "
        "firmware state code 1 has no name in firmware.state_codes"
    ), out
    assert not baseline.exists()
