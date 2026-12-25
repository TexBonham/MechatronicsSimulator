"""`designs/GUIDE.md` taken at its word (DES-058, DES-059, FAC-010, TST-027): its files put together from the page's own
code blocks in a folder outside the repository, its commands run in order, and each line of its table of mistakes
printed and the design refused by a run. The same machine then takes a firmware tree of another place, and firmware that
does not build. What the page says of a joint that slides, of a held part and of what a criterion can read is compared
with the lift of ACC-055, `tests/fixtures/lift/`, and the schema."""

from __future__ import annotations

import io
import json
import platform
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Callable, Iterator
from pathlib import Path
from typing import Any

import pytest

from mechsim.builder.preflight import design_problems
from mechsim.cli import EXIT_ERROR, EXIT_FAIL, EXIT_PASS, main
from mechsim.design.chip import load_chip
from mechsim.design.schema import load_design, yaml_loader
from mechsim.library.registry import default_registry
from mechsim.record.reader import RecordArchiveReader
from mechsim.testing import core_wiring
from mechsim.testing.schema import QUANTITY_REF_PATTERN
from tests.unit.firmware_support import copy_tree

ROOT = Path(__file__).resolve().parents[2]
GUIDE = (ROOT / "designs" / "GUIDE.md").read_text(encoding="utf-8")
LIFT = ROOT / "tests" / "fixtures" / "lift"
FENCED = re.compile(r"^```(\w+)\n(.*?)^```$", re.MULTILINE | re.DOTALL)
NAMED = re.compile(r"^`([^`\n]+)`:\n\n```\w+\n(.*?)^```$", re.MULTILINE | re.DOTALL)
ROW = re.compile(r"^\| `([^`]+)` \| [^|]+ \| [^|]+ \|$", re.MULTILINE)
QUANTITY = re.compile(r"^\| `(\w+)` \| `([^`]+)` \| ([^|]+) \| [^|]+ \|$", re.MULTILINE)
FILES: dict[str, str] = dict(NAMED.findall(GUIDE))
DESIGN = "lever/design.yaml"
CASE = "lever/cases/L1.yaml"
SOURCE = "lever/firmware/lever.c"
HEADER = "lever/firmware/channels.h"
APPLICATION = "  application: firmware\n"


def _section(title: str) -> str:
    return GUIDE.split(f"\n## {title}\n")[1].split("\n## ")[0]


def _write_case(path: Path, case: Any) -> None:
    with path.open("w", encoding="utf-8") as handle:
        yaml_loader().dump(case, handle)


def _blocks(language: str) -> list[str]:
    return [text for kind, text in FENCED.findall(GUIDE) if kind == language]


def _blocks_of(title: str, language: str = "yaml") -> list[str]:
    return [text for kind, text in FENCED.findall(_section(title)) if kind == language]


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
    _in_full(machine, said)
    assert (machine / "lever" / "runs" / "L1-seed1.h5").is_file()
    assert "status: pass" in (machine / "lever" / "cases" / "baseline.yaml").read_text(encoding="utf-8")
    after = _files_of(*(ROOT / name for name in ("firmware", "board_interface", "designs", "test_cases")))
    assert after == before
    assert list((machine / "simulator").iterdir()) == []


def _in_full(machine: Path, said: str) -> None:
    """What the page says of the `approximation:` lines, on the lever's own report (SCO-013, brief M9-L2)."""
    assert "ringing dies out too soon" in said
    assert "compare a run with `physics: {substeps: " in said
    assert "\n  so in every run of a machine with these parts:\n" in said
    (command,) = [shlex.split(line) for block in _blocks("bash") for line in block.splitlines()]
    assert command[:4] == ["uv", "run", "python", "-c"]
    full = subprocess.run([sys.executable, *command[3:]], cwd=machine / "simulator", capture_output=True, text=True)
    assert full.returncode == 0, full.stderr
    read, _ = RecordArchiveReader().open(machine / "lever" / "runs" / "L1-seed1.h5")
    assert full.stdout.splitlines() == list(read.report.approximations)
    assert "unresolved at this step" in full.stdout
    (replay,) = re.findall(r"`uv run mechsim (replay [^`]+)`", GUIDE)
    assert _call(shlex.split(replay))[0] == EXIT_PASS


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
    "firmware: 'firmware/CMakeLists.txt'": _dropped(APPLICATION),
}


@pytest.mark.req("DES-058", "DES-059")
def test_every_line_of_the_table_of_mistakes_is_what_validate_prints_and_a_run_refuses(
    machine: Path, tmp_path: Path
) -> None:
    rows = ROW.findall(_section("Common mistakes").split(WARNS)[0])
    assert len(rows) == len(MISTAKES)
    folder = tmp_path / "lever"
    shutil.copytree(machine / "lever" / "firmware", folder / "firmware")
    path = folder / "design.yaml"
    for row in rows:
        (edit,) = [edit for opening, edit in MISTAKES.items() if row.startswith(opening)]
        text = edit(FILES[DESIGN])
        path.write_text(text, encoding="utf-8")
        _call(["channels", str(path), "--out", str(folder / "firmware" / "channels.h")])
        lines = design_problems(load_design(path, default_registry()), default_registry())
        assert len(lines) == 1, lines
        named = lines[0].replace("application: 'missing'", "application: 'firmware'")
        assert named.startswith(row)
        code, out, _ = _call(["run", f"../{CASE}", "--design", str(path), "--out", str(tmp_path / "runs")])
        assert code == EXIT_ERROR, f"{row}: a run takes this\n{out}"


SPUN = "    angular:\n      - {friction: 0 N*m, damping: 0 N*m*s/rad, backlash: 0 rad}\ncomponents:\n"
STOPPED = SPUN.replace("{friction", "{limits: {lower: -1 rad, upper: 2 rad}, friction")


def _sensor(kind: str, part: str, pins: dict[str, str], mode: str, senses: str) -> Callable[[str], str]:
    """A sensor of the lever's joint, which has end stops then, its signals on pins of the chip and no other wire."""
    name = {"incremental_encoder": "lever_encoder", "rotary_limit_switch": "home_switch"}[kind]
    signals = ", ".join(f"{{name: {name}.{pin}, pin: {pin}, direction: emits}}" for pin in pins)
    entry = f"  - {{name: {name}, type: {kind}, part: {part}, signals: [{signals}], senses: {senses}}}\n"
    bound = "".join(f"  - {{signal: {name}.{pin}, pin: {place}, mode: {mode}}}\n" for pin, place in pins.items())

    def edit(text: str) -> str:
        text = _changed(SPUN, STOPPED + entry)(text)
        return _changed("pin_bindings:\n", f"pin_bindings:\n{bound}")(text)

    return edit


def _home_switch(position: str, above: str) -> Callable[[str], str]:
    senses = f"{{joint: lever_joint, position: {position}, actuate_above: {above}}}"
    return _sensor("rotary_limit_switch", "rotary_microswitch_generic", {"out": "PF0"}, "digital_input", senses)


WARNS = "| `validate` warns"
WARNED: dict[str, Callable[[str], str]] = {
    "motor 'lever_motor': no wire": _dropped(COILS[1]),
    "driver 'lever_driver': its 'lever_driver.step'": _changed(
        "pin: PK0, mode: pulse_output", "pin: PJ2, mode: digital_output"
    ),
    "encoder 'lever_encoder': no supply": _sensor(
        "incremental_encoder",
        "encoder_600ppr_generic",
        {"channel_a": "PA15", "channel_b": "PB3"},
        "counter_input",
        "{joint: lever_joint}",
    ),
    "limit switch 'home_switch': it changes at": _home_switch("-1.1 rad", "false"),
    "limit switch 'home_switch': it reads pressed over": _home_switch("-0.9 rad", "true"),
}


@pytest.mark.req("DES-061")
def test_every_line_of_the_table_of_warnings_is_what_validate_prints_and_a_run_repeats(
    machine: Path, tmp_path: Path
) -> None:
    rows = ROW.findall(_section("Common mistakes").split(WARNS)[1])
    assert len(rows) == len(WARNED)
    folder = tmp_path / "lever"
    shutil.copytree(machine / "lever" / "firmware", folder / "firmware")
    path = folder / "design.yaml"
    for row in rows:
        (edit,) = [edit for opening, edit in WARNED.items() if row.startswith(opening)]
        path.write_text(edit(FILES[DESIGN]), encoding="utf-8")
        _call(["channels", str(path)])
        code, out, err = _call(["validate", str(path)])
        assert (code, err) == (EXIT_PASS, ""), row
        (line, valid) = out.splitlines()
        assert line.startswith(f"{path}: warning: {row}")
        assert valid == f"{path}: valid design"
        code, out, _ = _call(["run", f"../{CASE}", "--design", str(path), "--out", str(tmp_path / "runs")])
        expected = EXIT_PASS
        if "lever_driver.step" in row:
            expected = EXIT_FAIL
        assert code == expected, out
        # The lever starts at 0, where a switch of the wrong side is pressed: the case's own line.
        warned = 1
        if "reads pressed over" in row:
            warned = 2
        assert out.count("note: warning: ") == warned
        assert f"  note: {line.removeprefix(f'{path}: ')}\n" in out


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
    section = _section("Sensors and other inputs")
    pairs = re.findall(r"`(P[A-K]\d+)` and `(P[A-K]\d+)`", section)
    inputs = chip.emulation.channels["counter_input"]
    assert pairs == [(inputs[pair.a], inputs[pair.b]) for pair in chip.emulation.encoders]
    assert re.findall(r"`(P[A-K]\d+)` to `(P[A-K]\d+)`", section) == [("PK0", "PK7")]
    assert [name for name, held in modes.items() if "pulse_output" in held] == [f"PK{index}" for index in range(8)]


# ===== The lift's lines and what a criterion reads =======================


@pytest.mark.req("DES-058")
def test_the_lines_of_the_sliding_joint_and_the_held_part_are_the_lifts() -> None:
    told = yaml_loader().load(_blocks_of("A joint that slides, and a part to hold")[0])
    design = yaml_loader().load((LIFT / "design.yaml").read_text(encoding="utf-8"))
    case = yaml_loader().load((LIFT / "cases" / "M1.yaml").read_text(encoding="utf-8"))
    assert sorted(told) == ["components", "initial_state", "joints"]
    for part in ("joints", "components"):
        assert len(told[part]) == 1
        assert told[part][0] in design[part]
    assert told["initial_state"]["payload"] == case["initial_state"]["payload"]


@pytest.mark.req("DES-058", "SCO-014", "INT-039", "TST-005")
def test_the_guides_line_for_a_tools_load_fails_the_lift_with_a_part_too_heavy_for_its_gripper(tmp_path: Path) -> None:
    """The line as the page has it, beside the lift's own criteria: 0.5 kg passes at the gripper's 1 kg, 1.5 kg fails by
    the number `<run>.integrity.json` holds, and `validate` refuses it once `integrity.yaml` does not list the check."""
    shutil.copytree(LIFT, tmp_path / "lift")
    path = tmp_path / "lift" / "cases" / "M1.yaml"
    config = tmp_path / "lift" / "integrity.yaml"
    case = yaml_loader().load(path.read_text(encoding="utf-8"))
    (_, line) = _blocks_of("A joint that slides, and a part to hold")
    # The load is largest 13 ms after the start, before the belt carries it.
    case["end"] = {"at": "0.1 s", "max_duration": "0.1 s"}
    design = ["--design", str(tmp_path / "lift" / "design.yaml")]
    for mass, status, code in ((0.5, "pass", EXIT_PASS), (1.5, "fail", EXIT_FAIL)):
        case["initial_state"]["payload"]["mass"] = f"{mass} kg"
        case["criteria"] = yaml_loader().load(line)
        _write_case(path, case)
        assert _call(["validate", str(path), *design])[0] == EXIT_PASS
        runs = tmp_path / f"runs{mass}"
        found, out, _ = _call(["run", str(path), *design, "--out", str(runs)])
        assert found == code, out
        written = json.loads((runs / "M1-seed1.integrity.json").read_text(encoding="utf-8"))
        ((row,),) = [check["rows"] for check in written["checks"] if check["check"] == "rating"]
        print(f"{mass} kg: {row['value']!r} kg at {row['time']} s")
        assert f"  {status}  gripper_holds_it: measured {row['value']:.12g} kg; limit maximum at_most 1 kg" in out, out
        assert mass < row["value"]
    config.write_text("schema_version: 1\nchecks: [{check: strength}]\n", encoding="utf-8")
    refused, _, told = _call(["validate", str(path), *design])
    assert refused == EXIT_FAIL
    assert "criteria[0].quantity: 'rated_load:gripper' needs `checks: [{check: rating}]` in integrity.yaml" in told


@pytest.mark.req("DES-058", "TST-005")
def test_the_quantities_the_guide_lists_are_the_schemas_own() -> None:
    rows = QUANTITY.findall(_section("The case"))
    kinds = [kind for kind, _, _ in rows]
    assert len(set(kinds)) == len(kinds)
    assert set(kinds) == set(re.findall(r"[(|]([a-z_]+):", QUANTITY_REF_PATTERN))
    for kind, example, _ in rows:
        assert example.startswith(f"{kind}:")
        assert re.fullmatch(QUANTITY_REF_PATTERN, example) is not None, example


@pytest.mark.req("DES-058", "SCO-020")
def test_the_guides_examples_read_what_it_says_in_the_lift(tmp_path: Path) -> None:
    """Each example of the lift's own names as a criterion of its case, which ends a second after the lift has come to
    rest: measured in the unit the page gives; `state` alone is refused, as the page says."""
    shutil.copytree(LIFT, tmp_path / "lift")
    path = tmp_path / "lift" / "cases" / "M1.yaml"
    case = yaml_loader().load(path.read_text(encoding="utf-8"))
    case["end"] = {"at": "4.5 s", "max_duration": "4.5 s"}
    rows = [
        row for row in QUANTITY.findall(_section("The case")) if row[0] not in ("fault", "deflection", "safety_factor")
    ]
    case["criteria"] = [
        {"name": kind, "check": "value", "quantity": example, "statistic": "final", "comparison": "at_least"}
        | {"limit": f"-1000 {unit}".removesuffix(" none").removesuffix(" 1").replace("N m", "N*m")}
        for kind, example, unit in rows
    ]
    design = ["--design", str(tmp_path / "lift" / "design.yaml")]
    _write_case(path, case)
    code, _, told = _call(["validate", str(path), *design])
    assert code == EXIT_FAIL
    (line,) = told.splitlines()
    assert "'state:holding' is an event, not a series: write `check: event`" in line
    case["criteria"] = [criterion for criterion in case["criteria"] if criterion["name"] != "state"]
    _write_case(path, case)
    code, out, _ = _call(["run", str(path), *design, "--out", str(tmp_path / "runs")])
    assert code == EXIT_PASS, out
    measured = dict(re.findall(r"^  pass  (\w+): measured [^ ;]+ ?([^;]*);", out, re.MULTILINE))
    assert measured == {kind: unit.removesuffix("none") for kind, _, unit in rows if kind != "state"}, out
    (rated,) = [text.strip() for kind, text in FENCED.findall(GUIDE) if kind == "text" and "INT-039" in text]
    assert f"  note: {rated}\n" in out


# ===== A firmware tree of another place =================================


ADD = "mechsim_fw_add_app(mechsim_fw_lever ${MECHSIM_FW_APP_ROOT}/lever/lever.c)\n"
AFTER = "mechsim_fw_add_app(mechsim_fw_arm ${MECHSIM_FW_APP_ROOT}/arm/arm.c)\n"


@pytest.mark.req("DES-058", "DES-040")
@pytest.mark.parametrize("added", [True, False], ids=["with the application", "without it"])
def test_another_trees_applications_are_asked_of_its_build(
    machine: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, added: bool
) -> None:
    """The machine without a folder of its own, its controller in a copy of the firmware tree under another name:
    `validate` passes both, and the run is the one that tells them apart."""
    tree = copy_tree(tmp_path).rename(tmp_path / "myfw")
    shutil.copytree(machine / "lever" / "firmware", tree / "app" / "lever")
    if added:
        lists = tree / "CMakeLists.txt"
        text = lists.read_text(encoding="utf-8")
        assert text.count(AFTER) == 1
        lists.write_text(text.replace(AFTER, AFTER + ADD), encoding="utf-8")
    path = tmp_path / DESIGN
    path.parent.mkdir()
    path.write_text(_changed("  path: firmware\n", "  path: myfw\n")(_dropped(APPLICATION)(FILES[DESIGN])), "utf-8")
    assert design_problems(load_design(path, default_registry()), default_registry(), tmp_path) == []
    monkeypatch.setattr(core_wiring, "ROOT", tmp_path)
    code, out, err = _call(["run", f"../{CASE}", "--design", str(path), "--out", str(tmp_path / "runs")])
    if added:
        assert (code, err) == (EXIT_PASS, ""), out
    else:
        assert code == EXIT_ERROR
        assert re.search(r"unknown target '?mechsim_fw_lever_native", out) is not None, out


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
    head = "--write-baseline: nothing written: L1 did not run: "
    assert err == f"{head}its design does not build, as its error in the report says\n", out
    assert f"{said}: " in out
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
    assert err == (
        "--write-baseline: nothing written: L1 did not run: its design does not fit its firmware or chip, as its error "
        "in the report says\n"
    ), out
    assert out.count("firmware state code 1 has no name in firmware.state_codes") == 1
    assert not baseline.exists()
