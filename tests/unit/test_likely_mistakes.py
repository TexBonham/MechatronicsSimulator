"""What `validate` warns of and does not refuse (DES-061): planted mistakes with their lines and with what a run makes
of each, designs and cases that must give no line, where a line is told, and that nothing of it is stored."""

from __future__ import annotations

import copy
import hashlib
import io
import shutil
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest
from ruamel.yaml import YAML

from mechsim.builder import build, likely_mistakes
from mechsim.builder.likely_mistakes import CHECK_FAILED, WARNING, design_warnings, start_warnings
from mechsim.builder.preflight import design_problems
from mechsim.cli import EXIT_FAIL, EXIT_PASS, main
from mechsim.design.schema import design_materials, design_registry, load_design
from mechsim.facade.service import Facade, RunResultSummary, default_services
from mechsim.library.registry import default_registry
from mechsim.record.reader import RecordArchiveReader
from mechsim.testing.runner import joint_starts, prepare
from tests.unit.test_preflight import (
    ARM,
    GANTRY,
    PASSES,
    Data,
    _cases_of,
    _component,
    _joint,
    _leave,
    _load,
    _run_error,
    _wire,
    _without_consumer,
    _without_wire,
    _write,
    own_builds,
)

ROOT = Path(__file__).resolve().parents[2]
LIFT = ROOT / "tests" / "fixtures" / "lift"
LIFT_DATA: Data = YAML(typ="safe").load((LIFT / "design.yaml").read_text(encoding="utf-8"))
LIFT_CASE: Data = YAML(typ="safe").load((LIFT / "cases" / "M1.yaml").read_text(encoding="utf-8"))
PLACED = "it changes at {} rad, and joint 'shoulder' goes from -1.75 rad to 1.75 rad"

Edit = Callable[[Data], None]


def _warnings(data: Data, folder: Path) -> list[str]:
    """But for those the gantry has as it is shipped."""
    design = _load(data, folder)
    shipped = {f"{axis}_max_switch" for axis in ("x", "y", "lift") if data["name"] == "gantry"}
    lines = design_warnings(design, default_registry())
    return [line for line in lines if not any(f"'{name}'" in line for name in shipped)]


def _bound(data: Data, signal: str, **changes: str) -> None:
    next(item for item in data["pin_bindings"] if item["signal"] == signal).update(changes)


def _unpowered(data: Data, name: str, pin: str) -> None:
    _without_wire(data, "logic_psu.v_out", f"{name}.{pin}")
    _without_consumer(data, "logic", name)


def _switch(data: Data, position: str, above: bool) -> None:
    _component(data, "shoulder_home")["senses"].update(position=position, actuate_above=above)


# ===== Planted mistakes =================================================


PLANTED: dict[str, tuple[Data, Edit, tuple[str, ...]]] = {}


def _planted(*lines: str, base: Data = ARM) -> Callable[[Edit], Edit]:
    def keep(edit: Edit) -> Edit:
        PLANTED[edit.__name__.removeprefix("_")] = (base, edit, lines)
        return edit

    return keep


BOTH_COILS = (
    "wire 'shoulder_driver.coil_a' to 'shoulder_motor.coil_a' and 'shoulder_driver.coil_b' to 'shoulder_motor.coil_b'"
)


@_planted("motor 'shoulder_motor': no wire reaches its 'coil_b', and a run turns it as if one did: " + BOTH_COILS)
def _one_coil(data: Data) -> None:
    PASSES["one_coil_wired"](data)


@_planted("motor 'shoulder_motor': no wire reaches its 'coil_a', and a run turns it as if one did: " + BOTH_COILS)
def _one_coil_and_the_wrong_one(data: Data) -> None:
    for coil in ("coil_a", "coil_b"):
        _without_wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")
    _wire(data, "shoulder_driver.coil_a", "shoulder_motor.coil_b")


@_planted(
    "motor 'shoulder_motor': its coils are crossed, and a run turns it as if they were not, where the real motor turns "
    "the other way: " + BOTH_COILS
)
def _crossed(data: Data) -> None:
    PASSES["coils_crossed"](data)


@_planted(
    "driver 'shoulder_driver': its 'shoulder_driver.step' is bound in mode digital_output, which makes no pulses: the "
    "firmware's 'step_count' does not reach it, and it takes one pulse in each tick the pin is high: bind it to a pin "
    "with mode pulse_output"
)
def _step_as_a_level(data: Data) -> None:
    PASSES["step_bound_as_a_level"](data)


def _no_supply(label: str, name: str, pin: str, ground: str) -> str:
    return (
        f"{label} '{name}': no supply reaches its pin '{pin}', and it reads in a run as if one did: wire a supply's "
        f"power pin to '{name}.{pin}' and its ground to '{name}.{ground}' under 'wiring', and add '{name}' to that "
        "rail's 'consumers' under 'power.rails'"
    )


@_planted(_no_supply("encoder", "shoulder_encoder", "vcc", "gnd"))
def _encoder_without_power(data: Data) -> None:
    _unpowered(data, "shoulder_encoder", "vcc")


@_planted(_no_supply("IMU", "imu", "vcc", "ground"), base=GANTRY)
def _imu_without_power_and_ground(data: Data) -> None:
    """One mistake and one line: the line names both wires."""
    _unpowered(data, "imu", "vcc")
    _without_wire(data, "logic_psu.gnd", "imu.ground")


@_planted(
    _no_supply("load cell", "load_cell", "excitation", "ground"),
    _no_supply("amplifier", "load_amp", "vcc", "ground"),
    base=GANTRY,
)
def _weighing_without_power(data: Data) -> None:
    _unpowered(data, "load_cell", "excitation")
    _unpowered(data, "load_amp", "vcc")


@_planted(
    "IMU 'imu': it is on no bus, so the firmware cannot read it, and a run goes on without it: list it under "
    "'devices' of a bus under 'buses', with its address",
    base=GANTRY,
)
def _imu_on_no_bus(data: Data) -> None:
    data["buses"] = []


@_planted(
    "amplifier 'load_amp': it has no lines to the controller, so the firmware cannot read it, and a run goes on "
    "without it: list it under 'frame_devices' with its 'channel', its 'pins' (clock and data) and a 'data_rate'",
    base=GANTRY,
)
def _amplifier_without_lines(data: Data) -> None:
    data["frame_devices"] = []


@_planted(
    "driver 'shoulder_driver': no wire on its ground pin 'gnd', and a run powers it all the same: wire "
    "'motor_supply.gnd' to 'shoulder_driver.gnd' under 'wiring'",
    "encoder 'elbow_encoder': no wire on its ground pin 'gnd', and a run powers it all the same: wire "
    "'logic_psu.gnd' to 'elbow_encoder.gnd' under 'wiring'",
    "brake 'elbow_brake': no wire on its ground pin 'ground', and a run powers it all the same: wire "
    "'motor_supply.gnd' to 'elbow_brake.ground' under 'wiring'",
    "watchdog 'watchdog': no wire on its ground pin 'gnd', and a run powers it all the same: wire 'motor_supply.gnd' "
    "to 'watchdog.gnd' under 'wiring'",
)
def _four_grounds_missing(data: Data) -> None:
    for wire in (
        ("motor_supply.gnd", "shoulder_driver.gnd"),
        ("logic_psu.gnd", "elbow_encoder.gnd"),
        ("motor_supply.gnd", "elbow_brake.ground"),
        ("motor_supply.gnd", "watchdog.gnd"),
    ):
        _without_wire(data, *wire)


INSIDE = "put its 'position' inside the {} limit by more than its resolution, 0.00174533 rad"


@_planted(
    f"limit switch 'shoulder_home': {PLACED.format('-1.8')}, so nothing presses it in a run: {INSIDE.format('lower')}"
)
def _switch_below_the_stop(data: Data) -> None:
    _switch(data, "-1.8 rad", False)


@_planted(
    f"limit switch 'shoulder_home': {PLACED.format('1.8')}, so nothing presses it in a run: {INSIDE.format('upper')}"
)
def _switch_above_the_stop(data: Data) -> None:
    _switch(data, "1.8 rad", True)


@_planted(
    f"limit switch 'shoulder_home': {PLACED.format('1.75')}, so nothing presses it in a run: " + INSIDE.format("upper")
)
def _switch_at_the_upper_stop(data: Data) -> None:
    """1.75 rad is no multiple of 0.1 degrees: the reading rounded down stays below it."""
    _switch(data, "1.75 rad", True)


@_planted(
    f"limit switch 'shoulder_home': {PLACED.format('1.8')}, so it reads pressed in a run wherever the joint is: put "
    "its 'position' inside the limits, and see that 'actuate_above' names the side that is to press it"
)
def _switch_pressed_everywhere(data: Data) -> None:
    _switch(data, "1.8 rad", False)


@_planted(
    f"limit switch 'shoulder_home': it reads pressed over 96 percent of the travel, since {PLACED.format('-1.6')}: "
    "write 'actuate_above: false' if the other side is to press it"
)
def _switch_of_the_wrong_side(data: Data) -> None:
    _switch(data, "-1.6 rad", True)


@_planted(
    "motor 'shoulder_motor': its 'overrides' set 'max_voltage', 'rated_current', which no run reads, so nothing the "
    "machine does changes with it: what a run reads of it is 'step_angle', 'holding_torque', 'rotor_inertia', "
    "'viscous_damping', the part's 'torque_speed_curve'",
    "driver 'shoulder_driver': its 'overrides' set 'max_output_current', which no run reads, so nothing the machine "
    "does changes with it: what a run reads of it is 'microsteps'",
)
def _currents_no_run_reads(data: Data) -> None:
    _component(data, "shoulder_motor")["overrides"] = {"rated_current": "1 A", "max_voltage": "12 V"}
    _component(data, "shoulder_driver")["overrides"] = {"max_output_current": "1 A"}


@_planted(
    "belt 'x_belt': its 'overrides' set 'max_tension', which no run reads, so nothing the machine does changes with "
    "it: what a run reads of it is 'ratio', 'efficiency', 'stiffness', 'backlash', 'damping_ratio', 'self_locking', "
    "'slip'",
    base=GANTRY,
)
def _belt_tension(data: Data) -> None:
    _component(data, "x_belt")["overrides"]["max_tension"] = "1 N"


@pytest.mark.req("DES-061", "DES-058")
@pytest.mark.parametrize("name", list(PLANTED))
def test_a_likely_mistake_is_a_line_and_the_design_runs(tmp_path: Path, name: str) -> None:
    base, edit, lines = PLANTED[name]
    data = copy.deepcopy(base)
    edit(data)
    assert _warnings(data, tmp_path) == list(lines)
    assert design_problems(_load(data, tmp_path), default_registry()) == []
    assert _run_error(data, tmp_path) is None


# ===== Designs without one ==============================================


SOUND: dict[str, tuple[Data, Edit]] = {}


def _sound(base: Data = ARM) -> Callable[[Edit], Edit]:
    def keep(edit: Edit) -> Edit:
        SOUND[edit.__name__.removeprefix("_")] = (base, edit)
        return edit

    return keep


@_sound()
def _a_ground_through_another_part(data: Data) -> None:
    _without_wire(data, "motor_supply.gnd", "elbow_driver.gnd")
    _wire(data, "shoulder_driver.gnd", "elbow_driver.gnd")


@_sound()
def _a_switch_at_the_lower_limit(data: Data) -> None:
    """The reading is rounded down, so a switch pressed below its position needs no travel past it."""
    _switch(data, "-1.75 rad", False)


@_sound()
def _a_switch_in_the_middle(data: Data) -> None:
    _switch(data, "0 rad", True)


@_sound()
def _a_switch_on_a_joint_without_stops(data: Data) -> None:
    del _joint(data, "shoulder")["angular"][0]["limits"]
    _switch(data, "-1.8 rad", True)


@_sound()
def _a_mass_and_a_value_a_run_reads(data: Data) -> None:
    _component(data, "shoulder_motor")["overrides"] = {"mass": "2 kg", "rotor_inertia": "300 g*cm**2"}


@_sound()
def _a_switch_without_its_common_wire(data: Data) -> None:
    """It is no powered part: its type has no supply pin."""
    assert not any(wire["destination"] == "shoulder_home.common" for wire in data["wiring"])


@_sound()
def _values_left_open(data: Data) -> None:
    _leave(data, _component(data, "shoulder_home")["senses"], "joint")
    data["open_parameters"].append({"name": "at", "dimension": "[angle]", "owed_by": "a case", "note": "test"})
    _component(data, "elbow_home")["senses"]["position"] = "${at}"


@_sound(GANTRY)
def _an_amplifier_read_by_a_converter(data: Data) -> None:
    data["frame_devices"] = []
    signal = {"name": "load_amp.out", "pin": "out", "direction": "emits"}
    _component(data, "load_amp")["signals"] = [signal]
    data["pin_bindings"].append({"signal": "load_amp.out", "pin": "PC0", "mode": "adc_input"})


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("name", list(SOUND))
def test_a_design_without_a_likely_mistake_has_no_line(tmp_path: Path, name: str) -> None:
    base, edit = SOUND[name]
    data = copy.deepcopy(base)
    edit(data)
    assert _warnings(data, tmp_path) == []


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("named", ["both", "the motor", "four"])
def test_coils_of_other_names_are_told_missing_and_crossed_only_where_the_names_tell(
    tmp_path: Path, named: str
) -> None:
    """Of a type of the user's own: with the same new names on both sides crossed coils show, with the motor's alone no
    name says which belongs to which, and of four coils no direction is claimed."""
    renamed = {"coil_a": "red", "coil_b": "blue"}
    data = copy.deepcopy(ARM)
    data["catalog"] = "parts"
    parts = tmp_path / "arm" / "parts"
    parts.mkdir(parents=True)
    for kind, name in (("stepper_behavioral", "shoulder_motor"), ("step_dir_driver", "shoulder_driver")):
        text = (ROOT / "mechsim" / "library" / "catalog" / f"{kind}.yaml").read_text(encoding="utf-8")
        own = YAML(typ="safe").load(text)
        own["types"][0]["name"] = f"my_{kind}"
        part = next(item for item in own["parts"] if item["name"] == _component(data, name)["part"])
        part.update(name=f"my_{part['name']}", type=f"my_{kind}")
        own["parts"] = [part]
        pins = own["types"][0]["electrical"]["pins"]
        for pin in list(pins):
            if pin["name"] in renamed and not (named == "the motor" and kind == "step_dir_driver"):
                pin["name"] = renamed[pin["name"]]
                if named == "four":
                    pins.append({**pin, "name": f"{pin['name']}_back"})
        with (parts / f"{kind}.yaml").open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(own, handle)
        _component(data, name).update(type=f"my_{kind}", part=part["name"])
    for coil in renamed:
        _without_wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")
    given = ["red", "blue"]
    if named == "the motor":
        given = ["coil_a", "coil_b"]
    wires = list(zip(given, ["blue", "red"], strict=True))
    right = list(zip(given, ["red", "blue"], strict=True))
    real = ", where the real motor turns the other way"
    if named == "four":
        wires += [("red_back", "red_back"), ("blue_back", "blue_back")]
        right += [("red_back", "red_back"), ("blue_back", "blue_back")]
        real = ""
    for source, target in wires:
        _wire(data, f"shoulder_driver.{source}", f"shoulder_motor.{target}")
    advice = " and ".join(f"'shoulder_driver.{out}' to 'shoulder_motor.{into}'" for out, into in right)
    crossed = [
        f"motor 'shoulder_motor': its coils are crossed, and a run turns it as if they were not{real}: wire {advice}"
    ]
    if named == "the motor":
        crossed = []
    assert _told_of(data, tmp_path) == crossed
    _without_wire(data, *(f"shoulder_{part}.{pin}" for part, pin in zip(("driver", "motor"), wires[0], strict=True)))
    missing = f"motor 'shoulder_motor': no wire reaches its 'blue', and a run turns it as if one did: wire {advice}"
    assert _told_of(data, tmp_path) == [missing]


def _told_of(data: Data, folder: Path) -> list[str]:
    design = _load(data, folder)
    return design_warnings(design, design_registry(design))


SHIPPED = sorted([*ROOT.glob("designs/*/design.yaml"), LIFT / "design.yaml"])
SHIPPED_CASES = sorted([*ROOT.glob("test_cases/*/*.yaml"), *LIFT.glob("cases/*.yaml")])


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("path", SHIPPED, ids=lambda path: path.parent.name)
def test_a_shipped_design_has_no_line_but_the_gantrys_three(path: Path) -> None:
    design = load_design(path, default_registry())
    expected: list[str] = []
    if path.parent.name == "gantry":
        # Known, for the gantry team's CAD to settle: each axis's far switch stands at the very end of its travel.
        expected = [
            f"limit switch '{axis}_max_switch': it changes at 0.5 m, and joint '{axis}_axis' goes from 0 m to 0.5 m, "
            "so the joint may stop before a run reads it pressed: put its 'position' inside the upper limit by more "
            "than its resolution, 0.0001 m"
            for axis in ("x", "y", "lift")
        ]
    assert design_warnings(design, design_registry(design)) == expected


@pytest.mark.req("DES-061")
def test_no_shipped_case_starts_on_a_switch() -> None:
    seen = 0
    for path in SHIPPED_CASES:
        if "criteria:" not in path.read_text(encoding="utf-8"):
            continue
        root = ROOT / "designs"
        if path.is_relative_to(LIFT):
            root = LIFT.parent
        prepared = prepare(path, designs_root=root)
        design = prepared.design
        assert start_warnings(design, design_registry(design), joint_starts(prepared.case)) == [], path
        seen += 1
    assert seen >= 34


@pytest.mark.req("DES-061")
def test_a_look_that_fails_is_a_line_beside_the_others(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """It refuses nothing: `validate` ends as for a valid design."""

    def broken(view: Any) -> Any:
        raise TypeError("a look of the test")

    data = copy.deepcopy(ARM)
    _crossed(data)
    monkeypatch.setattr(likely_mistakes, "_coils", broken)
    monkeypatch.setattr(likely_mistakes, "_steps", broken)
    _step_as_a_level(data)
    _encoder_without_power(data)
    failed = f"{CHECK_FAILED}TypeError: a look of the test"
    (_, _, (power,)) = PLANTED["encoder_without_power"]
    assert _warnings(data, tmp_path) == [failed, failed, power]
    path = _write(data, tmp_path)
    code, out, err = _call("validate", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == "".join(f"{path}: {WARNING}{line}\n" for line in (failed, failed, power)) + f"{path}: valid design\n"


def _call(*argv: object) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main([str(word) for word in argv], None, out, err)
    return code, out.getvalue(), err.getvalue()


# ===== Where a line is told =============================================


@pytest.mark.req("DES-061", "FAC-010")
def test_validate_warns_and_ends_with_0(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    _crossed(data)
    path = _write(data, tmp_path)
    (_, _, (line,)) = PLANTED["crossed"]
    code, out, err = _call("validate", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == f"{path}: warning: {line}\n{path}: valid design\n"
    (told,) = Facade(default_services()).validate(path).files
    assert (told.kind, told.errors, told.warnings) == ("design", [], [f"{path}: warning: {line}"])


@pytest.mark.req("DES-061", "FAC-010")
def test_a_refused_file_has_its_errors_and_no_warning(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    _crossed(data)
    del data["firmware"]["state_codes"]
    path = _write(data, tmp_path)
    (told,) = Facade(default_services()).validate(path).files
    assert len(told.errors) == 1
    assert told.warnings == []
    code, out, _ = _call("validate", path)
    assert (code, out) == (EXIT_FAIL, "")


@pytest.mark.req("DES-061", "FAC-010")
def test_a_warning_of_the_design_is_told_once_beside_its_file_and_by_a_case_alone(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    _crossed(data)
    path = _write(data, tmp_path)
    cases = _cases_of(data, tmp_path, ["", ""])
    (_, _, (line,)) = PLANTED["crossed"]
    of_file = f"{path}: warning: {line}"
    services = Facade(default_services())
    told = {file.path: file.warnings for file in services.validate(tmp_path, path).files}
    assert told == {str(path): [of_file], str(cases[0]): [], str(cases[1]): []}
    # Without the design's file among the paths the first of its cases tells it.
    code, out, err = _call("validate", *cases, "--design", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == f"{cases[0]}: warning: design 'arm': {line}\n{cases[0]}: valid case\n{cases[1]}: valid case\n"
    # The command joins what it found at each of its paths.
    code, out, err = _call("validate", cases[0], path, "--design", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == f"{cases[0]}: valid case\n{of_file}\n{path}: valid design\n"
    code, out, err = _call("validate", cases[0], "--design", path)
    assert (code, err) == (EXIT_PASS, "")
    assert out == f"{cases[0]}: warning: design 'arm': {line}\n{cases[0]}: valid case\n"


@pytest.mark.req("DES-061", "FAC-010")
def test_a_warning_a_case_brings_names_the_value(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    data["status"] = "draft"
    data["open_parameters"] = [{"name": "home_at", "dimension": "[angle]", "owed_by": "a case", "note": "test"}]
    _component(data, "shoulder_home")["senses"]["position"] = "${home_at}"
    path = _write(data, tmp_path)
    good, bad = _cases_of(data, tmp_path, ["parameters: {home_at: -1.6 rad}\n", "parameters: {home_at: -1.8 rad}\n"])
    (_, _, (line,)) = PLANTED["switch_below_the_stop"]
    told = {file.path: file.warnings for file in Facade(default_services()).validate(tmp_path, path).files}
    assert told == {
        str(path): [],
        str(good): [],
        str(bad): [f"{bad}: warning: design 'arm' with home_at = -1.8 rad: {line}"],
    }


STARTED = (
    "limit switch 'home_switch': it reads pressed from the start, with joint 'slide' at {}, since it is pressed below "
    "0 m: firmware that looks for it takes the place it starts from for the switch's: start the joint on the other "
    "side of it under 'initial_state.joints', or turn its 'actuate_above' round in the design"
)


def _lift(folder: Path, edit: Edit | None = None, case_edit: Edit | None = None) -> tuple[Path, Path]:
    """The lift with an edit of its design and one of its case, which ends once the carriage has been home."""
    root = folder / "lift"
    shutil.copytree(LIFT, root)
    data, case = copy.deepcopy(LIFT_DATA), copy.deepcopy(LIFT_CASE)
    case["end"] = {"at": "1.5 s", "max_duration": "1.5 s"}
    case["criteria"] = case["criteria"][1:2]
    if edit is not None:
        edit(data)
    if case_edit is not None:
        case_edit(case)
    for path, value in ((root / "design.yaml", data), (root / "cases" / "M1.yaml", case)):
        with path.open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(value, handle)
    return root / "design.yaml", root / "cases" / "M1.yaml"


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("start", "pressed"), [("0 mm", True), ("-5 mm", True), ("0.2 mm", False), ("${start_at}", False), (None, True)]
)
def test_a_case_that_starts_on_a_switch_has_a_line(tmp_path: Path, start: str | None, pressed: bool) -> None:
    """Of a joint the case does not name as well, which starts at 0; not of a start that is left to `--set`."""

    def place(case: Data) -> None:
        if start == "${start_at}":
            declared = {"name": "start_at", "dimension": "[length]", "owed_by": "the caller", "note": "test"}
            case["open_parameters"] = [declared]
        if start is None:
            case["initial_state"]["joints"] = []
        else:
            case["initial_state"]["joints"][0]["position"] = start

    design, case = _lift(tmp_path, None, place)
    told = Facade(default_services()).validate(tmp_path, design).files
    found = [line for file in told for line in file.warnings]
    expected: list[str] = []
    if pressed:
        shown = {"0 mm": "0 m", "-5 mm": "-0.005 m", None: "0 m"}[start]
        expected.append(f"{case}: warning: {STARTED.format(shown)}")
    assert found == expected


@pytest.mark.req("DES-061")
def test_a_switch_of_the_wrong_side_is_one_mistake_and_one_line(tmp_path: Path) -> None:
    """It is pressed from the start as well, which its place on the travel says already."""

    def turn(data: Data) -> None:
        _component(data, "home_switch")["senses"]["actuate_above"] = True

    design, case = _lift(tmp_path, turn)
    (told,) = Facade(default_services()).validate(case, design).files
    assert len(told.warnings) == 1
    assert told.warnings[0].startswith(
        f"{case}: warning: design 'lift': limit switch 'home_switch': it reads pressed over 97 percent of the travel"
    )


# ===== What a run makes of it ===========================================


@pytest.fixture(scope="module")
def as_it_is(tmp_path_factory: pytest.TempPathFactory) -> dict[str, str]:
    folder = tmp_path_factory.mktemp("lift")
    status, series, _ = _lift_run(folder)
    assert status == "pass"
    return series


def _lift_run(
    folder: Path, edit: Edit | None = None, case_edit: Edit | None = None, source: tuple[str, str] | None = None
) -> tuple[str, dict[str, str], RunResultSummary]:
    """The status, a digest of each recorded series and the answer of a run of the lift."""
    design, case = _lift(folder, edit, case_edit)
    if source is not None:
        path = design.parent / "firmware" / "lift.c"
        text = path.read_text(encoding="utf-8")
        assert text.count(source[0]) == 1
        path.write_text(text.replace(*source), encoding="utf-8")
    code, out, err = _call("channels", design)
    assert (code, err) == (EXIT_PASS, ""), out
    with own_builds():
        result = Facade(default_services()).run_case(case, design, out_dir=folder / "runs")
    assert result.archive is not None, result.report_text
    found: dict[str, str] = {}

    def keep(name: str, item: Any) -> None:
        if isinstance(item, h5py.Dataset) and not name.startswith("inputs/") and np.issubdtype(item.dtype, np.number):
            found[name] = hashlib.sha256(np.asarray(item[()]).tobytes()).hexdigest()

    with h5py.File(result.archive) as archive:
        archive.visititems(keep)
    assert len(found) > 40
    return result.status, found, result


def _crossed_lift(data: Data) -> None:
    data["wiring"] = [wire for wire in data["wiring"] if ".coil_" not in wire["source"]]
    _wire(data, "lift_driver.coil_a", "lift_motor.coil_b")
    _wire(data, "lift_driver.coil_b", "lift_motor.coil_a")


def _lift_without_a_coil_a_ground_and_with_values_of_no_use(data: Data) -> None:
    _without_wire(data, "lift_driver.coil_b", "lift_motor.coil_b")
    _without_wire(data, "motor_supply.gnd", "lift_driver.gnd")
    _component(data, "lift_motor")["overrides"] = {"rated_current": "0.2 A", "max_voltage": "5 V"}
    _component(data, "lift_belt")["overrides"] = {"max_tension": "1 N"}
    _component(data, "lift_driver")["overrides"] = {"max_output_current": "0.1 A"}


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("edit", "count"), [(_crossed_lift, 1), (_lift_without_a_coil_a_ground_and_with_values_of_no_use, 5)]
)
def test_a_run_does_not_see_the_coils_the_ground_and_the_values(
    tmp_path: Path, as_it_is: dict[str, str], edit: Edit, count: int
) -> None:
    """Every recorded series is the sound lift's, bit for bit."""
    status, series, result = _lift_run(tmp_path, edit)
    assert status == "pass"
    assert series == as_it_is
    assert len([note for note in result.notes if note.startswith(WARNING)]) == count


@pytest.mark.req("DES-061")
def test_an_encoder_counts_the_same_without_power(tmp_path: Path) -> None:
    def add(data: Data) -> None:
        signals = [{"name": f"scale.{pin}", "pin": pin, "direction": "emits"} for pin in ("channel_a", "channel_b")]
        data["components"].append(
            {"name": "scale", "type": "linear_encoder", "part": "linear_encoder_generic", "signals": signals}
            | {"mechanical": [{"mount": "flange", "body": "column"}], "senses": {"joint": "slide"}}
        )
        for signal, pin in zip(signals, ("PA15", "PB3"), strict=True):
            data["pin_bindings"].append({"signal": signal["name"], "pin": pin, "mode": "counter_input"})

    def powered(data: Data) -> None:
        add(data)
        _wire(data, "logic_supply.v_out", "scale.vcc")
        _wire(data, "logic_supply.gnd", "scale.gnd")
        next(rail for rail in data["power"]["rails"] if rail["name"] == "logic")["consumers"].append("scale")

    _, dead, result = _lift_run(tmp_path / "dead", add)
    _, live, _ = _lift_run(tmp_path / "live", powered)
    assert "signals/pins/scale.channel_a" in live
    assert dead == live
    assert any(note.startswith(f"{WARNING}encoder 'scale': no supply reaches its pin 'vcc'") for note in result.notes)


def _recorded(result: RunResultSummary, *references: str) -> list[list[float]]:
    assert result.archive is not None
    _, view = RecordArchiveReader().open(Path(result.archive))
    return [list(view.series(reference).values) for reference in references]


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("held_high", [False, True])
def test_a_step_signal_on_a_level_pin_takes_one_pulse_a_tick(tmp_path: Path, held_high: bool) -> None:
    """Nothing the firmware writes to `step_count` arrives; a level it holds is one pulse in each of the 1500 ticks but
    the first, whose outputs the layer has not taken yet."""

    def level(data: Data) -> None:
        next(item for item in data["pin_bindings"] if item["signal"] == "lift_driver.step").update(
            pin="PJ2", mode="digital_output"
        )

    source: tuple[str, str] | None = None
    expected = 0.0
    if held_high:
        last = "    outputs->state_code = g_state;\n"
        source = (last, f"    outputs->digital_out[MECHSIM_CH_LIFT_DRIVER_STEP] = MECHSIM_LEVEL_HIGH;\n{last}")
        expected = 1499.0
    _, _, result = _lift_run(tmp_path, level, source=source)
    (steps,) = _recorded(result, "signal:lift_driver.step")
    assert sum(steps) == expected


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("position", "warned", "reaches"),
    [
        ("-12 mm", "nothing presses it", False),
        ("-10 mm", "the joint may stop before", False),
        ("-9.9 mm", "", True),
    ],
)
def test_a_switch_at_or_beyond_the_stop_is_not_pressed(
    tmp_path: Path, position: str, warned: str, reaches: bool
) -> None:
    """The firmware goes on down for 40 mm where nothing stops it: the carriage lies on its stop by 1.6 s. At the very
    stop the lift's own numbers round the wrong way; a resolution inside it, no rounding matters."""

    def place(data: Data) -> None:
        _component(data, "home_switch")["senses"]["position"] = position

    def longer(case: Data) -> None:
        case["end"] = {"at": "1.7 s", "max_duration": "1.7 s"}

    _, _, result = _lift_run(tmp_path, place, longer)
    height, level = _recorded(result, "joint:slide.position", "signal:home_switch.out")
    assert (max(level) == 1.0) is reaches
    if not reaches:
        assert abs(min(height) + 0.01) < likely_mistakes.AT_THE_STOP
    told = [note for note in result.notes if note.startswith(WARNING)]
    assert len(told) == int(not reaches)
    assert all(warned in note for note in told)


@pytest.mark.req("DES-061", "SCO-008", "FAC-010")
def test_the_report_repeats_each_warning_and_nothing_stores_it(tmp_path: Path, as_it_is: dict[str, str]) -> None:
    """The design's and the case's, each a note of the text; the archive's own list of notes and the integrity results
    beside it are without them."""

    def turned(data: Data) -> None:
        _crossed_lift(data)

    def parked(case: Data) -> None:
        case["initial_state"]["joints"][0]["position"] = "0 mm"

    _, _, result = _lift_run(tmp_path, turned, parked)
    design = tmp_path / "lift" / "design.yaml"
    told = Facade(default_services()).validate(tmp_path / "lift" / "cases" / "M1.yaml", design).files[0].warnings
    lines = [line.split(": warning: ")[1].removeprefix("design 'lift': ") for line in told]
    assert len(lines) == 2
    assert [note for note in result.notes if "warning" in note] == [f"{WARNING}{line}" for line in lines]
    for line in lines:
        assert result.report_text.count(f"  note: warning: {line}\n") == 1
    assert result.archive is not None
    metadata, _ = RecordArchiveReader().open(Path(result.archive))
    assert not any("warning" in note for note in metadata.report.notes)
    beside = Path(result.archive).with_suffix(".integrity.json").read_text(encoding="utf-8")
    assert "warning" not in beside


# ===== The switch as the core reads it ==================================


@pytest.mark.req("DES-061", "SIG-009")
def test_a_joint_reads_at_zero_what_the_wiring_gives_the_core() -> None:
    from mechsim.testing.core_wiring import joint_places

    seen = 0
    for path in SHIPPED:
        design = load_design(path, default_registry())
        built = build(design, design_registry(design), design_materials(design), rigid_members=True)
        if built.physics is None:
            continue
        places, _ = joint_places(built.physics)
        for joint in design.joints:
            if joint.type in ("revolute", "prismatic"):
                assert likely_mistakes._reading_at_zero(joint) == (places[joint.name].offset or 0.0), joint.name
                seen += 1
    assert seen >= 12


# ===== The list of designs ==============================================


@pytest.mark.req("DES-061", "FAC-010")
def test_the_list_of_designs_has_the_warnings_of_those_a_run_takes(tmp_path: Path) -> None:
    sound, crossed, refused = (copy.deepcopy(ARM) for _ in range(3))
    crossed["name"], refused["name"] = "arm_b", "arm_c"
    for data in (crossed, refused):
        _crossed(data)
        data["firmware"]["application"] = "app"
    del refused["firmware"]["state_codes"]
    for data in (sound, crossed, refused):
        path = _write(data, tmp_path)
        (path.parent / "app").mkdir()
        (path.parent / "app" / "main.c").write_text("int unused;\n", encoding="utf-8")
    listed = Facade(replace(default_services(), designs_root=tmp_path)).list_designs().designs
    (_, _, (line,)) = PLANTED["crossed"]
    assert [(item.name, item.errors, item.warnings) for item in listed] == [
        ("arm", [], []),
        ("arm_b", [], [line]),
        ("arm_c", [], []),
    ]
