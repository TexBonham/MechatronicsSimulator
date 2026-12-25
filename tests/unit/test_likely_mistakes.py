"""What `validate` warns of and does not refuse (DES-061): planted mistakes with their lines and with what a run makes
of each, designs and cases that must give no line, where a line is told, and that nothing of it is stored."""

from __future__ import annotations

import copy
import hashlib
import io
import shutil
from collections.abc import Callable, Iterator, Mapping, Sequence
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
from mechsim.cli import EXIT_ERROR, EXIT_FAIL, EXIT_PASS, main
from mechsim.design.schema import design_materials, design_registry, load_design
from mechsim.facade.service import Facade, RunResultSummary, default_services
from mechsim.library.registry import default_registry
from mechsim.record.reader import RecordArchiveReader
from mechsim.testing.runner import joint_starts, prepare
from tests.unit.test_preflight import (
    ARM as SHIPPED_ARM,
)
from tests.unit.test_preflight import (
    GANTRY as SHIPPED_GANTRY,
)
from tests.unit.test_preflight import (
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


def without_shipped_lines(data: Data) -> Data:
    """A shipped machine whose drivers give their motors' current and whose parts ask for the voltage they get, so that
    a test sees the lines of its own mistake alone."""
    data = copy.deepcopy(data)
    for item in data["components"]:
        if item["type"] == "step_dir_driver":
            item.setdefault("overrides", {})["max_output_current"] = "3 A"
        if item["type"] in ("incremental_encoder", "linear_encoder", "load_cell_amplifier"):
            item.setdefault("overrides", {})["supply_voltage"] = "3.3 V"
    return data


ARM, GANTRY = without_shipped_lines(SHIPPED_ARM), without_shipped_lines(SHIPPED_GANTRY)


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
    "driver 'shoulder_driver': its 'overrides' set 'logic_voltage', which no run reads, so nothing the machine does "
    "changes with it: what a run reads of it is 'microsteps'",
)
def _currents_no_run_reads(data: Data) -> None:
    _component(data, "shoulder_motor")["overrides"] = {"rated_current": "1 A", "max_voltage": "12 V"}
    _component(data, "shoulder_driver")["overrides"] = {"max_output_current": "1 A", "logic_voltage": "5 V"}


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


def _lift_switch(data: Data, position: str, above: bool, normally_open: bool = True) -> None:
    switch = _component(data, "home_switch")
    switch["senses"].update(position=position, actuate_above=above)
    if not normally_open:
        switch["overrides"] = {"normally_open": False}


# Sound switches that read pressed over half of the lift's travel or more, from -10 mm to 290 mm (the stage review of
# this change): flags near the middle, zones, and a home switch that is read by its other level.
LIFT_SWITCHES: dict[str, tuple[str, bool, bool]] = {
    "a flag at the middle": ("140 mm", False, True),
    "a flag past the middle": ("150 mm", False, True),
    "a zone": ("100 mm", True, True),
    "a zone near the middle": ("139 mm", True, True),
    "just under nine tenths": ("20.1 mm", True, True),
    "started on, just over a tenth into the travel": ("20.1 mm", False, True),
    "an inverted home switch": ("0 mm", True, False),
}


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("name", list(LIFT_SWITCHES))
def test_a_flag_a_zone_and_an_inverted_switch_have_no_line(tmp_path: Path, name: str) -> None:
    """Nor of the case, which starts at 20 mm: on the flags."""
    position, above, normally_open = LIFT_SWITCHES[name]
    design, case = _lift(tmp_path, lambda data: _lift_switch(data, position, above, normally_open))
    (told,) = Facade(default_services()).validate(design).files
    assert (told.kind, told.errors, told.warnings) == ("design", [], [])
    (told,) = Facade(default_services()).validate(case, design).files
    assert (told.kind, told.errors, told.warnings) == ("case", [], [])


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(("position", "above"), [("19.9 mm", True), ("20 mm", True), ("260 mm", False)])
def test_a_switch_pressed_over_nine_tenths_of_the_travel_has_a_line(tmp_path: Path, position: str, above: bool) -> None:
    """To the stop at 290 mm, and from the one at -10 mm; nine tenths to the last bit as well, from either side."""
    design, _ = _lift(tmp_path, lambda data: _lift_switch(data, position, above))
    (told,) = Facade(default_services()).validate(design).files
    (line,) = told.warnings
    assert f"{design}: warning: limit switch 'home_switch': it reads pressed over 90 percent of the travel" in line


@pytest.mark.req("DES-061")
def test_a_case_that_starts_on_a_switch_a_tenth_into_the_travel_has_a_line(tmp_path: Path) -> None:
    design, case = _lift(tmp_path, lambda data: _lift_switch(data, "20 mm", False))
    (told,) = Facade(default_services()).validate(case, design).files
    (line,) = told.warnings
    assert "'home_switch': it reads pressed from the start, with joint 'slide' at 0.02 m" in line


@pytest.mark.req("DES-061")
def test_a_case_that_starts_on_a_switch_of_a_joint_without_stops_has_a_line(tmp_path: Path) -> None:
    """Nothing says there where in its travel the switch stands."""

    def edit(data: Data) -> None:
        _lift_switch(data, "140 mm", False)
        del _joint(data, "slide")["linear"][0]["limits"]

    design, case = _lift(tmp_path, edit)
    (told,) = Facade(default_services()).validate(design).files
    assert told.warnings == []
    (told,) = Facade(default_services()).validate(case, design).files
    (line,) = told.warnings
    assert "'home_switch': it reads pressed from the start, with joint 'slide' at 0.02 m" in line


@_sound()
def _an_index_near_the_middle_of_many_turns(data: Data) -> None:
    _joint(data, "shoulder")["angular"][0]["limits"] = {"lower": "-20 rad", "upper": "20 rad"}
    _switch(data, "0.3 rad", False)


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


def _with_coils(folder: Path, motor: Sequence[str], driver: Sequence[str]) -> Data:
    """The arm, its shoulder's motor and driver of types of the user's own with these coil pins, none of them wired."""
    data = copy.deepcopy(ARM)
    data["catalog"] = "parts"
    parts = folder / "arm" / "parts"
    parts.mkdir(parents=True)
    for kind, name, coils in (
        ("stepper_behavioral", "shoulder_motor", motor),
        ("step_dir_driver", "shoulder_driver", driver),
    ):
        text = (ROOT / "mechsim" / "library" / "catalog" / f"{kind}.yaml").read_text(encoding="utf-8")
        own = YAML(typ="safe").load(text)
        own["types"][0]["name"] = f"my_{kind}"
        part = next(item for item in own["parts"] if item["name"] == _component(data, name)["part"])
        part.update(name=f"my_{part['name']}", type=f"my_{kind}")
        own["parts"] = [part]
        pins = own["types"][0]["electrical"]["pins"]
        shipped = next(pin for pin in pins if pin["signal_kind"] == "coil")
        own["types"][0]["electrical"]["pins"] = [pin for pin in pins if pin["signal_kind"] != "coil"]
        own["types"][0]["electrical"]["pins"] += [{**shipped, "name": coil} for coil in coils]
        with (parts / f"{kind}.yaml").open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(own, handle)
        _component(data, name).update(type=f"my_{kind}", part=part["name"])
    for coil in ("coil_a", "coil_b"):
        _without_wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")
    return data


def _coil_wires(data: Data, order: Mapping[str, str]) -> None:
    for source, target in order.items():
        _wire(data, f"shoulder_driver.{source}", f"shoulder_motor.{target}")


def _wires(given: Sequence[str], taken: Sequence[str]) -> str:
    pairs = zip(given, taken, strict=True)
    return "wire " + " and ".join(f"'shoulder_driver.{out}' to 'shoulder_motor.{into}'" for out, into in pairs)


TWO, FOUR = ("red", "blue"), ("a1", "a2", "b1", "b2")


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("driver", [TWO, ("coil_a", "coil_b")], ids=["the same names", "other names"])
def test_two_coils_are_told_crossed_where_the_names_tell(tmp_path: Path, driver: Sequence[str]) -> None:
    """With other names on the driver nothing says which of its coils belongs to which."""
    data = _with_coils(tmp_path, TWO, driver)
    _coil_wires(data, dict(zip(driver, reversed(TWO), strict=True)))
    expected = [
        "motor 'shoulder_motor': its coils are crossed, and a run turns it as if they were not, where the real motor "
        f"turns the other way: {_wires(TWO, TWO)}"
    ]
    if driver != TWO:
        expected = []
    assert _told_of(data, tmp_path) == expected


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    "order",
    [("a2", "a1", "b2", "b1"), ("b1", "b2", "a2", "a1"), ("b1", "b2", "a1", "a2")],
    ids=["both coils reversed", "changed over and one reversed", "changed over"],
)
def test_of_two_pins_a_coil_no_order_is_judged(tmp_path: Path, order: Sequence[str]) -> None:
    """The first two turn a real motor as the straight wires do: a coil reversed turns it round, and so do the coils
    changed over."""
    data = _with_coils(tmp_path, FOUR, FOUR)
    _coil_wires(data, dict(zip(FOUR, order, strict=True)))
    assert _told_of(data, tmp_path) == []


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("motor", "driver"),
    [(TWO, TWO), (TWO, ("coil_a", "coil_b")), (FOUR, FOUR)],
    ids=["two", "two of other names", "four"],
)
def test_a_missing_wire_is_told_of_any_number_of_coils(
    tmp_path: Path, motor: Sequence[str], driver: Sequence[str]
) -> None:
    data = _with_coils(tmp_path, motor, driver)
    _coil_wires(data, dict(zip(driver[:-1], motor[:-1], strict=True)))
    assert _told_of(data, tmp_path) == [
        f"motor 'shoulder_motor': no wire reaches its '{motor[-1]}', and a run turns it as if one did: "
        + _wires(driver, motor)
    ]


def _told_of(data: Data, folder: Path) -> list[str]:
    design = _load(data, folder)
    return design_warnings(design, design_registry(design))


SHIPPED = sorted([*ROOT.glob("designs/*/design.yaml"), LIFT / "design.yaml"])
SHIPPED_CASES = sorted([*ROOT.glob("test_cases/*/*.yaml"), *LIFT.glob("cases/*.yaml")])


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("path", SHIPPED, ids=lambda path: path.parent.name)
def test_a_shipped_design_has_no_line_but_those_it_is_known_for(path: Path) -> None:
    """The arm's shoulder and the gantry's three motors are for 2.8 A on the driver of 2 A, and the parts that ask for 5
    V are on the logic supply of 3.3 V."""
    design = load_design(path, default_registry())
    expected: list[str] = []
    for motor in {"arm": ("shoulder",), "gantry": ("x", "y", "lift")}.get(path.parent.name, ()):
        expected.append(
            f"motor '{motor}_motor': it is rated for 2.8 A ('rated_current') and its driver '{motor}_driver' gives 2 A "
            "at most ('max_output_current'): a run gives it the torque of its whole 'torque_speed_curve', which holds "
            "for the rated current, where a real one has about 71 percent of it at low speed: 'torque_margin' reads "
            "too high, and steps it would lose may not show: take a driver for 2.8 A, or give the motor a part whose "
            "curve was measured at 2 A"
        )
    sensors = {
        "arm": ("encoder 'shoulder_encoder'", "encoder 'elbow_encoder'"),
        "gantry": ("encoder 'x_encoder'", "encoder 'y_encoder'", "encoder 'lift_encoder'", "amplifier 'load_amp'"),
    }
    for sensor in sensors.get(path.parent.name, ()):
        expected.append(
            f"{sensor}: its pin 'vcc' gets 3.3 V from 'logic_psu', and its part asks for 5 V ('supply_voltage'): it "
            "works in a run as if it had that, where a real one may not work: take a supply of 5 V and wire the pin to "
            "it, and list the part under the 'consumers' of that supply's rail, or, if its data sheet allows 3.3 V, "
            "set its 'supply_voltage' to that under 'overrides'"
        )
    if path.parent.name == "gantry":
        # Known, for the gantry team's CAD to settle: each axis's far switch stands at the very end of its travel.
        expected += [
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
def test_a_look_that_fails_ends_validate_with_an_error_and_stops_no_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The program is what is broken: `validate` ends as when the check of the design fails (TST-030), the lines of the
    other looks told once beside it; a run and a suite keep their result and say it."""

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
    (case, other) = _cases_of(data, tmp_path, ["", ""])
    code, out, err = _call("validate", path, case, "--design", path)
    assert code == EXIT_ERROR
    assert out == f"{path}: {WARNING}{power}\n"
    assert err == f"{path}: {failed}\n" * 2 + f"{case}: design 'arm': {failed}\n" * 2
    folder = tmp_path / "cases"
    folder.mkdir()
    for item in (case, other):
        item.rename(folder / item.name)
    code, out, err = _call("run", folder / case.name, "--design", path, "--out", tmp_path / "runs")
    assert (code, err) == (EXIT_PASS, "")
    assert out.count(f"  note: {WARNING}{failed}\n") == 2
    code, out, err = _call("suite", folder, "--design", path, "--out", tmp_path / "runs")
    assert (code, err) == (EXIT_PASS, "")
    assert out.count(f"{WARNING}{failed}\n") == 2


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
    "limit switch 'home_switch': it reads pressed from the start, with joint 'slide' at {}, since it is pressed {} "
    "0 m: firmware that takes the first pressed reading for home takes the place it starts from: start the joint on "
    "the other side of the switch under 'initial_state.joints', or turn its 'actuate_above' round in the design"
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
        expected.append(f"{case}: warning: {STARTED.format(shown, 'below')}")
    assert found == expected


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("normally_open", [True, False])
def test_a_switch_of_the_wrong_side_is_told_of_the_design_and_of_the_start(tmp_path: Path, normally_open: bool) -> None:
    """The first reader's own mistake. A switch that is open while pressed gives the firmware the level of one that is
    not pressed: neither line is right of it."""
    design, case = _lift(tmp_path, lambda data: _lift_switch(data, "0 mm", True, normally_open))
    (told,) = Facade(default_services()).validate(case, design).files
    assert told.errors == []
    if not normally_open:
        assert told.warnings == []
        return
    (of_design, of_start) = told.warnings
    assert of_design.startswith(
        f"{case}: warning: design 'lift': limit switch 'home_switch': it reads pressed over 97 percent of the travel"
    )
    assert of_start == f"{case}: warning: {STARTED.format('0.02 m', 'above')}"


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
    return result.status, _digests(Path(result.archive)), result


def _digests(path: Path) -> dict[str, str]:
    """Of each recorded series of numbers, by its name."""
    found: dict[str, str] = {}

    def keep(name: str, item: Any) -> None:
        if isinstance(item, h5py.Dataset) and not name.startswith("inputs/") and np.issubdtype(item.dtype, np.number):
            found[name] = hashlib.sha256(np.asarray(item[()]).tobytes()).hexdigest()

    with h5py.File(path) as archive:
        archive.visititems(keep)
    assert len(found) > 40
    return found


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


@pytest.mark.req("DES-061", "SCO-008")
def test_a_suites_report_has_a_designs_warning_at_its_first_case_and_a_starts_at_each(tmp_path: Path) -> None:
    """As `validate` tells them. The report file has the lines; the recordings and the baseline do not."""

    def parked(case: Data) -> None:
        case["initial_state"]["joints"][0]["position"] = "0 mm"
        case["end"] = {"at": "20 ms", "max_duration": "20 ms"}

    design, case = _lift(tmp_path, _crossed_lift, parked)
    text = case.read_text(encoding="utf-8")
    assert "id: M1" in text
    case.with_name("M2.yaml").write_text(text.replace("id: M1", "id: M2"), encoding="utf-8")
    assert _call("channels", design)[0] == EXIT_PASS
    runs, baseline, markdown = tmp_path / "runs", tmp_path / "baseline.yaml", tmp_path / "report.md"
    with own_builds():
        code, out, err = _call(
            *("suite", case.parent, "--design", design, "--out", runs),
            *("--write-baseline", baseline, "--report", markdown),
        )
    assert (code, err) == (EXIT_PASS, ""), out
    (_, first, second) = out.split("\nCase ")
    assert (first[:2], second[:2]) == ("M1", "M2")
    crossed, started = "motor 'lift_motor': its coils are crossed", "'home_switch': it reads pressed from the start"
    assert (first.count(crossed), second.count(crossed)) == (1, 0)
    assert (first.count(started), second.count(started)) == (1, 1)
    for report in (runs / "cases_report.txt", markdown):
        written = report.read_text(encoding="utf-8")
        assert (written.count(crossed), written.count(started)) == (1, 2), report
    assert "warning" not in baseline.read_text(encoding="utf-8")
    for name in ("M1", "M2"):
        metadata, _ = RecordArchiveReader().open(runs / f"{name}-seed1.h5")
        assert not any("warning" in note for note in metadata.report.notes)


# ===== What a run reads of a part =======================================


LIFT_PARTS: Data = YAML(typ="safe").load((LIFT / "parts" / "lift_parts.yaml").read_text(encoding="utf-8"))
MY_DRIVER = {"mass": "10 g", "microsteps": "16", "max_output_current": "2 A", "max_supply_voltage": "35 V"} | {
    "logic_voltage": "3.3 V",
    "min_step_pulse": "1 us",
    "step_delay": "0 s",
}
MY_SCREW = {"mass": "0.4 kg", "ratio": "40 mm/turn", "efficiency": "0.9", "stiffness": "90 N/mm", "slip": "0"} | {
    "backlash": "0 mm",
    "damping_ratio": "0.02",
    "self_locking": False,
    "length": "500 mm",
    "max_axial_load": "300 N",
}
MY_GEAR = {"mass": "0.1 kg", "ratio": "20", "efficiency": "0.9", "stiffness": "500 N*m/rad", "slip": "0"} | {
    "backlash": "0 rad",
    "damping_ratio": "0.02",
    "self_locking": False,
}


def _on_a_screw(data: Data, case: Data) -> None:
    ends = [{"mount": "drive_end", "joint": "motor_spin"}, {"mount": "nut", "body": "carriage"}]
    _component(data, "lift_belt").update(type="lead_screw", part="my_screw", mechanical=ends)


def _on_a_gear(data: Data, case: Data) -> None:
    """The carriage turns about its rail's foot instead of sliding along it."""
    ends = [{"mount": "input", "joint": "motor_spin"}, {"mount": "output", "body": "carriage"}]
    _component(data, "lift_belt").update(type="gear_pair", part="my_gear", mechanical=ends)
    slide = _joint(data, "slide")
    del slide["linear"]
    limits = {"lower": "-1 rad", "upper": "3 rad"}
    free = {"limits": limits, "friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}
    slide.update(type="revolute", axis=[1.0, 0.0, 0.0], angular=[free])
    senses = {"joint": "slide", "position": "0 rad", "actuate_above": False}
    _component(data, "home_switch").update(type="rotary_limit_switch", part="rotary_microswitch_generic", senses=senses)
    case["initial_state"]["joints"][0].update(position="0.5 rad", velocity="0 rad/s")
    case["criteria"][0]["limit"] = "10 rad"


MOTOR_VALUES = {"step_angle": "0.9 deg", "rotor_inertia": "300 g*cm**2", "viscous_damping": "4e-3 N*m*s"} | {
    "rated_current": "1 A",
    "max_voltage": "12 V",
    "phase_resistance": "5 ohm",
    "phase_inductance": "9 mH",
    "detent_torque": "0.1 N*m",
}
DRIVER_VALUES = {"microsteps": "8", "max_output_current": "0.1 A", "max_supply_voltage": "5 V"} | {
    "logic_voltage": "1 V",
    "min_step_pulse": "10 ms",
    "step_delay": "50 ms",
}
DRIVE_VALUES = {"efficiency": "0.5", "damping_ratio": "0.2", "slip": "0.2"}
LINEAR_VALUES = {**DRIVE_VALUES, "ratio": "30 mm/turn", "stiffness": "50 N/mm", "backlash": "1 mm"}
# Per type: the lift's component of it, the edit that puts one there, another value of each of its values, and those
# that no run of an override can show, with why.
Change = Callable[[Data, Data], None]
READ: dict[str, tuple[str, Change | None, dict[str, Any], dict[str, str]]] = {
    "stepper_behavioral": ("lift_motor", None, MOTOR_VALUES, {"holding_torque": "not the holding torque"}),
    "step_dir_driver": ("lift_driver", None, DRIVER_VALUES, {}),
    "belt_pulley": (
        "lift_belt",
        None,
        {**LINEAR_VALUES, "max_tension": "1 N"},
        {"self_locking": "is self-locking, which a belt cannot be"},
    ),
    "lead_screw": (
        "lift_belt",
        _on_a_screw,
        {**LINEAR_VALUES, "self_locking": True, "length": "1 mm", "max_axial_load": "1 N"},
        {},
    ),
    "gear_pair": (
        "lift_belt",
        _on_a_gear,
        {**DRIVE_VALUES, "ratio": "10", "stiffness": "200 N*m/rad", "backlash": "0.05 rad"},
        {"self_locking": "is self-locking, which a gear pair cannot be"},
    ),
}
UNSHOWN = {"holding_torque": "1.8 N*m", "self_locking": True}


@pytest.fixture(scope="module")
def one_build() -> Iterator[None]:
    """One build of the lift's firmware for all the runs that change none of it."""
    with own_builds():
        yield


def _short_run(
    folder: Path, change: Change | None, component: str, overrides: Data, parts: Edit | None = None
) -> tuple[dict[str, str], list[str]] | str:
    """What 0.3 s of the lift record, each of its drive's parts at the highest tier of its type, and the warnings of an
    override; or why there is no run."""
    data, case, own = copy.deepcopy(LIFT_DATA), copy.deepcopy(LIFT_CASE), copy.deepcopy(LIFT_PARTS)
    case.update(end={"at": "0.3 s", "max_duration": "0.3 s"}, criteria=case["criteria"][1:2])
    motor = next(part for part in own["parts"] if part["name"] == "my_stepper_1n9")
    motor["tier"] = "electrical"
    motor["values"].update(phase_resistance="1 ohm", phase_inductance="3 mH", detent_torque="0 N*m")
    for name, kind, tier, values in (
        ("my_driver", "step_dir_driver", "timing", MY_DRIVER),
        ("my_screw", "lead_screw", "compliant", MY_SCREW),
        ("my_gear", "gear_pair", "compliant", MY_GEAR),
    ):
        own["parts"].append(
            {"name": name, "type": kind, "tier": tier, "description": "test", "source": "test", "values": values}
        )
    if parts is not None:
        parts(own)
    _component(data, "lift_driver")["part"] = "my_driver"
    if change is not None:
        change(data, case)
    if len(overrides) > 0:
        _component(data, component)["overrides"] = overrides
    root = folder / "lift"
    shutil.copytree(LIFT, root)
    files = {"design.yaml": data, "cases/M1.yaml": case, "parts/lift_parts.yaml": own}
    for name, value in files.items():
        with (root / name).open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(value, handle)
    code, _, err = _call("channels", root / "design.yaml")
    if code != EXIT_PASS:
        return err
    result = Facade(default_services()).run_case(
        root / "cases" / "M1.yaml", root / "design.yaml", out_dir=folder / "runs"
    )
    if result.archive is None:
        return result.report_text
    return _digests(Path(result.archive)), [note for note in result.notes if note.startswith(WARNING)]


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("name", list(READ))
def test_the_warning_names_a_value_when_and_only_when_no_run_reads_it(
    tmp_path: Path, one_build: None, name: str
) -> None:
    """Found out from the runs: an override with another value either gives the very same recording and is warned of, or
    another recording and is not. A value a type gains wants a line here. `mass` is no part of it: no run moves it, and
    the report names it. Nor are a driver's highest voltage and current: its supply's and its motor's lines read them.
    An override of `holding_torque` alone and a belt or a gear with `self_locking: true` are refused, each with its own
    words; the first is shown with the curve that starts at it (below)."""
    component, change, others, refused = READ[name]
    kind = default_registry().component_type(name)
    assert sorted([*others, *refused, "mass"]) == sorted(item.name for item in kind.parameters)
    base = _short_run(tmp_path / "base", change, component, {})
    assert not isinstance(base, str), base
    assert base[1] == []
    for value, other in others.items():
        run = _short_run(tmp_path / value, change, component, {value: other})
        assert not isinstance(run, str), run
        words = {
            "max_output_current": "its driver 'lift_driver' gives 0.1 A at most",
            "max_supply_voltage": "gets 24 V from 'motor_supply', and its part takes 5 V at most",
        }.get(value, f"its 'overrides' set '{value}', which no run reads")
        told = [line for line in run[1] if words in line]
        assert (len(told), len(run[1])) == (int(run[0] == base[0]),) * 2, (value, run[1])
    for value, words in refused.items():
        run = _short_run(tmp_path / value, change, component, {value: UNSHOWN[value]})
        assert isinstance(run, str), value
        assert words in run


@pytest.mark.req("DES-061")
def test_a_run_reads_the_curve_and_the_holding_torque_it_starts_at(tmp_path: Path, one_build: None) -> None:
    """The rest of what the motor's warning says a run reads: values of a part, which no override can give."""

    def motor_of(own: Data) -> Data:
        motor: Data = next(part for part in own["parts"] if part["name"] == "my_stepper_1n9")
        return motor

    def weaker(own: Data) -> None:
        motor_of(own)["torque_speed_curve"][0]["torque"] = motor_of(own)["values"]["holding_torque"] = "1.7 N*m"

    def weak_once_it_turns(own: Data) -> None:
        """The lift homes at 30 rpm."""
        first = motor_of(own)["torque_speed_curve"][0]
        motor_of(own)["torque_speed_curve"] = [first, {"speed": "5 rpm", "torque": "0.01 N*m"}]

    base = _short_run(tmp_path / "base", None, "lift_motor", {})
    holding = _short_run(tmp_path / "holding", None, "lift_motor", {}, weaker)
    curve = _short_run(tmp_path / "curve", None, "lift_motor", {}, weak_once_it_turns)
    assert not isinstance(base, str)
    assert not isinstance(holding, str)
    assert not isinstance(curve, str)
    assert base[0] != holding[0]
    assert base[0] != curve[0]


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
