"""What a run would refuse, found in the design alone (DES-058): planted mistakes, designs that must pass, open values
in every field, and the property that a design `validate` passes also starts a run."""

from __future__ import annotations

import ast
import copy
import inspect
import io
import itertools
import random
import re
import shutil
import sys
import tempfile
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.builder import build, preflight
from mechsim.builder.likely_mistakes import CHECK_FAILED as LOOK_FAILED
from mechsim.builder.likely_mistakes import design_warnings
from mechsim.builder.preflight import CHANNELS, design_problems, names_target
from mechsim.cli import EXIT_ERROR, main
from mechsim.design.chip import shipped_chips
from mechsim.design.schema import Design, DesignError, design_materials, load_design
from mechsim.facade.service import Facade, default_services
from mechsim.library import registry as library_registry
from mechsim.library.registry import BUILT_INS, Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR
from mechsim.materials.schema import MaterialError
from mechsim.units import UnitError, read_quantity

ROOT = Path(__file__).resolve().parents[2]
DESIGNS = sorted(ROOT.glob("designs/*/design.yaml"))
Data = dict[str, Any]

CASE = """id: T1
title: A few ticks
design: {{name: {name}, version: {version}}}
{mode}seed: 1
initial_state:
  payload: {{attached: false}}
end: {{at: 5 ms, max_duration: 5 ms}}
criteria:
  - {{name: any, check: value, quantity: "pose:{body}.x", statistic: maximum, comparison: at_most, limit: 100 m}}
"""


def _data(name: str) -> Data:
    loaded: Data = YAML(typ="safe").load((ROOT / "designs" / name / "design.yaml").read_text(encoding="utf-8"))
    return loaded


ARM = _data("arm")
GANTRY = _data("gantry")


def _write(data: Data, folder: Path) -> Path:
    path = folder / str(data["name"]) / "design.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        YAML(typ="safe").dump(data, handle)
    return path


def _load(data: Data, folder: Path, registry: Registry | None = None) -> Design:
    return load_design(_write(data, folder), registry or default_registry())


@contextmanager
def own_builds() -> Iterator[None]:
    """Firmware built in here goes to a folder of its own that is removed again, so that a tree or a design of a test
    leaves nothing in the build directory every checkout shares. Not in the test's folder: with CMake's own below it
    the path comes near the 260 characters a Windows compiler takes."""
    from mechsim.testing import core_wiring

    builds = Path(tempfile.mkdtemp(prefix="fw-"))
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(core_wiring, "NATIVE_BUILD_DIR", builds)
        patch.setattr(core_wiring, "_LIBRARIES", {})
        patch.setattr(core_wiring, "_TARGET_IMAGES", {})
        try:
            yield
        finally:
            shutil.rmtree(builds, ignore_errors=True)


def _run_error(data: Data, folder: Path, checked: bool = True, more: str = "") -> str | None:
    """Five steps of the design at rest under the native controller: why the run was refused, or None. The builds of
    the arm and the gantry at 1 kHz are those every test shares. Not `checked`: a run that does not ask what `validate`
    asks (`Services.problems`), and so finds in the machine itself what it cannot start. `more` ends the case's text."""
    shared = data["name"] in ("arm", "gantry") and data.get("firmware", {}).get("tick_rate", "1 kHz") == "1 kHz"
    if shared:
        return _run(data, folder, checked, more)
    with own_builds():
        return _run(data, folder, checked, more)


def _run(data: Data, folder: Path, checked: bool, more: str) -> str | None:
    path = _write(data, folder)
    mode = ""
    if "firmware" in data:
        mode = "controller_mode: native\n"
    case = folder / "T1.yaml"
    text = CASE.format(name=data["name"], version=data["version"], mode=mode, body=data["bodies"][0]["name"])
    case.write_text(text + more, encoding="utf-8")
    services = default_services()
    if not checked:
        assert services.runner is not None
        services = replace(services, runner=replace(services.runner, problems=None))
    result = Facade(services).run_case(case, path, out_dir=folder / "runs")
    if result.status != "error":
        return None
    if result.error is None:
        return result.report_text
    return result.error.cause


# ===== Edits of a design file ==========================================


def _component(data: Data, name: str) -> Data:
    found: Data = next(item for item in data["components"] if item["name"] == name)
    return found


def _joint(data: Data, name: str) -> Data:
    found: Data = next(item for item in data["joints"] if item["name"] == name)
    return found


def _rail(data: Data, name: str) -> Data:
    found: Data = next(item for item in data["power"]["rails"] if item["name"] == name)
    return found


def _without_component(data: Data, name: str) -> None:
    """The instance and all that names it."""
    data["components"] = [item for item in data["components"] if item["name"] != name]
    ends = ("source", "destination")
    data["wiring"] = [item for item in data["wiring"] if all(item[end].split(".")[0] != name for end in ends)]
    data["pin_bindings"] = [item for item in data["pin_bindings"] if item["signal"].split(".")[0] != name]
    for rail in data.get("power", {"rails": []})["rails"]:
        rail["consumers"] = [item for item in rail["consumers"] if item != name]
        rail["gated_by"] = [item for item in rail.get("gated_by", []) if item != name]


def _without_wire(data: Data, source: str, destination: str) -> None:
    data["wiring"] = [item for item in data["wiring"] if (item["source"], item["destination"]) != (source, destination)]


def _without_consumer(data: Data, rail: str, name: str) -> None:
    for item in data.get("power", {"rails": []})["rails"]:
        if item["name"] == rail and name in item["consumers"]:
            item["consumers"].remove(name)


def _without_signal(data: Data, signal: str) -> None:
    data["pin_bindings"] = [item for item in data["pin_bindings"] if item["signal"] != signal]
    for item in data["components"]:
        item["signals"] = [entry for entry in item.get("signals", []) if entry["name"] != signal]


def _without_firmware_field(data: Data, name: str) -> None:
    data.get("firmware", {}).pop(name, None)


def _wire(data: Data, source: str, destination: str) -> None:
    data["wiring"].append({"source": source, "destination": destination})


def _twin(data: Data, name: str, twin: str) -> Data:
    made = copy.deepcopy(_component(data, name))
    made["name"] = twin
    made.pop("signals", None)
    data["components"].append(made)
    return made


# ===== Planted mistakes =================================================


@dataclass(frozen=True)
class Plant:
    """One mistake: the edit, and per expected line the instance or field it opens with and what it says to add."""

    edit: Callable[[Data], None]
    lines: tuple[tuple[str, str], ...]
    base: str = "arm"


PLANTS: dict[str, Plant] = {}


def _plant(*lines: tuple[str, str], base: str = "arm") -> Callable[[Callable[[Data], None]], Callable[[Data], None]]:
    def add(edit: Callable[[Data], None]) -> Callable[[Data], None]:
        PLANTS[edit.__name__.removeprefix("_")] = Plant(edit, lines, base)
        return edit

    return add


@_plant(
    ("firmware: missing, and motor 'shoulder_motor'", "add a 'firmware' block with 'path', 'chip' and 'tick_rate'"),
    ("motor 'shoulder_motor': nothing drives it", "add a stepper driver"),
    ("motor 'elbow_motor': nothing drives it", "add a stepper driver"),
)
def _no_firmware(data: Data) -> None:
    keep = ("shoulder_motor", "elbow_motor", "shoulder_gear", "elbow_gear", "tool")
    for name in [item["name"] for item in data["components"] if item["name"] not in keep]:
        _without_component(data, name)
    for key in ("firmware", "power", "operator_messages"):
        data.pop(key, None)


@_plant(("firmware.tick_rate: 1000.5 Hz", "give one, such as '1 kHz'"))
def _tick_rate_of_a_fraction(data: Data) -> None:
    data["firmware"]["tick_rate"] = "1000.5 Hz"


@_plant(("firmware.state_codes: missing", "add 'state_codes' with a name for each state_code value"))
def _no_state_codes(data: Data) -> None:
    data["firmware"].pop("state_codes")


@_plant(("firmware.path: 'myfw' is no folder", "name the folder that holds the firmware's CMakeLists.txt"))
def _firmware_folder_missing(data: Data) -> None:
    data["firmware"]["path"] = "myfw"


@_plant(
    ("firmware.path: 'docs' has no CMakeLists.txt", "add it"),
    ("firmware.path: 'docs' has no CMakePresets.json", "add it"),
)
def _firmware_folder_of_something_else(data: Data) -> None:
    data["firmware"]["path"] = "docs"


@_plant(
    (
        "firmware: 'firmware/CMakeLists.txt' builds no application for design 'robot'",
        "add 'application' to 'firmware', naming the folder beside the design file that holds its C files",
    )
)
def _no_application(data: Data) -> None:
    data["name"] = "robot"


@_plant(("power: missing, so the controller, driver 'shoulder_driver'", "add 'power' with a rail"))
def _no_power(data: Data) -> None:
    data.pop("power")


@_plant(
    ("rail 'motor_power': its wires pass through 'estop', 'watchdog'", "write 'gated_by: [estop, watchdog]'"),
)
def _gates_in_the_wrong_order(data: Data) -> None:
    _rail(data, "motor_power")["gated_by"] = ["watchdog", "estop"]


@_plant(
    ("driver 'shoulder_driver': rail 'motor_power' lists it", "wire 'watchdog.contact_out' to 'shoulder_driver.vmot'")
)
def _supply_listed_not_wired(data: Data) -> None:
    _without_wire(data, "watchdog.contact_out", "shoulder_driver.vmot")


@_plant(("driver 'shoulder_driver': wired to rail 'motor_power'", "add 'shoulder_driver' to that rail's 'consumers'"))
def _supply_wired_not_listed(data: Data) -> None:
    _without_consumer(data, "motor_power", "shoulder_driver")


@_plant(
    ("driver 'shoulder_driver': no supply reaches its pin 'vmot'", "add 'shoulder_driver' to that rail's 'consumers'")
)
def _driver_without_supply(data: Data) -> None:
    _supply_listed_not_wired(data)
    _supply_wired_not_listed(data)


@_plant(("brake 'elbow_brake': no supply reaches its pin 'vcc'", "'elbow_brake.vcc' under 'wiring'"))
def _brake_without_supply(data: Data) -> None:
    _without_wire(data, "watchdog.contact_out", "elbow_brake.vcc")
    _without_consumer(data, "motor_power", "elbow_brake")


@_plant(("driver 'shoulder_driver': powered by 2 rails ('motor_power', 'logic')", "keep one, in 'wiring'"))
def _driver_on_two_rails(data: Data) -> None:
    _wire(data, "logic_psu.v_out", "shoulder_driver.vmot")
    _rail(data, "logic")["consumers"].append("shoulder_driver")


@_plant(
    ("gear 'shoulder_gear': no shaft turns it", "with 'joint: <the motor's shaft joint>'"),
    ("motor 'shoulder_motor': no belt, screw or gear is on its shaft joint", "add a transmission whose shaft mount"),
)
def _gear_without_a_shaft(data: Data) -> None:
    gear = _component(data, "shoulder_gear")
    gear["mechanical"] = [item for item in gear["mechanical"] if "joint" not in item]


@_plant(("gear 'shoulder_gear': it moves nothing", "with 'body: <the body it moves>'"))
def _gear_without_a_body(data: Data) -> None:
    gear = _component(data, "shoulder_gear")
    gear["mechanical"] = [item for item in gear["mechanical"] if "body" not in item]


@_plant(
    ("gear 'shoulder_gear': its shaft joint 'shoulder_motor_spin' is prismatic", "make that joint 'type: revolute'"),
    ("brake 'shoulder_brake': it cannot hold joint 'shoulder_motor_spin'", "name a revolute joint"),
)
def _motor_on_a_sliding_joint(data: Data) -> None:
    joint = _joint(data, "shoulder_motor_spin")
    joint["type"] = "prismatic"
    joint.pop("angular")
    joint["linear"] = [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}]


@_plant(("gear 'shoulder_gear': it moves joint 'wrist_mount', which is fixed", "or use a transmission for the joint"))
def _gear_on_a_fixed_joint(data: Data) -> None:
    for item in _component(data, "shoulder_gear")["mechanical"]:
        if "body" in item:
            item["body"] = _joint(data, "wrist_mount")["child"]


@_plant(
    ("gear 'shoulder_gear': its shaft and the body it moves are on one joint", "a revolute joint of its own"),
    ("brake 'shoulder_brake': it cannot hold joint 'shoulder_motor_spin'", "so write 'acts_on"),
)
def _gear_onto_its_own_shaft(data: Data) -> None:
    for item in _component(data, "shoulder_gear")["mechanical"]:
        if "body" in item:
            item["body"] = _joint(data, "shoulder_motor_spin")["child"]


@_plant(("gear 'shoulder_gear' and gear 'second_gear': all on shaft joint 'shoulder_motor_spin'", "remove one"))
def _two_gears_on_one_shaft(data: Data) -> None:
    _twin(data, "shoulder_gear", "second_gear")


@_plant(
    ("motor 'shoulder_motor': no belt, screw or gear is on its shaft joint 'shoulder_motor_spin'", "add a transmission")
)
def _no_gear(data: Data) -> None:
    _without_component(data, "shoulder_gear")


@_plant(("motor 'shoulder_motor': no belt, screw or gear is on its shaft joint 'shoulder'", "first give the motor a"))
def _motor_straight_on_the_joint_to_move(data: Data) -> None:
    _without_component(data, "shoulder_gear")
    _without_component(data, "shoulder_brake")
    for item in _component(data, "shoulder_motor")["mechanical"]:
        if "joint" in item:
            item["joint"] = "shoulder"


@_plant(("motor 'shoulder_motor': its shaft is on no joint", "with 'joint: <a revolute joint of its own>'"))
def _motor_without_a_shaft(data: Data) -> None:
    motor = _component(data, "shoulder_motor")
    motor["mechanical"] = [item for item in motor["mechanical"] if "joint" not in item]


@_plant(("motor 'shoulder_motor': nothing drives it", "add a stepper driver and wire its coil pins"))
def _no_driver(data: Data) -> None:
    _without_component(data, "shoulder_driver")


@_plant(("motor 'shoulder_motor': nothing drives it", "to 'shoulder_motor.coil_a' and 'shoulder_motor.coil_b'"))
def _coils_not_wired(data: Data) -> None:
    for coil in ("coil_a", "coil_b"):
        _without_wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")


@_plant(
    ("motor 'shoulder_motor': its coils are wired to driver 'shoulder_driver' and driver 'elbow_driver'", "wire both"),
)
def _two_drivers_on_one_motor(data: Data) -> None:
    _without_wire(data, "shoulder_driver.coil_b", "shoulder_motor.coil_b")
    _without_wire(data, "elbow_driver.coil_b", "elbow_motor.coil_b")
    _wire(data, "elbow_driver.coil_b", "shoulder_motor.coil_b")


@_plant(("shaft joint 'shoulder_motor_spin'", "give each motor a shaft body and a shaft joint of its own"))
def _two_motors_on_one_shaft(data: Data) -> None:
    _twin(data, "shoulder_motor", "extra_motor")
    _without_wire(data, "elbow_driver.coil_b", "elbow_motor.coil_b")
    _wire(data, "elbow_driver.coil_b", "extra_motor.coil_a")


@_plant(
    ("brake 'shoulder_brake': it cannot hold joint 'shoulder', which gear", "'acts_on: {joint: shoulder_motor_spin}'")
)
def _brake_on_the_moved_joint(data: Data) -> None:
    _component(data, "shoulder_brake")["acts_on"]["joint"] = "shoulder"


@_plant(("brake 'shoulder_brake': it cannot hold joint 'wrist_mount', which is fixed", "name a revolute joint"))
def _brake_on_a_fixed_joint(data: Data) -> None:
    _component(data, "shoulder_brake")["acts_on"]["joint"] = "wrist_mount"


@_plant(("encoder 'shoulder_encoder': it cannot read joint 'wrist_mount'", "name a revolute or prismatic joint"))
def _encoder_on_a_fixed_joint(data: Data) -> None:
    _component(data, "shoulder_encoder")["senses"]["joint"] = "wrist_mount"


@_plant(
    ("encoder 'x_encoder': type 'linear_encoder' reads a prismatic joint", "use a type for a revolute joint"),
    base="gantry",
)
def _linear_encoder_on_a_turning_joint(data: Data) -> None:
    turning = [item["name"] for item in data["joints"] if item["type"] == "revolute"]
    _component(data, "x_encoder")["senses"]["joint"] = turning[0]


@_plant(("operator link 'second_link': a design has one operator link", "remove one of them"))
def _two_operator_links(data: Data) -> None:
    _twin(data, "operator_link", "second_link")


@_plant(("pin_bindings[1]: signal 'shoulder_driver.dir' is bound in mode uart_tx", "give it the mode of the pin"))
def _direction_bound_as_a_serial_line(data: Data) -> None:
    _without_component(data, "operator_link")
    data["pin_bindings"][1].update(mode="uart_tx", pin="PA9")


@_plant(("driver 'shoulder_driver': the controller cannot use its pin 'coil_b'", "wire a driver's coil pins"))
def _coil_bound_to_the_chip(data: Data) -> None:
    _without_wire(data, "shoulder_driver.coil_b", "shoulder_motor.coil_b")
    signal = {"name": "shoulder_driver.coil_b", "pin": "coil_b", "direction": "emits"}
    _component(data, "shoulder_driver")["signals"].append(signal)
    data["pin_bindings"].append({"signal": "shoulder_driver.coil_b", "pin": "PF3", "mode": "digital_input"})


@_plant(("limit switch 'shoulder_home': signal 'shoulder_home.reached' is on pin 'out'", "name it 'shoulder_home.out'"))
def _signal_with_a_name_of_its_own(data: Data) -> None:
    _component(data, "shoulder_home")["signals"][0]["name"] = "shoulder_home.reached"
    for item in data["pin_bindings"]:
        if item["signal"] == "shoulder_home.out":
            item["signal"] = "shoulder_home.reached"


@_plant(("wiring[", "remove it"), base="gantry")
def _wire_to_a_pin_that_takes_none(data: Data) -> None:
    _without_signal(data, "x_min_switch.out")
    _wire(data, "x_min_switch.out", "imu.cs")


@_plant(("driver 'shoulder_driver': the controller does not reach its pin 'step'", "(mode pulse_output)"))
def _step_not_bound(data: Data) -> None:
    _without_signal(data, "shoulder_driver.step")


@_plant(("watchdog 'watchdog': the controller does not reach its pin 'heartbeat'", "(mode digital_output)"))
def _heartbeat_not_bound(data: Data) -> None:
    _without_signal(data, "watchdog.heartbeat")


@_plant(
    (
        "amplifier 'load_amp': nothing feeds its pin 'signal_in'",
        "wire a load cell's output pin, as 'source', to 'load_amp.signal_in'",
    ),
    base="gantry",
)
def _amplifier_without_a_cell(data: Data) -> None:
    data["wiring"] = [item for item in data["wiring"] if item["destination"] != "load_amp.signal_in"]


@_plant(("operator link 'operator_link': the controller does not hear it", "(mode uart_rx)"))
def _link_without_its_answer(data: Data) -> None:
    _without_signal(data, "operator_link.uart_rx")


@_plant(("e-stop relay 'estop': its pin 'reset' is worked by the run itself", "remove the signal or wire"))
def _reset_bound_to_the_chip(data: Data) -> None:
    signal = {"name": "estop.reset", "pin": "reset", "direction": "consumes"}
    _component(data, "estop").setdefault("signals", []).append(signal)
    data["pin_bindings"].append({"signal": "estop.reset", "pin": "PJ7", "mode": "digital_output"})


BASES = {"arm": ARM, "gantry": GANTRY}


def _planted(name: str) -> Data:
    data = copy.deepcopy(BASES[PLANTS[name].base])
    PLANTS[name].edit(data)
    return data


def _assert_lines(lines: Sequence[str], expected: Sequence[tuple[str, str]]) -> None:
    assert len(lines) == len(expected), "\n".join(lines)
    for line, (opening, advice) in zip(lines, expected, strict=True):
        assert line.startswith(opening), line
        assert advice in line, line


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("name", list(PLANTS))
def test_a_planted_mistake_is_named_with_what_to_add_and_a_run_refuses_it(tmp_path: Path, name: str) -> None:
    data = _planted(name)
    path = _write(data, tmp_path)
    checked = Facade(default_services()).validate(path).files[0]
    assert checked.kind == "design"
    assert all(line.startswith(f"{path}: ") for line in checked.errors), checked.errors
    lines = [line.removeprefix(f"{path}: ") for line in checked.errors]
    _assert_lines(lines, PLANTS[name].lines)
    error = _run_error(data, tmp_path)
    assert error is not None
    if name == "no_application":
        assert error.startswith("firmware host build failed: "), "the build itself says what its tree lacks"
    else:
        said = [line for line in error.splitlines() if not line.startswith("rates.physics_step: ")]
        assert said == lines, "a run is refused in the words of `validate`"
        assert (said != error.splitlines()) is (name == "tick_rate_of_a_fraction"), "and with what is the case's"
    assert _run_error(data, tmp_path, checked=False) is not None, "nor does it start without being asked"


SCHEMA_REFUSES: dict[str, tuple[Callable[[Data], None], str]] = {
    "no chip": (lambda data: _without_firmware_field(data, "chip"), "chip"),
    "no firmware under bindings": (lambda data: data.pop("firmware"), "firmware"),
    "brake without a joint": (lambda data: _component(data, "elbow_brake").pop("acts_on"), "elbow_brake"),
    "encoder without a joint": (lambda data: _component(data, "elbow_encoder").pop("senses"), "elbow_encoder"),
    "switch without a position": (lambda data: _component(data, "elbow_home")["senses"].pop("position"), "position"),
    "signal without a binding": (lambda data: data["pin_bindings"].pop(0), "shoulder_driver.step"),
}


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("name", list(SCHEMA_REFUSES))
def test_a_mistake_the_schema_refuses_is_still_the_schemas(tmp_path: Path, name: str) -> None:
    data = copy.deepcopy(ARM)
    edit, said = SCHEMA_REFUSES[name]
    edit(data)
    errors = Facade(default_services()).validate(_write(data, tmp_path)).files[0].errors
    assert any(said in line for line in errors)


@pytest.mark.req("DES-058")
def test_three_mistakes_give_three_lines(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    names = ("firmware_folder_missing", "brake_on_a_fixed_joint", "step_not_bound")
    for name in names:
        PLANTS[name].edit(data)
    lines = design_problems(_load(data, tmp_path), default_registry())
    _assert_lines(lines, [PLANTS[name].lines[0] for name in names])


# ===== Parts a run cannot read ==========================================


def _with_part(registry: Registry, part: str, **changes: Any) -> Registry:
    parts = {name: registry.part(name) for name in registry.part_names()}
    parts[part] = parts[part].model_copy(update=changes)
    types = {name: registry.component_type(name) for name in registry.type_names()}
    return Registry(types, {}, parts)


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("which", ["motor", "imu", "amplifier"])
def test_a_part_without_what_a_run_reads_is_named(tmp_path: Path, which: str) -> None:
    design = _load(copy.deepcopy(GANTRY), tmp_path)
    registry = default_registry()
    parts = {component.name: component.part for component in design.components}
    if which == "motor":
        said = ("motor 'x_motor': its part", "add 'torque_speed_curve' to the part")
        registry = _with_part(registry, parts["x_motor"], torque_speed_curve=None)
    elif which == "imu":
        said = ("IMU 'imu': its part", "choose a part whose 'serial_device' lists them")
        device = registry.part(parts["imu"]).serial_device
        assert device is not None
        registry = _with_part(registry, parts["imu"], serial_device=device.model_copy(update={"registers": []}))
    else:
        said = ("amplifier 'load_amp': its part", "choose a part that has them")
        facet = registry.part(parts["load_amp"]).frame_device
        assert facet is not None
        registry = _with_part(registry, parts["load_amp"], frame_device=facet.model_copy(update={"word_bits": 16}))
    lines = [line for line in design_problems(design, registry) if line.startswith(said[0])]
    assert len(lines) >= 1
    assert all(said[1] in line for line in lines)


@pytest.mark.req("DES-058", "LIB-008")
@pytest.mark.parametrize("which", ["built in", "form"])
def test_a_type_no_run_has_a_model_for_is_named(tmp_path: Path, which: str) -> None:
    """The arm on a catalog put together here: a file with such a type of a form is refused by the form's own row."""
    registry = default_registry()
    types = {name: registry.component_type(name) for name in registry.type_names()}
    used = {component.name: component.type for component in _load(copy.deepcopy(ARM), tmp_path).components}
    if which == "built in":
        kind = types[used["watchdog"]]
        types[kind.name] = kind.model_copy(update={"plugin": kind.plugin.model_copy(update={"cpp": "warp"})})
        said = ("safety 'watchdog': its type 'watchdog' names 'warp' under 'plugin.cpp'", "write one of brake, ")
    else:
        kind = types[used["elbow_gear"]]
        types[kind.name] = kind.model_copy(update={"transmission": None})
        said = ("transmission 'elbow_gear': its type 'gear_pair' has no 'transmission'", "write the form it moves in")
    parts = {name: registry.part(name) for name in registry.part_names()}
    lines = design_problems(_load(copy.deepcopy(ARM), tmp_path), Registry(types, {}, parts))
    found = [line for line in lines if line.startswith(said[0])]
    assert len(found) >= 1
    assert all(said[1] in line for line in found)
    assert not any("no neutral transmission model" in line for line in lines), "said once"


@pytest.mark.req("DES-058")
def test_more_signals_in_a_mode_than_the_controller_has_channels_are_counted(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The shipped chips have no more pins of a mode than the interface has channels, so a controller with fewer
    stands in for a chip with more."""
    monkeypatch.setitem(CHANNELS, "pulse_output", 1)
    said = "pin_bindings: 2 signals in mode pulse_output, and the controller has 1 such channel: remove 1"
    assert design_problems(_load(copy.deepcopy(ARM), tmp_path), default_registry()) == [said]


# ===== Every line is planted ============================================


@pytest.mark.req("DES-058")
def test_every_line_the_check_can_print_is_planted(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The calls that add a line, read from the source, against those the plants above reach: a check nobody plants a
    mistake for, or one that no longer finds its mistake, fails here."""
    tree = ast.parse(Path(preflight.__file__).read_text(encoding="utf-8"))
    sites = {
        node.lineno
        for node in ast.walk(tree)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and ast.unparse(node.func) == "found.add"
    }
    reached: set[int] = set()
    plain = preflight._Found.add

    def noted(self: Any, line: str, *restates: str) -> None:
        reached.add(sys._getframe(1).f_lineno)
        plain(self, line, *restates)

    monkeypatch.setattr(preflight._Found, "add", noted)
    for name in PLANTS:
        design_problems(_load(_planted(name), tmp_path / name), default_registry())
    test_a_part_without_what_a_run_reads_is_named(tmp_path / "motor", "motor")
    test_a_part_without_what_a_run_reads_is_named(tmp_path / "imu", "imu")
    test_a_part_without_what_a_run_reads_is_named(tmp_path / "amplifier", "amplifier")
    test_a_type_no_run_has_a_model_for_is_named(tmp_path / "built_in", "built in")
    test_a_type_no_run_has_a_model_for_is_named(tmp_path / "form", "form")
    test_an_open_supply_no_component_can_be_is_told(tmp_path / "supply")
    test_more_signals_in_a_mode_than_the_controller_has_channels_are_counted(tmp_path / "channels", monkeypatch)
    assert len(sites) > 30
    assert sites - reached == set()


# ===== What passes ======================================================


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("path", DESIGNS, ids=[path.parent.name for path in DESIGNS])
def test_a_shipped_design_has_no_problem(path: Path) -> None:
    assert design_problems(load_design(path, default_registry()), default_registry()) == []


@pytest.mark.req("DES-058")
def test_an_open_value_is_never_a_problem(tmp_path: Path) -> None:
    """Each joint, body and rail reference a component may leave open, all at once: a case closes them."""
    data = copy.deepcopy(ARM)
    data["status"] = "draft"
    opened: list[Data] = []

    def leave_open(holder: Data, key: str) -> None:
        name = f"value_{len(opened)}"
        opened.append({"name": name, "dimension": "choice", "owed_by": "a case", "note": "test"})
        holder[key] = f"${{{name}}}"

    for name in ("shoulder_motor", "shoulder_gear"):
        for item in _component(data, name)["mechanical"]:
            for key in ("joint", "body"):
                if key in item:
                    leave_open(item, key)
    leave_open(_component(data, "shoulder_brake")["acts_on"], "joint")
    leave_open(_component(data, "shoulder_encoder")["senses"], "joint")
    leave_open(_rail(data, "motor_power"), "supply")
    data["open_parameters"] = opened
    assert design_problems(_load(data, tmp_path), default_registry()) == []


@pytest.mark.req("DES-058")
def test_a_type_is_known_by_its_built_in_and_not_by_its_name(tmp_path: Path) -> None:
    """The catalog and each design with every type under a user's name, none of the shipped names left: every planted
    mistake in the same words, all its lines, but for the type names a line quotes, and no line for a design that runs,
    a belt and a screw on a slide among them."""
    folder = tmp_path / "catalog"
    folder.mkdir()
    for path in CATALOG_DIR.glob("*.yaml"):
        text = path.read_text(encoding="utf-8")
        data = YAML(typ="safe").load(text)
        for item in data["types"]:
            item["name"] = f"own_{item['name']}"
        for item in data["parts"]:
            item["type"] = f"own_{item['type']}"
        with (folder / path.name).open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(data, handle)
    renamed = load_registry(folder)
    assert set(renamed.type_names()).isdisjoint(default_registry().type_names())
    designs = {name: _planted(name) for name in PLANTS}
    for name, edit in PASSES.items():
        designs[name] = copy.deepcopy(ARM)
        edit(designs[name])
    told = 0
    for name, data in designs.items():
        said = design_problems(_load(data, tmp_path / name), default_registry())
        for item in data["components"]:
            item["type"] = f"own_{item['type']}"
        for body in data["bodies"]:
            if "catalog_part" in body:
                body["catalog_part"]["type"] = f"own_{body['catalog_part']['type']}"
        lines = design_problems(_load(data, tmp_path / f"own_{name}", renamed), renamed)
        assert [line.replace("own_", "") for line in lines] == said, name
        told += len(said)
    assert told > len(PLANTS)


# ===== An open value in every field =====================================


Steps = tuple[str | int, ...]
REFERENCES = ("joint", "body", "supply", "gated_by", "chip", "tick_rate")
# What of those a case may close: every one of them the arm uses.
OPENABLE = {
    "components.mechanical.joint",
    "components.mechanical.body",
    "components.acts_on.joint",
    "components.senses.joint",
    "power.rails.supply",
    "power.rails.gated_by",
    "firmware.chip",
    "firmware.tick_rate",
}


def _nodes(value: Any, path: Steps = ()) -> Iterator[Steps]:
    keys: list[str | int] = []
    if isinstance(value, dict):
        keys = list(value)
    elif isinstance(value, list):
        keys = list(range(len(value)))
    for key in keys:
        yield (*path, key)
        yield from _nodes(value[key], (*path, key))


def _dimensions(value: Any) -> list[str]:
    try:
        return [str(read_quantity(str(value)).dimensionality), "choice"]
    except (UnitError, ValueError):
        return ["choice"]


def _open_at(base: Data, path: Steps, folder: Path) -> Design | None:
    """The design with that field left open, or None for a field the schema leaves to no case."""
    value: Any = base
    for key in path:
        value = value[key]
    for dimension in _dimensions(value):
        data = copy.deepcopy(base)
        holder: Any = data
        for key in path[:-1]:
            holder = holder[key]
        holder[path[-1]] = "${left_open}"
        data["status"] = "draft"
        declared = {"name": "left_open", "dimension": dimension, "owed_by": "a case", "note": "test"}
        data.setdefault("open_parameters", []).append(declared)
        try:
            return _load(data, folder)
        except DesignError:
            continue
    return None


def _lines_of_open_fields(base: Data, folder: Path, paths: Sequence[Steps]) -> tuple[set[str], dict[str, list[str]]]:
    """The fields that can be left open, places in a list left out, and the lines each gives that the design as it
    stands does not."""
    closed = design_problems(_load(copy.deepcopy(base), folder), default_registry())
    held: set[str] = set()
    told: dict[str, list[str]] = {}
    for path in paths:
        design = _open_at(base, path, folder)
        if design is None:
            continue
        held.add(".".join(key for key in path if isinstance(key, str)))
        lines = [line for line in design_problems(design, default_registry()) if line not in closed]
        if len(lines) > 0:
            told[".".join(map(str, path))] = lines
    return held, told


@pytest.mark.req("DES-058")
def test_a_reference_left_open_gives_no_line(tmp_path: Path) -> None:
    """Every joint, body, supply and gate the arm names, its chip and its tick rate, one at a time."""
    paths = [path for path in _nodes(ARM) if path[0] != "bodies" and any(key in REFERENCES for key in path[-2:])]
    paths = [path for path in paths if path[0] in ("components", "power", "firmware")]
    held, told = _lines_of_open_fields(ARM, tmp_path, paths)
    assert told == {}
    assert held >= OPENABLE


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("end", ["from", "to"])
def test_an_open_coordinate_of_a_ropes_end_gives_no_line(tmp_path: Path, end: str) -> None:
    held, told = _lines_of_open_fields(_data("rope_pendulum"), tmp_path, [("ropes", 0, end, "point", 0)])
    assert (held, told) == ({f"ropes.{end}.point"}, {})


@pytest.mark.req("DES-058")
@pytest.mark.long_run
@pytest.mark.parametrize("name", list(BASES))
def test_no_field_left_open_gives_a_line(tmp_path: Path, name: str) -> None:
    """Every field of the arm the schema lets a case close, one at a time; of the gantry, twice as large, the
    first of each kind."""
    base = BASES[name]
    paths = [path for path in _nodes(base) if path[0] != "open_parameters"]
    if name == "gantry":
        kinds: dict[str, Steps] = {}
        for path in paths:
            kinds.setdefault(re.sub(r"\d+", "*", ".".join(map(str, path))), path)
        paths = list(kinds.values())
    held, told = _lines_of_open_fields(base, tmp_path, paths)
    assert told == {}
    assert held >= {*OPENABLE, "components.overrides.output_voltage", "bodies.mass_properties.mass"}


# ===== A mistake beside an open value ===================================


def _open_elsewhere(data: Data) -> Data:
    """`data` with a value left open that no line of the check depends on: a component of gravity."""
    opened = copy.deepcopy(data)
    opened["status"] = "draft"
    opened["environment"]["gravity"][0] = "${sideways}"
    declared = {"name": "sideways", "dimension": "[length] / [time] ** 2", "owed_by": "a case", "note": "test"}
    opened["open_parameters"] = [*opened.get("open_parameters", []), declared]
    return opened


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("name", list(PLANTS))
def test_a_mistake_is_told_the_same_with_another_value_open(tmp_path: Path, name: str) -> None:
    opened = design_problems(_load(_open_elsewhere(_planted(name)), tmp_path), default_registry())
    assert opened == design_problems(_load(_planted(name), tmp_path), default_registry())
    _assert_lines(opened, PLANTS[name].lines)


def _overlap(data: Data) -> None:
    data["bodies"].append({**copy.deepcopy(data["bodies"][0]), "name": "twin_a"})
    data["bodies"].append({**copy.deepcopy(data["bodies"][0]), "name": "twin_b"})
    for name in ("twin_a", "twin_b"):
        joint = {"name": f"{name}_hold", "type": "fixed", "parent": "world", "child": name}
        data["joints"].append({**joint, "placement": {"position": ["9 m", "9 m", "9 m"]}})


def _drag_of_no_shape(data: Data) -> None:
    data["environment"]["air_density"] = "1.2 kg/m**3"
    body = next(item for item in data["bodies"] if len(item["geometry"].get("shapes", [])) == 1)
    body["geometry"]["shapes"].append(copy.deepcopy(body["geometry"]["shapes"][0]))
    body["drag"] = {}


def _hull_of_other_bytes(data: Data) -> None:
    body = data["bodies"][0]
    body["mass_properties"] = {
        "mass": "1 kg",
        "com": ["0 m", "0 m", "0 m"],
        "inertia": {
            **dict.fromkeys(("ixx", "iyy", "izz"), "0.01 kg*m**2"),
            **dict.fromkeys(("ixy", "ixz", "iyz"), "0 kg*m**2"),
        },
    }
    body["geometry"] = {
        "kind": "step",
        "file": "cad/part.step",
        "mass_check_tolerance": "0.01",
        "seed": 1,
        "threshold": 0.05,
        "hulls": [{"file": "cad/part_0.obj", "sha256": "0" * 64}],
    }


def _cad(folder: Path) -> None:
    (folder / "arm" / "cad").mkdir(parents=True)
    for name in ("part.step", "part_0.obj"):
        (folder / "arm" / "cad" / name).write_text("not what was imported\n", encoding="utf-8")


# What the builder alone refuses, and only once it comes to build the model.
ITEMS: dict[str, tuple[Callable[[Data], None], str]] = {
    "overlap": (
        _overlap,
        "overlapping bodies 'twin_a' and 'twin_b' at the reference configuration (BLD-022): move one",
    ),
    "drag of no shape": (_drag_of_no_shape, "is not in the table (one sphere, box or cylinder primitive, BLD-042)"),
    "hull of other bytes": (_hull_of_other_bytes, "hull file cad/part_0.obj"),
    "self-locking gear": (
        lambda data: _component(data, "elbow_gear").setdefault("overrides", {}).update(self_locking=True),
        "is self-locking, which a gear pair cannot be",
    ),
}


@pytest.mark.req("DES-058", "BLD-025")
@pytest.mark.parametrize("name", list(ITEMS))
def test_what_the_builder_refuses_of_one_item_is_told_with_another_value_open(tmp_path: Path, name: str) -> None:
    edit, said = ITEMS[name]
    _cad(tmp_path)
    data = copy.deepcopy(ARM)
    edit(data)
    closed = design_problems(_load(data, tmp_path), default_registry())
    assert len(closed) == 1, closed
    assert said in closed[0]
    assert design_problems(_load(_open_elsewhere(data), tmp_path), default_registry()) == closed
    error = _run_error(data, tmp_path)
    assert error is not None
    assert error.splitlines() == closed


@pytest.mark.req("DES-058", "BLD-025")
def test_one_item_the_builder_refuses_does_not_hide_another(tmp_path: Path) -> None:
    _cad(tmp_path)
    data = copy.deepcopy(ARM)
    for edit, _ in ITEMS.values():
        edit(data)
    lines = design_problems(_load(data, tmp_path), default_registry())
    for _, said in ITEMS.values():
        assert len([line for line in lines if said in line]) == 1, said


ROPE = "rope_3mm_steel_generic"


def _without_diameter() -> Registry:
    values = {name: value for name, value in default_registry().part(ROPE).values.items() if name != "diameter"}
    return _with_part(default_registry(), ROPE, values=values, unused=[])


@pytest.mark.req("DES-058", "BLD-042")
@pytest.mark.parametrize("left", ["nothing", "gravity", "the rope's length", "the rope's coefficient"])
def test_a_rope_part_without_what_its_drag_needs_is_told_whatever_is_open(tmp_path: Path, left: str) -> None:
    data = _data("rope_pendulum")
    data["environment"]["air_density"] = "1.2 kg/m**3"
    data["ropes"][0]["drag"] = {}
    if left == "gravity":
        data = _open_elsewhere(data)
    elif left != "nothing":
        dimension = "[length]"
        holder, key = data["ropes"][0], "rest_length"
        if left == "the rope's coefficient":
            dimension = "dimensionless"
            holder, key = data["ropes"][0]["drag"], "drag_coefficient"
        holder[key] = "${left_open}"
        data["status"] = "draft"
        declared = {"name": "left_open", "dimension": dimension, "owed_by": "a case", "note": "test"}
        data.setdefault("open_parameters", []).append(declared)
    assert design_problems(_load(data, tmp_path), default_registry()) == []
    (line,) = design_problems(_load(data, tmp_path), _without_diameter())
    assert line.startswith("rope 'line': drag needs the part's diameter (LIB-020) and part")


@pytest.mark.req("DES-058", "LIB-020")
def test_a_part_that_is_no_rope_is_refused_whatever_is_open(tmp_path: Path) -> None:
    """The design's own row, before anything here: a rope takes only a part with a rope's values."""
    data = _data("rope_pendulum")
    data["ropes"][0]["part"] = ARM["components"][0]["part"]
    said = []
    for written in (data, _open_elsewhere(data)):
        with pytest.raises(DesignError, match=r"ropes\[0\].part: part .* is not a rope part") as raised:
            _load(written, tmp_path)
        said.append(str(raised.value))
    assert said[0] == said[1]


def _leave(data: Data, holder: Data, key: str) -> None:
    holder[key] = "${left_open}"
    data["status"] = "draft"
    data["open_parameters"] = [{"name": "left_open", "dimension": "choice", "owed_by": "a case", "note": "test"}]


@pytest.mark.req("DES-058")
@pytest.mark.parametrize(
    ("name", "end", "still"),
    [
        ("motor_on_a_sliding_joint", "body", True),
        ("motor_on_a_sliding_joint", "joint", False),
        ("gear_on_a_fixed_joint", "joint", True),
        ("gear_on_a_fixed_joint", "body", False),
    ],
)
def test_one_end_of_a_transmission_is_told_with_the_other_open(
    tmp_path: Path, name: str, end: str, still: bool
) -> None:
    """The wrong end is told as long as it stands; left open itself, a case may make it right."""
    said = [
        line
        for line in design_problems(_load(_planted(name), tmp_path), default_registry())
        if "'shoulder_gear'" in line
    ]
    assert len(said) >= 1
    data = _planted(name)
    for item in _component(data, "shoulder_gear")["mechanical"]:
        if end in item:
            _leave(data, item, end)
    told = design_problems(_load(data, tmp_path), default_registry())
    assert [line in told for line in said[:1]] == [still], told


@pytest.mark.req("DES-058")
def test_an_open_gate_takes_a_place_of_the_chain_and_no_more(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    gates = _rail(data, "motor_power")["gated_by"]
    assert len(gates) == 2
    kept = list(gates)
    _leave(data, gates, 0)  # type: ignore[arg-type]
    assert design_problems(_load(data, tmp_path), default_registry()) == []
    gates[1] = kept[0]
    (line,) = design_problems(_load(data, tmp_path), default_registry())
    assert line.startswith("rail 'motor_power': its wires pass through ")
    del gates[1]
    (line,) = design_problems(_load(data, tmp_path), default_registry())
    assert f"'gated_by: [{', '.join(kept)}]'" in line


@pytest.mark.req("DES-058")
def test_an_instance_on_no_rail_is_told_with_a_supply_open(tmp_path: Path) -> None:
    data = _planted("driver_without_supply")
    said = design_problems(_load(data, tmp_path), default_registry())
    _leave(data, _rail(data, "logic"), "supply")
    assert design_problems(_load(data, tmp_path), default_registry()) == said


def _supply_left_open(data: Data, default: str | None) -> Data:
    """The gantry's logic rail takes an open supply; `default` is what the open value falls back to."""
    opened = copy.deepcopy(data)
    (declared,) = [item for item in opened["open_parameters"] if item["name"] == "logic_supply"]
    declared.pop("default")
    if default is not None:
        declared["default"] = default
    return opened


RAILS: dict[str, tuple[Callable[[Data], None], str]] = {
    "listed, not wired": (
        lambda data: _without_wire(data, "logic_psu.v_out", "imu.vcc"),
        "IMU 'imu': rail 'logic' lists it as a consumer and no wire brings it that power: wire 'logic_psu.v_out' to "
        "'imu.vcc' under 'wiring'",
    ),
    "wired, not listed": (
        lambda data: _without_consumer(data, "logic", "imu"),
        "IMU 'imu': wired to rail 'logic' but not listed there: add 'imu' to that rail's 'consumers' under "
        "'power.rails'",
    ),
    "a gate no wire passes": (
        lambda data: _rail(data, "logic").update(gated_by=["estop"]),
        "rail 'logic': its wires pass through none, its 'gated_by' says 'estop': write 'gated_by: []', or wire the "
        "power through the gates in the order it names",
    ),
}


@pytest.mark.req("DES-058", "BLD-007")
@pytest.mark.parametrize("default", ["logic_psu", None])
@pytest.mark.parametrize("name", list(RAILS))
def test_a_rail_no_supply_makes_right_is_told_with_its_supply_open(
    tmp_path: Path, name: str, default: str | None
) -> None:
    """The shipped gantry leaves its logic supply to its cases: whichever they give, the rail is wrong, and the line is
    the one the run of a case has. Sound, it has no line, whatever the value falls back to."""
    edit, said = RAILS[name]
    assert design_problems(_load(_supply_left_open(GANTRY, default), tmp_path), default_registry()) == []
    data = copy.deepcopy(GANTRY)
    edit(data)
    assert design_problems(_load(_supply_left_open(data, default), tmp_path), default_registry()) == [said]
    _rail(data, "logic")["supply"] = "logic_psu"
    data["open_parameters"] = [item for item in data["open_parameters"] if item["name"] != "logic_supply"]
    assert design_problems(_load(data, tmp_path), default_registry()) == [said]


@pytest.mark.req("DES-058", "BLD-007")
def test_a_rail_one_supply_makes_right_is_not_told(tmp_path: Path) -> None:
    """A second supply wired as the rail wants: right with it, wrong with the one the value falls back to."""
    data = copy.deepcopy(GANTRY)
    _twin(data, "logic_psu", "spare_psu")
    for wire in [item for item in data["wiring"] if item["source"] == "logic_psu.v_out"]:
        _wire(data, "spare_psu.v_out", wire["destination"])
    _without_wire(data, "logic_psu.v_out", "imu.vcc")
    assert design_problems(_load(_supply_left_open(data, "logic_psu"), tmp_path), default_registry()) == []


def _validated(folder: Path, design: Path | None) -> dict[str, list[str]]:
    return {file.path: file.errors for file in Facade(default_services()).validate(folder, design).files}


@pytest.mark.req("DES-058", "FAC-010")
def test_what_the_design_alone_says_is_told_of_its_file_and_named_by_its_cases(tmp_path: Path) -> None:
    """The gantry without its IMU's wire, its supply left to the cases."""
    data = copy.deepcopy(GANTRY)
    RAILS["listed, not wired"][0](data)
    design = _write(data, tmp_path)
    cases = _cases_of(data, tmp_path, ["", ""])
    told = _validated(tmp_path, design)
    assert told[str(design)] == [f"{design}: {RAILS['listed, not wired'][1]}"]
    for case in cases:
        assert told[str(case)] == [f"{case}: design: {design} is refused by a run, as said of the file itself"]


@pytest.mark.req("DES-058", "FAC-010", "TST-030")
def test_a_line_only_the_cases_bring_stands_at_each_with_the_value_and_not_at_the_design(tmp_path: Path) -> None:
    """The same wrong value in every case of a sound design is every case's mistake: the design's file stays valid, and
    no case says that it does not. Of the values a case gives, the one that brings the line is named."""
    data = copy.deepcopy(ARM)
    _leave(data, _component(data, "elbow_brake")["acts_on"], "joint")
    data["environment"]["gravity"][0] = "${sideways}"
    declared = {"name": "sideways", "dimension": "[length] / [time] ** 2", "owed_by": "a case", "note": "test"}
    data["open_parameters"].append(declared)
    design = _write(data, tmp_path)
    wrong, right = (
        f"parameters: {{sideways: 0 m/s**2, left_open: {name}}}\n" for name in ("elbow", "elbow_motor_spin")
    )
    cases = _cases_of(data, tmp_path, [wrong, wrong])
    line = "brake 'elbow_brake': it cannot hold joint 'elbow', which gear 'elbow_gear' moves"
    told = _validated(tmp_path, design)
    assert told[str(design)] == []
    for case in cases:
        assert len(told[str(case)]) == 1
        assert told[str(case)][0].startswith(f"{case}: design 'arm' with left_open = elbow: {line}")
    (*_, sound) = _cases_of(data, tmp_path, [wrong, wrong, right])
    told = _validated(tmp_path, design)
    assert (told[str(design)], told[str(sound)]) == ([], [])


@pytest.mark.req("DES-058", "TST-030")
def test_a_line_two_values_bring_together_names_both_and_a_default_says_so(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    for index, name in enumerate(("shoulder_brake", "elbow_brake")):
        _component(data, name)["acts_on"]["joint"] = f"${{held_{index}}}"
    data["status"] = "draft"
    declared = {"dimension": "choice", "owed_by": "a case", "note": "test"}
    data["open_parameters"] = [{"name": f"held_{index}", **declared, "default": "elbow"} for index in range(2)]
    design = _write(data, tmp_path)
    given = "parameters: {held_0: elbow, held_1: elbow}\n"
    (alone, both) = _cases_of(data, tmp_path, ["", given])
    told = _validated(tmp_path, design)
    assert told[str(design)] == []
    assert len(told[str(alone)]) == len(told[str(both)]) == 2
    for line in told[str(alone)]:
        assert line.startswith(f"{alone}: design 'arm' with its open values at their defaults: brake '")
    for line in told[str(both)]:
        assert line.startswith(f"{both}: design 'arm' with held_0 = elbow, held_1 = elbow: brake '")


@pytest.mark.req("DES-058", "FAC-010")
def test_a_case_names_the_very_file_it_was_checked_against(tmp_path: Path) -> None:
    """Two gantries without the wire in one command: the cases are checked against the one given, and the other, of the
    same folder name and with the same line, is not what they name. Without the one given in the command, each case
    tells the line itself."""
    data = copy.deepcopy(GANTRY)
    RAILS["listed, not wired"][0](data)
    mine, other = _write(data, tmp_path / "all" / "mine"), _write(data, tmp_path / "all" / "other")
    (case,) = _cases_of(data, tmp_path / "all", [""])
    told = _validated(tmp_path / "all", mine)
    assert told[str(case)] == [f"{case}: design: {mine} is refused by a run, as said of the file itself"]
    assert len(told[str(mine)]) == len(told[str(other)]) == 1
    elsewhere = _write(data, tmp_path / "elsewhere")
    told = _validated(tmp_path / "all", elsewhere)
    assert told[str(case)] == [f"{case}: design 'gantry': {RAILS['listed, not wired'][1]}"]


@pytest.mark.req("DES-058", "BLD-007")
def test_an_open_supply_no_component_can_be_is_told(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    supplies = [_rail(data, name)["supply"] for name in ("motor_power", "logic")]
    for name in supplies:
        _without_component(data, name)
    _leave(data, _rail(data, "motor_power"), "supply")
    _rail(data, "logic")["supply"] = "${left_open}"
    lines = design_problems(_load(data, tmp_path), default_registry())
    for name in ("motor_power", "logic"):
        said = f"rail '{name}': its 'supply' is left open, and the design has no power component to give it: add one to"
        assert len([line for line in lines if line.startswith(said)]) == 1, lines


def _cases_of(data: Data, folder: Path, more: Sequence[str]) -> list[Path]:
    """A case file of the design for each text of `more`, which is added at its end."""
    paths: list[Path] = []
    for index, text in enumerate(more, 1):
        path = folder / f"T{index}.yaml"
        body = data["bodies"][0]["name"]
        case = CASE.format(name=data["name"], version=data["version"], mode="controller_mode: native\n", body=body)
        path.write_text(case.replace("id: T1", f"id: T{index}") + text, encoding="utf-8")
        paths.append(path)
    return paths


# ===== What a run says ==================================================


@pytest.mark.req("DES-058", "TST-030")
def test_a_design_the_builder_refuses_is_told_the_same_at_the_cases_rate(tmp_path: Path) -> None:
    """A tick rate of a fraction, a case that sets another, and a mistake the builder finds: the rate is no reason, for
    the run as for `validate`."""
    data = _planted("tick_rate_of_a_fraction")
    PLANTS["supply_listed_not_wired"].edit(data)
    path = _write(data, tmp_path)
    (case,) = _cases_of(data, tmp_path, ["rates: {control_rate: 1 kHz}\n"])
    told = Facade(default_services()).validate(case, path).files[0].errors
    lines = [line.removeprefix(f"{case}: design 'arm': ") for line in told]
    _assert_lines(lines, PLANTS["supply_listed_not_wired"].lines)
    result = Facade(default_services()).run_case(case, path, out_dir=tmp_path / "runs")
    assert result.error is not None
    assert result.error.cause.splitlines() == lines


@pytest.mark.req("DES-058", "TST-030", "TST-040")
@pytest.mark.parametrize("why", ["materials", "adapter"])
def test_what_stops_the_builder_first_does_not_hide_the_designs_problems(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, why: str
) -> None:
    from mechsim.testing import core_driver

    data = _planted("step_not_bound")
    path = _write(data, tmp_path)
    (case,) = _cases_of(data, tmp_path, [""])
    said = "the overrides cannot be read"
    if why == "materials":

        def refused(design: Design) -> Any:
            raise MaterialError(said)

        monkeypatch.setattr(core_driver, "design_materials", refused)
        monkeypatch.setattr(preflight, "design_materials", refused)
    else:
        monkeypatch.setattr(core_driver, "adapter_refusal", lambda adapter: said)
    result = Facade(default_services()).run_case(case, path, out_dir=tmp_path / "runs")
    assert result.error is not None
    lines = result.error.cause.splitlines()
    assert sorted(lines) == sorted([said, *design_problems(_load(data, tmp_path), default_registry(), failures=[])])
    _assert_lines([line for line in lines if line != said], PLANTS["step_not_bound"].lines)


@pytest.mark.req("DES-058", "TST-023")
def test_a_check_that_fails_itself_ends_as_a_case_that_did_not_run(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from mechsim.testing import core_driver

    def broken(*_: Any, **__: Any) -> list[str]:
        raise KeyError("no such pin")

    path = _write(copy.deepcopy(ARM), tmp_path)
    (case,) = _cases_of(ARM, tmp_path, [""])
    monkeypatch.setattr(core_driver, "design_problems", broken)
    result = Facade(default_services()).run_case(case, path, out_dir=tmp_path / "runs")
    assert result.status == "error"
    assert result.archive is None
    assert result.error is not None
    assert result.error.cause == "the check of the design failed: KeyError: 'no such pin'"


@pytest.mark.req("DES-058", "TST-030")
def test_a_rate_the_case_sets_stands_for_the_designs(tmp_path: Path) -> None:
    """The controller is built for the case's rate, so a tick rate of a fraction in the design is no reason then; and
    one a unit's conversion puts off a whole number in the last digits is none at all."""
    data = _planted("tick_rate_of_a_fraction")
    design = _load(data, tmp_path)
    assert len(design_problems(design, default_registry())) == 1
    assert _run_error(data, tmp_path) is not None
    case = tmp_path / "T1.yaml"
    case.write_text(case.read_text(encoding="utf-8") + "rates: {control_rate: 1 kHz}\n", encoding="utf-8")
    path = tmp_path / "arm" / "design.yaml"
    assert Facade(default_services()).validate(case, path).files[0].errors == []
    assert Facade(default_services()).run_case(case, path, out_dir=tmp_path / "runs").error is None
    data["firmware"]["tick_rate"] = f"{1000.0 * (1.0 + 1e-15)!r} Hz"
    assert design_problems(_load(data, tmp_path), default_registry()) == []


@pytest.mark.req("DES-058", "TST-030")
@pytest.mark.parametrize(
    ("rate", "fields"),
    [
        (
            "333.3 Hz",
            ["rates.control_rate: 333.3 Hz is not a whole number of hertz: give one", "rates.physics_step: the"],
        ),
        ("0.5 Hz", ["rates.control_rate: 0.5 Hz is not a whole number of hertz: give one"]),
        (
            "1500 Hz",
            ["rates.physics_step: the controller's tick of 0.000666667 s is not a whole number of physics steps"],
        ),
        ("500 Hz", []),
        ("1000.0000000000001 Hz", []),
    ],
)
def test_a_rate_the_case_sets_is_told_by_the_field_it_stands_in(tmp_path: Path, rate: str, fields: list[str]) -> None:
    """In `validate` and in the run alike, and nothing of the design's `tick_rate`; and beside them what is wrong with
    the design."""
    path = _write(copy.deepcopy(ARM), tmp_path)
    (case,) = _cases_of(ARM, tmp_path, [f"rates: {{control_rate: {rate}}}\n"])
    facade = Facade(default_services())
    told = [line.removeprefix(f"{case}: ") for line in facade.validate(case, path).files[0].errors]
    assert len(told) == len(fields)
    assert all(line.startswith(field) for line, field in zip(told, fields, strict=True)), told
    result = facade.run_case(case, path, out_dir=tmp_path / "runs")
    if len(fields) == 0:
        assert result.error is None
        return
    assert result.error is not None
    assert result.error.cause.splitlines() == told
    data = _planted("step_not_bound")
    _write(data, tmp_path)
    beside = [line.removeprefix(f"{case}: ") for line in facade.validate(case, path).files[0].errors]
    assert beside[: len(told)] == told
    _assert_lines([line.removeprefix("design 'arm': ") for line in beside[len(told) :]], PLANTS["step_not_bound"].lines)
    result = facade.run_case(case, path, out_dir=tmp_path / "runs")
    assert result.error is not None
    assert result.error.cause.splitlines() == [line.removeprefix("design 'arm': ") for line in beside]


@pytest.mark.req("DES-058", "FAC-010", "TST-027")
def test_an_error_inside_a_rule_is_a_line_and_ends_the_command_with_an_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """`validate` tells it at the design and at its case, with what the other rules find, and goes on to the other
    files; the run and the suite do not run the case."""

    def broken(view: Any, _: Any) -> None:
        if view.design.name == "arm":
            raise KeyError("no such pin")

    design = _write(_planted("step_not_bound"), tmp_path)
    cases = tmp_path / "cases"
    cases.mkdir()
    (case,) = _cases_of(ARM, cases, [""])
    (tmp_path / "swing" / "pendulum").mkdir(parents=True)
    sound = tmp_path / "swing" / "pendulum" / "design.yaml"
    shutil.copyfile(ROOT / "designs" / "pendulum" / "design.yaml", sound)
    monkeypatch.setattr(preflight, "_check_rails", broken)
    failed = "the check of the design failed: KeyError: 'no such pin'"

    def call(*argv: object) -> tuple[int, str, str]:
        out, err = io.StringIO(), io.StringIO()
        return main([str(word) for word in argv], None, out, err), out.getvalue(), err.getvalue()

    code, out, err = call("validate", tmp_path, "--design", design)
    assert code == EXIT_ERROR
    assert f"{design}: {failed}\n" in err
    assert f"{case}: design 'arm': {failed}\n" in err
    assert err.count("the controller does not reach its pin 'step'") == 2
    assert f"{sound}: valid design\n" in out
    code, out, _ = call("run", case, "--design", design, "--out", tmp_path / "runs")
    assert code == EXIT_ERROR
    assert failed in out
    for more in ([], ["--write-baseline", tmp_path / "baseline.yaml"]):
        code, out, _ = call("suite", cases, "--design", design, "--out", tmp_path / "runs", *more)
        assert code == EXIT_ERROR
        assert failed in out


# ===== Designs that must pass ===========================================


PASSES: dict[str, Callable[[Data], None]] = {}


def _passes(edit: Callable[[Data], None]) -> Callable[[Data], None]:
    PASSES[edit.__name__.removeprefix("_")] = edit
    return edit


def _keep(data: Data, *names: str) -> None:
    for name in [item["name"] for item in data["components"] if item["name"] not in names]:
        _without_component(data, name)


def _slide(data: Data, kind: str, part: str, shaft: str, clamp: str) -> None:
    """The shoulder as a slide, moved by a belt or a screw, with a linear encoder and a linear switch."""
    joint = _joint(data, "shoulder")
    joint["type"] = "prismatic"
    joint.pop("angular")
    limits = {"lower": "-0.1 m", "upper": "0.1 m"}
    joint["linear"] = [{"limits": limits, "friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}]
    mounts = [{"mount": shaft, "joint": "shoulder_motor_spin"}, {"mount": clamp, "body": "link1"}]
    _component(data, "shoulder_gear").update(type=kind, part=part, mechanical=mounts)
    _component(data, "shoulder_encoder").update(type="linear_encoder", part="linear_encoder_generic")
    _component(data, "shoulder_home").update(type="limit_switch", part="microswitch_generic")
    _component(data, "shoulder_home")["senses"]["position"] = "0.05 m"


@_passes
def _a_belt_on_a_slide(data: Data) -> None:
    _slide(data, "belt_pulley", "gt2_20t_6mm_generic", "pulley_bore", "belt_clamp")


@_passes
def _a_screw_on_a_slide(data: Data) -> None:
    _slide(data, "lead_screw", "tr8x8_generic", "drive_end", "nut")


@_passes
def _a_supply_and_a_rail_for_each_motor(data: Data) -> None:
    _twin(data, "motor_supply", "elbow_supply")
    for name, pin in (("elbow_driver", "vmot"), ("elbow_brake", "vcc")):
        _without_wire(data, "watchdog.contact_out", f"{name}.{pin}")
        _without_consumer(data, "motor_power", name)
        _wire(data, "elbow_supply.v_out", f"{name}.{pin}")
    rail = {"name": "elbow_power", "supply": "elbow_supply", "consumers": ["elbow_driver", "elbow_brake"]}
    data["power"]["rails"].append(rail)


@_passes
def _sensors_and_a_brake_on_a_joint_no_motor_moves(data: Data) -> None:
    for name in ("elbow_motor", "elbow_driver", "elbow_gear"):
        _without_component(data, name)
    _component(data, "elbow_brake")["acts_on"]["joint"] = "elbow"


@_passes
def _a_gear_on_a_shaft_no_motor_turns(data: Data) -> None:
    _without_component(data, "elbow_motor")
    _without_component(data, "elbow_driver")


@_passes
def _only_sensors(data: Data) -> None:
    _keep(data, "logic_psu", "shoulder_encoder", "shoulder_home")
    data["power"]["rails"] = [_rail(data, "logic")]


@_passes
def _only_an_imu_on_a_bus(data: Data) -> None:
    _keep(data, "logic_psu")
    data["power"]["rails"] = [_rail(data, "logic")]
    imu = copy.deepcopy(_component(GANTRY, "imu"))
    imu["mechanical"][0]["body"] = "wrist"
    imu["senses"]["body"] = "wrist"
    data["components"].append(imu)
    data["buses"] = copy.deepcopy(GANTRY["buses"])
    _wire(data, "logic_psu.v_out", "imu.vcc")
    _rail(data, "logic")["consumers"].append("imu")


@_passes
def _a_driver_enabled_by_the_watchdog(data: Data) -> None:
    _without_signal(data, "shoulder_driver.enable")
    _wire(data, "watchdog.tripped", "shoulder_driver.enable")


@_passes
def _a_brake_released_by_a_switch(data: Data) -> None:
    _without_signal(data, "shoulder_brake.release")
    _without_signal(data, "shoulder_home.out")
    _wire(data, "shoulder_home.out", "shoulder_brake.release")


@_passes
def _references_and_the_tick_rate_open_with_a_default(data: Data) -> None:
    opened: list[Data] = []

    def leave_open(holder: Data, key: str, dimension: str) -> None:
        name = f"value_{len(opened)}"
        declared = {"name": name, "dimension": dimension, "owed_by": "a case", "note": "test"}
        opened.append({**declared, "default": holder[key]})
        holder[key] = f"${{{name}}}"

    for component in data["components"]:
        holders = [*component.get("mechanical", []), component.get("acts_on", {}), component.get("senses", {})]
        for holder in holders:
            for key in ("joint", "body"):
                if key in holder:
                    leave_open(holder, key, "choice")
    for rail in data["power"]["rails"]:
        leave_open(rail, "supply", "choice")
    leave_open(data["firmware"], "tick_rate", "1 / [time]")
    data["status"] = "draft"
    data["open_parameters"] = opened


@_passes
def _encoder_lines_read_as_levels(data: Data) -> None:
    pins = {"shoulder_encoder.channel_a": "PF14", "shoulder_encoder.channel_b": "PF15"}
    for item in data["pin_bindings"]:
        if item["signal"] in pins:
            item.update(mode="digital_input", pin=pins[item["signal"]])


@_passes
def _step_bound_as_a_level(data: Data) -> None:
    for item in data["pin_bindings"]:
        if item["signal"] == "shoulder_driver.step":
            item.update(mode="digital_output", pin="PJ15")


@_passes
def _an_encoder_with_no_signal_and_no_power(data: Data) -> None:
    for channel in ("channel_a", "channel_b"):
        _without_signal(data, f"shoulder_encoder.{channel}")
    _without_wire(data, "logic_psu.v_out", "shoulder_encoder.vcc")
    _without_consumer(data, "logic", "shoulder_encoder")


@_passes
def _a_relay_and_a_watchdog_that_gate_nothing(data: Data) -> None:
    for item in data["wiring"]:
        if item["source"] == "watchdog.contact_out":
            item["source"] = "motor_supply.v_out"
    for ends in (("motor_supply.v_out", "estop.contact_in"), ("estop.contact_out", "watchdog.contact_in")):
        _without_wire(data, *ends)
    _rail(data, "motor_power")["gated_by"] = []


@_passes
def _half_the_tick_rate(data: Data) -> None:
    data["firmware"]["tick_rate"] = "0.5 kHz"


@_passes
def _one_coil_wired(data: Data) -> None:
    _without_wire(data, "shoulder_driver.coil_b", "shoulder_motor.coil_b")


@_passes
def _coils_crossed(data: Data) -> None:
    for coil in ("coil_a", "coil_b"):
        _without_wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")
    for source, target in (("coil_a", "coil_b"), ("coil_b", "coil_a")):
        _wire(data, f"shoulder_driver.{source}", f"shoulder_motor.{target}")


@_passes
def _no_ground_wire(data: Data) -> None:
    data["wiring"] = [item for item in data["wiring"] if not item["source"].endswith(".gnd")]


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("name", list(PASSES))
def test_a_design_a_run_starts_is_never_refused(tmp_path: Path, name: str) -> None:
    """Each starts a run today, so each must pass: a check that refuses more than the run fails here, and so does a
    run that has come to refuse one, which then wants a line."""
    data = copy.deepcopy(ARM)
    PASSES[name](data)
    error = _run_error(data, tmp_path)
    assert error is None, error
    assert design_problems(_load(data, tmp_path), default_registry()) == []


# ===== The core's own components ========================================


@pytest.mark.req("DES-058")
def test_a_condition_of_the_design_stands_once_and_both_sides_ask_it() -> None:
    """What the check says to a reader and what the wiring refuses of a build made by hand are two texts of one
    condition (`run_rules.py`)."""
    from mechsim.builder import run_rules
    from mechsim.testing import core_wiring

    def names(module: Any) -> set[str]:
        tree = ast.parse(Path(module.__file__).read_text(encoding="utf-8"))
        return {
            node.func.id for node in ast.walk(tree) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
        }

    tree = ast.parse(Path(run_rules.__file__).read_text(encoding="utf-8"))
    conditions = {node.name for node in tree.body if isinstance(node, ast.FunctionDef)} - {
        "rate_fraction",
        "broken_rate",
    }
    assert len(conditions) == 11
    assert conditions <= names(preflight)
    assert conditions <= names(core_wiring)
    # A part's values are asked of its catalog file, and of a build's by the same function.
    assert "not_given" in names(core_wiring) & names(library_registry)


@pytest.mark.req("LIB-008", "DES-043")
def test_the_wiring_asks_a_limit_switch_what_the_library_says_it_needs(tmp_path: Path) -> None:
    from mechsim.testing import core_wiring

    design = _load(copy.deepcopy(ARM), tmp_path)
    built = build(design, default_registry(), design_materials(design), rigid_members=True)
    assert built.physics is not None
    places, _ = core_wiring.joint_places(built.physics)
    switch = next(item for item in built.wiring.instances if item.name == "elbow_home")
    assert switch.senses is not None
    needed = BUILT_INS[core_wiring.core_type(switch)].required
    assert set(needed) == {"position", "actuate_above"}
    for name in needed:
        lacking = switch.model_copy(update={"senses": switch.senses.model_copy(update={name: None})})
        with pytest.raises(core_wiring.WiringError, match=rf"limit switch 'elbow_home': needs {name} \(DES-043\)"):
            core_wiring.component_parameters(lacking, places, built.physics)


@pytest.mark.req("DES-058")
def test_the_ports_are_those_of_the_cores_components(tmp_path: Path) -> None:
    """`BUILT_INS` restates what the signal layer asks of a built-in, since the check runs without the core: compared
    here with every component the arm and the gantry make. A driver's outputs to its motor, and a sensor's reading of
    the plant, are the layer's own and no pin of the design."""
    core = pytest.importorskip("mechsim._core")
    from mechsim.testing import core_wiring

    registry = default_registry()
    chips = shipped_chips()
    seen: set[str] = set()
    for name in ("arm", "gantry"):
        design = load_design(ROOT / "designs" / name / "design.yaml", registry)
        built = build(design, registry, design_materials(design), rigid_members=True)
        assert built.physics is not None
        assert built.chip is not None
        places, _ = core_wiring.joint_places(built.physics)
        for instance in built.wiring.instances:
            kind = registry.component_type(instance.type).plugin.cpp
            if kind not in BUILT_INS or kind in seen:
                continue
            seen.add(kind)
            if kind == preflight.LINK:
                continue
            parameters = core_wiring.component_parameters(
                instance, places, built.physics, ("payload",), chips[built.chip.name], "payload", registry
            )
            component = core.make_signal_component(core_wiring.core_type(instance), instance.name, parameters)
            pins = {pin.name for pin in registry.component_type(instance.type).electrical.pins}
            inputs = {item.split(".")[-1] for item in component.inputs()}
            asked = BUILT_INS[kind]
            stated = {*asked.inputs(), *asked.runner}
            rail = asked.rail()
            if rail is not None:
                stated.add(rail)
            assert {item for item in inputs if item in pins or item == "estop_loop"} == stated, kind
            assert {item.split(".")[-1] for item in component.outputs()} >= set(asked.driven()), kind
    assert seen == set(BUILT_INS)


def _refused(design: Design, registry: Registry, instance: str) -> bool:
    return any(f"'{instance}': its part" in line for line in design_problems(design, registry))


@pytest.mark.req("DES-058")
def test_the_registers_an_imu_is_read_by_are_the_runs(tmp_path: Path) -> None:
    """The gantry's IMU part with each of its registers left out in turn: refused by both or by neither."""
    from mechsim.testing import core_wiring

    design = _load(copy.deepcopy(GANTRY), tmp_path)
    name = next(component.part for component in design.components if component.name == "imu")
    device = default_registry().part(name).serial_device
    assert device is not None
    refused = 0
    for index in range(len(device.registers)):
        registers = [item for place, item in enumerate(device.registers) if place != index]
        registry = _with_part(
            default_registry(), name, serial_device=device.model_copy(update={"registers": registers})
        )
        raised = False
        try:
            core_wiring._imu_rate_tables("imu", registry.part(name))
        except core_wiring.WiringError:
            raised = True
        assert _refused(design, registry, "imu") is raised, index
        refused += int(raised)
    assert refused == 2


@pytest.mark.req("DES-058")
@pytest.mark.parametrize(
    ("change", "starts"),
    [
        ("shipped", True),
        ("selections in another order", True),
        ("16 bits", False),
        ("32 bits", False),
        ("unsigned", False),
        ("no selection of 27 pulses", False),
        ("a selection of 28 pulses", False),
    ],
)
def test_the_words_a_frame_device_sends_are_the_runs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, change: str, starts: bool
) -> None:
    """The gantry with its amplifier's part changed in the catalog every run reads."""
    name = next(item["part"] for item in GANTRY["components"] if item["name"] == "load_amp")
    registry = default_registry()
    facet = registry.part(name).frame_device
    assert facet is not None
    selections = list(facet.selections)
    last = next(item for item in selections if item.pulses == 27)
    others = [item for item in selections if item.pulses != 27]
    update: dict[str, Any] = {
        "shipped": {},
        "selections in another order": {"selections": selections[::-1]},
        "16 bits": {"word_bits": 16},
        "32 bits": {"word_bits": 32},
        "unsigned": {"signed": False},
        "no selection of 27 pulses": {"selections": others},
        "a selection of 28 pulses": {"selections": [*others, last.model_copy(update={"pulses": 28})]},
    }[change]
    changed = _with_part(registry, name, frame_device=facet.model_copy(update=update)).part(name)
    monkeypatch.setitem(registry._parts, name, changed)
    data = copy.deepcopy(GANTRY)
    assert (_run_error(data, tmp_path) is None) is starts
    assert _refused(_load(data, tmp_path), registry, "load_amp") is not starts


@pytest.mark.req("DES-058")
def test_a_line_names_the_pins_of_the_instances_own_type(tmp_path: Path) -> None:
    registry = default_registry()
    kind = registry.component_type("stepper_behavioral")
    names = {"coil_a": "phase_1", "coil_b": "phase_2"}
    pins = [pin.model_copy(update={"name": names.get(pin.name, pin.name)}) for pin in kind.electrical.pins]
    own = kind.model_copy(update={"electrical": kind.electrical.model_copy(update={"pins": pins})})
    types = {name: registry.component_type(name) for name in registry.type_names()}
    parts = {name: registry.part(name) for name in registry.part_names()}
    design = _load(_planted("no_driver"), tmp_path)
    lines = design_problems(design, Registry({**types, "stepper_behavioral": own}, {}, parts))
    (line,) = [line for line in lines if line.startswith("motor 'shoulder_motor': nothing drives it")]
    assert "to 'shoulder_motor.phase_1' and 'shoulder_motor.phase_2'" in line


@pytest.mark.req("DES-058")
def test_a_line_about_one_instance_says_so_in_the_singular(tmp_path: Path) -> None:
    data = copy.deepcopy(ARM)
    _keep(data, "logic_psu")
    for key in ("firmware", "power", "operator_messages"):
        data.pop(key, None)
    (line,) = design_problems(_load(data, tmp_path / "one"), default_registry())
    assert line.startswith("firmware: missing, and supply 'logic_psu' runs only with a controller")
    data = copy.deepcopy(ARM)
    _keep(data, "logic_psu")
    data.pop("power")
    (line,) = design_problems(_load(data, tmp_path / "controller"), default_registry())
    assert line.startswith("power: missing, so the controller has no supply")


@pytest.mark.req("DES-058")
def test_the_channel_counts_are_the_board_interfaces() -> None:
    header = (ROOT / "board_interface" / "mechsim_board.h").read_text(encoding="utf-8")
    counts = {name: int(count) for name, count in re.findall(r"#define MECHSIM_(\w+)_COUNT (\d+)u", header)}
    assert {
        "digital_input": counts["DIGITAL_IN"],
        "counter_input": counts["COUNTER"],
        "adc_input": counts["ADC"],
        "pulse_output": counts["AXIS"],
        "digital_output": counts["DIGITAL_OUT"],
    } == CHANNELS


# ===== The shipped tree's applications =================================


CALL = "mechsim_fw_add_app(mechsim_fw_robot app/robot/robot.c)\n"
TREES: dict[str, tuple[dict[str, str], bool]] = {
    "the call": ({"CMakeLists.txt": CALL}, True),
    "quoted, on a line of its own": (
        {"CMakeLists.txt": 'mechsim_fw_add_app(\n    "mechsim_fw_robot"\n    a.c)\n'},
        True,
    ),
    "in another CMake file of the tree": ({"CMakeLists.txt": "\n", "app/apps.cmake": CALL}, True),
    "after a hash in a string": ({"CMakeLists.txt": f'message("#")\n{CALL}'}, True),
    "after a hash in a bracket argument": ({"CMakeLists.txt": f"message([[#]]) {CALL}"}, True),
    "after an escaped quote": ({"CMakeLists.txt": f'message(\\")\n{CALL}message(\\")\n'}, True),
    "another design's": ({"CMakeLists.txt": "mechsim_fw_add_app(mechsim_fw_arm a.c)\n"}, False),
    "a longer name": ({"CMakeLists.txt": "mechsim_fw_add_app(mechsim_fw_robot2 a.c)\n"}, False),
    "commented out": ({"CMakeLists.txt": f"# {CALL}"}, False),
    "in a block comment": ({"CMakeLists.txt": f"#[=[\n{CALL}]=]\n"}, False),
    "in what an earlier build left": ({"CMakeLists.txt": "\n", "build/host/CMakeFiles/clean.cmake": CALL}, False),
}


@pytest.mark.req("DES-058", "DES-040")
@pytest.mark.parametrize("name", list(TREES))
def test_the_shipped_trees_application_is_its_name_in_a_cmake_file(tmp_path: Path, name: str) -> None:
    files, expected = TREES[name]
    for file, text in files.items():
        (tmp_path / file).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / file).write_text(text, encoding="utf-8")
    assert names_target(tmp_path, "mechsim_fw_robot") is expected


@pytest.mark.req("DES-058", "DES-040")
def test_the_shipped_tree_names_the_shipped_designs_and_no_other() -> None:
    tree = ROOT / "firmware"
    found = [name for name in ("arm", "gantry", "robot", "pendulum") if names_target(tree, f"mechsim_fw_{name}")]
    assert found == ["arm", "gantry"]


@pytest.mark.req("DES-058", "DES-040")
def test_only_the_shipped_tree_is_asked_for_its_applications(tmp_path: Path) -> None:
    """The same files without an application: refused as `firmware`, however the path is written, and not as `myfw`."""
    data = copy.deepcopy(ARM)
    for name in ("firmware", "myfw"):
        (tmp_path / name).mkdir()
        for file in ("CMakeLists.txt", "CMakePresets.json"):
            (tmp_path / name / file).write_text("\n", encoding="utf-8")
    found = {}
    for path in ("firmware", "./firmware", "myfw"):
        data["firmware"]["path"] = path
        found[path] = design_problems(_load(data, tmp_path), default_registry(), tmp_path)
    assert found["myfw"] == []
    for path in ("firmware", "./firmware"):
        (line,) = found[path]
        assert line.startswith(f"firmware: '{path}/CMakeLists.txt' builds no application for design 'arm': add ")


# ===== A design validate passes starts a run ============================


def _unhinged(data: Data) -> list[tuple[str, Callable[[Data], None]]]:
    """Each body, joint and closure taken out alone."""

    def drop(d: Data, section: str, name: str) -> None:
        d[section] = [item for item in d[section] if item["name"] != name]

    made: list[tuple[str, Callable[[Data], None]]] = []
    for section in ("bodies", "joints", "closures"):
        for item in data[section]:
            made.append((f"no {section} {item['name']}", lambda d, s=section, n=item["name"]: drop(d, s, n)))
    return made


def _removals(data: Data) -> list[tuple[str, Callable[[Data], None]]]:
    """Each component, wire, rail consumer, controller signal and firmware field of the design, taken out alone."""
    made: list[tuple[str, Callable[[Data], None]]] = []
    for item in data["components"]:
        made.append((f"component {item['name']}", lambda d, n=item["name"]: _without_component(d, n)))
    for item in data["wiring"]:
        ends = (item["source"], item["destination"])
        made.append((f"wire {' '.join(ends)}", lambda d, e=ends: _without_wire(d, *e)))
    for rail in data["power"]["rails"]:
        for name in rail["consumers"]:
            made.append((f"consumer {name}", lambda d, r=rail["name"], n=name: _without_consumer(d, r, n)))
    for item in data["pin_bindings"]:
        made.append((f"signal {item['signal']}", lambda d, s=item["signal"]: _without_signal(d, s)))
    for name in data["firmware"]:
        made.append((f"firmware {name}", lambda d, n=name: _without_firmware_field(d, n)))
    return made


# The fields that name another part of the design, and the list whose names they take.
NAMING = {"joint": "joints", "body": "bodies", "supply": "components", "parent": "bodies", "child": "bodies"}
FREE = {
    "revolute": {
        "axis": [0.0, 0.0, 1.0],
        "angular": [{"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}],
    },
    "prismatic": {"axis": [0.0, 0.0, 1.0], "linear": [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}]},
    "fixed": {},
}
Edits = list[tuple[str, Callable[[Data], None]]]


def _at(data: Any, path: Steps) -> Any:
    for key in path:
        data = data[key]
    return data


def _set(data: Data, path: Steps, value: Any) -> None:
    _at(data, path[:-1])[path[-1]] = copy.deepcopy(value)


def _exchange(data: Data, section: str, first: int, second: int, key: str) -> None:
    items = data[section]
    items[first][key], items[second][key] = items[second][key], items[first][key]


def _retype(data: Data, index: int, kind: str) -> None:
    joint = data["joints"][index]
    for key in ("axis", "angular", "linear"):
        joint.pop(key, None)
    joint.update(type=kind, **copy.deepcopy(FREE[kind]))


def _swaps(data: Data) -> Edits:
    """Each name of a joint, body or supply changed for another of the design, each part for another of its type, each
    joint made another type, the gates turned round, and any two wires' ends, bindings' pins and signals exchanged."""
    made: Edits = []
    registry = default_registry()
    for path in _nodes(data):
        value, key, where = _at(data, path), path[-1], ".".join(map(str, path))
        others: list[str] = []
        if key in NAMING and isinstance(value, str):
            others = [item["name"] for item in data.get(NAMING[str(key)], [])]
            if key == "parent":
                others.append("world")
        elif key == "part" and isinstance(value, str):
            others = [name for name in registry.part_names() if registry.part(name).type == registry.part(value).type]
        elif key == "gated_by" and len(value) > 1:
            made.append((f"{where} turned round", lambda d, p=path, v=value[::-1]: _set(d, p, v)))
        for other in others:
            if other != value:
                made.append((f"{where} is {other}", lambda d, p=path, v=other: _set(d, p, v)))
    for index, joint in enumerate(data["joints"]):
        for kind in FREE:
            if kind != joint["type"]:
                made.append((f"joint {joint['name']} is {kind}", lambda d, i=index, k=kind: _retype(d, i, k)))
    for section, keys in (("wiring", ["destination"]), ("pin_bindings", ["pin", "signal"])):
        for (a, b), key in itertools.product(itertools.combinations(range(len(data.get(section, []))), 2), keys):
            made.append(
                (f"{section} {a} and {b}, {key}", lambda d, s=section, a=a, b=b, k=key: _exchange(d, s, a, b, k))
            )
    return made


def _additions(data: Data) -> Edits:
    """Each component, body, joint and closure a second time under another name, each instance on each list of a rail,
    a wire from each source to the end of each other wire, and air with drag on each body."""
    made: Edits = []
    for section in ("components", "bodies", "joints", "closures"):
        for item in data.get(section, []):
            twin = {**copy.deepcopy(item), "name": f"{item['name']}_twin"}
            twin.pop("signals", None)
            made.append((f"{section} {twin['name']}", lambda d, s=section, v=twin: d[s].append(copy.deepcopy(v))))
    for index, rail in enumerate(data.get("power", {}).get("rails", [])):
        for key, item in itertools.product(("consumers", "gated_by"), data["components"]):
            if item["name"] not in rail.get(key, []):
                path = ("power", "rails", index, key)
                made.append(
                    (
                        f"{item['name']} in {key}",
                        lambda d, p=path, n=item["name"]: _at(d, p[:-1]).setdefault(p[-1], []).append(n),
                    )
                )
    for first, second in itertools.permutations(data.get("wiring", []), 2):
        wire = (first["source"], second["destination"])
        made.append((f"wire {' '.join(wire)}", lambda d, w=wire: _wire(d, *w)))
    for index, body in enumerate(data["bodies"]):
        made.append((f"drag on {body['name']}", lambda d, i=index: _set(d, ("bodies", i, "drag"), {})))
    made.append(("air", lambda d: _set(d, ("environment", "air_density"), "1.2 kg/m**3")))
    return made


def _onto_the_linkage(data: Data) -> Edits:
    """The arm's motor, gear, encoder and brake on the joints of a design that has no component."""
    made: Edits = []
    joints = [item["name"] for item in data["joints"]]
    for name in ("elbow_motor", "elbow_gear", "elbow_encoder", "elbow_brake"):
        for joint, body in zip(joints, [item["name"] for item in data["bodies"]][::-1], strict=True):
            item = copy.deepcopy(_component(ARM, name))
            item.pop("signals", None)
            for holder in (item.get("senses", {}), item.get("acts_on", {}), *item.get("mechanical", [])):
                holder.update({key: value for key, value in (("joint", joint), ("body", body)) if key in holder})
            made.append(
                (f"{name} on {joint}", lambda d, v=item: d.setdefault("components", []).append(copy.deepcopy(v)))
            )
    return made


def _power_wires(data: Data) -> list[Data]:
    registry = default_registry()
    kinds = {item["name"]: registry.component_type(item["type"]).electrical.pins for item in data["components"]}

    def direction(end: str) -> str:
        name, _, port = end.partition(".")
        return next(str(pin.direction) for pin in kinds[name] if pin.name == port)

    return [wire for wire in data["wiring"] if direction(wire["destination"]) == "power_in"]


def _power(data: Data) -> Edits:
    """The rails and what feeds them: each consumer off its rail's list, off its wire, off both, on another rail's list,
    on its wire, on both rails; the gates none, turned round, without the first; the controller on another rail; each
    power wire gone, or from another power pin."""
    made: Edits = []
    rails = {rail["name"]: rail for rail in data["power"]["rails"]}
    wires = _power_wires(data)
    fed = {wire["destination"].partition(".")[0]: (wire["source"], wire["destination"]) for wire in wires}
    outlets = {name: fed[rail["consumers"][0]][0] for name, rail in rails.items()}

    def take(d: Data, rail: str, name: str, listed: bool, wired: bool) -> None:
        if listed:
            _without_consumer(d, rail, name)
        if wired:
            _without_wire(d, *fed[name])

    def give(d: Data, rail: str, name: str, listed: bool, wired: bool) -> None:
        if listed:
            _rail(d, rail)["consumers"].append(name)
        if wired:
            _wire(d, outlets[rail], fed[name][1])

    ways = (("list", True, False), ("wire", False, True), ("list and wire", True, True))
    for rail, item in rails.items():
        for name, (what, listed, wired) in itertools.product(item["consumers"], ways):
            made.append(
                (f"{name} off {rail}, {what}", lambda d, a=(rail, name, listed, wired): take(d, *a)),
            )
            for other in [found for found in rails if found != rail]:
                made.append((f"{name} on {other} too, {what}", lambda d, a=(other, name, listed, wired): give(d, *a)))
        gates = item.get("gated_by", [])
        more = [gate for found in rails.values() for gate in found.get("gated_by", []) if gate not in gates]
        chains = {"no gates": [], "gates turned round": gates[::-1], "a gate less": gates[1:]}
        for what, chain in {**chains, "a gate more": [*gates, *more[:1]]}.items():
            if chain != gates:
                made.append((f"{rail}: {what}", lambda d, r=rail, c=chain: _rail(d, r).update(gated_by=list(c))))
        if rail != data["power"]["controller_rail"]:
            made.append((f"the controller on {rail}", lambda d, r=rail: d["power"].update(controller_rail=r)))
    for wire in wires:
        ends = (wire["source"], wire["destination"])
        made.append((f"power wire {' '.join(ends)}", lambda d, e=ends: _without_wire(d, *e)))
        for source in sorted({item["source"] for item in wires} - {ends[0]}):
            made.append(
                (f"{ends[1]} from {source}", lambda d, e=ends, s=source: (_without_wire(d, *e), _wire(d, s, e[1])))
            )
    return made


def _what_is_held_and_sensed(data: Data) -> Edits:
    return [(said, edit) for said, edit in _swaps(data) if ".acts_on." in said or ".senses." in said]


def _beside_the_arm(linkage: Data) -> Data:
    """The arm and its controller with the linkage 5 m beside it, whose joints its brakes and sensors may name: on the
    linkage alone every electrical part lacks a controller, and that line hides what the rules after it say."""
    data = copy.deepcopy(ARM)
    for section in ("bodies", "joints", "closures"):
        data.setdefault(section, []).extend(copy.deepcopy(linkage[section]))
    for joint in data["joints"]:
        if joint["name"] in ("crank_pivot", "rocker_pivot"):
            joint["placement"]["position"][0] = f"{5.0 + read_quantity(joint['placement']['position'][0]).magnitude} m"
    return data


FOUR_BAR = _data("four_bar")
CONTROLLED = _beside_the_arm(FOUR_BAR)
EDITS: dict[str, tuple[Data, tuple[Callable[[Data], Edits], ...]]] = {
    "arm": (ARM, (_power, _removals, _what_is_held_and_sensed, _swaps, _additions)),
    "four_bar": (FOUR_BAR, (_unhinged, _swaps, _additions, _onto_the_linkage)),
    "four_bar with a controller": (CONTROLLED, (_what_is_held_and_sensed, _swaps, _additions)),
    # Its logic supply is left to the cases, so what is wrong with that rail is the check's alone to say.
    "gantry": (GANTRY, (_power,)),
}
# How the run's error opens when the machine is what cannot start: no line of a design's check (DES-058).
MACHINE = "run physics at step 0: "


def _others(data: Data) -> list[str]:
    """What a case says to give an open supply each power component but the one it falls back to."""
    registry = default_registry()
    declared = {item["name"]: item.get("default") for item in data.get("open_parameters", [])}
    supplies = [
        item["name"] for item in data.get("components", []) if registry.component_type(item["type"]).category == "power"
    ]
    said: list[str] = []
    for rail in data.get("power", {}).get("rails", []):
        name = rail["supply"].removeprefix("${").removesuffix("}")
        if name in declared and name != rail["supply"]:
            said.extend(f"parameters: {{{name}: {other}}}\n" for other in supplies if other != declared[name])
    return said


def _judged(data: Data, lines: Sequence[str], folder: Path) -> tuple[str, str]:
    """What becomes of a design `validate` has `lines` for: `started`, `refused`, `machine`, or `another value` where
    an open supply's default is refused and another one runs, and why that is not what the lines say, or nothing."""
    others = _others(data)
    error = _run_error(data, folder)
    if len(lines) == 0:
        if error is None:
            return "started", ""
        if error.startswith(MACHINE):
            return "machine", ""
        if any(_run_error(data, folder, more=more) is None for more in others):
            return "another value", ""
        return "refused", f"validate [], run {error}"
    if any(_run_error(data, folder, checked=False, more=more) is None for more in ["", *others]):
        return "started", f"runs, and is refused by the check alone: {lines}"
    said = str(error).splitlines()
    # A rail that another supply makes right is told by the run alone, which has the default.
    if list(lines) == said or (len(others) > 0 and set(lines) <= set(said)):
        return "refused", ""
    return "refused", f"validate {lines}, run {error}"


def _sweep(name: str, folder: Path, count: int, seed: int, enough: int = 1000) -> tuple[dict[str, int], list[str]]:
    """What becomes of `count` edited designs that load, one or two edits each, the first from each way of editing in
    turn (`_judged`), and a line for each that `validate` and a run do not agree on, `enough` of them at most. A run is
    refused with `validate`'s own lines, so each refused design is run once more without them: one that starts then is
    a design that runs and is refused. `warned` counts those that start with a likely mistake (DES-061): a warning is
    no refusal, and none of the looks fails on any of them.

    Not seen here: a line that is wrong beside one that is right, since the design is refused either way (the planted
    mistakes have all their lines compared); what a case gives but an open supply (`rates`, `parameters`: their own
    tests); the files of a firmware folder (`tests/unit/test_firmware_application.py`); a type or part no shipped
    catalog has; and a rule whose every refusal the builder has as well, on a design without an open value."""
    base, ways = EDITS[name]
    drawn = random.Random(seed)
    made = [way(base) for way in ways]
    registry = default_registry()
    counts = dict.fromkeys(("schema", "refused", "started", "warned", "machine", "another value"), 0)
    wrong: list[str] = []
    seen: set[tuple[str, ...]] = set()
    judged, turn, missed = 0, 0, 0
    while judged < count and len(wrong) < enough:
        if missed > 40:
            turn, missed = turn + 1, 0  # What this way makes is used up, or all of it the schema's to refuse.
        missed += 1
        combination = [drawn.choice(made[turn % len(made)])]
        if drawn.random() < 0.5:
            combination.append(drawn.choice(drawn.choice(made)))
        what = tuple(sorted(said for said, _ in combination))
        if what in seen:
            continue
        seen.add(what)
        data = copy.deepcopy(base)
        try:
            for _, edit in combination:
                edit(data)
            design = _load(data, folder, registry)
        except (DesignError, LookupError, StopIteration, ValueError):
            counts["schema"] += 1  # Refused by the schema, or the second edit's place went with the first.
            continue
        judged, turn, missed = judged + 1, turn + 1, 0
        likely = design_warnings(design, registry)
        became, but = _judged(data, design_problems(design, registry), folder)
        counts[became] += 1
        if became == "started" and len(likely) > 0:
            counts["warned"] += 1
        failed = [line for line in likely if line.startswith(LOOK_FAILED)]
        if len(failed) > 0:
            wrong.append(f"{' + '.join(what)}: {failed}")
        if but != "":
            wrong.append(f"{' + '.join(what)}: {but}")
    return counts, wrong


# How many designs the short test judges of each base, 40 to 50 s of one worker in all, and the seed it draws by: one of
# those whose draws reach the brakes, the sensors and the rails, as the seeded faults below ask of them.
SHORT = {"arm": 14, "four_bar": 12, "four_bar with a controller": 9, "gantry": 9}
SEED = 13


@pytest.mark.req("DES-058")
@pytest.mark.parametrize("name", list(EDITS))
def test_what_validate_passes_starts_a_run_and_what_it_refuses_does_not(tmp_path: Path, name: str) -> None:
    counts, wrong = _sweep(name, tmp_path, SHORT[name], SEED)
    assert wrong == []
    assert min(counts["started"], counts["refused"]) >= 2, counts
    assert counts["machine"] <= 1, counts


@pytest.mark.req("DES-058")
@pytest.mark.long_run
@pytest.mark.parametrize(
    ("name", "count"), [("arm", 400), ("four_bar", 160), ("four_bar with a controller", 160), ("gantry", 120)]
)
def test_what_validate_passes_starts_a_run_over_a_wide_sweep(tmp_path: Path, name: str, count: int) -> None:
    """At about a second each, two of the gantry."""
    counts, wrong = _sweep(name, tmp_path, count, seed=1158)
    assert wrong == []
    assert min(counts["started"], counts["refused"]) >= count // 10, counts
    if name != "four_bar":  # The linkage alone has nothing electrical, and the edits give it no switch.
        assert counts["warned"] >= count // 50, counts
    assert counts["machine"] <= count // 20, counts


@pytest.mark.req("DES-058")
@pytest.mark.long_run
@pytest.mark.parametrize("name", list(EDITS))
def test_the_property_fails_on_a_rule_that_refuses_a_design_that_runs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    """The run is refused with the same function's lines, so the two agree on a rule nobody needs: every design without
    a mistake is refused here, and the run that does not ask must be what tells. The short test's draws."""
    from mechsim.testing import core_driver

    asked = design_problems

    def stricter(design: Design, registry: Registry, root: Path | None = None, **given: Any) -> list[str]:
        lines = asked(design, registry, root, **given)
        return lines or ["seeded: a line no run needs"]

    monkeypatch.setattr(core_driver, "design_problems", stricter)
    monkeypatch.setitem(globals(), "design_problems", stricter)
    _, wrong = _sweep(name, tmp_path, SHORT[name], SEED, enough=1)
    assert len(wrong) == 1
    assert wrong[0].endswith("runs, and is refused by the check alone: ['seeded: a line no run needs']")


@pytest.mark.req("DES-058")
@pytest.mark.long_run
@pytest.mark.parametrize(
    ("name", "rule"),
    [
        ("arm", "_check_brakes"),
        ("arm", "_check_sensors"),
        ("four_bar", "_check_firmware"),
        ("four_bar with a controller", "_check_brakes"),
        ("four_bar with a controller", "_check_sensors"),
        ("gantry", "_check_rails"),
    ],
)
def test_the_property_fails_on_a_rule_that_is_gone(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, name: str, rule: str
) -> None:
    """The short test's draws. On the linkage alone no rule after the controller's can show: any electrical part of it
    lacks one. Of a rail the builder says as much, unless its supply is open: hence the gantry."""
    monkeypatch.setattr(preflight, rule, lambda *_: None)
    _, wrong = _sweep(name, tmp_path, SHORT[name], SEED, enough=1)
    assert len(wrong) == 1
    assert ": validate [], run " in wrong[0]


@pytest.mark.req("DES-058")
@pytest.mark.long_run
@pytest.mark.parametrize(
    ("rule", "was", "turned"),
    [
        ("_check_supplied", "if name not in wired.derived:", "if name in wired.derived:"),
        ("_check_supplied", "if name not in rail.consumers:", "if name in rail.consumers:"),
        ("_check_rails", "(len(said.lines) > 0, supply != stands,", "(len(said.lines) > 0, supply == stands,"),
        ("_check_rails", "for _, said, fed in sorted(", "for _, said, fed in [] and sorted("),
    ],
    ids=["listed", "wired", "the supply gone by", "no supply told"],
)
def test_the_property_fails_on_a_condition_of_the_rails_turned(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, rule: str, was: str, turned: str
) -> None:
    text = inspect.getsource(getattr(preflight, rule))
    assert text.count(was) == 1
    made: dict[str, Any] = {}
    exec(
        compile(f"from __future__ import annotations\n{text.replace(was, turned)}", rule, "exec"), vars(preflight), made
    )
    monkeypatch.setattr(preflight, rule, made[rule])
    _, wrong = _sweep("gantry", tmp_path, SHORT["gantry"], SEED, enough=1)
    assert len(wrong) == 1


# ===== A baseline beside a design no run starts =========================


@pytest.mark.req("TST-027", "DES-058")
@pytest.mark.parametrize("refused_by", ["the builder", "the wiring"])
def test_a_baseline_goes_by_who_refuses_a_design_its_case_has_closed(tmp_path: Path, refused_by: str) -> None:
    """The value the case gives makes the design one no run starts. Where it does not build, the design is the reason
    and nothing is written; where it builds and cannot be wired, the case is, and stands as `not_run`: as when each was
    found in its own step, though both now have the lines of one check."""
    data = copy.deepcopy(ARM)
    data["status"] = "draft"
    declared = {"name": "chosen", "dimension": "choice", "owed_by": "a case", "note": "test"}
    data["open_parameters"] = [declared]
    if refused_by == "the builder":
        _rail(data, "motor_power")["gated_by"][0] = "${chosen}"
        value, said = "elbow_brake", "rail 'motor_power': its wires pass through"
    else:
        _component(data, "elbow_brake")["acts_on"]["joint"] = "${chosen}"
        value, said = "elbow", "brake 'elbow_brake': it cannot hold joint 'elbow', which gear 'elbow_gear' moves"
    path = _write(data, tmp_path)
    folder = tmp_path / "cases"
    folder.mkdir()
    mode = "controller_mode: native\n"
    text = CASE.format(name="arm", version=data["version"], mode=mode, body=data["bodies"][0]["name"])
    (folder / "T1.yaml").write_text(f"{text}parameters: {{chosen: {value}}}\n", encoding="utf-8")
    baseline = tmp_path / "baseline.yaml"
    argv = ["suite", folder, "--design", path, "--out", tmp_path / "runs", "--write-baseline", baseline]
    out, err = io.StringIO(), io.StringIO()
    assert main([str(word) for word in argv], None, out, err) == EXIT_ERROR
    assert said in out.getvalue()
    if refused_by == "the builder":
        reason = "T1 did not run: its design does not build, as its error in the report says"
        assert err.getvalue() == f"--write-baseline: nothing written: {reason}\n"
        assert not baseline.exists()
    else:
        assert err.getvalue() == ""
        assert "status: not_run\n" in baseline.read_text(encoding="utf-8")
