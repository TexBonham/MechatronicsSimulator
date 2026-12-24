"""What a run would refuse, found in the design alone (DES-058): planted mistakes, designs that must pass, open values
in every field, and the property that a design `validate` passes also starts a run."""

from __future__ import annotations

import ast
import copy
import itertools
import random
import re
import shutil
import sys
import tempfile
from collections.abc import Callable, Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.builder import build, preflight
from mechsim.builder.preflight import CHANNELS, PORTS, builds_application, design_problems
from mechsim.design.chip import shipped_chips
from mechsim.design.schema import Design, DesignError, design_materials, load_design
from mechsim.facade.service import Facade, default_services
from mechsim.library.registry import Registry, default_registry
from mechsim.units import UnitError, read_quantity
from tests.unit.firmware_support import copy_tree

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


def _run_error(data: Data, folder: Path) -> str | None:
    """Five steps of the design at rest under the native controller: why the run was refused, or None. The builds of
    the arm and the gantry at 1 kHz are those every test shares."""
    shared = data["name"] in ("arm", "gantry") and data.get("firmware", {}).get("tick_rate", "1 kHz") == "1 kHz"
    if shared:
        return _run(data, folder)
    with own_builds():
        return _run(data, folder)


def _run(data: Data, folder: Path) -> str | None:
    path = _write(data, folder)
    mode = ""
    if "firmware" in data:
        mode = "controller_mode: native\n"
    case = folder / "T1.yaml"
    text = CASE.format(name=data["name"], version=data["version"], mode=mode, body=data["bodies"][0]["name"])
    case.write_text(text, encoding="utf-8")
    result = Facade(default_services()).run_case(case, path, out_dir=folder / "runs")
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
    _assert_lines([line.removeprefix(f"{path}: ") for line in checked.errors], PLANTS[name].lines)
    assert _run_error(data, tmp_path) is not None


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
    """The catalog and the arm with every type under another name: the same mistakes in the same words, but for the
    type names a line quotes."""
    registry = default_registry()
    names = sorted(registry.type_names(), key=len, reverse=True)
    types = {f"own_{name}": registry.component_type(name).model_copy(update={"name": f"own_{name}"}) for name in names}
    parts = {
        name: registry.part(name).model_copy(update={"type": f"own_{registry.part(name).type}"})
        for name in registry.part_names()
    }
    renamed = Registry(types, {}, parts)
    for plant in ("no_driver", "no_gear", "brake_on_the_moved_joint", "encoder_on_a_fixed_joint", "step_not_bound"):
        design = _load(_planted(plant), tmp_path / plant)
        own = design.model_copy(
            update={"components": [item.model_copy(update={"type": f"own_{item.type}"}) for item in design.components]}
        )
        assert design_problems(own, renamed)[:1] == design_problems(design, registry)[:1]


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
def test_the_ports_are_those_of_the_cores_components(tmp_path: Path) -> None:
    """`PORTS` restates what the signal layer asks of a built-in, since the check runs without the core: compared here
    with every component the arm and the gantry make. A driver's outputs to its motor, and a sensor's reading of the
    plant, are the layer's own and no pin of the design."""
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
            if kind not in PORTS or kind in seen:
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
            ports = PORTS[kind]
            stated = {*ports.inputs, *ports.runner}
            if ports.rail is not None:
                stated.add(ports.rail)
            assert {item for item in inputs if item in pins or item == "estop_loop"} == stated, kind
    assert seen == set(PORTS)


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


# ===== Reading the firmware's CMakeLists.txt ============================


CALL = "mechsim_fw_add_app(mechsim_fw_robot app/robot/robot.c)\n"
# The shipped tree's own function (`firmware/CMakeLists.txt`), and one that puts the start of the name before its own.
SCAFFOLD = (
    "function(mechsim_fw_add_app name)\n    set(sources ${ARGN})\n    add_library(${name} STATIC ${sources})\n"
    "    add_library(${name}_native SHARED ${sources})\nendfunction()\n"
)
ADDS_START = "function(mechsim_fw_add_design design)\n    mechsim_fw_add_app(mechsim_fw_${design} a.c)\nendfunction()\n"
PRESET = '{"configurePresets": [{"name": "host", "cacheVariables": %s}]}'
BY_SETTING = 'set(A arm CACHE STRING "")\ninclude(on/${A}.cmake)\n'
TREES: dict[str, tuple[dict[str, str], bool]] = {
    "the call": ({"CMakeLists.txt": CALL}, True),
    "over lines and quoted": ({"CMakeLists.txt": 'mechsim_fw_add_app(\n    "mechsim_fw_robot"\n    a.c)\n'}, True),
    "its own library": ({"CMakeLists.txt": "add_library(mechsim_fw_robot_native SHARED a.c)\n"}, True),
    "another design's": ({"CMakeLists.txt": "mechsim_fw_add_app(mechsim_fw_arm a.c)\n"}, False),
    "a longer name": ({"CMakeLists.txt": "mechsim_fw_add_app(mechsim_fw_robot2 a.c)\n"}, False),
    "commented out": ({"CMakeLists.txt": f"# {CALL}"}, False),
    "in a block comment": ({"CMakeLists.txt": f"#[[\n{CALL}]]\n"}, False),
    "after a hash in a string": ({"CMakeLists.txt": f'message("#")\n{CALL}'}, True),
    "included": ({"CMakeLists.txt": "include(apps.cmake)\n", "apps.cmake": CALL}, True),
    "included by a known variable": (
        {"CMakeLists.txt": "set(HERE cmake)\ninclude(${HERE}/apps.cmake)\n", "cmake/apps.cmake": CALL},
        True,
    ),
    "in a folder of the tree": ({"CMakeLists.txt": "add_subdirectory(apps)\n", "apps/CMakeLists.txt": CALL}, True),
    "a folder without it": ({"CMakeLists.txt": "add_subdirectory(apps)\n", "apps/CMakeLists.txt": "\n"}, False),
    "files that include each other": (
        {"CMakeLists.txt": "include(a.cmake)\n", "a.cmake": "include(a.cmake)\ninclude(CMakeLists.txt)\n"},
        False,
    ),
    "a name from a variable": ({"CMakeLists.txt": "mechsim_fw_add_app(mechsim_fw_${DESIGN} a.c)\n"}, True),
    "an include it cannot resolve": ({"CMakeLists.txt": "include(${ELSEWHERE}/apps.cmake)\n"}, True),
    "a path changed after it is set": (
        {"CMakeLists.txt": "set(A apps)\nstring(APPEND A .cmake)\ninclude(cmake/${A})\n", "cmake/apps.cmake": CALL},
        True,
    ),
    "a path changed after it is set, where the first one is a file too": (
        {
            "CMakeLists.txt": "set(A apps)\ncmake_path(APPEND A mine)\nadd_subdirectory(${A})\n",
            "apps/CMakeLists.txt": "\n",
            "apps/mine/CMakeLists.txt": CALL,
        },
        True,
    ),
    "a loop over a name set before": (
        {
            "CMakeLists.txt": "set(d none)\nforeach(d arm robot)\n    include(app/${d}.cmake)\nendforeach()\n",
            "app/none.cmake": "\n",
            "app/robot.cmake": CALL,
        },
        True,
    ),
    "a setting no preset gives": (
        {"CMakeLists.txt": 'set(A none CACHE STRING "")\ninclude(${A}/apps.cmake)\n', "none/apps.cmake": "\n"},
        False,
    ),
    "a setting whose presets name the folder": (
        {
            "CMakeLists.txt": 'set(A "" CACHE STRING "")\nif(A)\n    include(on/${A}/a.cmake)\nendif()\n',
            "CMakePresets.json": '{"configurePresets": [{"name": "x", "cacheVariables": {"A": "robot"}}]}',
            "on/robot/a.cmake": CALL,
        },
        True,
    ),
    "the same without the application": (
        {
            "CMakeLists.txt": 'set(A "" CACHE STRING "")\nif(A)\n    include(on/${A}/a.cmake)\nendif()\n',
            "CMakePresets.json": '{"configurePresets": [{"name": "x", "cacheVariables": {"A": {"value": "arm"}}}]}',
            "on/arm/a.cmake": "\n",
        },
        False,
    ),
    "a setting whose presets are kept elsewhere": (
        {
            "CMakeLists.txt": 'set(A none CACHE STRING "")\ninclude(${A}/apps.cmake)\n',
            "CMakePresets.json": '{"include": ["more.json"]}',
            "none/apps.cmake": "\n",
        },
        True,
    ),
    "a setting a preset leaves as it is": (
        {"CMakeLists.txt": BY_SETTING, "CMakePresets.json": PRESET % '{"A": null}', "on/arm.cmake": "\n"},
        False,
    ),
    "a setting a preset switches on": (
        {
            "CMakeLists.txt": BY_SETTING,
            "CMakePresets.json": PRESET % '{"A": true}',
            "on/arm.cmake": "\n",
            "on/TRUE.cmake": CALL,
        },
        True,
    ),
    "a setting the run gives": (
        {
            "CMakeLists.txt": BY_SETTING.replace("A arm", "MECHSIM_APP_TICK_HZ 100").replace(
                "{A}", "{MECHSIM_APP_TICK_HZ}"
            ),
            "on/100.cmake": "\n",
            "on/1000.cmake": CALL,
        },
        True,
    ),
    **{
        f"a file CMake reads by the preset's {name}": (
            {"CMakeLists.txt": "\n", "CMakePresets.json": PRESET % f'{{"{name}": "${{sourceDir}}/own.cmake"}}'},
            True,
        )
        for name in (
            "CMAKE_PROJECT_INCLUDE",
            "CMAKE_PROJECT_INCLUDE_BEFORE",
            "CMAKE_PROJECT_mechsim_firmware_INCLUDE",
            "CMAKE_PROJECT_TOP_LEVEL_INCLUDES",
            "CMAKE_MODULE_PATH",
        )
    },
    **{
        f"presets that are not as CMake reads them: {text}": ({"CMakeLists.txt": "\n", "CMakePresets.json": text}, True)
        for text in (
            "[1, 2]",
            "no json",
            '{"configurePresets": ["host", 3]}',
            '{"configurePresets": null}',
            '{"configurePresets": {"host": {}}}',
            PRESET % "null",
            PRESET % '["A=1"]',
            PRESET % '{"A": 1}',
            PRESET % '{"A": {"value": ["b"]}}',
        )
    },
    "a file it does not find": ({"CMakeLists.txt": "include(made/by/the/build.cmake)\n"}, True),
    "a folder it does not find": ({"CMakeLists.txt": "add_subdirectory(made)\n"}, True),
    "a variable set once and only read": (
        {"CMakeLists.txt": "set(A cmake)\nmessage(${A})\ninclude(${A}/apps.cmake)\n", "cmake/apps.cmake": "\n"},
        False,
    ),
    "a variable set twice": ({"CMakeLists.txt": "set(A x)\nset(A y)\ninclude(${A}/apps.cmake)\n"}, True),
    "code CMake writes": ({"CMakeLists.txt": "cmake_language(EVAL CODE ${LINES})\n"}, True),
    "a module folder": ({"CMakeLists.txt": "set(CMAKE_MODULE_PATH cmake)\ninclude(Apps)\n"}, True),
    "a module of a folder given elsewhere": ({"CMakeLists.txt": "include(Apps)\n"}, True),
    "a module that only sounds like CMake's own": ({"CMakeLists.txt": "include(CMakeApps)\n"}, True),
    "a package of its own": ({"CMakeLists.txt": "find_package(Apps)\n"}, True),
    "a module of CMake's own": ({"CMakeLists.txt": "include(FetchContent)\ninclude(CheckCCompilerFlag)\n"}, False),
    "a function of the tree's own that adds the name's start": (
        {"CMakeLists.txt": SCAFFOLD + ADDS_START + "mechsim_fw_add_design(robot)\n"},
        True,
    ),
    "the same as a macro": (
        {"CMakeLists.txt": SCAFFOLD + ADDS_START.replace("function", "macro") + "mechsim_fw_add_design(robot)\n"},
        True,
    ),
    "the same called from a file it includes": (
        {
            "CMakeLists.txt": SCAFFOLD + ADDS_START + "include(apps.cmake)\n",
            "apps.cmake": "mechsim_fw_add_design(robot)\n",
        },
        True,
    ),
    "the shipped function made to take the short name": (
        {
            "CMakeLists.txt": SCAFFOLD.replace("${name}", "mechsim_fw_${name}")
            + "mechsim_fw_add_app(arm arm.c)\nmechsim_fw_add_app(robot robot.c)\n"
        },
        True,
    ),
    "the shipped function that sets its own name again": (
        {
            "CMakeLists.txt": SCAFFOLD.replace("ARGN})", "ARGN})\n    set(name mechsim_fw_${name})")
            + "mechsim_fw_add_app(robot robot.c)\n"
        },
        True,
    ),
    "a function that adds each folder": (
        {
            "CMakeLists.txt": SCAFFOLD
            + "function(mechsim_fw_add_all)\n    file(GLOB found app/*)\n    foreach(folder ${found})\n"
            "        get_filename_component(design ${folder} NAME)\n"
            "        mechsim_fw_add_app(mechsim_fw_${design} ${folder}/${design}.c)\n    endforeach()\nendfunction()\n"
            "mechsim_fw_add_all()\n"
        },
        True,
    ),
    "a function that adds an ending the target has": (
        {
            "CMakeLists.txt": SCAFFOLD
            + "function(add_kind start)\n    mechsim_fw_add_app(${start}_robot a.c)\nendfunction()\n"
            + "add_kind(mechsim_fw)\n"
        },
        True,
    ),
    "a function inside a function": (
        {"CMakeLists.txt": "function(a)\n" + ADDS_START + "mechsim_fw_add_design(robot)\nendfunction()\na()\n"},
        True,
    ),
    "the shipped function alone, for others": (
        {"CMakeLists.txt": SCAFFOLD + "mechsim_fw_add_app(mechsim_fw_arm arm.c)\n"},
        False,
    ),
    "the shipped function given a name from a variable": (
        {
            "CMakeLists.txt": SCAFFOLD
            + "foreach(d arm robot)\n    mechsim_fw_add_app(mechsim_fw_${d} a.c)\nendforeach()\n"
        },
        True,
    ),
    "a function handing its name on": (
        {
            "CMakeLists.txt": SCAFFOLD
            + "function(add_mine design)\n    mechsim_fw_add_app(${design} a.c)\nendfunction()\n"
            + "add_mine(mechsim_fw_arm)\n"
        },
        False,
    ),
    "after a hash in a bracket argument": ({"CMakeLists.txt": f"message([[#]]) {CALL}"}, True),
    "after a comment's opening in a bracket argument": (
        {"CMakeLists.txt": f"message([==[ #[[ ]==])\n{CALL}message([[ ]])\n"},
        True,
    ),
    "read for the tree's tests alone, and not there": (
        {"CMakeLists.txt": "if(MECHSIM_FW_BUILD_TESTS)\n    add_subdirectory(tests)\nendif()\n"},
        False,
    ),
    "read for the tests within another condition": (
        {
            "CMakeLists.txt": "if(A)\n    if ( MECHSIM_FW_BUILD_TESTS )\n        if(B)\n"
            "            include(none.cmake)\n        endif()\n    endif()\nendif()\n"
        },
        False,
    ),
    "read without the tests": (
        {"CMakeLists.txt": "if(MECHSIM_FW_BUILD_TESTS)\nelse()\n    include(none.cmake)\nendif()\n"},
        True,
    ),
    "read unless there are tests": (
        {"CMakeLists.txt": "if(NOT MECHSIM_FW_BUILD_TESTS)\n    include(none.cmake)\nendif()\n"},
        True,
    ),
    "read after the tests' block": (
        {"CMakeLists.txt": "if(MECHSIM_FW_BUILD_TESTS)\nendif()\ninclude(none.cmake)\n"},
        True,
    ),
    "read for the tests, which the tree turns on": (
        {
            "CMakeLists.txt": "set(MECHSIM_FW_BUILD_TESTS ON)\nif(MECHSIM_FW_BUILD_TESTS)\n    include(none.cmake)\n"
            "endif()\n"
        },
        True,
    ),
    "added for the tests alone": ({"CMakeLists.txt": f"if(MECHSIM_FW_BUILD_TESTS)\n{CALL}endif()\n"}, True),
    "after an escaped quote": ({"CMakeLists.txt": f'message(\\")\n{CALL}message(\\")\n'}, True),
}


@pytest.mark.req("DES-058", "DES-040")
@pytest.mark.parametrize("name", list(TREES))
def test_the_application_is_read_from_the_tree_and_what_cannot_be_read_passes(tmp_path: Path, name: str) -> None:
    files, expected = TREES[name]
    for file, text in files.items():
        (tmp_path / file).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / file).write_text(text, encoding="utf-8")
    assert builds_application(tmp_path, "mechsim_fw_robot") is expected


@pytest.mark.req("DES-058", "DES-040")
def test_the_shipped_tree_builds_the_shipped_designs_and_no_other() -> None:
    tree = ROOT / "firmware"
    found = [name for name in ("arm", "gantry", "robot", "pendulum") if builds_application(tree, f"mechsim_fw_{name}")]
    assert found == ["arm", "gantry"]


@pytest.mark.req("DES-058", "DES-040")
def test_a_copy_of_the_shipped_tree_without_its_tests_refuses_a_design_it_has_no_line_for(tmp_path: Path) -> None:
    """Neither `firmware/tests/` nor the core's `cmake/`, which only those read, is in the copy."""
    tree = copy_tree(tmp_path)
    assert not (tree / "tests").exists()
    assert not (tmp_path / "core").exists()
    found = [name for name in ("arm", "gantry", "robot", "pendulum") if builds_application(tree, f"mechsim_fw_{name}")]
    assert found == ["arm", "gantry"]


# ===== A design validate passes starts a run ============================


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


def _sweep(folder: Path, pairs: int, singles: int | None, seed: int) -> dict[str, int]:
    """`validate` and a run of the arm agree on every removal drawn: passed and started, or refused and refused."""
    drawn = random.Random(seed)
    edits = _removals(ARM)
    chosen: list[tuple[tuple[str, Callable[[Data], None]], ...]] = [(edit,) for edit in edits]
    if singles is not None:
        chosen = drawn.sample(chosen, singles)
    chosen.extend(drawn.sample(list(itertools.combinations(edits, 2)), pairs))
    registry = default_registry()
    counts = {"schema": 0, "refused": 0, "started": 0}
    wrong: list[str] = []
    for combination in chosen:
        data = copy.deepcopy(ARM)
        for _, edit in combination:
            edit(data)
        try:
            design = _load(data, folder, registry)
        except DesignError:
            counts["schema"] += 1
            continue
        lines = design_problems(design, registry)
        error = _run_error(data, folder)
        if len(lines) == 0 and error is None:
            counts["started"] += 1
        elif len(lines) > 0 and error is not None:
            counts["refused"] += 1
        else:
            wrong.append(f"{' + '.join(name for name, _ in combination)}: validate {lines}, run {error}")
    assert wrong == []
    return counts


@pytest.mark.req("DES-058")
def test_what_validate_passes_starts_a_run_and_what_it_refuses_does_not(tmp_path: Path) -> None:
    counts = _sweep(tmp_path, pairs=12, singles=14, seed=58)
    assert min(counts["started"], counts["refused"]) >= 3, counts


@pytest.mark.req("DES-058")
@pytest.mark.long_run
def test_what_validate_passes_starts_a_run_over_a_wide_sweep(tmp_path: Path) -> None:
    """Every single removal and 400 pairs of the arm, at about half a second each."""
    counts = _sweep(tmp_path, pairs=400, singles=None, seed=1158)
    assert min(counts["started"], counts["refused"]) >= 50, counts
