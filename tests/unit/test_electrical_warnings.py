"""What `validate` warns of the voltage at a supply pin, a driver's current and an encoder's two lines (DES-061, brief
M9-P2): planted mistakes with their lines, the edges of the chosen numbers, twenty sound designs without a line, and
that a run records the same either way."""

from __future__ import annotations

import copy
from collections.abc import Callable
from pathlib import Path

import pytest
from ruamel.yaml import YAML

from mechsim.builder.likely_mistakes import LEAST_OF_HIGHEST, OFF_BY, OTHER_KIND, WARNING, design_warnings
from mechsim.builder.preflight import design_problems
from mechsim.cli import EXIT_FAIL, EXIT_PASS
from mechsim.design.schema import design_registry, load_design
from mechsim.facade.service import Facade, default_services
from mechsim.library.registry import default_registry
from tests.unit.test_likely_mistakes import (
    ARM,
    GANTRY,
    LIFT_DATA,
    ROOT,
    _bound,
    _call,
    _digests,
    _lift,
    _told_of,
    _warnings,
    _with_coils,
)
from tests.unit.test_preflight import (
    Data,
    _component,
    _load,
    _run_error,
    _wire,
    _write,
    own_builds,
)

Edit = Callable[[Data], None]
LINES = "'pin_bindings', then write 'channels.h' again, which alone does not cure it"


def _over(data: Data, name: str, **values: object) -> None:
    _component(data, name).setdefault("overrides", {}).update(values)


def _on(data: Data, name: str, pin: str, supply: str, rail: str) -> None:
    """The part's supply pin on this supply alone, and the part on its rail."""
    data["wiring"] = [wire for wire in data["wiring"] if wire["destination"] != f"{name}.{pin}"]
    _wire(data, f"{supply}.v_out", f"{name}.{pin}")
    for item in data["power"]["rails"]:
        item["consumers"] = [consumer for consumer in item["consumers"] if consumer != name]
        if item["name"] == rail:
            item["consumers"].append(name)


def _brake_on_the_logic(data: Data) -> None:
    _on(data, "elbow_brake", "vcc", "logic_psu", "logic")


def _driver_on_the_logic(data: Data) -> None:
    _on(data, "elbow_driver", "vmot", "logic_psu", "logic")


def _encoder_on_the_motors(data: Data) -> None:
    _on(data, "elbow_encoder", "vcc", "motor_supply", "motor_power")


def _small_driver(data: Data) -> None:
    _over(data, "shoulder_driver", max_output_current="2 A")


def _lines_changed_over(data: Data) -> None:
    _bound(data, "elbow_encoder.channel_a", pin="PA7")
    _bound(data, "elbow_encoder.channel_b", pin="PA6")


MOVE = "wire the pin to it, and list the part under the 'consumers' of that supply's rail"
PLANTED: dict[str, tuple[Data, Edit, str]] = {
    "a brake on the logic supply": (
        ARM,
        _brake_on_the_logic,
        "brake 'elbow_brake': its pin 'vcc' gets 3.3 V from 'logic_psu', and its part asks for 24 V ('coil_voltage', a "
        "placeholder): a run releases it as if it had that, where a real one may stay shut: take a supply of 24 V and "
        f"{MOVE}, or, if its data sheet allows 3.3 V, set its 'coil_voltage' to that under 'overrides'",
    ),
    "a driver on the logic supply": (
        ARM,
        _driver_on_the_logic,
        "driver 'elbow_driver': its pin 'vmot' gets 3.3 V from 'logic_psu', and its part takes up to 35 V "
        "('max_supply_voltage', a placeholder): a run drives the motor as if this were enough, where a real driver "
        f"does not work at so little: take the motor's supply and {MOVE}",
    ),
    "an encoder on the motors' supply": (
        ARM,
        _encoder_on_the_motors,
        "encoder 'elbow_encoder': its pin 'vcc' gets 24 V from 'motor_supply', and its part asks for 3.3 V "
        "('supply_voltage'), which a run does not look at, where a real one may burn: take a supply of 3.3 V and "
        f"{MOVE}, or, if its data sheet allows 24 V, set its 'supply_voltage' to that under 'overrides'",
    ),
    "a driver above its highest": (
        ARM,
        lambda data: _over(data, "elbow_driver", max_supply_voltage="23.9 V"),
        "driver 'elbow_driver': its pin 'vmot' gets 24 V from 'motor_supply', and its part takes 23.9 V at most "
        "('max_supply_voltage'), which a run does not look at, where a real one may burn: take a supply of 23.9 V or "
        f"less and {MOVE}, or a part for 24 V",
    ),
    "a contact above its highest": (
        ARM,
        lambda data: _over(data, "watchdog", contact_voltage="12 V"),
        "watchdog 'watchdog': its pin 'contact_in' gets 24 V from 'motor_supply', and its part takes 12 V at most "
        "('contact_voltage'), which a run does not look at, where a real one may burn: take a supply of 12 V or less "
        f"and {MOVE}, or a part for 24 V",
    ),
    "a load cell above its excitation": (
        GANTRY,
        lambda data: _over(data, "load_cell", excitation_voltage="2.5 V"),
        "load cell 'load_cell': its pin 'excitation' gets 3.3 V from 'logic_psu', and its part asks for 2.5 V "
        "('excitation_voltage'), which a run does not look at, where a real one may burn: take a supply of 2.5 V and "
        f"{MOVE}, or, if its data sheet allows 3.3 V, set its 'excitation_voltage' to that under 'overrides'",
    ),
    "a driver too small for its motor": (
        ARM,
        _small_driver,
        "motor 'shoulder_motor': it is rated for 2.8 A ('rated_current') and its driver 'shoulder_driver' gives 2 A at "
        "most ('max_output_current'): a run gives it the torque of its whole 'torque_speed_curve', which holds for the "
        "rated current, where a real one has about 71 percent of it at low speed: 'torque_margin' reads too high, and "
        "steps it would lose may not show: take a driver for 2.8 A, or give the motor a part whose curve was measured "
        "at 2 A",
    ),
    "an encoder's lines changed over": (
        ARM,
        _lines_changed_over,
        "encoder 'elbow_encoder': 'elbow_encoder.channel_a' is bound to PA7, where the chip's timer takes line B, and "
        "'elbow_encoder.channel_b' to PA6, where it takes line A: a run counts as if they were not changed over, where "
        "the real counter runs the other way: bind 'elbow_encoder.channel_a' to PA6 and 'elbow_encoder.channel_b' to "
        f"PA7 under {LINES}",
    ),
}


@pytest.mark.req("DES-061", "DES-058")
@pytest.mark.parametrize("name", list(PLANTED))
def test_a_wrong_voltage_current_or_line_is_a_warning_and_the_design_runs(tmp_path: Path, name: str) -> None:
    base, edit, line = PLANTED[name]
    data = copy.deepcopy(base)
    edit(data)
    assert _warnings(data, tmp_path) == [line]
    assert design_problems(_load(data, tmp_path), default_registry()) == []
    assert _run_error(data, tmp_path) is None


# ===== The chosen numbers ===============================================


@pytest.mark.req("DES-061")
def test_the_chosen_shares_are_the_rows() -> None:
    assert (OFF_BY, LEAST_OF_HIGHEST, OTHER_KIND) == (0.1, 0.1, 0.5)


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("name", "values", "told"),
    [
        # A supply of 24 V: a tenth of what the part asks for either way, 24 / 0.9 and 24 / 1.1, and just past it.
        ("shoulder_brake", {"coil_voltage": "26.6666666666 V"}, False),
        ("shoulder_brake", {"coil_voltage": "26.67 V"}, True),
        ("shoulder_brake", {"coil_voltage": "21.8181818182 V"}, False),
        ("shoulder_brake", {"coil_voltage": "21.81 V"}, True),
        # The highest voltage allows nothing above it, and a driver's a tenth of it below.
        ("shoulder_driver", {"max_supply_voltage": "24 V"}, False),
        ("shoulder_driver", {"max_supply_voltage": "23.99 V"}, True),
        ("shoulder_driver", {"max_supply_voltage": "240 V"}, False),
        ("shoulder_driver", {"max_supply_voltage": "240.1 V"}, True),
        # The motor of 2.8 A.
        ("shoulder_driver", {"max_output_current": "2.52 A"}, False),
        ("shoulder_driver", {"max_output_current": "2.519 A"}, True),
    ],
)
def test_a_line_starts_just_past_the_chosen_share(
    tmp_path: Path, name: str, values: dict[str, str], told: bool
) -> None:
    data = copy.deepcopy(ARM)
    _over(data, name, **values)
    assert len(_warnings(data, tmp_path)) == int(told)


def _plain_encoder(data: Data) -> None:
    """The elbow's encoder as the catalogue has it: 5 V, which its part lists as a placeholder."""
    assert _component(data, "elbow_encoder")["part"] == "encoder_600ppr_generic"
    del _component(data, "elbow_encoder")["overrides"]["supply_voltage"]


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(
    ("volts", "told"), [("3.3 V", False), ("2.51 V", False), ("2.5 V", True), ("9.99 V", False), ("10 V", True)]
)
def test_a_placeholder_tells_the_kind_of_supply_alone(tmp_path: Path, volts: str, told: bool) -> None:
    """From half down and from double up of a number no data sheet gave; the same number stated has a line at once."""
    data = copy.deepcopy(ARM)
    _own_logic(volts)(data)
    _plain_encoder(data)
    lines = _warnings(data, tmp_path)
    assert len(lines) == int(told)
    if told:
        assert "its part asks for 5 V ('supply_voltage', a placeholder)" in lines[0]
    _over(data, "elbow_encoder", supply_voltage="5 V")
    (line,) = _warnings(data, tmp_path)
    assert "its part asks for 5 V ('supply_voltage')" in line


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("volts", ["12 V", "48 V"])
def test_the_next_common_supply_is_told_from_the_one_a_placeholder_names(tmp_path: Path, volts: str) -> None:
    """The arm's brakes, 24 V in the catalogue as a placeholder, on the supplies one takes for that of 24 V."""
    data = copy.deepcopy(ARM)
    _supply(volts)(data)
    lines = [line for line in _warnings(data, tmp_path) if line.startswith("brake ")]
    assert len(lines) == 2
    for line in lines:
        assert "its part asks for 24 V ('coil_voltage', a placeholder)" in line


@pytest.mark.req("DES-061")
@pytest.mark.parametrize(("volts", "told"), [("5 V", False), ("6.59 V", False), ("6.6 V", True), ("2.9 V", True)])
def test_an_amplifiers_one_number_stands_for_a_range(tmp_path: Path, volts: str, told: bool) -> None:
    """The gantry's HX711 on 3.3 V, for this voltage: its data sheet allows 2.6 V to 5.5 V."""
    data = copy.deepcopy(GANTRY)
    _over(data, "load_amp", supply_voltage=volts)
    assert len(_warnings(data, tmp_path)) == int(told)


def _own_type(data: Data, folder: Path, name: str, rating: str, volts: str) -> None:
    """The instance's part of a type of the user's own, a copy of the shipped one with its supply's rating renamed."""
    component = _component(data, name)
    path = ROOT / "mechsim" / "library" / "catalog" / f"{component['type']}.yaml"
    own = YAML(typ="safe").load(path.read_text(encoding="utf-8"))
    (kind,) = own["types"]
    (pin,) = [item for item in kind["electrical"]["pins"] if item["direction"] == "power_in"]
    old = pin["voltage_rating"]
    text = path.read_text(encoding="utf-8").replace(old, rating)
    own = YAML(typ="safe").load(text)
    own["types"][0]["name"] = "my_type"
    part = next(item for item in own["parts"] if item["name"] == component["part"])
    part.update(name="my_part", type="my_type", placeholders=[])
    part["values"][rating] = volts
    own["parts"] = [part]
    component.update(type="my_type", part="my_part", overrides={})
    data["catalog"] = "parts"
    (folder / "arm" / "parts").mkdir(parents=True)
    with (folder / "arm" / "parts" / "my_type.yaml").open("w", encoding="utf-8") as handle:
        YAML(typ="safe").dump(own, handle)


@pytest.mark.req("DES-061", "DES-059")
@pytest.mark.parametrize(
    ("name", "rating", "volts", "said"),
    [
        # Less than a number that may be the highest the part takes is no mistake; more is one under any name.
        ("elbow_encoder", "supply_voltage_limit", "5.5 V", None),
        ("elbow_encoder", "max_supply", "5.5 V", None),
        ("elbow_encoder", "supply_voltage_limit", "2.9 V", "its part states 2.9 V ('supply_voltage_limit')"),
        ("elbow_encoder", "max_supply", "3.2 V", "its part takes 3.2 V at most ('max_supply')"),
        ("elbow_encoder", "supply_voltage", "5.5 V", "its part asks for 5.5 V ('supply_voltage')"),
        ("elbow_driver", "motor_voltage_limit", "40 V", None),
        ("elbow_driver", "motor_voltage_limit", "241 V", "its part takes up to 241 V ('motor_voltage_limit')"),
        ("elbow_brake", "coil_voltage_limit", "48 V", None),
    ],
)
def test_a_rating_of_a_users_own_name_is_not_taken_for_what_the_part_asks_for(
    tmp_path: Path, name: str, rating: str, volts: str, said: str | None
) -> None:
    data = copy.deepcopy(ARM)
    _own_type(data, tmp_path, name, rating, volts)
    lines = [line for line in _told_of(data, tmp_path) if "its pin" in line]
    assert len(lines) == int(said is not None), lines
    if said is not None:
        assert said in lines[0]


# ===== Sound designs ====================================================


def _supply(volts: str) -> Edit:
    return lambda data: _over(data, "motor_supply", output_voltage=volts)


def _own_logic(volts: str) -> Edit:
    """The elbow's encoder for this voltage, on a supply of its own that gives it."""

    def edit(data: Data) -> None:
        data["components"].append(
            {"name": "sensor_supply", "type": "power_supply", "part": "psu_24v_10a_generic"}
            | {"overrides": {"output_voltage": volts, "max_current": "1 A"}}
        )
        _over(data, "elbow_encoder", supply_voltage=volts)
        data["power"]["rails"].append({"name": "sensors", "supply": "sensor_supply", "consumers": []})
        _on(data, "elbow_encoder", "vcc", "sensor_supply", "sensors")

    return edit


def _low_voltage_driver(data: Data) -> None:
    _driver_on_the_logic(data)
    _over(data, "elbow_driver", max_supply_voltage="10.8 V")


def _second_timer(data: Data) -> None:
    _bound(data, "elbow_encoder.channel_a", pin="PB6")
    _bound(data, "elbow_encoder.channel_b", pin="PB7")


def _line_b_listed_first(data: Data) -> None:
    pins = data["pin_bindings"]
    first = next(index for index, item in enumerate(pins) if item["signal"] == "elbow_encoder.channel_a")
    pins[first], pins[first + 1] = pins[first + 1], pins[first]


def _open(name: str, parameter: str, dimension: str) -> Edit:
    def edit(data: Data) -> None:
        _over(data, name, **{parameter: "${left_open}"})
        data["status"] = "draft"
        declared = {"name": "left_open", "dimension": dimension, "owed_by": "a case", "note": "test"}
        data["open_parameters"] = [declared]

    return edit


VOLTAGE = "[mass] * [length] ** 2 / [time] ** 3 / [current]"
SOUND: dict[str, tuple[Data, Edit]] = {
    "a supply a tenth low": (ARM, _supply("21.6 V")),
    "a supply a tenth high": (ARM, _supply("26.4 V")),
    "a driver at its highest voltage": (ARM, lambda data: _over(data, "elbow_driver", max_supply_voltage="24 V")),
    "a driver at a tenth of its highest": (ARM, lambda data: _over(data, "elbow_driver", max_supply_voltage="240 V")),
    "a driver for 60 V on 24 V": (ARM, lambda data: _over(data, "elbow_driver", max_supply_voltage="60 V")),
    "a driver for 10.8 V on 3.3 V": (ARM, _low_voltage_driver),
    "a driver a tenth short": (ARM, lambda data: _over(data, "shoulder_driver", max_output_current="2.52 A")),
    "a driver with current to spare": (ARM, lambda data: _over(data, "shoulder_driver", max_output_current="8 A")),
    "an encoder of 5 V on its own supply": (ARM, _own_logic("5 V")),
    "an encoder of 24 V on its own supply": (ARM, _own_logic("24 V")),
    "an encoder of 3.6 V on 3.3 V": (ARM, lambda data: _over(data, "elbow_encoder", supply_voltage="3.6 V")),
    "a load cell for 10 V on 3.3 V": (GANTRY, lambda data: _over(data, "load_cell", excitation_voltage="10 V")),
    "a contact at its highest voltage": (ARM, lambda data: _over(data, "watchdog", contact_voltage="24 V")),
    "an encoder on another timer": (ARM, _second_timer),
    "line B bound before line A": (ARM, _line_b_listed_first),
    "an encoder mounted the other way": (
        ARM,
        lambda data: _component(data, "elbow_encoder")["senses"].update(reversed=True),
    ),
    "a supply's voltage left open": (ARM, _open("motor_supply", "output_voltage", VOLTAGE)),
    "a brake's voltage left open": (ARM, _open("elbow_brake", "coil_voltage", VOLTAGE)),
    "a driver's current left open": (ARM, _open("shoulder_driver", "max_output_current", "[current]")),
    "the lift as it is": (LIFT_DATA, lambda data: None),
}


@pytest.mark.req("DES-061")
@pytest.mark.parametrize("name", list(SOUND))
def test_a_sound_design_at_the_edge_has_no_line(tmp_path: Path, name: str) -> None:
    base, edit = SOUND[name]
    if base is LIFT_DATA:
        design = load_design(_lift(tmp_path)[0])
        assert design_warnings(design, design_registry(design)) == []
        return
    data = copy.deepcopy(base)
    edit(data)
    assert _warnings(data, tmp_path) == []


@pytest.mark.req("DES-061")
def test_twenty_sound_designs_are_looked_at() -> None:
    assert len(SOUND) == 20


@pytest.mark.req("DES-061")
def test_a_part_whose_type_names_no_rating_has_no_line(tmp_path: Path) -> None:
    """A type of the user's own whose coil pins state no current, on the shipped driver's 2 A."""
    data = _with_coils(tmp_path, ("coil_a", "coil_b"), ("coil_a", "coil_b"))
    for coil in ("coil_a", "coil_b"):
        _wire(data, f"shoulder_driver.{coil}", f"shoulder_motor.{coil}")
    _over(data, "shoulder_driver", max_output_current="2 A")
    assert len(_told_of(data, tmp_path)) == 1
    path = tmp_path / "arm" / "parts" / "stepper_behavioral.yaml"
    text = path.read_text(encoding="utf-8")
    assert "current_rating" in text
    path.write_text(text.replace("current_rating: rated_current, ", ""), encoding="utf-8")
    assert "current_rating" not in path.read_text(encoding="utf-8")
    assert _told_of(data, tmp_path) == []


# ===== What a run makes of it ===========================================


@pytest.mark.req("DES-061")
def test_a_run_records_the_same_with_each_of_them(tmp_path: Path) -> None:
    """Every series of the sound arm's first 3 s of homing, bit for bit: the brakes let go and the elbow turns."""
    homing = YAML(typ="safe").load((ROOT / "test_cases" / "arm" / "A5.yaml").read_text(encoding="utf-8"))
    homing.update(end={"at": "3 s", "max_duration": "3 s"}, commands=homing["commands"][:1])
    homing["criteria"] = [
        {"name": "turned", "check": "value", "quantity": "joint:elbow.position", "statistic": "amplitude"}
        | {"comparison": "above", "limit": "0.05 rad"}
    ]
    found: list[dict[str, str]] = []
    edits: list[Edit] = [lambda data: None, _brake_on_the_logic, _driver_on_the_logic, _encoder_on_the_motors]
    edits += [_small_driver, _lines_changed_over]
    for index, edit in enumerate(edits):
        folder = tmp_path / str(index)
        folder.mkdir()
        data = copy.deepcopy(ARM)
        edit(data)
        path = _write(data, folder)
        case = folder / "A5.yaml"
        with case.open("w", encoding="utf-8") as handle:
            YAML(typ="safe").dump(homing, handle)
        result = Facade(default_services()).run_case(case, path, out_dir=folder / "runs")
        assert result.archive is not None, result.report_text
        assert result.status == "pass", result.report_text
        assert len([note for note in result.notes if note.startswith(WARNING)]) == int(index > 0)
        found.append(_digests(Path(result.archive)))
    assert any(name.startswith("signals/pins/elbow_encoder") for name in found[0])
    for other in found[1:]:
        assert other == found[0]


@pytest.mark.req("DES-061", "DES-059", "FAC-024")
def test_a_header_written_anew_leaves_the_warning_of_the_changed_lines(tmp_path: Path) -> None:
    """`validate` refuses the old header first and says to write it anew: with the new one the warning is there."""

    def add(data: Data) -> None:
        signals = [{"name": f"scale.{pin}", "pin": pin, "direction": "emits"} for pin in ("channel_a", "channel_b")]
        data["components"].append(
            {"name": "scale", "type": "linear_encoder", "part": "linear_encoder_generic", "signals": signals}
            | {"mechanical": [{"mount": "flange", "body": "column"}], "senses": {"joint": "slide"}}
            | {"overrides": {"supply_voltage": "3.3 V"}}
        )
        for signal, pin in zip(signals, ("PB3", "PA15"), strict=True):
            data["pin_bindings"].append({"signal": signal["name"], "pin": pin, "mode": "counter_input"})
        _on(data, "scale", "vcc", "logic_supply", "logic")
        _wire(data, "logic_supply.gnd", "scale.gnd")

    design, case = _lift(tmp_path, add)
    code, out, err = _call("validate", design)
    assert (code, out) == (EXIT_FAIL, "")
    assert "channels.h is not what the design makes now" in err
    assert _call("channels", design)[0] == EXIT_PASS
    code, out, err = _call("validate", design)
    assert (code, err) == (EXIT_PASS, "")
    (warned, valid) = out.splitlines()
    assert warned.startswith(
        f"{design}: warning: encoder 'scale': 'scale.channel_a' is bound to PB3, where the chip's "
    )
    assert warned.endswith(LINES)
    assert valid == f"{design}: valid design"
    with own_builds():
        result = Facade(default_services()).run_case(case, design, out_dir=tmp_path / "runs")
    assert result.status == "pass"
    assert f"note: {warned.removeprefix(f'{design}: ')}\n" in result.report_text
