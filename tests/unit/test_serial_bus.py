"""Unit tier: the chip's bus vocabulary and emulated-mode fields (DES-052) and the design's bus and frame-device
bindings (DES-053), ADR 0018 "Chip vocabulary" and "Binding", ADR 0019 decision 3."""

from __future__ import annotations

import copy
import functools
import json
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.builder.build import build
from mechsim.builder.result import BuildError
from mechsim.builder.wiring import channels_header
from mechsim.design.chip import BUS_MODES, Chip, load_chip, validate_chip_file
from mechsim.design.schema import Design, design_materials
from mechsim.library.registry import Registry, default_registry

ROOT = Path(__file__).resolve().parents[2]
PLACEHOLDER_CHIP = ROOT / "chips" / "stm32_placeholder" / "chip.yaml"
GANTRY = ROOT / "designs" / "gantry" / "design.yaml"
PENDULUM = ROOT / "designs" / "pendulum" / "design.yaml"
CHIP_NAME = "stm32_placeholder"


@functools.cache
def _raw(path: Path) -> Any:
    return YAML(typ="safe").load(path.read_text(encoding="utf-8"))


def placeholder_chip() -> dict[str, Any]:
    return copy.deepcopy(_raw(PLACEHOLDER_CHIP))


def bus_chip() -> dict[str, Any]:
    """The placeholder chip with I2C1 (1 MHz), I2C2 (400 kHz) and SPI2 (10 MHz) pins and four spare GPIO pins."""
    data = placeholder_chip()
    data["bus_peripherals"] = [
        {"name": "I2C1", "kind": "i2c", "max_clock": "1 MHz"},
        {"name": "I2C2", "kind": "i2c", "max_clock": "400 kHz"},
        {"name": "SPI2", "kind": "spi", "max_clock": "10 MHz"},
    ]
    data["pins"].extend(
        [
            {"name": "PB9", "modes": ["digital_input", "i2c_scl"], "peripherals": {"i2c_scl": ["I2C1"]}},
            {"name": "PB10", "modes": ["digital_input", "i2c_sda"], "peripherals": {"i2c_sda": ["I2C1", "I2C2"]}},
            {"name": "PB11", "modes": ["i2c_sda"], "peripherals": {"i2c_sda": ["I2C2"]}},
            {"name": "PB12", "modes": ["digital_input"]},
            {"name": "PB13", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": ["I2C2"]}},
            {"name": "PC6", "modes": ["spi_sck"], "peripherals": {"spi_sck": ["SPI2"]}},
            {"name": "PC7", "modes": ["spi_mosi"], "peripherals": {"spi_mosi": ["SPI2"]}},
            {"name": "PC8", "modes": ["spi_miso"], "peripherals": {"spi_miso": ["SPI2"]}},
            {"name": "PC9", "modes": ["digital_output", "spi_cs"], "peripherals": {"spi_cs": ["SPI2"]}},
            {"name": "PC10", "modes": ["digital_output", "spi_cs"], "peripherals": {"spi_cs": ["SPI2"]}},
            {"name": "PD0", "modes": ["digital_output"]},
            {"name": "PD1", "modes": ["digital_input"]},
            {"name": "PD2", "modes": ["digital_output"]},
            {"name": "PD3", "modes": ["digital_input"]},
        ]
    )
    return data


def chip_rejected(data: Any, *fragments: str) -> None:
    with pytest.raises(ValidationError) as caught:
        Chip.model_validate(data)
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text, text


def i2c_bus() -> dict[str, Any]:
    return {
        "name": "imu_bus",
        "kind": "i2c",
        "index": 0,
        "peripheral": "I2C1",
        "pins": {"scl": "PB9", "sda": "PB10"},
        "clock": "400 kHz",
        "devices": [{"component": "imu", "address": 0x6A}],
    }


def spi_bus() -> dict[str, Any]:
    return {
        "name": "spi_bus",
        "kind": "spi",
        "index": 1,
        "peripheral": "SPI2",
        "pins": {"sck": "PC6", "mosi": "PC7", "miso": "PC8"},
        "clock": "1 MHz",
        "spi_mode": 3,
        "devices": [{"component": "imu_spi", "chip_select": {"pin": "PC9", "index": 0}}],
    }


def frame() -> dict[str, Any]:
    return {"component": "load_amp", "channel": 0, "pins": {"clock": "PD0", "data": "PD1"}, "data_rate": "80 Hz"}


def serial_imu(name: str, data: dict[str, Any]) -> dict[str, Any]:
    return {"name": name, "type": "serial_imu", "part": "st_lsm6dso", "senses": {"body": data["bodies"][-1]["name"]}}


# The gantry's pins on the placeholder chip before brief M4-K3 moved it onto the H7 (ruling 12), by signal.
PLACEHOLDER_PINS = {
    "x_driver.step": "PA0",
    "x_driver.dir": "PA1",
    "x_driver.enable": "PA2",
    "y_driver.step": "PA3",
    "y_driver.dir": "PA4",
    "y_driver.enable": "PA5",
    "lift_driver.step": "PA6",
    "lift_driver.dir": "PA7",
    "lift_driver.enable": "PA8",
    "x_min_switch.out": "PB0",
    "x_max_switch.out": "PB1",
    "y_min_switch.out": "PB2",
    "y_max_switch.out": "PB3",
    "lift_min_switch.out": "PB4",
    "lift_max_switch.out": "PB5",
    "x_encoder.channel_a": "PC0",
    "x_encoder.channel_b": "PC1",
    "y_encoder.channel_a": "PC2",
    "y_encoder.channel_b": "PC3",
    "lift_encoder.channel_a": "PC4",
    "lift_encoder.channel_b": "PC5",
    "watchdog.heartbeat": "PB6",
    "operator_link.uart_tx": "PA9",
    "operator_link.uart_rx": "PA10",
    "estop.status": "PB7",
    "lift_brake.release": "PB8",
}


def placeholder_gantry() -> dict[str, Any]:
    """The gantry on the placeholder chip without its IMU, bus or frame device: the fixture bindings are added to."""
    data = copy.deepcopy(_raw(GANTRY))
    data.pop("buses")
    data.pop("frame_devices")
    data["components"] = [component for component in data["components"] if component["name"] != "imu"]
    data["wiring"] = [item for item in data["wiring"] if not item["destination"].startswith("imu.")]
    for rail in data["power"]["rails"]:
        rail["consumers"] = [name for name in rail["consumers"] if name != "imu"]
    data["firmware"]["chip"] = CHIP_NAME
    for binding in data["pin_bindings"]:
        binding["pin"] = PLACEHOLDER_PINS[binding["signal"]]
    return data


def bus_design() -> dict[str, Any]:
    """The gantry with two serial IMUs, an I2C bus, an SPI bus and its HX711 on frame channel 0."""
    data = placeholder_gantry()
    for name in ("imu", "imu_spi"):
        data["components"].append(serial_imu(name, data))
    data["buses"] = [i2c_bus(), spi_bus()]
    data["frame_devices"] = [frame()]
    return data


def context(registry: Registry | None = None) -> dict[str, Any]:
    result: dict[str, Any] = {"chips": {CHIP_NAME: Chip.model_validate(bus_chip())}}
    if registry is not None:
        result["registry"] = registry
    return result


def accepted(data: Any, registry: Registry | None = None) -> Design:
    return Design.model_validate(data, context=context(registry))


def rejected(data: Any, *fragments: str, registry: Registry | None = None) -> None:
    with pytest.raises(ValidationError) as caught:
        Design.model_validate(data, context=context(registry))
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text, text


# ===== Chip (DES-052) ======================================================


@pytest.mark.req("DES-052")
def test_the_vocabulary_carries_the_six_bus_modes_and_the_schema_lists_them() -> None:
    assert BUS_MODES == {
        "i2c_scl": "i2c",
        "i2c_sda": "i2c",
        "spi_sck": "spi",
        "spi_mosi": "spi",
        "spi_miso": "spi",
        "spi_cs": "spi",
    }
    schema = json.loads((ROOT / "schemas" / "chip.json").read_text(encoding="utf-8"))
    modes = schema["$defs"]["ChipPin"]["properties"]["modes"]["items"]["enum"]
    for mode in BUS_MODES:
        assert mode in modes
    chip = Chip.model_validate(bus_chip())
    assert chip.pin_peripherals()["PB10"] == {"i2c_sda": ["I2C1", "I2C2"]}
    assert chip.bus_peripheral("I2C2") is not None
    assert chip.bus_peripheral("I2C2").max_clock == pytest.approx(400e3)
    assert chip.bus_peripheral("SPI2").kind == "spi"
    assert chip.bus_peripheral("I2C3") is None


@pytest.mark.req("DES-052")
def test_the_shipped_placeholder_chip_validates_unchanged_without_the_new_fields() -> None:
    chip = load_chip(PLACEHOLDER_CHIP)
    assert chip.bus_peripherals == []
    assert chip.platform_overlay is None
    for pin in chip.pins:
        assert pin.peripherals == {}
        assert pin.renode == {}
    data = placeholder_chip()
    data["bus_peripherals"] = []
    assert Chip.model_validate(data) == chip


@pytest.mark.req("DES-052")
@pytest.mark.parametrize("mode", sorted(BUS_MODES))
def test_a_bus_mode_without_its_peripheral_instance_is_rejected(mode: str) -> None:
    data = bus_chip()
    data["pins"].append({"name": "PE0", "modes": [mode]})
    chip_rejected(data, f"pin 'PE0' mode {mode!r} names no peripheral instance")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("pin", "fragment"),
    [
        (
            {"name": "PE0", "modes": ["digital_input"], "peripherals": {"i2c_scl": ["I2C1"]}},
            "mode 'i2c_scl' is not among the pin's modes",
        ),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": []}}, "lists no instance"),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": ["I2C1", "I2C1"]}}, "more than once"),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": ["I2C9"]}}, "which bus_peripherals does not"),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": ["SPI2"]}}, "needs an i2c peripheral"),
        ({"name": "PE0", "modes": ["spi_cs"], "peripherals": {"spi_cs": ["I2C1"]}}, "needs an spi peripheral"),
        ({"name": "PE0", "modes": ["digital_input"], "peripherals": {"adc_input": ["I2C1"]}}, "peripherals.adc_input"),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": ["i2c1"]}}, "should match pattern"),
        ({"name": "PE0", "modes": ["i2c_scl"], "peripherals": {"i2c_scl": "I2C1"}}, "Input should be a valid list"),
        ({"name": "PE0", "modes": ["can_rx"]}, "can_rx"),
    ],
)
def test_bad_pin_peripherals_are_rejected(pin: dict[str, Any], fragment: str) -> None:
    data = bus_chip()
    data["pins"].append(pin)
    chip_rejected(data, fragment)


@pytest.mark.req("DES-052")
def test_bus_peripherals_are_unique_and_complete() -> None:
    data = bus_chip()
    data["bus_peripherals"].append({"name": "I2C1", "kind": "i2c", "max_clock": "100 kHz"})
    chip_rejected(data, "duplicate bus peripheral 'I2C1'")
    for field in ("name", "kind", "max_clock"):
        data = bus_chip()
        del data["bus_peripherals"][0][field]
        chip_rejected(data, f"bus_peripherals.0.{field}", "Field required")
    data = bus_chip()
    data["bus_peripherals"][0]["speed"] = "1 MHz"
    chip_rejected(data, "Extra inputs are not permitted")
    data = bus_chip()
    data["bus_peripherals"][0]["kind"] = "uart"
    chip_rejected(data, "bus_peripherals.0.kind")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("value", "hertz"),
    [
        ("1 MHz", 1e6),
        ("400 kHz", 4e5),
        ("1e-9 Hz", 1e-9),
        ("0 Hz", None),
        ("-1 Hz", None),
        ("1", None),
        ("1 m", None),
        (1, None),
        (True, None),
        ("", None),
    ],
)
def test_the_clock_limit_is_a_positive_frequency_with_its_unit(value: Any, hertz: float | None) -> None:
    data = bus_chip()
    data["bus_peripherals"][0]["max_clock"] = value
    if hertz is None:
        chip_rejected(data, "bus_peripherals.0.max_clock")
        return
    assert Chip.model_validate(data).bus_peripherals[0].max_clock == pytest.approx(hertz)


@pytest.mark.req("DES-052")
def test_renode_handles_name_modes_the_pin_lists() -> None:
    data = bus_chip()
    data["pins"][0]["renode"] = {
        "digital_input": {"peripheral": "gpioPortA", "index": 0},
        "pulse_output": {"peripheral": "sysbus.gpioPortA", "index": 0},
    }
    data["pins"][9]["renode"] = {"uart_tx": {"peripheral": "usart1"}}
    chip = Chip.model_validate(data)
    assert chip.pins[0].renode["digital_input"].index == 0
    assert chip.pins[9].renode["uart_tx"].index is None
    data["pins"][0]["renode"] = {"adc_input": {"peripheral": "adc1", "index": 0}}
    chip_rejected(data, "renode: mode 'adc_input' is not among the pin's modes")
    for handle, fragment in [
        ({"peripheral": "gpioPortA", "index": -1}, "greater than or equal to 0"),
        ({"peripheral": "gpio port", "index": 0}, "should match pattern"),
        ({"index": 0}, "Field required"),
        ({"peripheral": "gpioPortA", "index": 0, "line": 0}, "Extra inputs are not permitted"),
        ({"peripheral": "gpioPortA", "index": "0"}, "valid integer"),
    ]:
        data["pins"][0]["renode"] = {"digital_input": handle}
        chip_rejected(data, fragment)


@pytest.mark.req("DES-052")
def test_the_platform_overlay_is_a_file_in_the_chip_folder_or_a_placeholder(tmp_path: Path) -> None:
    yaml = YAML(typ="safe")
    for overlay, errors in [("overlay.repl", 0), ("missing.repl", 1), ("placeholder", 0)]:
        folder = tmp_path / overlay.replace(".", "_") / CHIP_NAME
        folder.mkdir(parents=True)
        (folder / "overlay.repl").write_text("// overlay\n", encoding="utf-8")
        data = bus_chip()
        data["platform_overlay"] = overlay
        with (folder / "chip.yaml").open("w", encoding="utf-8") as stream:
            yaml.dump(data, stream)
        found = validate_chip_file(folder / "chip.yaml")
        assert len(found) == errors, found
        if errors > 0:
            assert "platform_overlay: missing file 'missing.repl'" in found[0]
    data = bus_chip()
    data["platform_overlay"] = "../overlay.repl"
    chip_rejected(data, "may not leave its folder")


# ===== Design (DES-053) ====================================================


@pytest.mark.req("DES-053")
def test_a_design_binds_buses_and_frame_devices() -> None:
    design = accepted(bus_design())
    first, second = design.buses
    assert first.kind == "i2c"
    assert first.clock == pytest.approx(400e3)
    assert first.devices[0].address == 0x6A
    assert second.kind == "spi"
    assert second.devices[0].chip_select.pin == "PC9"
    assert design.frame_devices[0].data_rate == pytest.approx(80.0)
    schema = json.loads((ROOT / "schemas" / "design.json").read_text(encoding="utf-8"))
    assert {"buses", "frame_devices"} <= set(schema["properties"])


def _built(data: dict[str, Any], path: Path) -> dict[str, str]:
    design = Design.model_validate(data, context={"base": path.parent})
    result = build(design, default_registry(), design_materials(design), base=path.parent).model_dump(mode="json")
    return {key: json.dumps(result[key], sort_keys=True) for key in ("physics", "wiring", "chip", "module_instances")}


@pytest.mark.req("DES-053")
@pytest.mark.parametrize("path", [GANTRY, PENDULUM], ids=["gantry", "pendulum"])
def test_a_design_without_buses_builds_the_same_neutral_model_and_pin_table(path: Path) -> None:
    data = copy.deepcopy(_raw(path))
    if path == GANTRY:
        data = placeholder_gantry()
    assert "buses" not in data
    assert "frame_devices" not in data
    shipped = _built(data, path)
    data["buses"] = []
    data["frame_devices"] = []
    assert _built(data, path) == shipped


@pytest.mark.req("DES-053")
def test_two_devices_at_one_address_or_chip_select_on_a_bus_are_rejected() -> None:
    data = bus_design()
    data["buses"][0]["devices"].append({"component": "imu_spi", "address": 0x6A})
    data["buses"][1]["devices"] = [{"component": "imu", "chip_select": {"pin": "PC9", "index": 0}}]
    rejected(data, "buses[0].devices[1].address: address 0x6a is used twice on bus 'imu_bus'")
    data = bus_design()
    data["components"].append(serial_imu("imu_two", data))
    data["buses"][1]["devices"].append({"component": "imu_two", "chip_select": {"pin": "PC10", "index": 0}})
    rejected(data, "buses[1].devices[1].chip_select.index: chip select 0 is used twice on bus 'spi_bus'")
    data["buses"][1]["devices"][1]["chip_select"] = {"pin": "PC9", "index": 1}
    rejected(data, "chip_select.pin: chip-select pin 'PC9' is used twice on bus 'spi_bus'")
    data["buses"][1]["devices"][1]["chip_select"] = {"pin": "PC10", "index": 1}
    assert len(accepted(data).buses[1].devices) == 2


@pytest.mark.req("DES-053")
def test_a_bus_pin_whose_chip_modes_lack_the_bus_mode_is_rejected() -> None:
    data = bus_design()
    data["buses"][0]["pins"]["sda"] = "PB12"
    rejected(data, "buses[0].pins.sda: chip 'stm32_placeholder' pin 'PB12' does not support mode 'i2c_sda'")
    data = bus_design()
    data["buses"][1]["devices"][0]["chip_select"]["pin"] = "PD0"
    rejected(data, "chip_select.pin: chip 'stm32_placeholder' pin 'PD0' does not support mode 'spi_cs'")
    data = bus_design()
    data["buses"][0]["pins"]["scl"] = "PZ9"
    rejected(data, "buses[0].pins.scl: chip 'stm32_placeholder' has no pin 'PZ9'")


@pytest.mark.req("DES-053")
def test_pins_of_one_bus_on_different_peripheral_instances_are_rejected() -> None:
    data = bus_design()
    data["buses"][0]["pins"]["sda"] = "PB11"
    rejected(data, "pin 'PB11' carries 'i2c_sda' on I2C2, not on bus 'imu_bus''s peripheral 'I2C1'")
    data["buses"][0]["peripheral"] = "I2C2"
    rejected(data, "pin 'PB9' carries 'i2c_scl' on I2C1, not on bus 'imu_bus''s peripheral 'I2C2'")


@pytest.mark.req("DES-053")
def test_a_peripheral_the_chip_lacks_or_of_the_other_kind_is_rejected() -> None:
    data = bus_design()
    data["buses"][0]["peripheral"] = "I2C3"
    rejected(data, "buses[0].peripheral: chip 'stm32_placeholder' has no bus peripheral 'I2C3'")
    data["buses"][0]["peripheral"] = "SPI2"
    rejected(data, "buses[0].peripheral: 'SPI2' on chip 'stm32_placeholder' is spi, the bus is i2c")


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    ("peripheral", "scl", "clock", "message"),
    [
        ("I2C1", "PB9", "1 MHz", None),
        ("I2C1", "PB9", "1000001 Hz", "buses[0].clock: 1000001.0 Hz is above the 1000000.0 Hz limit of 'I2C1'"),
        ("I2C2", "PB13", "400 kHz", None),
        ("I2C2", "PB13", "400001 Hz", "buses[0].clock: 400001.0 Hz is above the 400000.0 Hz limit of 'I2C2'"),
    ],
)
def test_a_clock_above_the_chip_limit_for_its_peripheral_is_rejected(
    peripheral: str, scl: str, clock: str, message: str | None
) -> None:
    data = bus_design()
    data["buses"][0]["peripheral"] = peripheral
    data["buses"][0]["pins"]["scl"] = scl
    data["buses"][0]["clock"] = clock
    if message is None:
        assert accepted(data).buses[0].clock == pytest.approx({"1 MHz": 1e6, "400 kHz": 4e5}[clock])
        return
    rejected(data, message)


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    ("clock", "message"),
    [
        ("400 kHz", None),
        ("399999 Hz", None),
        ("400000.5 Hz", "buses[0].clock: 400000.5 Hz is not a whole number of hertz"),
        ("250000.75 Hz", "buses[0].clock: 250000.75 Hz is not a whole number of hertz"),
    ],
)
def test_a_fractional_bus_clock_is_rejected_at_design_load(clock: str, message: str | None) -> None:
    # Bus time is counted in whole clocks against the controller's ticks (SIG-042), so the wiring reads the clock as an
    # integer; a fractional one is a design error at load beside DES-053's others, not a failure at run wiring.
    data = bus_design()
    data["buses"][0]["clock"] = clock
    if message is None:
        assert accepted(data).buses[0].clock == round(accepted(data).buses[0].clock)
        return
    rejected(data, message)


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    "value", ["0 Hz", "-1 Hz", "400", "400 m", 400, True, "", "${bus_clock}"], ids=lambda value: repr(value)
)
def test_a_bus_clock_is_a_positive_frequency_with_its_unit(value: Any) -> None:
    data = bus_design()
    data["buses"][0]["clock"] = value
    rejected(data, "buses.0.i2c.clock")


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    ("where", "field", "low", "high"),
    [
        ("i2c", "index", 0, 3),
        ("spi", "index", 0, 3),
        ("spi", "spi_mode", 0, 3),
        ("address", "address", 0, 127),
        ("select", "index", 0, 255),
        ("frame", "channel", 0, 3),
    ],
)
def test_integer_bounds_at_inside_and_outside(where: str, field: str, low: int, high: int) -> None:
    for value, good in [(low - 1, False), (low, True), ((low + high) // 2, True), (high, True), (high + 1, False)]:
        for written in (value, str(value)):
            data = bus_design()
            if where == "i2c":
                data["buses"] = [data["buses"][0]]
            if where == "spi":
                data["buses"] = [data["buses"][1]]
            target = data["frame_devices"][0]
            if where in ("i2c", "spi"):
                target = data["buses"][0]
            if where == "address":
                target = data["buses"][0]["devices"][0]
            if where == "select":
                target = data["buses"][1]["devices"][0]["chip_select"]
            target[field] = written
            if good and isinstance(written, int):
                accepted(data)
                continue
            with pytest.raises(ValidationError):
                Design.model_validate(data, context=context())


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    ("where", "field"),
    [("i2c", key) for key in ("name", "kind", "index", "peripheral", "pins", "clock", "devices")]
    + [("spi", "spi_mode"), ("i2c_pins", "scl"), ("i2c_pins", "sda"), ("spi_pins", "sck"), ("spi_pins", "mosi")]
    + [("spi_pins", "miso"), ("i2c_device", "component"), ("i2c_device", "address"), ("spi_device", "chip_select")]
    + [("select", "pin"), ("select", "index"), ("frame", "component"), ("frame", "channel"), ("frame", "pins")]
    + [("frame", "data_rate"), ("frame_pins", "clock"), ("frame_pins", "data")],
)
def test_each_required_field_missing_is_rejected(where: str, field: str) -> None:
    data = bus_design()
    target = {
        "i2c": data["buses"][0],
        "spi": data["buses"][1],
        "i2c_pins": data["buses"][0]["pins"],
        "spi_pins": data["buses"][1]["pins"],
        "i2c_device": data["buses"][0]["devices"][0],
        "spi_device": data["buses"][1]["devices"][0],
        "select": data["buses"][1]["devices"][0]["chip_select"],
        "frame": data["frame_devices"][0],
        "frame_pins": data["frame_devices"][0]["pins"],
    }[where]
    del target[field]
    rejected(data)


@pytest.mark.req("DES-053")
@pytest.mark.parametrize(
    ("where", "key"),
    [
        ("i2c", "spi_mode"),
        ("i2c", "speed"),
        ("spi", "address"),
        ("i2c_device", "chip_select"),
        ("spi_device", "address"),
        ("frame", "gain"),
        ("i2c_pins", "sck"),
        ("frame_pins", "power"),
    ],
)
def test_unknown_keys_are_rejected(where: str, key: str) -> None:
    data = bus_design()
    target = {
        "i2c": data["buses"][0],
        "spi": data["buses"][1],
        "i2c_pins": data["buses"][0]["pins"],
        "i2c_device": data["buses"][0]["devices"][0],
        "spi_device": data["buses"][1]["devices"][0],
        "frame": data["frame_devices"][0],
        "frame_pins": data["frame_devices"][0]["pins"],
    }[where]
    target[key] = 1
    rejected(data, "Extra inputs are not permitted")


@pytest.mark.req("DES-053")
def test_wrong_types_and_kinds_are_rejected() -> None:
    for path, value in [
        (("buses", 0, "kind"), "can"),
        (("buses", 0, "devices", 0, "address"), "0x6A"),
        (("buses", 0, "pins", "scl"), "pb9"),
        (("buses", 0, "peripheral"), "i2c1"),
        (("buses", 0, "name"), "IMU"),
        (("frame_devices", 0, "pins", "clock"), 0),
        (("buses",), {"name": "x"}),
    ]:
        data = bus_design()
        target: Any = data
        for step in path[:-1]:
            target = target[step]
        target[path[-1]] = value
        rejected(data)


@pytest.mark.req("DES-053")
def test_empty_collections() -> None:
    data = bus_design()
    data["buses"][0]["devices"] = []
    rejected(data, "List should have at least 1 item")
    data = bus_design()
    data["buses"] = []
    data["frame_devices"] = []
    design = accepted(data)
    assert design.buses == []
    assert design.frame_devices == []


@pytest.mark.req("DES-053")
def test_frame_channel_used_twice_and_its_data_rate_and_pins_are_checked() -> None:
    data = bus_design()
    data["components"].append({"name": "load_amp_two", "type": "load_cell_amplifier", "part": "avia_hx711_class"})
    data["frame_devices"].append(
        {"component": "load_amp_two", "channel": 0, "pins": {"clock": "PD2", "data": "PD3"}, "data_rate": "10 Hz"}
    )
    rejected(data, "frame_devices[1].channel: frame channel 0 is used twice, first at frame_devices[0]")
    data["frame_devices"][1]["channel"] = 3
    assert [item.channel for item in accepted(data).frame_devices] == [0, 3]
    data["frame_devices"][1]["data_rate"] = "20 Hz"
    rejected(data, "frame_devices[1].data_rate: 20.0 Hz is not a data rate of part 'avia_hx711_class'")
    data = bus_design()
    data["frame_devices"][0]["pins"] = {"clock": "PD1", "data": "PD0"}
    rejected(
        data,
        "frame_devices[0].pins.clock: chip 'stm32_placeholder' pin 'PD1' does not support mode 'digital_output'",
        "frame_devices[0].pins.data: chip 'stm32_placeholder' pin 'PD0' does not support mode 'digital_input'",
    )


@pytest.mark.req("DES-053")
def test_components_bound_without_their_facet_or_twice_or_unknown_are_rejected() -> None:
    data = bus_design()
    data["buses"][0]["devices"][0]["component"] = "load_amp"
    rejected(data, "component 'load_amp' (part 'avia_hx711_class') has no serial facet")
    data = bus_design()
    data["frame_devices"][0]["component"] = "imu"
    data["buses"][0]["devices"][0]["component"] = "imu_spi"
    data["buses"][1]["devices"][0]["component"] = "load_amp"
    rejected(
        data,
        "frame_devices[0].component: component 'imu' (part 'st_lsm6dso') has no frame facet",
        "buses[1].devices[0].component: component 'load_amp' (part 'avia_hx711_class') has no serial facet",
    )
    data = bus_design()
    data["buses"][1]["devices"][0]["component"] = "imu"
    rejected(data, "buses[1].devices[0].component: component 'imu' is bound more than once, first at buses[0]")
    data["buses"][1]["devices"][0]["component"] = "ghost"
    rejected(data, "buses[1].devices[0].component: unknown component instance 'ghost'")


@pytest.mark.req("DES-053")
def test_a_device_on_a_bus_kind_its_part_does_not_speak_is_rejected() -> None:
    shipped = default_registry()
    parts = {name: shipped.part(name) for name in shipped.part_names()}
    part = parts["st_lsm6dso"]
    assert part.serial_device is not None
    narrowed = part.serial_device.model_copy(update={"interfaces": ["spi"]})
    parts["st_lsm6dso"] = part.model_copy(update={"serial_device": narrowed})
    registry = Registry({name: shipped.component_type(name) for name in shipped.type_names()}, {}, parts)
    rejected(bus_design(), "part 'st_lsm6dso' speaks spi, not i2c", registry=registry)


@pytest.mark.req("DES-053")
def test_bus_names_indices_and_mcu_pins_are_unique() -> None:
    data = bus_design()
    data["buses"][1]["name"] = "imu_bus"
    data["buses"][1]["index"] = 0
    rejected(
        data,
        "buses[1].name: duplicate bus 'imu_bus', first at buses[0]",
        "buses[1].index: bus index 0 is used twice, first at buses[0]",
    )
    data = bus_design()
    data["frame_devices"][0]["pins"]["clock"] = "PA0"
    rejected(data, "frame_devices[0].pins.clock: MCU pin 'PA0' is bound more than once, first at pin_bindings[")
    data = bus_design()
    data["frame_devices"][0]["pins"]["clock"] = "PC9"
    rejected(data, "frame_devices[0].pins.clock: MCU pin 'PC9' is bound more than once, first at buses[1]")


@pytest.mark.req("DES-053")
def test_a_bus_mode_in_the_pin_binding_table_and_buses_without_firmware_are_rejected() -> None:
    data = bus_design()
    data["pin_bindings"][0]["mode"] = "i2c_scl"
    rejected(data, "pin_bindings[0].mode: bus mode 'i2c_scl' is bound through 'buses', not pin_bindings")
    data = copy.deepcopy(_raw(PENDULUM))
    data["components"] = [serial_imu("imu", data)]
    data["buses"] = [i2c_bus()]
    data.pop("firmware", None)
    rejected(data, "firmware: a design with controller-facing signals must declare its firmware and chip")


@pytest.mark.req("DES-043")
def test_a_serial_imu_senses_the_body_it_rides() -> None:
    data = bus_design()
    data["components"][-1].pop("senses")
    rejected(data, f"components[{len(data['components']) - 1}].senses")
    data = bus_design()
    data["components"][-1]["senses"] = {"joint": data["joints"][0]["name"]}
    rejected(data, f"components[{len(data['components']) - 1}].senses")


# ===== Channel header (BLD-043) ==============================================


def _header(data: dict[str, Any]) -> str:
    """The generator alone on a design validated against the test chip (the shipped gantry's build: FW-031)."""
    return channels_header(accepted(data), [])


@pytest.mark.req("BLD-043")
def test_the_channel_header_names_each_bus_device_and_frame_device() -> None:
    lines = _header(bus_design()).splitlines()
    title = "/* Bus index and device address or chip select of each bus device; channel of each frame device. */"
    serial = lines[lines.index(title) + 1 :]
    assert serial[:5] == [
        "#define MECHSIM_CH_IMU_BUS 0 /* i2c imu_bus I2C1 PB9 PB10 400000 Hz */",
        "#define MECHSIM_CH_IMU_ADDRESS 0x6A /* i2c address on imu_bus */",
        "#define MECHSIM_CH_IMU_SPI_BUS 1 /* spi spi_bus SPI2 PC6 PC7 PC8 1000000 Hz */",
        "#define MECHSIM_CH_IMU_SPI_CHIP_SELECT 0 /* spi chip select PC9 on spi_bus */",
        "#define MECHSIM_CH_LOAD_AMP_FRAME 0 /* frame PD0 PD1 80 Hz */",
    ]
    assert serial[5:] == ["", "#endif /* MECHSIM_CHANNELS_H */"]


@pytest.mark.req("BLD-043")
def test_a_fractional_rate_and_a_two_digit_address_are_written_exactly() -> None:
    data = bus_design()
    data["buses"][0]["clock"] = "100.5 kHz"
    data["buses"][0]["devices"][0]["address"] = 0x0B
    header = _header(data)
    assert "#define MECHSIM_CH_IMU_BUS 0 /* i2c imu_bus I2C1 PB9 PB10 100500 Hz */" in header
    assert "#define MECHSIM_CH_IMU_ADDRESS 0x0B /* i2c address on imu_bus */" in header
    # A bus clock in fractional hertz never reaches the header: bus time counts whole clocks (SIG-042), so the design
    # refuses it (brief M4-K2c).
    data["buses"][0]["clock"] = "400000.5 Hz"
    rejected(data, "buses[0].clock: 400000.5 Hz is not a whole number of hertz")
    data["buses"][0]["clock"] = "100.5 kHz"
    data["frame_devices"][0]["data_rate"] = "10 Hz"
    data["frame_devices"][0]["component"] = "load_amp"
    assert "#define MECHSIM_CH_LOAD_AMP_FRAME 0 /* frame PD0 PD1 10 Hz */" in _header(data)


@pytest.mark.req("BLD-043")
def test_a_design_without_buses_gets_no_serial_block() -> None:
    header = _header(placeholder_gantry())
    assert "Bus index and device address" not in header
    assert "_BUS " not in header
    assert "_FRAME " not in header


@pytest.mark.req("BLD-043")
def test_a_bus_macro_a_signal_already_spells_fails_the_build() -> None:
    data = bus_design()
    for component in data["components"]:
        if component["name"] == "load_amp":
            component["signals"] = [{"name": "load_amp.frame", "pin": "out", "direction": "emits"}]
    data["pin_bindings"].append({"signal": "load_amp.frame", "pin": "PA11", "mode": "adc_input"})
    design = accepted(data)
    with pytest.raises(BuildError) as raised:
        build(design, default_registry(), design_materials(design), chips=context()["chips"], rigid_members=True)
    assert any(
        "'load_amp.frame' and the binding 'frame PD0 PD1 80 Hz' share the macro MECHSIM_CH_LOAD_AMP_FRAME" in failure
        for failure in raised.value.failures
    )
