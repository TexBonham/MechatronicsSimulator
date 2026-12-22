"""Unit tier: the chip's `emulation` block (DES-052, brief M6-H1): the H7's facts emulated mode reads, moved out of
`mechsim/testing/core_wiring.py` into `chips/stm32h7/chip.yaml`, and the schema refusing a malformed block field by
field."""

from __future__ import annotations

import copy
import json
import re
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.design.chip import Chip, load_chip, validate_chip_file

ROOT = Path(__file__).resolve().parents[2]
H7 = ROOT / "chips" / "stm32h7" / "chip.yaml"
PLACEHOLDER_CHIP = ROOT / "chips" / "stm32_placeholder" / "chip.yaml"
BOARD_CMAKE = ROOT / "firmware" / "board" / "stm32h7" / "board.cmake"
FIRMWARE_PRESETS = ROOT / "firmware" / "CMakePresets.json"
REQUIRED = (
    "machine",
    "vector_table_offset",
    "firmware_preset",
    "bus_target",
    "bus",
    "frame_pins",
    "frame_source",
    "build_settings",
    "channels",
)


def h7_data() -> dict[str, Any]:
    data: dict[str, Any] = YAML(typ="safe").load(H7.read_text(encoding="utf-8"))
    return copy.deepcopy(data)


def rejected(data: Any, *fragments: str) -> None:
    with pytest.raises(ValidationError) as caught:
        Chip.model_validate(data)
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text, text


@pytest.mark.req("DES-052")
def test_the_h7_chip_file_holds_its_emulation_facts() -> None:
    assert validate_chip_file(H7) == []
    emulation = load_chip(H7).emulation
    assert emulation is not None
    assert emulation.machine == "h7"
    assert emulation.vector_table_offset == 0x08000000
    assert type(emulation.vector_table_offset) is int
    assert emulation.firmware_preset == "stm32h7"
    assert emulation.bus_target == "mechsimI2CTarget"
    assert emulation.frame_source == "mechsimHx711"
    stock = ("veml7700", "iis2mdc", "tmp108", "lps25hb", "lsm6dso")
    assert emulation.unregister == [f"sysbus.i2c1.{name}" for name in stock]
    settings = emulation.build_settings
    assert (settings.i2c_bus, settings.i2c_clock, settings.frame_channel) == (
        "MECHSIM_H7_I2C_BUS",
        "MECHSIM_H7_I2C_HZ",
        "MECHSIM_H7_FRAME_CHANNEL",
    )
    assert emulation.channels == {
        "digital_input": [f"PF{line}" for line in range(16)],
        "digital_output": [f"PJ{line}" for line in range(16)],
        "pulse_output": [f"PK{line}" for line in range(8)],
        "counter_input": ["PA15", "PB3", "PA6", "PA7", "PB6", "PB7", "PH10", "PH11"],
        "adc_input": [f"PC{line}" for line in range(4)],
        "uart_tx": ["PA9"],
        "uart_rx": ["PA10"],
    }
    assert [(timer.a, timer.b) for timer in emulation.encoders] == [(0, 1), (2, 3), (4, 5), (6, 7)]
    assert emulation.channel_pin("digital_output", 4) == "PJ4"
    assert emulation.channel_pin("digital_output", 16) is None
    assert emulation.channel_pin("digital_output", -1) is None
    assert emulation.channel_pin("i2c_scl", 0) is None


@pytest.mark.req("DES-052")
def test_the_h7_facts_name_what_its_board_layer_and_firmware_tree_declare() -> None:
    """The build settings are the cache variables `board.cmake` declares, the preset one of the firmware tree's."""
    emulation = load_chip(H7).emulation
    assert emulation is not None
    declared = set(re.findall(r'^set\((\w+) "" CACHE STRING', BOARD_CMAKE.read_text(encoding="utf-8"), re.MULTILINE))
    settings = emulation.build_settings
    assert declared == {settings.i2c_bus, settings.i2c_clock, settings.frame_channel}
    presets = json.loads(FIRMWARE_PRESETS.read_text(encoding="utf-8"))["configurePresets"]
    assert emulation.firmware_preset in {preset["name"] for preset in presets if not preset.get("hidden", False)}


@pytest.mark.req("DES-052")
def test_a_chip_without_the_block_validates_as_before() -> None:
    assert validate_chip_file(PLACEHOLDER_CHIP) == []
    assert load_chip(PLACEHOLDER_CHIP).emulation is None
    data = h7_data()
    del data["emulation"]
    assert Chip.model_validate(data).emulation is None


@pytest.mark.req("DES-052")
def test_the_optional_fields_default_to_none() -> None:
    data = h7_data()
    del data["emulation"]["unregister"]
    del data["emulation"]["encoders"]
    emulation = Chip.model_validate(data).emulation
    assert emulation is not None
    assert (emulation.unregister, emulation.encoders) == ([], [])


@pytest.mark.req("DES-052")
@pytest.mark.parametrize("field", REQUIRED)
def test_a_required_field_missing_is_rejected(field: str) -> None:
    data = h7_data()
    del data["emulation"][field]
    rejected(data, f"emulation.{field}", "Field required")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize("field", ["i2c_bus", "i2c_clock", "frame_channel"])
def test_a_build_setting_missing_is_rejected(field: str) -> None:
    data = h7_data()
    del data["emulation"]["build_settings"][field]
    rejected(data, f"emulation.build_settings.{field}", "Field required")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("field", "value", "fragment"),
    [
        ("machine", "1h7", "String should match pattern"),
        ("machine", "h7.machine", "String should match pattern"),
        ("machine", 7, "Input should be a valid string"),
        ("vector_table_offset", -1, "greater than or equal to 0"),
        ("vector_table_offset", 0x100000000, "less than or equal to 4294967295"),
        ("vector_table_offset", "0x08000000", "Input should be a valid integer"),
        ("vector_table_offset", 1.5, "Input should be a valid integer"),
        ("vector_table_offset", True, "Input should be a valid integer"),
        ("firmware_preset", "", "String should match pattern"),
        ("firmware_preset", "stm32 h7", "String should match pattern"),
        ("firmware_preset", "../stm32h7", "String should match pattern"),
        ("bus_target", "mechsim-target", "String should match pattern"),
        ("bus_target", "", "String should match pattern"),
        ("bus", "I2C1", "Input should be a valid dictionary"),
        ("bus", {"peripheral": "I2C1", "scl": "PB8"}, "Field required"),
        ("bus", {"peripheral": "i2c1", "scl": "PB8", "sda": "PB9"}, "String should match pattern"),
        ("frame_pins", {"clock": "PE2"}, "Field required"),
        ("frame_pins", {"clock": "PE2", "data": "pe3"}, "String should match pattern"),
        ("frame_pins", {"clock": "PE2", "data": "PE3", "gain": 1}, "Extra inputs are not permitted"),
        ("frame_source", "9source", "String should match pattern"),
        ("frame_source", ["mechsimHx711"], "Input should be a valid string"),
        ("unregister", "sysbus.i2c1.veml7700", "Input should be a valid list"),
        ("unregister", ["sysbus..veml7700"], "String should match pattern"),
        ("build_settings", "MECHSIM_H7_I2C_BUS", "Input should be a valid dictionary"),
        ("channels", {}, "at least 1 item"),
        ("channels", ["PF0"], "Input should be a valid dictionary"),
        ("channels", {"i2c_scl": ["PB8"]}, "emulation.channels.i2c_scl"),
        ("channels", {"digital_input": ["pf0"]}, "String should match pattern"),
        ("channels", {"digital_input": "PF0"}, "Input should be a valid list"),
        ("encoders", {"a": 0, "b": 1}, "Input should be a valid list"),
        ("encoders", [{"a": -1, "b": 1}], "greater than or equal to 0"),
        ("encoders", [{"a": 0}], "Field required"),
        ("encoders", [{"a": 0, "b": 1, "timer": "TIM2"}], "Extra inputs are not permitted"),
    ],
)
def test_a_malformed_field_is_rejected(field: str, value: Any, fragment: str) -> None:
    data = h7_data()
    data["emulation"][field] = value
    rejected(data, f"emulation.{field}", fragment)


@pytest.mark.req("DES-052")
@pytest.mark.parametrize("field", ["i2c_bus", "i2c_clock", "frame_channel"])
@pytest.mark.parametrize("value", ["MECHSIM-H7", "1BUS", "", 0])
def test_a_malformed_build_setting_is_rejected(field: str, value: Any) -> None:
    data = h7_data()
    data["emulation"]["build_settings"][field] = value
    rejected(data, f"emulation.build_settings.{field}")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize("where", ["block", "build_settings"])
def test_an_unknown_key_is_rejected(where: str) -> None:
    data = h7_data()
    target = data["emulation"]
    if where == "build_settings":
        target = target["build_settings"]
    target["spare"] = 1
    rejected(data, "spare", "Extra inputs are not permitted")


@pytest.mark.req("DES-052")
def test_a_peripheral_unregistered_twice_is_rejected() -> None:
    data = h7_data()
    data["emulation"]["unregister"].append("sysbus.i2c1.veml7700")
    rejected(data, "emulation.unregister: a peripheral is listed more than once")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("channels", "fragment"),
    [
        ({"digital_input": []}, "emulation.channels: mode 'digital_input' lists no pin"),
        ({"digital_input": ["PF0", "PF0"]}, "emulation.channels: mode 'digital_input' lists a pin more than once"),
        ({"digital_input": ["PZ9"]}, "emulation.channels.digital_input[0]: pin 'PZ9' is not among the chip's pins"),
        ({"digital_output": ["PJ0", "PF1"]}, "emulation.channels.digital_output[1]: pin 'PF1' does not list mode"),
    ],
)
def test_a_line_map_off_the_pins_is_rejected(channels: dict[str, list[str]], fragment: str) -> None:
    data = h7_data()
    data["emulation"]["channels"] = channels
    data["emulation"]["encoders"] = []
    rejected(data, fragment)


@pytest.mark.req("DES-052")
def test_a_line_map_pin_without_a_renode_handle_for_its_mode_is_rejected() -> None:
    data = h7_data()
    for pin in data["pins"]:
        if pin["name"] == "PF3":
            del pin["renode"]
    rejected(data, "emulation.channels.digital_input[3]: pin 'PF3' has no Renode handle for mode 'digital_input'")


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("encoders", "fragment"),
    [
        ([{"a": 2, "b": 2}], "emulation.encoders[0]: line A and line B are both channel 2"),
        ([{"a": 6, "b": 8}], "emulation.encoders[0]: counter channel 8 has no pin in emulation.channels.counter_input"),
        ([{"a": 0, "b": 1}, {"a": 1, "b": 2}], "emulation.encoders[1]: counter channel 1 is in another timer"),
    ],
)
def test_a_malformed_encoder_timer_is_rejected(encoders: list[dict[str, int]], fragment: str) -> None:
    data = h7_data()
    data["emulation"]["encoders"] = encoders
    rejected(data, fragment)


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("block", "field", "value", "fragment"),
    [
        ("bus", "peripheral", "I2C2", "emulation.bus.peripheral: 'I2C2' is not an i2c peripheral of the chip"),
        ("bus", "scl", "PZ1", "emulation.bus.scl: pin 'PZ1' is not among the chip's pins"),
        ("bus", "scl", "PB9", "emulation.bus.scl: pin 'PB9' does not list mode 'i2c_scl'"),
        ("bus", "sda", "PB8", "emulation.bus.sda: pin 'PB8' does not list mode 'i2c_sda'"),
        ("frame_pins", "clock", "PZ1", "emulation.frame_pins.clock: pin 'PZ1' is not among the chip's pins"),
        ("frame_pins", "clock", "PE3", "emulation.frame_pins.clock: pin 'PE3' does not list mode 'digital_output'"),
        ("frame_pins", "data", "PE2", "emulation.frame_pins.data: pin 'PE2' does not list mode 'digital_input'"),
    ],
)
def test_bus_and_frame_pins_off_the_chip_are_rejected(block: str, field: str, value: str, fragment: str) -> None:
    data = h7_data()
    data["emulation"][block][field] = value
    rejected(data, fragment)


@pytest.mark.req("DES-052")
def test_a_bus_pin_of_another_peripheral_is_rejected() -> None:
    data = h7_data()
    data["bus_peripherals"].append({"name": "I2C4", "kind": "i2c", "max_clock": "1 MHz"})
    data["emulation"]["bus"]["peripheral"] = "I2C4"
    rejected(data, "emulation.bus.scl: pin 'PB8' does not carry 'i2c_scl' of 'I2C4'")


@pytest.mark.req("DES-052")
def test_one_name_for_two_build_settings_is_rejected() -> None:
    data = h7_data()
    data["emulation"]["build_settings"]["frame_channel"] = "MECHSIM_H7_I2C_BUS"
    rejected(data, "emulation.build_settings: i2c_bus and frame_channel are both 'MECHSIM_H7_I2C_BUS'")


@pytest.mark.req("DES-052")
def test_the_block_without_a_platform_overlay_is_rejected() -> None:
    data = h7_data()
    del data["platform_overlay"]
    rejected(data, "emulation: the chip names no platform_overlay, which emulated mode loads")


@pytest.mark.req("DES-052")
def test_encoders_need_a_counter_line_map() -> None:
    data = h7_data()
    del data["emulation"]["channels"]["counter_input"]
    rejected(
        data, "emulation.encoders[0]: counter channel 0 has no pin in emulation.channels.counter_input (0 channels)"
    )


# ===== The block against board.c ============================================
# A text tie: the map as `board.c` configures, reads and drives it. A rewrite of board.c that keeps the behaviour
# fails here too, and the reader below then follows it.
BOARD_C = ROOT / "firmware" / "board" / "stm32h7" / "board.c"
BOARD_HEADER = ROOT / "board_interface" / "mechsim_board.h"
# DS12117: the alternate function that puts each signal on its pin, and ADC1's external inputs.
ALTERNATES = {
    ("PA15", 1): "TIM2_CH1",
    ("PB3", 1): "TIM2_CH2",
    ("PA6", 2): "TIM3_CH1",
    ("PA7", 2): "TIM3_CH2",
    ("PB6", 2): "TIM4_CH1",
    ("PB7", 2): "TIM4_CH2",
    ("PH10", 2): "TIM5_CH1",
    ("PH11", 2): "TIM5_CH2",
    ("PA9", 7): "USART1_TX",
    ("PA10", 7): "USART1_RX",
    ("PB8", 4): "I2C1_SCL",
    ("PB9", 4): "I2C1_SDA",
}
ADC1_INPUTS = {10: "PC0", 11: "PC1", 12: "PC2", 13: "PC3"}


def _one(pattern: str, text: str) -> str:
    found = re.findall(pattern, text)
    assert len(found) == 1, f"{pattern}: {found}"
    return str(found[0])


def board_map(text: str) -> dict[str, Any]:
    """The pins `board.c` serves each channel, bus and frame line on, and each pin's Renode line or ADC channel."""
    header = BOARD_HEADER.read_text(encoding="utf-8")
    defines = {name: int(value) for name, value in re.findall(r"^#define (\w+) (\d+)u$", header + text, re.MULTILINE)}

    def number(token: str) -> int:
        if token.endswith("u") and token[:-1].isdigit():
            return int(token[:-1])
        return defines[token]

    loops = re.findall(
        r"for \(uint32_t (\w+) = 0u; \1 < (\w+); \1\+\+\) \{\s*gpio_mode\(GPIO([A-Z]), \1, H7_MODE_(\w+)\);", text
    )
    assert [mode for *_, mode in loops] == ["INPUT", "OUTPUT", "OUTPUT"]
    served = (
        r"levels = GPIO([A-Z])->IDR;",
        r"GPIO([A-Z])->BSRR = set \|",
        r"GPIO([A-Z])->BSRR = line;\n +GPIO\1->BSRR",
    )
    channels: dict[str, list[str]] = {}
    for mode, (_, count, port, _), use in zip(
        ("digital_input", "digital_output", "pulse_output"), loops, served, strict=True
    ):
        assert _one(use, text) == port, mode
        channels[mode] = [f"P{port}{line}" for line in range(number(count))]
    _one(
        r"(digital_in\[pin\] = MECHSIM_LEVEL_LOW;\s+"
        r"if \(pin < H7_DIGITAL_IN_PINS && \(\(levels >> pin\) & 1u\) != 0u\))",
        text,
    )
    _one(r"(digital_out\[pin\] != MECHSIM_LEVEL_LOW\) \{\s+set \|= 1u << pin;)", text)
    _one(r"(uint32_t line = 1u << axis;)", text)

    alternates = [
        (f"P{port}{number(pin)}", number(function))
        for port, pin, function in re.findall(r"^    gpio_alternate\(GPIO([A-Z]), (\w+), (\w+)\);", text, re.MULTILINE)
    ]
    timers = re.findall(r"return (TIM\d+);", text)
    assert len(timers) == defines["H7_ENCODERS"]
    bus = "I2C" + _one(r"I2C(\d)->TIMINGR = ", text)
    signals = [f"{timer}_CH{line}" for timer in timers for line in (1, 2)]
    signals += ["USART1_TX", "USART1_RX", f"{bus}_SCL", f"{bus}_SDA"]
    assert [ALTERNATES.get(entry) for entry in alternates] == signals
    pins = [pin for pin, _ in alternates]
    lines = 2 * len(timers)
    channels["counter_input"], channels["uart_tx"], channels["uart_rx"] = pins[:lines], [pins[lines]], [pins[lines + 1]]
    stride = int(_one(r"counter_delta\[(\d+)u \* index\] =", text))

    _one(r"(SQR1 = \(H7_ADC_FIRST_CHANNEL \+ channel\) <<)", text)
    inputs = [defines["H7_ADC_FIRST_CHANNEL"] + channel for channel in range(defines["H7_ADC_CHANNELS"])]
    channels["adc_input"] = [ADC1_INPUTS[item] for item in inputs]

    clock, clock_pin = re.findall(r"gpio_mode\(GPIO([A-Z]), (H7_HX711_\w+), H7_MODE_OUTPUT\);", text)[0]
    data, data_pin = re.findall(r"gpio_mode\(GPIO([A-Z]), (H7_HX711_\w+), H7_MODE_INPUT\);", text)[0]
    assert _one(r"\(GPIO([A-Z])->IDR >> " + data_pin + r"\) & 1u", text) == data
    _one(r"(uint32_t line = 1u << " + clock_pin + r";)", text)
    assert _one(r"GPIO([A-Z])->BSRR = line;\n +wait_cycles", text) == clock

    renode = {pin: int(re.sub(r"\D", "", pin)) for mode in channels for pin in channels[mode] if "uart" not in mode}
    renode |= dict(zip(channels["adc_input"], inputs, strict=True))
    return {
        "channels": channels,
        "encoders": [(stride * index, stride * index + 1) for index in range(len(timers))],
        "bus": {"peripheral": bus, "scl": pins[lines + 2], "sda": pins[lines + 3]},
        "frame_pins": {"clock": f"P{clock}{defines[clock_pin]}", "data": f"P{data}{defines[data_pin]}"},
        "renode": renode,
    }


def chip_map() -> dict[str, Any]:
    """The same map as `chips/stm32h7/chip.yaml` states it."""
    chip = load_chip(H7)
    block = chip.emulation
    assert block is not None
    pins = {pin.name: pin for pin in chip.pins}
    return {
        "channels": block.channels,
        "encoders": [(timer.a, timer.b) for timer in block.encoders],
        "bus": block.bus.model_dump(),
        "frame_pins": block.frame_pins.model_dump(),
        "renode": {
            pin: pins[pin].renode[mode].index
            for mode, names in block.channels.items()
            for pin in names
            if "uart" not in mode
        },
    }


@pytest.mark.req("DES-052")
def test_the_h7_block_is_the_map_board_c_serves() -> None:
    assert board_map(BOARD_C.read_text(encoding="utf-8")) == chip_map()


@pytest.mark.req("DES-052")
@pytest.mark.parametrize(
    ("old", "new"),
    [
        ("#define H7_DIGITAL_IN_PINS 16u", "#define H7_DIGITAL_IN_PINS 15u"),
        ("#define H7_DIGITAL_OUT_PINS 16u", "#define H7_DIGITAL_OUT_PINS 8u"),
        ("#define H7_ENCODERS 4u", "#define H7_ENCODERS 3u"),
        ("#define H7_ADC_CHANNELS 4u", "#define H7_ADC_CHANNELS 3u"),
        ("#define H7_ADC_FIRST_CHANNEL 10u", "#define H7_ADC_FIRST_CHANNEL 11u"),
        ("#define H7_I2C_SCL_PIN 8u", "#define H7_I2C_SCL_PIN 6u"),
        ("#define H7_HX711_SCK_PIN 2u", "#define H7_HX711_SCK_PIN 4u"),
        ("#define H7_HX711_DOUT_PIN 3u", "#define H7_HX711_DOUT_PIN 5u"),
        ("gpio_mode(GPIOF, pin", "gpio_mode(GPIOG, pin"),
        ("levels = GPIOF->IDR", "levels = GPIOG->IDR"),
        ("gpio_mode(GPIOJ, pin", "gpio_mode(GPIOI, pin"),
        ("gpio_mode(GPIOK, axis", "gpio_mode(GPIOI, axis"),
        ("gpio_alternate(GPIOB, 3u, 1u)", "gpio_alternate(GPIOA, 1u, 1u)"),
        ("gpio_alternate(GPIOA, 9u, 7u)", "gpio_alternate(GPIOB, 14u, 4u)"),
        ("return TIM3;", "return TIM4;"),
        ("counter_delta[2u * index]", "counter_delta[1u * index]"),
        ("(levels >> pin)", "(levels >> (15u - pin))"),
        ("line = 1u << axis", "line = 2u << axis"),
        ("I2C1->TIMINGR", "I2C2->TIMINGR"),
    ],
)
def test_an_edit_to_board_c_alone_breaks_the_tie(old: str, new: str) -> None:
    text = BOARD_C.read_text(encoding="utf-8")
    assert text.count(old) == 1
    try:
        found = board_map(text.replace(old, new))
    except (AssertionError, KeyError):
        return
    assert found != chip_map()
