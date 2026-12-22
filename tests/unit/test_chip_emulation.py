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
def test_encoders_need_a_counter_line_map() -> None:
    data = h7_data()
    del data["emulation"]["channels"]["counter_input"]
    rejected(
        data, "emulation.encoders[0]: counter channel 0 has no pin in emulation.channels.counter_input (0 channels)"
    )
