"""Chip definitions (DES-029, Decisions log row 11). Generates `schemas/chip.json`.

A chip is data: an emulator platform description, an SVD register map and a pin map, in `chips/<name>/chip.yaml`.
The pin map names every MCU pin and the peripheral modes it supports; a design's pin-binding table may only use a pin
and mode the map lists. A `placeholder` chip stands in until a real part is selected and may leave its platform
description and SVD as `placeholder`; a `verified` chip names both files, relative to its folder. Every chip states its
electrical facts the controller runtime and signal layer consume (CTL-013, SIG-014): core voltage, brownout threshold,
ADC resolution and reference, and the width of its timer encoder counters, as unit strings in the file and SI inside.
A pin with an I2C or SPI mode names the bus peripheral instances that carry it, and the chip lists each bus peripheral
with its clock limit (DES-052, ADR 0018). Emulated mode (ADR 0019) adds, optional, the platform overlay and per pin and
mode the Renode handle the runtime addresses, and the `emulation` block: the chip's facts the emulated wiring reads
instead of spelling them in code (machine, vector table, target preset, overlay peripherals, the board layer's build
setting names, the channel line map and the encoder timers; DES-052, CTL-039).
"""

from __future__ import annotations

import argparse
import functools
import json
import sys
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import AfterValidator, ConfigDict, Field, ValidationError, WithJsonSchema, model_validator
from ruamel.yaml import YAML

from mechsim.library.schema import QUANTITY_PATTERN
from mechsim.schema_base import StrictModel, format_errors, one_line
from mechsim.textfiles import write_fresh
from mechsim.units import Frequency, Voltage

SCHEMA_PATH = Path(__file__).resolve().parents[2] / "schemas" / "chip.json"
CHIPS_DIR = Path(__file__).resolve().parents[2] / "chips"
CHIP_FILE = "chip.yaml"
PLACEHOLDER = "placeholder"

PeripheralMode = Literal[
    "digital_input",
    "digital_output",
    "counter_input",
    "adc_input",
    "pulse_output",
    "uart_rx",
    "uart_tx",
    "i2c_scl",
    "i2c_sda",
    "spi_sck",
    "spi_mosi",
    "spi_miso",
    "spi_cs",
]
"""The runtime's peripheral modes (`core/signals/CLAUDE.md`) and the bus modes of ADR 0018 (DES-052)."""
BusMode = Literal["i2c_scl", "i2c_sda", "spi_sck", "spi_mosi", "spi_miso", "spi_cs"]
BusKind = Literal["i2c", "spi"]
BUS_MODES: dict[str, str] = {
    "i2c_scl": "i2c",
    "i2c_sda": "i2c",
    "spi_sck": "spi",
    "spi_mosi": "spi",
    "spi_miso": "spi",
    "spi_cs": "spi",
}
"""Each bus mode and the kind of bus peripheral that carries it."""
ChannelMode = Literal[
    "digital_input", "digital_output", "counter_input", "adc_input", "pulse_output", "uart_rx", "uart_tx"
]
"""The modes a board layer serves by channel number, each with its own count from 0 (the emulation line map)."""

Name = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]
McuPin = Annotated[str, Field(pattern=r"^[A-Z][A-Z0-9_]*$")]
PositiveVoltage = Annotated[Voltage, Field(gt=0.0), WithJsonSchema({"type": "string", "pattern": QUANTITY_PATTERN})]
PositiveFrequency = Annotated[Frequency, Field(gt=0.0), WithJsonSchema({"type": "string", "pattern": QUANTITY_PATTERN})]
Peripheral = Annotated[str, Field(pattern=r"^[A-Z][A-Z0-9_]*$")]
RenodeName = Annotated[str, Field(pattern=r"^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)*$")]
Identifier = Annotated[str, Field(pattern=r"^[A-Za-z_][A-Za-z0-9_]*$")]
PresetName = Annotated[str, Field(pattern=r"^[A-Za-z0-9_][A-Za-z0-9_.\-]*$")]


def _no_parent_segment(value: str) -> str:
    if ".." in value.split("/"):
        raise ValueError(f"path {value!r} may not leave its folder with '..'")
    return value


ChipFile = Annotated[str, Field(pattern=r"^[A-Za-z0-9_.\-]+(/[A-Za-z0-9_.\-]+)*$"), AfterValidator(_no_parent_segment)]


class ChipError(ValueError):
    """A chip definition failed to load; the message names the file and the reason."""


class RenodeHandle(StrictModel):
    """What the emulated-mode runtime addresses for one pin and mode (ADR 0019 decision 3): the Renode peripheral
    (a GPIO port, an ADC, the encoder timer, a USART) and its index (the GPIO line, the ADC channel, the timer's
    input line, 0 for A and 1 for B); a USART needs no index."""

    peripheral: RenodeName
    index: int | None = Field(default=None, ge=0)


class BuildSettings(StrictModel):
    """The board layer's CMake cache variable names that take the design's settings (FW-050 to FW-052)."""

    i2c_bus: Identifier
    i2c_clock: Identifier
    frame_channel: Identifier

    @model_validator(mode="after")
    def _distinct(self) -> BuildSettings:
        fields: dict[str, str] = {}
        errors: list[str] = []
        for field in ("i2c_bus", "i2c_clock", "frame_channel"):
            name = getattr(self, field)
            if name in fields:
                errors.append(f"emulation.build_settings: {fields[name]} and {field} are both {name!r}")
            else:
                fields[name] = field
        if len(errors) > 0:
            raise ValueError("\n".join(errors))
        return self


class EmulatedBus(StrictModel):
    """The one I2C bus the board layer opens: the chip's bus peripheral and its pins."""

    peripheral: Peripheral
    scl: McuPin
    sda: McuPin


class EmulatedFramePins(StrictModel):
    """The pins the board layer clocks (`clock`) and reads (`data`) for the one frame channel."""

    clock: McuPin
    data: McuPin


class EncoderTimer(StrictModel):
    """One encoder timer: the counter channels of its line A and its line B."""

    a: int = Field(ge=0)
    b: int = Field(ge=0)


class ChipEmulation(StrictModel):
    """What emulated mode reads from the chip beyond its pins (DES-052, CTL-039); native mode never reads it."""

    machine: Identifier
    vector_table_offset: int = Field(ge=0, le=0xFFFFFFFF)
    firmware_preset: PresetName
    bus_target: RenodeName
    bus: EmulatedBus
    frame_source: RenodeName
    frame_pins: EmulatedFramePins
    unregister: list[RenodeName] = Field(default_factory=list)
    build_settings: BuildSettings
    channels: dict[ChannelMode, list[McuPin]] = Field(min_length=1)
    encoders: list[EncoderTimer] = Field(default_factory=list)

    @model_validator(mode="after")
    def _consistent(self) -> ChipEmulation:
        errors: list[str] = []
        if len(set(self.unregister)) != len(self.unregister):
            errors.append("emulation.unregister: a peripheral is listed more than once")
        for mode, pins in self.channels.items():
            if len(pins) == 0:
                errors.append(f"emulation.channels: mode {mode!r} lists no pin")
            if len(set(pins)) != len(pins):
                errors.append(f"emulation.channels: mode {mode!r} lists a pin more than once")
        counters = len(self.channels.get("counter_input", []))
        used: set[int] = set()
        for index, timer in enumerate(self.encoders):
            if timer.a == timer.b:
                errors.append(f"emulation.encoders[{index}]: line A and line B are both channel {timer.a}")
            for channel in (timer.a, timer.b):
                if channel >= counters:
                    errors.append(
                        f"emulation.encoders[{index}]: counter channel {channel} has no pin in "
                        f"emulation.channels.counter_input ({counters} channels)"
                    )
                elif channel in used:
                    errors.append(f"emulation.encoders[{index}]: counter channel {channel} is in another timer")
                used.add(channel)
        if len(errors) > 0:
            raise ValueError("\n".join(errors))
        return self

    def channel_pin(self, mode: str, channel: int) -> str | None:
        """The pin channel `channel` of `mode` uses, None when the line map has no pin for it."""
        pins: list[str] = self.channels.get(mode, [])  # type: ignore[call-overload]
        if channel < 0 or channel >= len(pins):
            return None
        return pins[channel]


class ChipPin(StrictModel):
    name: McuPin
    modes: list[PeripheralMode] = Field(min_length=1)
    peripherals: dict[BusMode, list[Peripheral]] = Field(default_factory=dict)
    renode: dict[PeripheralMode, RenodeHandle] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _unique_modes(self) -> ChipPin:
        errors: list[str] = []
        seen: set[str] = set()
        for mode in self.modes:
            if mode in seen:
                errors.append(f"pin {self.name!r} lists mode {mode!r} more than once")
            seen.add(mode)
        for mode in self.modes:
            if mode in BUS_MODES and mode not in self.peripherals:
                errors.append(f"pin {self.name!r} mode {mode!r} names no peripheral instance in 'peripherals'")
        for mode, instances in self.peripherals.items():
            if mode not in seen:
                errors.append(f"pin {self.name!r} peripherals: mode {mode!r} is not among the pin's modes")
            if len(instances) == 0:
                errors.append(f"pin {self.name!r} peripherals: mode {mode!r} lists no instance")
            if len(set(instances)) != len(instances):
                errors.append(f"pin {self.name!r} peripherals: mode {mode!r} lists an instance more than once")
        for mode in self.renode:
            if mode not in seen:
                errors.append(f"pin {self.name!r} renode: mode {mode!r} is not among the pin's modes")
        if len(errors) > 0:
            raise ValueError("\n".join(errors))
        return self


class BusPeripheral(StrictModel):
    """A bus peripheral instance of the chip and its clock limit (DES-052)."""

    name: Peripheral
    kind: BusKind
    max_clock: PositiveFrequency


class ChipAdc(StrictModel):
    resolution_bits: int = Field(ge=1, le=32)
    reference_voltage: PositiveVoltage


class Chip(StrictModel):
    """Root of `chips/<name>/chip.yaml`."""

    model_config = ConfigDict(extra="forbid", strict=True, title="ChipFile")

    name: Name
    family: str = Field(min_length=1)
    status: Literal["placeholder", "verified"]
    description: str | None = None
    platform_description: ChipFile
    platform_overlay: ChipFile | None = None
    svd: ChipFile
    pins: list[ChipPin] = Field(min_length=1)
    bus_peripherals: list[BusPeripheral] = Field(default_factory=list)
    core_voltage: PositiveVoltage
    brownout_threshold: PositiveVoltage
    adc: ChipAdc
    counter_bits: int = Field(ge=1, le=64)
    emulation: ChipEmulation | None = None

    @model_validator(mode="after")
    def _consistent(self) -> Chip:
        errors: list[str] = []
        seen: set[str] = set()
        for index, pin in enumerate(self.pins):
            if pin.name in seen:
                errors.append(f"pins[{index}]: duplicate pin {pin.name!r}")
            seen.add(pin.name)
        kinds: dict[str, str] = {}
        for index, peripheral in enumerate(self.bus_peripherals):
            if peripheral.name in kinds:
                errors.append(f"bus_peripherals[{index}]: duplicate bus peripheral {peripheral.name!r}")
            kinds[peripheral.name] = peripheral.kind
        for index, pin in enumerate(self.pins):
            for mode, instances in pin.peripherals.items():
                for instance in instances:
                    if instance not in kinds:
                        errors.append(
                            f"pins[{index}]: pin {pin.name!r} mode {mode!r} names {instance!r}, which "
                            "bus_peripherals does not list"
                        )
                    elif kinds[instance] != BUS_MODES[mode]:
                        errors.append(
                            f"pins[{index}]: pin {pin.name!r} mode {mode!r} needs an {BUS_MODES[mode]} peripheral, "
                            f"{instance!r} is {kinds[instance]}"
                        )
        if self.brownout_threshold >= self.core_voltage:
            errors.append(
                f"brownout_threshold: {self.brownout_threshold} V must be below core_voltage {self.core_voltage} V"
            )
        if self.emulation is not None:
            if self.platform_overlay is None:
                errors.append("emulation: the chip names no platform_overlay, which emulated mode loads")
            errors.extend(self._serial_errors(self.emulation))
            pins = {pin.name: pin for pin in self.pins}
            for served, names in self.emulation.channels.items():
                for channel, name in enumerate(names):
                    where = f"emulation.channels.{served}[{channel}]"
                    if name not in pins:
                        errors.append(f"{where}: pin {name!r} is not among the chip's pins")
                    elif served not in pins[name].modes:
                        errors.append(f"{where}: pin {name!r} does not list mode {served!r}")
                    elif served not in pins[name].renode:
                        errors.append(f"{where}: pin {name!r} has no Renode handle for mode {served!r}")
        if self.status == "verified":
            for field in ("platform_description", "svd"):
                if getattr(self, field) == PLACEHOLDER:
                    errors.append(f"{field}: a verified chip must name its file, not {PLACEHOLDER!r}")
        if len(errors) > 0:
            raise ValueError("\n".join(errors))
        return self

    def _serial_errors(self, emulation: ChipEmulation) -> list[str]:
        """The block's bus and frame pins against the chip's pins and bus peripherals."""
        errors: list[str] = []
        pins = {pin.name: pin for pin in self.pins}
        bus = emulation.bus
        peripheral = self.bus_peripheral(bus.peripheral)
        if peripheral is None or peripheral.kind != "i2c":
            errors.append(f"emulation.bus.peripheral: {bus.peripheral!r} is not an i2c peripheral of the chip")
        wanted: list[tuple[str, str, PeripheralMode]] = [
            ("bus.scl", bus.scl, "i2c_scl"),
            ("bus.sda", bus.sda, "i2c_sda"),
            ("frame_pins.clock", emulation.frame_pins.clock, "digital_output"),
            ("frame_pins.data", emulation.frame_pins.data, "digital_input"),
        ]
        for field, name, mode in wanted:
            if name not in pins:
                errors.append(f"emulation.{field}: pin {name!r} is not among the chip's pins")
            elif mode not in pins[name].modes:
                errors.append(f"emulation.{field}: pin {name!r} does not list mode {mode!r}")
            elif mode in BUS_MODES and bus.peripheral not in self.pin_peripherals()[name].get(mode, []):
                errors.append(f"emulation.{field}: pin {name!r} does not carry {mode!r} of {bus.peripheral!r}")
        return errors

    def pin_modes(self) -> dict[str, list[str]]:
        return {pin.name: list(pin.modes) for pin in self.pins}

    def pin_peripherals(self) -> dict[str, dict[str, list[str]]]:
        """Per pin, each bus mode's peripheral instances."""
        return {pin.name: {mode: list(items) for mode, items in pin.peripherals.items()} for pin in self.pins}

    def bus_peripheral(self, name: str) -> BusPeripheral | None:
        for peripheral in self.bus_peripherals:
            if peripheral.name == name:
                return peripheral
        return None


def check_files(chip: Chip, base: Path) -> list[str]:
    """Every file a chip names, other than a placeholder, must exist relative to the chip's folder."""
    errors: list[str] = []
    for field in ("platform_description", "platform_overlay", "svd"):
        value = getattr(chip, field)
        if value is None:
            continue
        if value != PLACEHOLDER and not (base / value).is_file():
            errors.append(f"{field}: missing file {value!r}")
    return errors


def yaml_loader() -> YAML:
    yaml = YAML(typ="rt")
    yaml.indent(mapping=2, sequence=4, offset=2)
    yaml.width = 120
    yaml.preserve_quotes = True
    return yaml


def _load(path: Path) -> tuple[Chip | None, list[str]]:
    try:
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
    except Exception as error:
        return None, [f"{path}: YAML parse error: {one_line(error)}"]
    try:
        chip = Chip.model_validate(data)
    except ValidationError as error:
        return None, [f"{path}: {message}" for message in format_errors(error)]
    errors = [f"{path}: {message}" for message in check_files(chip, path.parent)]
    if chip.name != path.parent.name:
        errors.append(f"{path}: name: chip {chip.name!r} must match its folder {path.parent.name!r}")
    if len(errors) > 0:
        return None, errors
    return chip, []


def validate_chip_file(path: Path) -> list[str]:
    """Every error in the chip file at `path`, each prefixed with the file; empty when it is valid."""
    return _load(path)[1]


def load_chip(path: Path) -> Chip:
    chip, errors = _load(path)
    if chip is None:
        raise ChipError("\n".join(errors))
    return chip


def load_chips(directory: Path) -> tuple[dict[str, Chip], list[str]]:
    """Every chip under `directory/<name>/chip.yaml` by name, and every error loading them."""
    chips: dict[str, Chip] = {}
    errors: list[str] = []
    for path in sorted(directory.glob(f"*/{CHIP_FILE}")):
        chip, problems = _load(path)
        errors.extend(problems)
        if chip is not None:
            chips[chip.name] = chip
    return chips, errors


@functools.cache
def shipped_chips() -> dict[str, Chip]:
    chips, errors = load_chips(CHIPS_DIR)
    if len(errors) > 0:
        raise ChipError("\n".join(errors))
    return chips


def chip_json_schema() -> dict[str, Any]:
    schema = Chip.model_json_schema()
    schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
    schema["$id"] = SCHEMA_PATH.name
    return schema


def schema_text() -> str:
    return json.dumps(chip_json_schema(), indent=2, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Chip definition schema")
    parser.add_argument("--write-schema", action="store_true", help=f"write {SCHEMA_PATH}")
    parser.add_argument("--validate", type=Path, nargs="*", default=[], help="chip files to validate")
    arguments = parser.parse_args(argv)
    if arguments.write_schema:
        write_fresh(SCHEMA_PATH, schema_text())
        return 0
    if len(arguments.validate) > 0:
        status = 0
        for path in arguments.validate:
            for message in validate_chip_file(path):
                sys.stderr.write(message + "\n")
                status = 1
        return status
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
