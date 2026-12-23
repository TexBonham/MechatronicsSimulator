"""One registry of every component type and catalog part of a run (LIB), the lookup design files resolve against, and
what each C++ built-in of the signal layer reads of a type that names it (`BUILT_INS`).

The registry merges the shipped files under `mechsim/library/catalog/` and a user's folders beside them: a part may be
of a type any of the files states (LIB-007), and a type or part name declared in two files is refused, so a design
reference names exactly one thing.
"""

from __future__ import annotations

import functools
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from pydantic import ValidationError

from mechsim.library.schema import (
    CATALOG_DIR,
    CatalogError,
    CatalogPart,
    ComponentType,
    FlagParameter,
    PartEntry,
    QuantityParameter,
    catalog_file,
    read_catalog,
    stated_types,
)
from mechsim.units import ANGULAR_SPEED, FREQUENCY, UnitError, dimensions_equal, parse_quantity


class RegistryError(ValueError):
    """The catalog files could not be merged into one registry, or a lookup failed."""


# ===== C++ built-ins ====================================================

BRAKE = "brake"
ESTOP_RELAY = "estop_relay"
INCREMENTAL_ENCODER = "incremental_encoder"
LIMIT_SWITCH = "limit_switch"
LOAD_CELL = "load_cell"
LOAD_CELL_AMPLIFIER = "load_cell_amplifier"
POWER_SUPPLY = "power_supply"
SERIAL_IMU = "serial_imu"
STEP_DIR_DRIVER = "step_dir_driver"
STEPPER = "stepper_behavioral"
UART_LINK = "uart_link"
WATCHDOG = "watchdog"

FLAG = ("flag",)
RATIO = ("dimensionless",)
TIME = ("[time]",)
PER_SECOND = (FREQUENCY,)
ANGLE = ("[angle]",)
FORCE = ("[mass] * [length] / [time] ** 2",)
TORQUE = ("[mass] * [length] ** 2 / [time] ** 2",)
VOLTAGE = ("[mass] * [length] ** 2 / [time] ** 3 / [current]",)
TURN_RATE = (ANGULAR_SPEED,)
# A sensor on a joint reads a sliding joint's length or a turning one's angle, all its readings in the same one.
READING = ("[length]", "[angle]")


@dataclass(frozen=True)
class BuiltIn:
    """What the simulator reads of a type whose `plugin.cpp` names one C++ built-in: the category whose stage of the
    signal layer it steps in; the part values it `needs`, which a part must give at its tier; those it `takes`, an
    effect that is off for a part below the parameter's tier (invariant 6); the `optional` ones, read where the type
    has them; each with its dimension, or the choice of dimensions; and the `ports` known by name, with their
    direction."""

    category: str
    needs: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    takes: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    optional: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    ports: Mapping[str, str] = field(default_factory=dict)

    def reads(self) -> dict[str, tuple[str, ...]]:
        return {**self.needs, **self.takes, **self.optional}


BUILT_INS: Mapping[str, BuiltIn] = {
    BRAKE: BuiltIn(
        "safety",
        needs={"brake_torque": TORQUE, "engage_delay": TIME, "release_delay": TIME, "power_off_engaged": FLAG},
        ports={"release": "input", "vcc": "power_in"},
    ),
    ESTOP_RELAY: BuiltIn(
        "safety",
        needs={"cutoff_delay": TIME, "manual_reset": FLAG},
        ports={"estop_loop": "input", "reset": "input"},
    ),
    INCREMENTAL_ENCODER: BuiltIn(
        "sensor",
        needs={"resolution": READING},
        takes={"noise": READING, "delay": TIME, "sample_rate": PER_SECOND},
    ),
    LIMIT_SWITCH: BuiltIn(
        "sensor",
        needs={"resolution": READING, "normally_open": FLAG},
        takes={"noise": READING, "delay": TIME, "sample_rate": PER_SECOND, "debounce_time": TIME},
        optional={"hysteresis": READING},
    ),
    LOAD_CELL: BuiltIn(
        "sensor",
        needs={
            "capacity": FORCE,
            "sensitivity": RATIO,
            "excitation_voltage": VOLTAGE,
            "resolution": FORCE,
            "overload_limit": FORCE,
        },
        takes={"nonlinearity": RATIO, "noise": FORCE, "delay": TIME, "sample_rate": PER_SECOND},
    ),
    LOAD_CELL_AMPLIFIER: BuiltIn(
        "front_end",
        needs={"gain": RATIO, "output_full_scale": VOLTAGE, "bandwidth": PER_SECOND},
        takes={"offset": VOLTAGE},
        optional={"supply_voltage": VOLTAGE},
        ports={"signal_in": "input"},
    ),
    POWER_SUPPLY: BuiltIn("power", needs={"output_voltage": VOLTAGE}),
    SERIAL_IMU: BuiltIn(
        "sensor",
        needs={"resolution": ("[length] / [time] ** 2",), "gyro_resolution": TURN_RATE},
        takes={
            "noise": ("[length] / [time] ** 1.5",),
            "gyro_noise": ("[angle] / [time] ** 0.5",),
            "gyro_offset_x": TURN_RATE,
            "gyro_offset_y": TURN_RATE,
            "gyro_offset_z": TURN_RATE,
            "delay": TIME,
        },
    ),
    STEP_DIR_DRIVER: BuiltIn(
        "driver",
        needs={"microsteps": RATIO},
        ports={"step": "input", "dir": "input", "enable": "input", "vmot": "power_in"},
    ),
    STEPPER: BuiltIn(
        "actuator",
        needs={
            "step_angle": ANGLE,
            "rotor_inertia": ("[mass] * [length] ** 2",),
            "holding_torque": TORQUE,
            "viscous_damping": ("[mass] * [length] ** 2 / [time] / [angle]",),
        },
    ),
    UART_LINK: BuiltIn("driver", needs={"baud": PER_SECOND}, ports={"uart_tx": "input", "uart_rx": "output"}),
    WATCHDOG: BuiltIn(
        "safety",
        needs={"timeout": TIME, "cutoff_delay": TIME, "manual_reset": FLAG},
        ports={"heartbeat": "input"},
    ),
}


def built_in_of(kind: ComponentType) -> BuiltIn | None:
    """What the signal-layer built-in `kind` names reads; None for a type that names none of them."""
    if kind.plugin.cpp is None:
        return None
    return BUILT_INS.get(kind.plugin.cpp)


def built_in_problem(kind: ComponentType) -> str | None:
    """What a type that names a signal-layer built-in lacks of what the built-in reads (LIB-008), in one line."""
    built_in = built_in_of(kind)
    if built_in is None:
        return None
    missing: list[str] = []
    if kind.category != built_in.category:
        missing.append(f"category {built_in.category!r} (it has {kind.category!r})")
    declared = {parameter.name: parameter for parameter in kind.parameters}
    readings: list[str] = []
    for name, dimensions in built_in.reads().items():
        if name not in declared:
            if name not in built_in.optional:
                missing.append(f"parameter {name!r} ({' or '.join(dimensions)})")
            continue
        parameter = declared[name]
        found = "flag"
        if isinstance(parameter, QuantityParameter):
            found = parameter.dimension
        wrong = found not in dimensions
        if isinstance(parameter, QuantityParameter) and dimensions != FLAG:
            wrong = not any(dimensions_equal(found, dimension) for dimension in dimensions)
        if wrong:
            missing.append(f"parameter {name!r} as {' or '.join(dimensions)} (it has {found})")
        elif len(dimensions) > 1:
            readings.append(found)
    if any(not dimensions_equal(readings[0], other) for other in readings):
        missing.append("one dimension for all it reads of the joint")
    pins = {pin.name: pin.direction for pin in kind.electrical.pins}
    for name, direction in built_in.ports.items():
        if name not in pins:
            missing.append(f"pin {name!r} ({direction})")
        elif pins[name] != direction:
            missing.append(f"pin {name!r} as {direction} (it has {pins[name]})")
    if len(missing) == 0:
        return None
    return f"type {kind.name!r} names the C++ built-in {kind.plugin.cpp!r}, which needs {', '.join(missing)}"


def tier_problem(kind: ComponentType, part: CatalogPart) -> str | None:
    """The values a part's built-in needs that the part does not give, being above its tier (LIB-006, LIB-008)."""
    built_in = built_in_of(kind)
    if built_in is None:
        return None
    missing = [name for name in built_in.needs if name not in part.values]
    if len(missing) == 0:
        return None
    named = ", ".join(f"{name!r} (tier {kind.parameter_tier(name)!r})" for name in missing)
    return (
        f"part {part.name!r} is at tier {part.tier!r} of type {kind.name!r}, whose C++ built-in "
        f"{kind.plugin.cpp!r} needs {named}: choose that tier"
    )


# ===== Registry =========================================================


class Registry:
    """Component types and resolved catalog parts by name, merged from every catalog file in a directory. `files` gives
    the file each type and part was read from, by ("type" or "part", name)."""

    def __init__(
        self,
        types: Mapping[str, ComponentType],
        entries: Mapping[str, PartEntry],
        parts: Mapping[str, CatalogPart],
        files: Mapping[tuple[str, str], Path] | None = None,
    ) -> None:
        self._types = dict(types)
        self._entries = dict(entries)
        self._parts = dict(parts)
        self._files = dict(files or {})

    def type_names(self) -> list[str]:
        return sorted(self._types)

    def part_names(self) -> list[str]:
        return sorted(self._parts)

    def has_type(self, name: str) -> bool:
        return name in self._types

    def has_part(self, name: str) -> bool:
        return name in self._parts

    def component_type(self, name: str) -> ComponentType:
        if name not in self._types:
            raise RegistryError(f"no component type {name!r} in the catalog")
        return self._types[name]

    def part(self, name: str) -> CatalogPart:
        if name not in self._parts:
            raise RegistryError(f"no catalog part {name!r} in the catalog")
        return self._parts[name]

    def resolve_part(self, name: str, overrides: dict[str, str | bool] | None = None) -> CatalogPart:
        """The part `name` resolved against its type with `overrides` (unit strings or flags) replacing its values."""
        if name not in self._entries:
            raise RegistryError(f"no catalog part {name!r} in the catalog")
        entry = self._entries[name]
        try:
            return CatalogPart.resolve(entry, self._types[entry.type], overrides)
        except ValidationError as error:
            messages = "; ".join(str(item["msg"]) for item in error.errors())
            raise RegistryError(f"part {name!r}: {messages}") from error

    def parameter_override(self, type_name: str, parameter: str, value: str) -> str | bool:
        """`value` checked as one run's override of `parameter` of `type_name` (LIB-016): a quantity's unit string
        must have the parameter's dimension; a flag takes `true` or `false`. Returns the value to store."""
        component = self.component_type(type_name)
        declared = {item.name: item for item in component.parameters}
        if parameter not in declared:
            raise RegistryError(f"component type {type_name!r} has no parameter {parameter!r}")
        definition = declared[parameter]
        if isinstance(definition, FlagParameter):
            if value not in ("true", "false"):
                raise RegistryError(f"{type_name}.{parameter} is a flag: give true or false, got {value!r}")
            return value == "true"
        if not isinstance(definition, QuantityParameter):
            raise RegistryError(f"{type_name}.{parameter}: unsupported parameter kind")
        try:
            parse_quantity(value, definition.dimension)
        except UnitError as error:
            raise RegistryError(f"{type_name}.{parameter} ({definition.dimension}): {error}") from error
        return value

    def substitute_part(self, type_name: str, part: str) -> CatalogPart:
        """The catalog part replacing an instance's part (LIB-017): it must exist and be of `type_name`."""
        if part not in self._parts:
            raise RegistryError(f"no catalog part {part!r} in the catalog (instance type {type_name!r})")
        found = self._parts[part]
        if found.type != type_name:
            raise RegistryError(f"part {part!r} is a {found.type!r}, not a {type_name!r}")
        return found

    def fastener_grade(self, grade: str, size: str) -> CatalogPart:
        """The ISO 898-1 part of property class `grade` ("8.8") and thread size `size` ("M5", "M3.5") (LIB-039):
        part `iso898_<grade>_<size>` of a type of category `fastener`; an unknown class or size raises."""
        name = fastener_grade_name(grade, size)
        if name not in self._parts or self.component_type(self._parts[name].type).category != "fastener":
            raise RegistryError(f"no fastener grade {grade!r} in size {size!r} in the catalog (part {name!r}, LIB-039)")
        return self._parts[name]

    def without(self, path: Path) -> Registry:
        """This registry less what it read from `path`."""
        gone = {key for key, file in self._files.items() if file.resolve() == path.resolve()}
        return Registry(
            {name: kind for name, kind in self._types.items() if ("type", name) not in gone},
            {name: entry for name, entry in self._entries.items() if ("part", name) not in gone},
            {name: part for name, part in self._parts.items() if ("part", name) not in gone},
            {key: file for key, file in self._files.items() if key not in gone},
        )

    def joined(self, files: Sequence[Path], elsewhere: Mapping[str, ComponentType] | None = None) -> Registry:
        """This registry with every type and part of `files`. The types of all the files are read before any part, so
        a part may be of a type of any of them, of this registry or of `elsewhere`, in any order of files. An error
        names the file, and the type or part."""
        types = dict(self._types)
        entries = dict(self._entries)
        parts = dict(self._parts)
        sources = dict(self._files)
        read = [(path, read_catalog(path)) for path in files]
        for path, data in read:
            for kind in stated_types(path, data):
                if kind.name in types:
                    raise RegistryError(
                        f"duplicate component type {kind.name!r} in {sources[('type', kind.name)]} and {path}"
                    )
                problem = built_in_problem(kind)
                if problem is not None:
                    raise RegistryError(f"{path}: {problem}")
                types[kind.name] = kind
                sources[("type", kind.name)] = path
        known = {**(elsewhere or {}), **types}
        for path, data in read:
            catalog = catalog_file(path, data, known)
            for entry, resolved in zip(catalog.parts, catalog.resolved_parts(), strict=True):
                if entry.name in entries:
                    raise RegistryError(
                        f"duplicate catalog part {entry.name!r} in {sources[('part', entry.name)]} and {path}"
                    )
                problem = tier_problem(known[entry.type], resolved)
                if problem is not None:
                    raise RegistryError(f"{path}: {problem}")
                entries[entry.name] = entry
                parts[entry.name] = resolved
                sources[("part", entry.name)] = path
        return Registry(types, entries, parts, sources)


def fastener_grade_name(grade: str, size: str) -> str:
    """The catalog part name of an ISO 898-1 class and size: dots to underscores, the size in lower case."""
    return f"iso898_{grade.strip().replace('.', '_')}_{size.strip().lower().replace('.', '_')}"


def load_registry(directory: Path = CATALOG_DIR, *extra: Path) -> Registry:
    """Load every `*.yaml` catalog file in `directory`, then in each `extra` folder (a user's catalog beside the
    shipped one, LIB-007, LIB-009), into one registry; a folder without catalog files or a duplicate type or part name
    raises. A file may hold parts of types other files state, and then none of its own."""
    files: list[Path] = []
    for folder in (directory, *extra):
        found = sorted(folder.glob("*.yaml"))
        if len(found) == 0:
            raise RegistryError(f"{folder}: no catalog files")
        files.extend(found)
    return Registry({}, {}, {}).joined(files)


def check_catalog_file(path: Path, registry: Registry) -> None:
    """Raise unless the catalog file `path` loads beside `registry`. A part may be of a type of the registry or of
    another catalog file of its folder, where `load_registry` would find it."""
    elsewhere: dict[str, ComponentType] = {}
    for other in sorted(path.resolve().parent.glob("*.yaml")):
        if other == path.resolve():
            continue
        try:
            elsewhere.update({kind.name: kind for kind in stated_types(other, read_catalog(other))})
        except CatalogError:
            continue
    registry.without(path).joined([path], elsewhere)


@functools.cache
def default_registry() -> Registry:
    """The shipped catalog, loaded once per process."""
    return load_registry(CATALOG_DIR)
