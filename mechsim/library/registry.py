"""One registry of every component type and catalog part of a run (LIB), the lookup design files resolve against, and
what a run reads of a type by what the type is built on: the C++ built-in of the signal layer it names (`BUILT_INS`) or
the transmission form it declares (`FORMS`).

The registry merges the shipped files under `mechsim/library/catalog/` and a user's folders beside them: a part may be
of a type any of the files states (LIB-007), and a type or part name declared in two files is refused, so a design
reference names exactly one thing.
"""

from __future__ import annotations

import functools
from collections.abc import Collection, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from pydantic import ValidationError

from mechsim.library.schema import (
    CATALOG_DIR,
    DECLARING_CATEGORY,
    REQUIRED_BY_CATEGORY,
    CatalogError,
    CatalogPart,
    ComponentType,
    FlagParameter,
    PartEntry,
    QuantityParameter,
    TransmissionForm,
    TypeForm,
    catalog_file,
    may_hold,
    read_catalog,
    refused_types,
    stated_types,
)
from mechsim.schema_base import format_errors
from mechsim.units import (
    ANGULAR_SPEED,
    FREQUENCY,
    ROTATIONAL_STIFFNESS,
    TRAVEL_PER_ANGLE,
    UnitError,
    dimensions_equal,
    parse_quantity,
)


class RegistryError(ValueError):
    """The catalog files could not be merged into one registry, or a lookup failed."""


# ===== What a type is built on ==========================================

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
    """What a run reads of a type built on one C++ built-in, or on one transmission form.

    `category`: the type's, whose stage of the signal layer a built-in steps in. Parameters, each with its dimension or
    the choice of dimensions: those it `needs`, which a part must give at its tier; those it `takes`, an effect that is
    off for a part below the parameter's tier (invariant 6); the `optional` ones, read where the type has them.
    Pins: the `ports` a type must have, with their direction; the `outputs` it drives besides, which a type need not
    have; the `runner`'s, inputs of `ports` the run itself works, never wired and never bound. Declarations: the
    `targets` it can read, of which a type names at least one and no other; the fields each instance must give
    (`required`) and may (`fields`); whether it `acts_on` a joint."""

    category: str
    needs: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    takes: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    optional: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    ports: Mapping[str, str] = field(default_factory=dict)
    outputs: tuple[str, ...] = ()
    runner: tuple[str, ...] = ()
    targets: tuple[str, ...] = ()
    required: tuple[str, ...] = ()
    fields: tuple[str, ...] = ()
    acts_on: bool = False

    def reads(self) -> dict[str, tuple[str, ...]]:
        return {**self.needs, **self.takes, **self.optional}

    def inputs(self) -> tuple[str, ...]:
        """The pins that each need exactly one source: the firmware through a pin binding, or a wire."""
        return tuple(name for name, way in self.ports.items() if way == "input" and name not in self.runner)

    def driven(self) -> tuple[str, ...]:
        """The pins a wire or a pin binding may read."""
        return (*(name for name, way in self.ports.items() if way == "output"), *self.outputs)

    def rail(self) -> str | None:
        """The pin the power rail that lists the instance feeds, for a built-in that has one."""
        return next((name for name, way in self.ports.items() if way == "power_in"), None)


BUILT_INS: Mapping[str, BuiltIn] = {
    BRAKE: BuiltIn(
        "safety",
        needs={"brake_torque": TORQUE, "engage_delay": TIME, "release_delay": TIME, "power_off_engaged": FLAG},
        ports={"release": "input", "vcc": "power_in"},
        acts_on=True,
    ),
    ESTOP_RELAY: BuiltIn(
        "safety",
        needs={"cutoff_delay": TIME, "manual_reset": FLAG},
        ports={"estop_loop": "input", "reset": "input"},
        outputs=("status",),
        runner=("estop_loop", "reset"),
    ),
    INCREMENTAL_ENCODER: BuiltIn(
        "sensor",
        needs={"resolution": READING},
        takes={"noise": READING, "delay": TIME, "sample_rate": PER_SECOND},
        outputs=("channel_a", "channel_b"),
        targets=("joint",),
        fields=("reversed",),
    ),
    LIMIT_SWITCH: BuiltIn(
        "sensor",
        needs={"resolution": READING, "normally_open": FLAG},
        takes={"noise": READING, "delay": TIME, "sample_rate": PER_SECOND, "debounce_time": TIME},
        optional={"hysteresis": READING},
        outputs=("out",),
        targets=("joint",),
        required=("position", "actuate_above"),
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
        outputs=("signal",),
        targets=("joint", "payload", "joint_reaction"),
    ),
    LOAD_CELL_AMPLIFIER: BuiltIn(
        "front_end",
        needs={"gain": RATIO, "output_full_scale": VOLTAGE, "bandwidth": PER_SECOND},
        takes={"offset": VOLTAGE},
        optional={"supply_voltage": VOLTAGE},
        ports={"signal_in": "input"},
        outputs=("out",),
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
        targets=("body",),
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
        outputs=("tripped",),
    ),
}

# What `mechsim/builder/physics.py` reads of a transmission by its form. A part below the tier of `stiffness` is refused
# by the build, which names the tier to choose (BLD-005).
_TRAVEL: Mapping[str, tuple[str, ...]] = {
    "stiffness": ("[mass] / [time] ** 2",),
    "backlash": ("[length]",),
    "slip": RATIO,
}
FORMS: Mapping[TransmissionForm, BuiltIn] = {
    "belt_pulley": BuiltIn(
        "transmission",
        needs={"ratio": (TRAVEL_PER_ANGLE,), "efficiency": RATIO, "self_locking": FLAG},
        takes=_TRAVEL,
        optional={"damping_ratio": RATIO},
    ),
    "lead_screw": BuiltIn(
        "transmission",
        needs={"ratio": (TRAVEL_PER_ANGLE,), "efficiency": RATIO, "self_locking": FLAG},
        takes=_TRAVEL,
        optional={"damping_ratio": RATIO},
    ),
    "gear_pair": BuiltIn(
        "transmission",
        needs={"ratio": RATIO, "efficiency": RATIO, "self_locking": FLAG},
        takes={"stiffness": (ROTATIONAL_STIFFNESS,), "backlash": ANGLE, "slip": RATIO},
        optional={"damping_ratio": RATIO},
    ),
}


def built_in_of(kind: TypeForm) -> BuiltIn | None:
    """What the signal-layer built-in `kind` names reads; None for a type that names none of them."""
    if kind.plugin.cpp is None:
        return None
    return BUILT_INS.get(kind.plugin.cpp)


def _built_on(kind: TypeForm) -> tuple[str, BuiltIn] | None:
    """What a type is built on, in words, and what that reads of it."""
    if kind.transmission is not None:
        return f"transmission form {kind.transmission!r}", FORMS[kind.transmission]
    built_in = built_in_of(kind)
    if built_in is None:
        return None
    return f"C++ built-in {kind.plugin.cpp!r}", built_in


def _mislabelled(kind: TypeForm) -> str | None:
    """What `plugin.cpp` of a type that declares a transmission form names, where that is another model. No run reads it
    of such a type, but `validate` would ask for the pins of the built-in it names."""
    named = kind.plugin.cpp
    if kind.transmission is None or named is None or named == kind.transmission:
        return None
    if named in BUILT_INS:
        return f"its 'plugin.cpp' names the C++ built-in {named!r}: write {kind.transmission!r} there"
    if named in FORMS:
        return f"its 'plugin.cpp' names another form, {named!r}: write {kind.transmission!r} there"
    return None


def _undeclared(kind: TypeForm, built_in: BuiltIn, refused: Collection[str]) -> tuple[list[str], list[str]]:
    """The declarations `kind` lacks of those its built-in needs, and those its file states that the built-in does not
    read, which an instance would then write to no effect."""
    missing: list[str] = []
    unread: list[str] = []
    if built_in.acts_on and kind.acts_on is None and "acts_on" not in refused:
        missing.append("'acts_on: joint'")
    if kind.acts_on is not None and not built_in.acts_on and kind.category == DECLARING_CATEGORY["acts_on"]:
        unread.append("'acts_on'")
    if len(built_in.targets) == 0 or "senses" in refused:
        return missing, unread
    senses = kind.sensing()
    if set(senses.targets).isdisjoint(built_in.targets):
        missing.append(f"target {' or '.join(map(repr, built_in.targets))} under 'senses'")
    given: set[str] = set(senses.required)
    for field_name in built_in.required:
        if field_name not in given:
            missing.append(f"field {field_name!r} among 'required' under 'senses'")
    if kind.senses is None:
        return missing, unread
    for target in senses.targets:
        if target not in built_in.targets:
            unread.append(f"target {target!r} under 'senses'")
    for declared in senses.fields():
        if declared not in (*built_in.required, *built_in.fields):
            unread.append(f"field {declared!r} under 'senses'")
    return missing, unread


def built_in_problem(kind: TypeForm, unread: Collection[str] = ()) -> str | None:
    """What a type lacks of what the built-in it names, or the transmission form it declares, reads of it, and what it
    states that is not read or names another model (LIB-008), in one line. `unread` as of `type_problems`."""
    found_on = _built_on(kind)
    if found_on is None or "transmission" in unread:
        return None
    base, built_in = found_on
    missing: list[str] = []
    # What `type_problems` has a line for, a declaration or a parameter of the type's category, is not said again.
    misplaced = [name for name, category in DECLARING_CATEGORY.items() if getattr(kind, name) is not None]
    told = any(DECLARING_CATEGORY[name] == built_in.category for name in misplaced)
    required = REQUIRED_BY_CATEGORY.get(kind.category, ())
    if kind.category != built_in.category and not told and "category" not in unread:
        missing.append(f"category {built_in.category!r} (it has {kind.category!r})")
    declared = {parameter.name: parameter for parameter in kind.parameters}
    readings: list[str] = []
    for name, dimensions in built_in.reads().items():
        if name not in declared:
            if name not in (*built_in.optional, *required) and not may_hold(unread, "parameters", name):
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
            if not may_hold(unread, "pins", name):
                missing.append(f"pin {name!r} ({direction})")
        elif pins[name] != direction:
            missing.append(f"pin {name!r} as {direction} (it has {pins[name]})")
    ignored: list[str] = []
    if kind.category == built_in.category:
        undeclared, ignored = _undeclared(kind, built_in, unread)
        missing += undeclared
    problems = [f"the file states {item}, which the built-in does not read: remove it" for item in ignored]
    mislabelled = _mislabelled(kind)
    if mislabelled is not None:
        problems.append(mislabelled)
    if len(missing) == 0 and len(problems) == 0:
        return None
    opening = f"type {kind.name!r} names the {base}"
    if len(missing) > 0:
        opening += f", which needs {', '.join(missing)}"
    return "; ".join([opening, *problems])


def not_given(values: Mapping[str, float | bool], *names: str) -> list[str]:
    """Those of `names`, which what a type is built on needs, that a part's values at its tier do not have."""
    return [name for name in names if name not in values]


def tier_problem(kind: ComponentType, part: CatalogPart) -> str | None:
    """The values a part's built-in or transmission form needs that the part does not give, being above its tier
    (LIB-006, LIB-008)."""
    found_on = _built_on(kind)
    if found_on is None:
        return None
    base, built_in = found_on
    missing = not_given(part.values, *built_in.needs)
    if len(missing) == 0:
        return None
    named = ", ".join(f"{name!r} (tier {kind.parameter_tier(name)!r})" for name in missing)
    return (
        f"part {part.name!r} is at tier {part.tier!r} of type {kind.name!r}, whose {base} needs {named}: choose that "
        "tier"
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
            head = f"part {name!r}"
            lines = [line.removeprefix(f"{head}: ").removeprefix(f"{head} ") for line in format_errors(error)]
            raise RegistryError(f"{head}: {'; '.join(lines)}") from error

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

    def files(self) -> frozenset[Path]:
        """The files this registry was read from, as far as they are known."""
        return frozenset(file.resolve() for file in self._files.values())

    def without(self, path: Path) -> Registry:
        """This registry less what it read from `path`."""
        gone = {key for key, file in self._files.items() if file.resolve() == path.resolve()}
        return Registry(
            {name: kind for name, kind in self._types.items() if ("type", name) not in gone},
            {name: entry for name, entry in self._entries.items() if ("part", name) not in gone},
            {name: part for name, part in self._parts.items() if ("part", name) not in gone},
            {key: file for key, file in self._files.items() if key not in gone},
        )

    def joined(
        self,
        files: Sequence[Path],
        elsewhere: Mapping[str, ComponentType] | None = None,
        taken: Mapping[tuple[str, str], Path] | None = None,
    ) -> Registry:
        """This registry with every type and part of `files`. The types of all the files are read before any part, so
        a part may be of a type of any of them, of this registry or of `elsewhere`, in any order of files. A name this
        registry holds, or a file outside `files` states (`taken`, by ("type" or "part", name)), is refused. An error
        names the file, and the type or part."""
        others = dict(taken or {})
        types = dict(self._types)
        entries = dict(self._entries)
        parts = dict(self._parts)
        sources = dict(self._files)
        read = [(path, read_catalog(path)) for path in files]
        for path, data in read:
            others_types = {**(elsewhere or {}), **types}
            try:
                kinds = stated_types(path, data, others_types)
            except CatalogError as error:
                lines = [str(error)]
                for item in refused_types(data):
                    problem = built_in_problem(item.kind, item.unread)
                    if problem is not None:
                        lines.append(f"{path}: {problem}")
                raise CatalogError("\n".join(lines)) from error
            refused: list[str] = []
            for kind in kinds:
                key = ("type", kind.name)
                if kind.name in types or key in others:
                    first = sources.get(key, others.get(key))
                    refused.append(_duplicate("component type", kind.name, first, path))
                    continue
                problem = built_in_problem(kind)
                if problem is not None:
                    refused.append(f"{path}: {problem}")
                types[kind.name] = kind
                sources[("type", kind.name)] = path
            if len(refused) > 0:
                try:
                    catalog_file(path, data, others_types)
                except CatalogError as error:
                    refused.append(str(error))
                raise RegistryError("\n".join(refused))
        known = {**(elsewhere or {}), **types}
        for path, data in read:
            catalog = catalog_file(path, data, known)
            problems: list[str] = []
            for entry, resolved in zip(catalog.parts, catalog.resolved_parts(), strict=True):
                key = ("part", entry.name)
                if entry.name in entries or key in others:
                    problems.append(_duplicate("catalog part", entry.name, sources.get(key, others.get(key)), path))
                    continue
                problem = tier_problem(known[entry.type], resolved)
                if problem is not None:
                    problems.append(f"{path}: {problem}")
                entries[entry.name] = entry
                parts[entry.name] = resolved
                sources[("part", entry.name)] = path
            if len(problems) > 0:
                raise RegistryError("\n".join(problems))
        return Registry(types, entries, parts, sources)


def _duplicate(what: str, name: str, first: Path | None, path: Path) -> str:
    where = str(first)
    if first is None:
        where = "the catalog (the file it came from is not known)"
    return f"duplicate {what} {name!r} in {where} and {path}"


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


def _texts(data: Any, section: str, key: str) -> list[str]:
    """The text under `key` of each entry of a catalog file's `section`, whatever else is wrong with the file."""
    if not isinstance(data, Mapping) or not isinstance(data.get(section), list):
        return []
    entries = [entry for entry in data[section] if isinstance(entry, Mapping)]
    return [str(entry[key]) for entry in entries if isinstance(entry.get(key), str)]


def check_catalog_file(path: Path, registry: Registry) -> None:
    """Raise unless the catalog file `path` loads beside `registry` and the other files of its folder, as it would by
    `load_registry` on the folder: a part may be of a type another file states, and a name another file states is taken.
    So a folder loads when each of its files passes. What is wrong with another file is that file's error, but one that
    cannot be read is named when it may state a type that is missing here."""
    elsewhere: dict[str, ComponentType] = {}
    taken: dict[tuple[str, str], Path] = {}
    unread: list[str] = []
    held = registry.files()
    for other in sorted(path.parent.glob("*.yaml")):
        if other.name == path.name or other.resolve() in held:
            continue
        try:
            data = read_catalog(other)
            kinds = stated_types(other, data)
        except CatalogError as error:
            unread.append(str(error))
            continue
        for kind in kinds:
            elsewhere[kind.name] = kind
            taken[("type", kind.name)] = other
        for name in _texts(data, "parts", "name"):
            taken[("part", name)] = other
    try:
        registry.without(path).joined([path], elsewhere, taken)
    except CatalogError as error:
        data = read_catalog(path)
        stated = {*registry.type_names(), *elsewhere, *_texts(data, "types", "name")}
        if len(unread) == 0 or stated.issuperset(_texts(data, "parts", "type")):
            raise
        lines = [str(error), "a file beside it could not be read, whose types are not known:", *unread]
        raise CatalogError("\n".join(lines)) from error


@functools.cache
def default_registry() -> Registry:
    """The shipped catalog, loaded once per process."""
    return load_registry(CATALOG_DIR)
