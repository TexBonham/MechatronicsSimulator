"""The test runner (TST): load a case and its design, resolve `${}` values, check the controller precondition, build
the command and fault timelines in base ticks, run through a `SimulationDriver`, archive, and hand every run to scoring.

Timing rule (TST open parameter, ruled form): a scheduled time is taken to 12 significant digits, which removes the
float error of unit conversion from the decimal the file states, and an operator command or a fault edge between base
ticks is delivered at the next base tick, the first tick n with n / base_rate >= t. A fault is active for
start_tick <= n < end_tick; a window that rounds to no tick is an error. The end time and `max_duration` must fall on a
base tick, as the kernel requires (KER, invariant 7).
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from fractions import Fraction
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import ValidationError

from mechsim.builder.likely_mistakes import WARNING, design_warnings, start_warnings
from mechsim.builder.preflight import failed_check
from mechsim.builder.run_rules import SIGNIFICANT_DIGITS, broken_rate, rate_fraction, whole_hertz
from mechsim.builder.wiring import core_type
from mechsim.design.schema import (
    CHOICE,
    DESIGN_FILE,
    Design,
    DesignError,
    LoadedCatalog,
    OpenParameter,
    StepGeometry,
    blob_hash_of,
    design_catalog_files,
    design_registry,
    iter_open_values,
    open_name,
    yaml_loader,
)
from mechsim.integrity.config import FILE_NAME as INTEGRITY_FILE
from mechsim.integrity.export import write_beside
from mechsim.integrity.plugin import IntegrityError, late_evaluation
from mechsim.integrity.rules.service import RulesReport
from mechsim.integrity.table import IntegrityReport
from mechsim.integrity.tier1 import design_folder
from mechsim.library.plugin import override_tier_problem, slow_path_problems
from mechsim.library.registry import STEP_DIR_DRIVER, STEPPER, Registry, RegistryError
from mechsim.library.schema import QuantityParameter
from mechsim.materials.schema import MaterialError
from mechsim.record.archive import design_files_hash, stays_in_a_folder
from mechsim.schema_base import format_errors, one_line
from mechsim.scoring.score import (
    CaseScore,
    ScoringError,
    StepperDrive,
    SuiteScore,
    not_run,
    regression_diff,
    run_failed,
    score_run,
    suite_baseline,
)
from mechsim.testing.baseline import (
    Baseline,
    BaselineDiff,
    BaselineError,
    FileDigests,
    RunIdentity,
    file_digests,
    load_baseline,
)
from mechsim.testing.driver import (
    Archiver,
    Builder,
    BuildResult,
    EndSpec,
    FaultOwner,
    IntegrityCheck,
    IntegrityResults,
    MaterialOverridesRecord,
    MemberSection,
    RenodeRunSettings,
    RunConfig,
    RunMetadata,
    RunReport,
    ScheduledCommand,
    ScheduledFault,
    SimulationDriver,
)
from mechsim.testing.schema import (
    ADAPTER_SETTING,
    DEFAULT_PHYSICS_ADAPTER,
    DESIGN_REFUSED,
    DESIGNS_ROOT,
    INSTANCE_PREFIX,
    SLOW_PATH_SETTING,
    STATIC_START_SETTING,
    SUITE_FILE,
    Case,
    DesignRef,
    Quantity,
    SensorNoisy,
    SuiteError,
    SuiteFile,
    Sweep,
    Variation,
    Variations,
    cross_check,
    load_suite_file,
    parse_any_quantity,
    si_unit,
)
from mechsim.textfiles import lf_text
from mechsim.units import (
    UnitError,
    dimension_problem,
    dimensionality,
    dimensions_equal,
    has_offset,
    parse_quantity,
    read_quantity,
)

DEFAULT_PHYSICS_STEP = 0.001
BASELINE_FILE = "baseline.yaml"
# The design of a case or suite that did not load far enough to name one.
UNKNOWN_DESIGN = DesignRef(name="unknown", version="0.0.0")
FAULT_OWNERS: dict[str, FaultOwner] = {
    "sensor_stuck": "signals",
    "sensor_noisy": "signals",
    "sensor_dropped": "signals",
    "sensor_forced": "signals",
    "motor_stall": "signals",
    "power_loss": "signals",
    "estop_press": "signals",
    "slip": "physics",
    "payload_change": "physics",
    "controller_freeze": "controller",
    "bus_nack": "signals",
    "bus_stuck": "signals",
    "bus_corrupt": "signals",
}
_SAFE = re.compile(r"[^A-Za-z0-9_.\-]+")

DriverFactory = Callable[[], SimulationDriver]


class RunnerError(ValueError):
    """A case cannot run: invalid file, design mismatch, unresolved value, precondition mismatch, off-tick time."""


# ===== Timing ==========================================================


def seconds_fraction(seconds: float) -> Fraction:
    return Fraction(f"{seconds:.{SIGNIFICANT_DIGITS}g}")


def rational_lcm(first: Fraction, second: Fraction) -> Fraction:
    """lcm of two positive rationals p/q, r/s in lowest terms: lcm(p, r) / gcd(q, s)."""
    return Fraction(math.lcm(first.numerator, second.numerator), math.gcd(first.denominator, second.denominator))


def next_tick(seconds: float, base_rate: Fraction) -> int:
    """The first base tick at or after `seconds` (the delivery rule for a time between ticks)."""
    return math.ceil(seconds_fraction(seconds) * base_rate)


def exact_tick(seconds: float, base_rate: Fraction, what: str) -> int:
    ticks = seconds_fraction(seconds) * base_rate
    if ticks.denominator != 1:
        raise RunnerError(
            f"{what}: {seconds:g} s is not on the base tick of 1/{base_rate} s: give a whole number of ticks"
        )
    return ticks.numerator


# ===== Loading and resolution ==========================================


@dataclass(frozen=True)
class Prepared:
    """A case ready to run: the case as written, the resolved case and design, the limit texts as written; and the
    design file's and the case file's bytes, each read once."""

    case_path: Path
    design_path: Path
    written: Case
    case: Case
    design: Design
    limits: dict[str, str]
    bindings: tuple[tuple[str, str], ...]
    design_file: bytes = b""
    case_file: bytes = b""


def _plain(path: Path, what: str) -> Any:
    return _read(path, what)[0]


def _read(path: Path, what: str) -> tuple[Any, bytes]:
    """A YAML file's plain data and the bytes it was read from."""
    try:
        content = path.read_bytes()
        data = yaml_loader().load(lf_text(content.decode("utf-8")))
    except Exception as error:
        raise RunnerError(f"{path}: cannot read {what}: {one_line(error)}") from error
    return json.loads(json.dumps(data)), content


def _validate_case(data: Any, path: Path) -> Case:
    try:
        return Case.model_validate(data)
    except ValidationError as error:
        raise RunnerError("\n".join(f"{path}: {message}" for message in format_errors(error))) from error


def _validate_design(data: Any, path: Path, registry: Registry | None, catalog: LoadedCatalog | None = None) -> Design:
    """`catalog` is the design's when this run has read it before: a run reads the design's own folder once."""
    context: dict[str, Any] = {"base": path.parent, "registry": registry, "catalog": catalog}
    try:
        return Design.model_validate(data, context=context)
    except ValidationError as error:
        raise RunnerError("\n".join(f"{path}: {message}" for message in format_errors(error))) from error


def _substitute(data: Any, values: Mapping[str, Any], skip: frozenset[str]) -> Any:
    if isinstance(data, dict):
        out: dict[str, Any] = {}
        for key, item in data.items():
            if key in skip:
                out[key] = item
            else:
                out[key] = _substitute(item, values, frozenset())
        return out
    if isinstance(data, list):
        return [_substitute(item, values, frozenset()) for item in data]
    if isinstance(data, str):
        name = open_name(data)
        if name is not None and name in values:
            return values[name]
    return data


def _design_targets(data: Any, parameter: str) -> tuple[list[dict[str, Any]], str]:
    """The dicts holding the last field of `<bodies|joints|components>.<item>.<field>[.<field>]` and its name. A field
    whose value is a list of mappings (a joint's per-DOF `angular` or `linear` entries) addresses every entry."""
    section, item, *fields = parameter.split(".")
    entries = data.get(section)
    if not isinstance(entries, list):
        raise RunnerError(f"sweep {parameter}: the design has no {section}")
    targets: list[Any] = [entry for entry in entries if isinstance(entry, dict) and entry.get("name") == item]
    if len(targets) == 0:
        raise RunnerError(f"sweep {parameter}: no {section} item {item!r}")
    for name in fields[:-1]:
        found: list[Any] = []
        for target in targets:
            value = target.get(name)
            if isinstance(value, dict):
                found.append(value)
            elif isinstance(value, list) and len(value) > 0 and all(isinstance(entry, dict) for entry in value):
                found.extend(value)
            else:
                raise RunnerError(f"sweep {parameter}: no field {name!r}")
        targets = found
    for target in targets:
        if fields[-1] not in target:
            raise RunnerError(f"sweep {parameter}: no field {fields[-1]!r}")
    return targets, fields[-1]


def get_design_path(data: Any, parameter: str) -> Any:
    """The value at a design field path (`set_design_path` addressing); entries of a per-DOF list must agree."""
    targets, name = _design_targets(data, parameter)
    values = [target[name] for target in targets]
    if any(value != values[0] for value in values):
        raise RunnerError(f"variation {parameter}: the entries differ: {values}")
    return values[0]


def set_design_path(data: Any, parameter: str, value: str) -> Any:
    """Set `<bodies|joints|components>.<item>.<field>[.<field>]` in a design's plain data (sweep addressing); through
    a per-DOF list, every entry."""
    targets, name = _design_targets(data, parameter)
    for target in targets:
        target[name] = value
    return data


def resolve_open_values(
    declared: Mapping[str, OpenParameter], case_values: Mapping[str, str], given: Mapping[str, str]
) -> dict[str, str | dict[str, str]]:
    """Each declared open parameter's value, in order (DES-044): `--set`, the case's `parameters`, the parameter's
    `default`. A parameter with none of the three stays unresolved and is reported where it is referenced."""
    values: dict[str, str | dict[str, str]] = {}
    for name in sorted(declared):
        default = declared[name].default
        if name in given:
            values[name] = given[name]
        elif name in case_values:
            values[name] = case_values[name]
        elif default is not None:
            values[name] = default
    return values


def split_instance_values(values: Mapping[str, str]) -> tuple[dict[str, str], dict[str, str]]:
    """Open-parameter values and `instance:<name>.<field>` overrides, apart."""
    plain: dict[str, str] = {}
    instances: dict[str, str] = {}
    for name, value in values.items():
        if name.startswith(INSTANCE_PREFIX):
            instances[name] = value
        else:
            plain[name] = value
    return plain, instances


def apply_instance_overrides(
    raw_design: Any, design: Design, overrides: Mapping[str, str], registry: Registry
) -> list[str]:
    """Apply `instance:<name>.<parameter>=<quantity>` (one catalog parameter for this run, LIB-016) and
    `instance:<name>.part=<part>` (a part of the same type, LIB-017) to the design's plain data, before the builder.
    Returns every problem; the design data is changed only for overrides that check."""
    problems: list[str] = []
    components = {component.name: component for component in design.components}
    entries: dict[str, Any] = {}
    for entry in raw_design.get("components", []):
        if isinstance(entry, dict):
            entries[str(entry.get("name"))] = entry
    for key in sorted(overrides, key=lambda item: (item.rpartition(".")[2] != "part", item)):
        value = overrides[key]
        name, separator, field_name = key.removeprefix(INSTANCE_PREFIX).partition(".")
        if separator == "" or name == "" or field_name == "" or "." in field_name:
            problems.append(f"{key}: expected instance:<name>.<parameter> or instance:<name>.part")
            continue
        component = components.get(name)
        if component is None or name not in entries:
            problems.append(f"{key}: unknown component instance {name!r}")
            continue
        try:
            if field_name == "part":
                registry.substitute_part(component.type, value)
                entries[name]["part"] = value
            else:
                stored = registry.parameter_override(component.type, field_name, value)
                part = str(entries[name].get("part", component.part))
                if registry.has_part(part):
                    problem = override_tier_problem(
                        registry.component_type(component.type), part, registry.part(part).tier, field_name
                    )
                    if problem is not None:
                        problems.append(f"{key}: instance {name!r}: {problem}")
                        continue
                overrides_data = entries[name].setdefault("overrides", {})
                overrides_data[field_name] = stored
        except RegistryError as error:
            problems.append(f"{key}: instance {name!r}: {error}")
    return problems


def _binding_text(value: str | dict[str, str]) -> str:
    if isinstance(value, str):
        return value
    return json.dumps(value, sort_keys=True)


def _static_start_value(text: str, case_path: Path) -> bool:
    """`--set physics.static_start=` takes `true` or `false` exactly (TST-048); anything else names the field."""
    if text == "true":
        return True
    if text == "false":
        return False
    raise RunnerError(f"{case_path}: {STATIC_START_SETTING}: {text!r} is not true or false")


def prepare(
    case_path: Path,
    bindings: Mapping[str, str] | None = None,
    designs_root: Path = DESIGNS_ROOT,
    design_values: Mapping[str, str] | None = None,
    registry: Registry | None = None,
) -> Prepared:
    """Load and validate the case (TST-009), check the design version (TST-011) and the case against the design,
    then resolve every `${}` in both from `bindings`; anything left unresolved is an error. `instance:` entries of
    `bindings` and the case's `parameters` override catalog parameters and parts (LIB-016, LIB-017), `bindings`
    first; each applied override is listed in the prepared bindings, so the archive records it. `registry` is the
    catalog the design's own folder joins (DES-060), default the shipped one."""
    given_all = dict(bindings or {})
    adapter = given_all.pop(ADAPTER_SETTING, None)
    static_start = given_all.pop(STATIC_START_SETTING, None)
    slow_path = given_all.pop(SLOW_PATH_SETTING, None)
    given, given_instances = split_instance_values(given_all)
    raw_case, case_file = _read(case_path, "test case")
    written = _validate_case(raw_case, case_path)
    if adapter is not None:
        physics = raw_case.get("physics")
        if not isinstance(physics, dict):
            physics = {}
        raw_case["physics"] = {**physics, "adapter": adapter}
    if static_start is not None:
        physics = raw_case.get("physics")
        if not isinstance(physics, dict):
            physics = {}
        raw_case["physics"] = {**physics, "static_start": _static_start_value(static_start, case_path)}
    if slow_path is not None:
        signals = raw_case.get("signals")
        if not isinstance(signals, dict):
            signals = {}
        names = [name.strip() for name in slow_path.split(",") if name.strip() != ""]
        raw_case["signals"] = {**signals, "slow_path": names}
    design_path = designs_root / written.design.name / DESIGN_FILE
    if not design_path.is_file():
        raise RunnerError(f"{case_path}: design.name: no design file {design_path}")
    raw_design, design_file = _read(design_path, "design")
    try:
        design_written = _validate_design(raw_design, design_path, registry)
    except RunnerError as error:
        raise RunnerError(f"{case_path}: {DESIGN_REFUSED}{error}") from error
    catalog = design_written._loaded_catalog
    registry = design_registry(design_written)
    if written.design.version != design_written.version:
        raise RunnerError(
            f"{case_path}: design.version: case was written against {written.design.version}, "
            f"design is {design_written.version}"
        )
    errors = cross_check(written, design_written)
    if len(errors) > 0:
        raise RunnerError("\n".join(f"{case_path}: {message}" for message in errors))
    declared = {parameter.name: parameter for parameter in design_written.open_parameters}
    for parameter in written.open_parameters:
        declared[parameter.name] = parameter
    case_values, case_instances = split_instance_values(written.parameters)
    problems: list[str] = []
    for source, values in (("parameters", case_values), ("binding", given)):
        for name in sorted(values):
            if name not in declared:
                problems.append(f"{source} {name!r}: not an open parameter of the design or the case")
                continue
            parameter = declared[name]
            if parameter.dimension != CHOICE:
                try:
                    parse_quantity(values[name], parameter.dimension)
                except UnitError as error:
                    problems.append(f"{source} {name!r}: {error}")
    if len(problems) > 0:
        raise RunnerError("\n".join(f"{case_path}: {message}" for message in problems))
    resolved = resolve_open_values(declared, case_values, given)
    given = {name: _binding_text(value) for name, value in resolved.items()}
    for path, value in (design_values or {}).items():
        set_design_path(raw_design, path, value)
    instance_values = {**case_instances, **given_instances}
    if len(instance_values) > 0:
        problems = apply_instance_overrides(raw_design, design_written, instance_values, registry)
        if len(problems) > 0:
            raise RunnerError("\n".join(f"{case_path}: {message}" for message in problems))
        given.update(instance_values)
    resolved_design_data = _substitute(raw_design, resolved, frozenset({"open_parameters"}))
    resolved_case_data = _substitute(
        raw_case, resolved, frozenset({"open_parameters", "parameters", "sweeps", "variations"})
    )
    resolved_case_data["open_parameters"] = []
    resolved_case_data["parameters"] = {}
    # What a run is made of has its values: they were checked above against the open parameters, which are gone here.
    resolved_case_data["sweeps"] = []
    resolved_case_data["variations"] = None
    design = _validate_design(resolved_design_data, design_path, registry, catalog)
    case = _validate_case(resolved_case_data, case_path)
    unresolved = [
        f"{path}: unresolved {value}"
        for path, value in [*iter_open_values(design, "design"), *iter_open_values(case, "case")]
    ]
    if len(unresolved) > 0:
        raise RunnerError("\n".join(f"{case_path}: {message}" for message in unresolved))
    errors = cross_check(case, design)
    if len(case.signals.slow_path) > 0:
        instances = [
            (component.type, registry.component_type(component.type).category)
            for component in design.components
            if registry.has_type(component.type)
        ]
        errors.extend(slow_path_problems(case.signals.slow_path, registry, instances))
    errors.extend(_noise_problems(case, design, registry))
    if len(errors) > 0:
        raise RunnerError("\n".join(f"{case_path}: {message}" for message in errors))
    limits = {criterion.name: criterion.limit_text() for criterion in written.criteria}
    bound = tuple(sorted(given.items()))
    return Prepared(case_path, design_path, written, case, design, limits, bound, design_file, case_file)


def design_without(prepared: Prepared, name: str) -> Design:
    """The design of the prepared case but for the value its `parameters` give `name`: the parameter's default, or open
    again, or the instance's own part or value."""
    path = prepared.design_path
    registry = design_registry(prepared.design)
    raw = _plain(path, "design")
    written = _validate_design(raw, path, registry, prepared.design._loaded_catalog)
    kept = {key: value for key, value in prepared.written.parameters.items() if key != name}
    values, instances = split_instance_values(kept)
    declared = {item.name: item for item in (*written.open_parameters, *prepared.written.open_parameters)}
    apply_instance_overrides(raw, written, instances, registry)
    data = _substitute(raw, resolve_open_values(declared, values, {}), frozenset({"open_parameters"}))
    return _validate_design(data, path, registry, prepared.design._loaded_catalog)


def _noise_problems(case: Case, design: Design, registry: Registry) -> list[str]:
    """Each `sensor_noisy` fault whose standard deviation is in another unit than its sensor's reading (TST-004). The
    unit is that of the type's own noise parameters, a density's (per root hertz) without the density; a type with no
    such parameter is not checked."""
    parts = {component.name: component.type for component in design.components}
    errors: list[str] = []
    for index, fault in enumerate(case.faults):
        if not isinstance(fault, SensorNoisy) or not isinstance(fault.standard_deviation, Quantity):
            continue
        type_name = parts.get(fault.target)
        if type_name is None or not registry.has_type(type_name):
            continue
        problems: list[str] = []
        for parameter in registry.component_type(type_name).parameters:
            if not isinstance(parameter, QuantityParameter) or not f"_{parameter.name}".endswith("_noise"):
                continue
            dimension = parameter.dimension
            if dimensionality(dimension).get("[time]", 0) % 1 != 0:
                dimension = f"{dimension} / [time] ** 0.5"
            problems.append(dimension_problem(read_quantity(fault.standard_deviation.text), dimension) or "")
        if len(problems) > 0 and "" not in problems:
            errors.append(
                f"faults[{index}].standard_deviation: {fault.standard_deviation.text!r} {', or '.join(problems)}, the "
                f"unit of what '{fault.target}' measures"
            )
    return errors


# ===== Timelines =======================================================


def _seconds(value: Any, what: str) -> float:
    if isinstance(value, float):
        return value
    raise RunnerError(f"{what}: unresolved {value}")


def _si(value: Any, what: str) -> float:
    if isinstance(value, Quantity):
        return value.value
    if isinstance(value, float):
        return value
    raise RunnerError(f"{what}: unresolved {value}")


def _set_rate(case: Case) -> Any:
    """The controller's rate the case sets in place of the design's `firmware.tick_rate`; None when it sets none."""
    if case.rates is None:
        return None
    return case.rates.control_rate


def design_as_run(case: Case, design: Design) -> Design:
    """The design a run of the case takes: the controller ticks at the rate the case sets, where it sets one. That rate
    is the case's to answer for (`rate_problems`): one the firmware cannot be built for stands here as the whole number
    above it, so that nothing is said of the design's own field."""
    rate = _set_rate(case)
    if design.firmware is None or rate is None:
        return design
    if isinstance(rate, float) and not whole_hertz(rate):
        rate = float(math.ceil(rate))
    firmware = design.firmware.model_copy(update={"tick_rate": rate})
    return design.model_copy(update={"firmware": firmware})


def run_rates(case: Case, design: Design) -> tuple[Fraction, Fraction | None, Fraction]:
    """Physics, control (None without one) and base rate: from the case, else the design (firmware tick) and the 1 ms
    default step."""
    step = DEFAULT_PHYSICS_STEP
    control: Fraction | None = None
    if design.firmware is not None:
        control = rate_fraction(_seconds(_set_rate(case) or design.firmware.tick_rate, "the controller's rate"))
    if case.rates is not None and case.rates.physics_step is not None:
        step = _seconds(case.rates.physics_step, "rates.physics_step")
    physics = 1 / seconds_fraction(step)
    if control is None:
        return physics, None, physics
    return physics, control, rational_lcm(physics, control)


def rate_refusal(physics: Fraction, control: Fraction | None, base: Fraction) -> str | None:
    """Why the driver runs none of these rates, or None: it steps the physics once a base tick."""
    if base == physics:
        return None
    if control is None:
        return f"the base rate {base} Hz is not the physics rate {physics} Hz"
    return (
        f"rates.physics_step: the controller's tick of {float(1 / control):.6g} s is not a whole number of physics "
        f"steps of {float(1 / physics):.6g} s: give that tick or a whole part of it"
    )


def rate_problems(case: Case, design: Design) -> list[str]:
    """Why no run has these rates, each line by the field the value stands in: the design's own tick rate is its check's
    to tell (DES-058)."""
    problems: list[str] = []
    rate = _set_rate(case)
    if design.firmware is not None and isinstance(rate, float) and not whole_hertz(rate):
        problems.append(broken_rate("rates.control_rate", rate))
    refusal = rate_refusal(*run_rates(case, design))
    if refusal is not None:
        problems.append(refusal)
    return problems


def run_config(case: Case, design: Design, build: BuildResult, dry: bool = False) -> RunConfig:
    """The run's rates (`run_rates`), settings and seeds per D1 (TST-028)."""
    physics, control, base = run_rates(case, design)
    _check_static_start_window(case, physics)
    return RunConfig(
        physics_rate=physics,
        control_rate=control,
        base_rate=base,
        seed=case.seed,
        module_seeds=module_seeds(case.seed, build.module_instances),
        controller_mode=case.controller_mode,
        dry=dry,
        physics_adapter=case.physics.adapter,
        physics_substeps=case.physics.substeps,
        physics_static_start=case.physics.static_start,
        signals_slow_path=tuple(case.signals.slow_path),
        physics_integrator=case.physics.integrator,
        physics_rho_inf=case.physics.tier_rho_inf(),
        renode=_renode_settings(case),
    )


def _renode_settings(case: Case) -> RenodeRunSettings | None:
    if case.controller_mode != "emulated":
        return None
    renode = case.controller.renode
    return RenodeRunSettings(
        path=renode.path,
        quantum=renode.quantum,
        startup_limit=renode.startup_limit,
        connect_timeout=renode.connect_timeout,
        run_for_timeout=renode.run_for_timeout,
        reply_timeout=renode.reply_timeout,
        callback_timeout=renode.callback_timeout,
    )


def _check_static_start_window(case: Case, physics: Fraction) -> None:
    """TST-048: with a static start the first recorded row holds the start pose at rest and the solve precedes the
    second step, so the case's evaluation start (TST-044, absent: 0 s) must be at or after two physics steps for the
    judged state to be the solved one; earlier is a validation error naming both fields."""
    if not case.physics.static_start:
        return
    start = 0.0
    if case.integrity is not None:
        start = _seconds(case.integrity.evaluate_from, "integrity.evaluate_from")
    earliest = 2 / physics
    if Fraction(repr(start)) < earliest:
        raise RunnerError(
            f"{STATIC_START_SETTING}: true needs integrity.evaluate_from at or after two physics steps "
            f"({float(earliest):.6g} s), the first step being held at the start pose; it is {start:.6g} s"
        )


def module_seeds(seed: int, instances: Sequence[str]) -> tuple[tuple[str, int], ...]:
    """One child of SeedSequence(seed) per module instance, spawned in registration order (D1, TST-028)."""
    if len(set(instances)) != len(instances):
        raise RunnerError("module instances must be unique to seed them")
    children = np.random.SeedSequence(seed).spawn(len(instances))
    return tuple(
        (name, int(child.generate_state(1, dtype=np.uint64)[0]))
        for name, child in zip(instances, children, strict=True)
    )


def command_timeline(case: Case, base_rate: Fraction) -> list[ScheduledCommand]:
    commands: list[ScheduledCommand] = []
    for index, command in enumerate(case.commands):
        at = _seconds(command.at, f"commands[{index}].at")
        payload = tuple(
            (name, _si(value, f"commands[{index}].payload.{name}")) for name, value in command.payload.items()
        )
        commands.append(ScheduledCommand(next_tick(at, base_rate), command.message, payload))
    return commands


def fault_timeline(case: Case, base_rate: Fraction) -> list[ScheduledFault]:
    """Each fault routed to the module that owns the thing it breaks (TST-014 to TST-020, TST-037)."""
    faults: list[ScheduledFault] = []
    problems: list[str] = []
    for index, fault in enumerate(case.faults):
        path = f"faults[{index}]"
        start = _seconds(fault.start, f"{path}.start")
        start_tick = next_tick(start, base_rate)
        end_tick: int | None = None
        parameters: list[tuple[str, float | str]] = []
        target: str | None = None
        if fault.kind == "payload_change":
            target = fault.target
            parameters.append(("mass", _si(fault.mass, f"{path}.mass")))
        else:
            if fault.end is not None:
                end = seconds_fraction(_seconds(fault.end, f"{path}.end"))
            else:
                end = seconds_fraction(start) + seconds_fraction(_seconds(fault.duration, f"{path}.duration"))
            end_tick = math.ceil(end * base_rate)
            if end_tick <= start_tick:
                problems.append(
                    f"{path}: the fault window covers no base tick of 1/{base_rate} s: start it on one or lengthen it"
                )
            if fault.kind == "power_loss":
                target = fault.rail
            elif fault.kind != "controller_freeze":
                target = fault.target
            if fault.kind == "sensor_noisy":
                parameters.append(("standard_deviation", _si(fault.standard_deviation, f"{path}.standard_deviation")))
            elif fault.kind == "sensor_forced":
                parameters.append(("level", fault.level))
            elif fault.kind == "slip":
                parameters.append(("fraction", _si(fault.fraction, f"{path}.fraction")))
            elif fault.kind == "motor_stall":
                parameters.append(("available_torque", _si(fault.available_torque, f"{path}.available_torque")))
            elif fault.kind == "bus_corrupt":
                parameters.append(("fraction", _si(fault.fraction, f"{path}.fraction")))
        faults.append(
            ScheduledFault(FAULT_OWNERS[fault.kind], fault.kind, target, start_tick, end_tick, tuple(parameters))
        )
    if len(problems) > 0:
        raise RunnerError("\n".join(problems))
    return faults


def end_spec(case: Case, base_rate: Fraction) -> EndSpec:
    ticks: dict[str, int] = {}
    problems: list[str] = []
    for name, value in (("end.max_duration", case.end.max_duration), ("end.at", case.end.at)):
        if value is None:
            continue
        try:
            ticks[name] = exact_tick(_seconds(value, name), base_rate, name)
        except RunnerError as error:
            problems.append(str(error))
    if len(problems) > 0:
        raise RunnerError("\n".join(problems))
    return EndSpec(ticks["end.max_duration"], ticks.get("end.at"), case.end.message, case.end.controller_state)


def _check_evaluation_start(case: Case, design: Design) -> None:
    """TST-044: the integrity checks of a run have no sample from an evaluation start after its end. A run that ends on
    a message or a state may end before its `max_duration`: what is certain is told."""
    if case.integrity is None or not (design_folder(design) / INTEGRITY_FILE).is_file():
        return
    start = _seconds(case.integrity.evaluate_from, "integrity.evaluate_from")
    end = _seconds(case.end.max_duration, "end.max_duration")
    if case.end.at is not None:
        end = _seconds(case.end.at, "end.at")
    refusal = late_evaluation(start, float(seconds_fraction(end)))
    if refusal is not None:
        raise RunnerError(refusal)


def start_problems(case: Case, design: Design) -> list[str]:
    """Every reason in the case itself for which `run_case` refuses it between `prepare` and the driver, all at once
    (TST-030): the run's own functions say them. A value left open is not one: what closes it may be."""
    try:
        physics, _, base = run_rates(case, design)
    except RunnerError:
        return []
    problems = rate_problems(case, design)
    checks: list[Callable[[], object]] = [
        lambda: _check_static_start_window(case, physics),
        lambda: fault_timeline(case, base),
        lambda: end_spec(case, base),
        lambda: _check_evaluation_start(case, design),
    ]
    for check in checks:
        try:
            check()
        except RunnerError as error:
            problems.extend(line for line in str(error).splitlines() if ": unresolved " not in line)
    return problems


def joint_starts(case: Case) -> dict[str, float | None]:
    """Where the case puts its joints, None for one it leaves open."""
    starts: dict[str, float | None] = {}
    for item in case.initial_state.joints:
        starts[item.joint] = None
        if isinstance(item.position, Quantity):
            starts[item.joint] = item.position.value
    return starts


def run_warnings(case: Case, design: Design, registry: Registry | None) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """The likely mistakes of the design as the case runs it, and those of where the case starts it, for the printed
    report alone (DES-061)."""
    known = design_registry(design, registry)
    lines = (design_warnings(design, known), start_warnings(design, known, joint_starts(case)))
    of_design, of_start = (tuple(f"{WARNING}{line}" for line in told) for told in lines)
    return of_design, of_start


def _warned_once(runs: Sequence[RunResult]) -> list[RunResult]:
    """The runs of a suite, each warning of a design left in the report of the first that has it (DES-061)."""
    told: set[tuple[str, str, str]] = set()
    out: list[RunResult] = []
    for run in runs:
        design = run.score.design
        found = {(design.name, design.version, line) for line in run.design_warnings}
        repeated = {line for _, _, line in found & told}
        told |= found
        if len(repeated) > 0:
            notes = tuple(note for note in run.score.notes if note not in repeated)
            run = replace(run, score=replace(run.score, notes=notes))
        out.append(run)
    return out


def emulated_problems(case: Case, design: Design, services: Services) -> list[str]:
    """What the driver refuses of an emulated case before it starts the emulator, for one `start_problems` takes."""
    if case.controller_mode != "emulated" or design.firmware is None or services.emulated is None:
        return []
    _, _, base = run_rates(case, design)
    return services.emulated(services.builder(design, case.physics.adapter), fault_timeline(case, base))


def check_precondition(case: Case, reported: Mapping[str, bool | str]) -> None:
    """`initial_state.controller` is a precondition on the firmware's reported state before t = 0, not a state the
    runner sets; any mismatch is an error (owner ruling 2026-11-04)."""
    problems: list[str] = []
    for name, expected in case.initial_state.controller.items():
        if name not in reported:
            problems.append(f"initial_state.controller.{name}: the firmware reports no {name!r}")
        elif reported[name] != expected or type(reported[name]) is not type(expected):
            problems.append(
                f"initial_state.controller.{name}: expected {expected!r}, firmware reports {reported[name]!r}"
            )
    if len(problems) > 0:
        raise RunnerError("controller precondition not met: " + "; ".join(problems))


# ===== Runs ============================================================


@dataclass(frozen=True)
class RunResult:
    """`design_files` holds the design's own files of the run archived, and those of the archive it took the place of,
    as `regression_diff` takes them; `design_warnings` the likely mistakes of the design among its score's notes."""

    score: CaseScore
    report: RunReport | None = None
    metadata: RunMetadata | None = None
    archive: Path | None = None
    config: RunConfig | None = None
    commands: tuple[ScheduledCommand, ...] = ()
    faults: tuple[ScheduledFault, ...] = ()
    design_files: Mapping[str, FileDigests] = field(default_factory=dict)
    design_warnings: tuple[str, ...] = ()


@dataclass(frozen=True)
class Services:
    """What a run needs from outside the runner: a fresh driver per run, the builder, the archive writer, the
    integrity check that attaches the per-member table to each run (brief I1; none until it lands), the design rules,
    what emulated mode refuses of a build and the case's faults before the emulator starts (CTL-009, CTL-039), and why
    the driver runs no case of a design, given as the case runs it (`design_as_run`, DES-058)."""

    driver: DriverFactory
    builder: Builder
    archiver: Archiver | None = None
    designs_root: Path = DESIGNS_ROOT
    registry: Registry | None = None
    integrity: IntegrityCheck | None = None
    rules: Callable[[Any, Path], RulesReport | None] | None = None
    emulated: Callable[[Any, Sequence[ScheduledFault]], list[str]] | None = None
    problems: Callable[[Design], list[str]] | None = None


@dataclass(frozen=True)
class Variant:
    """What a sweep or variation run changes: the sweep (parameter, value) and its (sweep, value) index, or the
    variation's seed and drawn (parameter, value) pairs."""

    sweep: tuple[str, str] | None = None
    sweep_index: tuple[int, int] | None = None
    seed: int | None = None
    variation: tuple[tuple[str, str], ...] | None = None


def run_id(
    case: Case,
    sweep_index: tuple[int, int] | None,
    sweep_value: str | None = None,
    adapter: str = DEFAULT_PHYSICS_ADAPTER,
) -> str:
    """`<case>-seed<seed>`; a sweep run adds `-sweep<i>-<j>-<value>` (TST-025); a variation run is
    `<case>-variation-seed<variation seed>`, the same whether run in the batch or alone (TST-026); a run on any
    adapter but the default ends in `-<adapter>` (TST-040)."""
    text = f"{case.id}-seed{case.seed}"
    if sweep_index is not None:
        text = f"{text}-sweep{sweep_index[0]}-{sweep_index[1]}"
        if sweep_value is not None:
            text = f"{text}-{sweep_value}"
    return _SAFE.sub("_", _adapter_suffix(text, adapter))


def variation_run_id(case_id: str, seed: int, adapter: str = DEFAULT_PHYSICS_ADAPTER) -> str:
    return _SAFE.sub("_", _adapter_suffix(f"{case_id}-variation-seed{seed}", adapter))


def _adapter_suffix(text: str, adapter: str) -> str:
    if adapter == DEFAULT_PHYSICS_ADAPTER:
        return text
    return f"{text}-{adapter}"


def _assign(parameter: str, value: str, values: dict[str, str], design_values: dict[str, str]) -> None:
    name = open_name(parameter)
    if name is not None:
        values[name] = value
    elif parameter.startswith(INSTANCE_PREFIX):
        values[parameter] = value
    else:
        design_values[parameter] = value


def prepare_variant(
    case_path: Path,
    variant: Variant,
    designs_root: Path,
    registry: Registry | None,
    bindings: Mapping[str, str] | None = None,
) -> Prepared:
    """The case with the values of one of its sweep or variation runs (TST-025, TST-026)."""
    values = dict(bindings or {})
    design_values: dict[str, str] = {}
    if variant.sweep is not None:
        _assign(variant.sweep[0], variant.sweep[1], values, design_values)
    for parameter, value in variant.variation or ():
        _assign(parameter, value, values, design_values)
    return prepare(case_path, values, designs_root, design_values, registry)


def member_sections(build: BuildResult) -> tuple[MemberSection, ...]:
    """The build's structural member list (BLD-008) as the archive records it; empty for a build without one."""
    members: list[MemberSection] = []
    for member in getattr(build, "members", ()):
        section = member.section
        members.append(
            MemberSection(
                str(member.name),
                str(member.material),
                float(section.area),
                float(section.second_moment_of_area),
                float(section.length),
                _optional_float(section.second_moment_y),
                _optional_float(section.fibre_y),
                _optional_float(section.fibre_z),
            )
        )
    return tuple(members)


def _optional_float(value: Any) -> float | None:
    if value is None:
        return None
    return float(value)


LARGE_DESIGN_FILES = 50_000_000
FILE_CHANGED = "changed, or saved again, while the run was made of it: run again"


@dataclass(frozen=True)
class _Read:
    """A file as it was read, None for one that is not there or does not open, and, of a `timed` one, when it was last
    written: of a file changed and changed back between two readings the bytes alone would say nothing."""

    content: bytes | None = None
    written: tuple[int, int] | None = None


def _read_once(path: Path, timed: bool) -> _Read:
    try:
        with path.open("rb") as file:
            content = file.read()
            status = os.fstat(file.fileno())
    except OSError:
        return _Read()
    if not timed:
        return _Read(content)
    return _Read(content, (status.st_mtime_ns, status.st_ctime_ns))


@dataclass(frozen=True)
class _Beside:
    """The files beside the design file that a run opens by their names (REC-030): `integrity.yaml` and the materials
    overrides, read from the build to the integrity results, and the STEP files and hulls of its bodies, read by the
    build alone. Each of their readers opens them anew, so the run takes them before the first and asks after the last
    whether they are still what it took (`changes`). Of the first two the time counts as well as the bytes; of the
    others it need not, since the build holds what it reads to the SHA-256 the design records. A file that does not
    open is told by its reader, in its words."""

    folder: Path
    overrides: str | None
    configured: Mapping[str, _Read]
    shapes: Mapping[str, _Read]

    def changes(self, started: bool) -> list[str]:
        """A line for each file that is not what the run took; `started`, of those alone that are read after that."""
        asked = [(name, taken, True) for name, taken in self.configured.items()]
        if not started:
            asked.extend((name, taken, False) for name, taken in self.shapes.items())
        wrong: list[str] = []
        for name, taken, timed in asked:
            path = self.folder / name
            if _read_once(path, timed) != taken:
                wrong.append(f"{path}: {FILE_CHANGED}")
            elif taken.content is None and name != INTEGRITY_FILE:
                wrong.append(f"{path}: cannot be read")
        return wrong

    def files(self) -> dict[str, bytes]:
        """The bytes of each by its path below the design's folder; a file outside it has none."""
        held: dict[str, bytes] = {}
        for name, taken in (*self.configured.items(), *self.shapes.items()):
            path = _path_within(self.folder, name)
            if taken.content is not None and path is not None:
                held[path] = taken.content
        return held

    def material_overrides(self) -> MaterialOverridesRecord | None:
        """The text and the sha256 of the overrides file, recorded with the run (brief M's metadata key)."""
        if self.overrides is None:
            return None
        content = self.configured[self.overrides].content or b""
        return MaterialOverridesRecord(content.decode("utf-8"), hashlib.sha256(content).hexdigest())

    def notes(self, unheld: Sequence[str], design_folder: tuple[tuple[str, bytes], ...]) -> tuple[str, ...]:
        """The report's lines on what the archive holds of the design's own files, and on those it does not. An
        absolute path stands in none of them: an archive tells nothing of the machine it was made on."""
        lines: list[str] = []
        overrides: str | None = None
        if self.overrides is not None:
            overrides = _path_within(self.folder, self.overrides)
            if overrides is None:
                lines.append(
                    "materials.overrides names a file that is not in the design's folder: the archive holds its text "
                    "among the run's metadata, not with the design's files (REC-030)"
                )
        for name in unheld:
            line = (
                f"'{name}': the archive holds no file of a name with a backslash or a colon, which may lead out of a "
                "folder on another system"
            )
            if name == overrides:
                line = f"{line}; its text is among the run's metadata"
            else:
                line = f"{line}: from the archive alone the run does not repeat, if it is made of this file"
            lines.append(f"{line} (REC-030)")
        size = sum(len(content) for _, content in design_folder)
        if size > LARGE_DESIGN_FILES:
            name, largest = max(design_folder, key=lambda item: len(item[1]))
            lines.append(
                f"the design's own files, which every archive of a run holds, are {size / 1e6:.1f} MB; the largest is "
                f"{name}, {len(largest) / 1e6:.1f} MB (REC-030)"
            )
        return tuple(lines)


def _path_within(folder: Path, name: str) -> str | None:
    """Where in `folder` the file lies that the design names so, with `/`; None for one that lies elsewhere. The place
    as it is written comes first, so that a link in the folder is the file of its own place; a `..` leads where the
    system takes it, which behind a link is not what is written."""
    path = folder / name
    for place, root in ((path, folder), (path.parent.resolve() / path.name, folder.resolve())):
        if place.is_relative_to(root):
            within = place.relative_to(root)
            if ".." not in within.parts:
                return within.as_posix()
    return None


def _beside(design: Design, folder: Path) -> _Beside:
    overrides: str | None = None
    if design.materials is not None:
        overrides = design.materials.overrides
    named: list[str] = []
    for body in design.bodies:
        if isinstance(body.geometry, StepGeometry):
            named.extend([body.geometry.file, *(hull.file for hull in body.geometry.hulls)])
    configured = [INTEGRITY_FILE]
    if overrides is not None:
        configured.append(overrides)
    return _Beside(
        folder,
        overrides,
        {name: _read_once(folder / name, timed=True) for name in configured},
        {name: _read_once(folder / name, timed=False) for name in named},
    )


def run_case(
    case_path: Path,
    services: Services,
    bindings: Mapping[str, str] | None = None,
    out_dir: Path | None = None,
    dry: bool = False,
    sweep: tuple[str, str] | None = None,
    sweep_index: tuple[int, int] | None = None,
    variant: Variant | None = None,
) -> RunResult:
    """One run, always scored (TST-023): a case stopped before t = 0 is scored as errored and not run; a run that
    ends in a run error is scored as errored with its end reason and time (TST-022). A `variant` (or the older
    `sweep`, `sweep_index`) sets the sweep value or the variation's seed and values for this run."""
    if variant is None:
        variant = Variant(sweep, sweep_index)
    try:
        prepared = prepare_variant(case_path, variant, services.designs_root, services.registry, bindings)
        beside = _beside(prepared.design, prepared.design_path.parent)
    except (RunnerError, DesignError) as error:
        return RunResult(_unrun(case_path, str(error), variant))
    case = prepared.case
    if variant.seed is not None:
        case = case.model_copy(update={"seed": variant.seed})
    rules: RulesReport | None = None
    try:
        build = _built(services, case, prepared.design)
        rules = design_rules(services, build)
        config = run_config(case, prepared.design, build, dry)
        commands = command_timeline(case, config.base_rate)
        faults = fault_timeline(case, config.base_rate)
        end = end_spec(case, config.base_rate)
        driver = services.driver()
        driver.load(build, case)
        driver.configure(config)
        driver.set_initial_state(case.initial_state)
        if prepared.design.firmware is not None:
            check_precondition(case, driver.reported_controller_state())
        for command in commands:
            driver.schedule_command(command)
        for fault in faults:
            driver.schedule_fault(fault)
        changed = beside.changes(started=False)
        if len(changed) > 0:
            raise RunnerError("\n".join(changed))
    except RunnerError as error:
        text = with_rule_lines(str(error), rules)
        return RunResult(_scored(not_run(case, case.id, case.design, case.seed, text, variant.sweep), variant))
    if dry:
        score = not_run(case, case.id, case.design, case.seed, "dry run: configured, not run", variant.sweep)
        return RunResult(_scored(score, variant), config=config, commands=tuple(commands), faults=tuple(faults))
    try:
        report = driver.run(end)
        recording = driver.recording()
        integrity: IntegrityResults | None = None
        if services.integrity is not None and not report.errored:
            integrity = services.integrity(build, case, recording)
        changed = beside.changes(started=True)
        if len(changed) > 0:
            raise RunnerError("\n".join([line for line in (report.error, *changed) if line is not None]))
        own_files = _design_folder(prepared.design, report, beside.files())
    except (RunnerError, IntegrityError, MaterialError) as error:
        text = with_rule_lines(_with_changes(str(error), beside), rules)
        return RunResult(
            _scored(run_failed(case, text, variant.sweep), variant),
            config=config,
            commands=tuple(commands),
            faults=tuple(faults),
        )
    if rules is not None:
        report = replace(report, notes=(*rules.lines(), *report.notes))
    design_folder = tuple(item for item in own_files if stays_in_a_folder(item[0]))
    unheld = [name for name, _ in own_files if not stays_in_a_folder(name)]
    report = replace(report, notes=(*report.notes, *beside.notes(unheld, design_folder)))
    of_design, of_start = run_warnings(case, prepared.design, services.registry)
    remarks = (*of_design, *of_start)
    if isinstance(integrity, IntegrityReport):
        report = replace(report, notes=tuple(report.notes) + integrity.notes)
        remarks = (*remarks, *integrity.remarks)
    adapter = case.physics.adapter
    identifier = run_id(case, variant.sweep_index, _sweep_value(variant), adapter)
    if variant.seed is not None:
        identifier = variation_run_id(case.id, variant.seed, adapter)
    metadata = RunMetadata(
        run_id=identifier,
        case_id=case.id,
        design_name=case.design.name,
        design_version=case.design.version,
        design_hash=blob_hash_of(prepared.design_file),
        case_hash=blob_hash_of(prepared.case_file),
        seed=case.seed,
        controller_mode=case.controller_mode,
        sweep=variant.sweep,
        report=report,
        bindings=prepared.bindings,
        control_rate=config.control_rate,
        members=member_sections(build),
        material_overrides=beside.material_overrides(),
        variation=variant.variation,
        integrity=integrity,
        physics_adapter=adapter,
        physics_static_start=case.physics.static_start,
        signals_slow_path=tuple(case.signals.slow_path),
        physics_integrator=case.physics.integrator,
        physics_rho_inf=case.physics.tier_rho_inf(),
        design_file=prepared.design_file,
        case_file=prepared.case_file,
        design_folder=design_folder,
    )
    archive: Path | None = None
    identity: RunIdentity | None = None
    held: dict[str, FileDigests] = {}
    if services.archiver is not None and out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        archive = out_dir / f"{identifier}.h5"
        for files in (services.archiver.design_files(archive), design_folder):
            if files is not None:
                held[design_files_hash(files)] = file_digests(files)
        own_digests: dict[str, str] | None = None
        if len(design_folder) > 0:
            own_digests = {name: digests[0] for name, digests in file_digests(design_folder).items()}
        digest = services.archiver.write(archive, recording, metadata)
        # A suite keeps every run's result, and a STEP file may be large: the archive has them.
        metadata = replace(metadata, design_folder=())
        identity = RunIdentity(
            run_id=identifier,
            archive_sha256=digest,
            design_hash=metadata.design_hash,
            case_hash=metadata.case_hash,
            design_files_hash=design_files_hash(design_folder),
            design_files=own_digests,
        )
        if integrity is not None:
            write_beside(archive, integrity, recording, metadata)
    score = score_run(
        case,
        recording,
        report,
        prepared.limits,
        variant.sweep,
        identity,
        integrity,
        design_gravity(build.design),
        stepper_drives(build),
        remarks,
    )
    return RunResult(
        _scored(score, variant),
        report,
        metadata,
        archive,
        config,
        tuple(commands),
        tuple(faults),
        held,
        of_design,
    )


def _built(services: Services, case: Case, design: Design) -> BuildResult:
    """The model of the design as the case runs it, or everything it is refused for (DES-058) and what is wrong with the
    rates the case runs it at (TST-030), before any firmware is built. The builder is
    asked although the check has refused the design, and its words come first: `suite --write-baseline` tells a design
    that does not build from one a driver cannot run by which of the two refuses it (TST-027)."""
    problems: list[str] = []
    rates = rate_problems(case, design)
    design = design_as_run(case, design)
    if services.problems is not None:
        try:
            problems = [*rates, *services.problems(design)]
        except RunnerError:
            raise
        except Exception as error:
            raise RunnerError(failed_check(error)) from error
    try:
        build = services.builder(design, case.physics.adapter)
    except RunnerError as error:
        said = str(error).splitlines()
        rest = [line for line in problems if not set(line.splitlines()) <= set(said)]
        raise RunnerError("\n".join([str(error), *rest])) from error
    if len(problems) > 0:
        raise RunnerError("\n".join(problems))
    return build


def _with_changes(error: str, beside: _Beside) -> str:
    """What ended a run once it had started, and after it each file that is not what the run took: a reader that found
    another one there tells what is wrong with that alone."""
    told = error.splitlines()
    return "\n".join([error, *(line for line in beside.changes(started=True) if line not in told)])


def _design_folder(design: Design, report: RunReport, beside: Mapping[str, bytes]) -> tuple[tuple[str, bytes], ...]:
    """The design's own files the run was made of (REC-030), its catalog's, its firmware's and those it names, by path.
    A file that is two of these, one of a catalog folder inside the firmware's, was read for each and must be the
    same."""
    files = dict(design_catalog_files(design))
    for name, content in (*report.firmware_files, *beside.items()):
        if files.setdefault(name, content) != content:
            raise RunnerError(f"{name}: changed between two of this run's readings of it: run again")
    return tuple(sorted(files.items()))


def design_rules(services: Services, build: Any) -> RulesReport | None:
    """The build-time design rules (INT-038) after the build and before the driver: a flagged `fail` row, or a rule
    that cannot be evaluated, ends the case before any simulation (invariant 7)."""
    if services.rules is None:
        return None
    try:
        report = services.rules(build, services.designs_root)
    except IntegrityError as error:
        raise RunnerError(str(error)) from error
    if report is not None and len(report.failures()) > 0:
        others = [result.line() for result in report.results if not (result.row.flagged and result.severity == "fail")]
        raise RunnerError("\n".join((*report.failures(), *others)))
    return report


def with_rule_lines(error: str, rules: RulesReport | None) -> str:
    """A run error's text with the design rules' report lines after it, so warn rows ride in the error report."""
    if rules is None or len(rules.lines()) == 0:
        return error
    return "\n".join((error, *rules.lines()))


def design_gravity(design: Design) -> tuple[float, float, float] | None:
    """The design's gravity (m/s^2) that `swing:` criteria measure from (SCO-030); None while any component is an
    unresolved open value, which scoring then reports as the missing gravity input."""
    values = [value for value in design.environment.gravity if isinstance(value, float)]
    if len(values) != 3:
        return None
    return (values[0], values[1], values[2])


def stepper_drives(build: BuildResult) -> tuple[StepperDrive, ...]:
    """Each stepper motor instance of the build as scoring reads it (SCO-031, SCO-032): its part's catalog data
    after the run's overrides and part substitution (LIB-016, LIB-017), its shaft joint, the step and direction driver
    wired to its coils with that driver's microsteps, and the transmission on its shaft; empty for a build without a
    wiring table."""
    wiring = getattr(build, "wiring", None)
    if wiring is None:
        return ()
    instances = {item.name: item for item in wiring.instances}
    drivers: dict[str, str] = {}
    for wire in build.design.wiring:
        source = wire.source.split(".")[0]
        destination = wire.destination.split(".")[0]
        if source not in instances or destination not in instances:
            continue
        if core_type(instances[source]) == STEP_DIR_DRIVER and core_type(instances[destination]) == STEPPER:
            drivers.setdefault(destination, source)
    out: list[StepperDrive] = []
    for instance in wiring.instances:
        if core_type(instance) != STEPPER:
            continue
        shafts = [mount.joint for mount in instance.mounts if mount.kind == "shaft" and mount.joint is not None]
        if len(shafts) == 0:
            continue
        shaft = shafts[0]
        transmission: str | None = None
        for other in wiring.instances:
            if other.category == "transmission" and any(mount.joint == shaft for mount in other.mounts):
                transmission = other.name
                break
        driver = drivers.get(instance.name)
        microsteps = 1
        if driver is not None:
            microsteps = int(instances[driver].parameters["microsteps"])
        out.append(
            StepperDrive(
                motor=instance.name,
                part=instance.part,
                shaft_joint=shaft,
                step_angle=float(instance.parameters["step_angle"]),
                holding_torque=float(instance.parameters["holding_torque"]),
                torque_speed=tuple(instance.torque_speed),
                driver=driver,
                microsteps=microsteps,
                transmission=transmission,
            )
        )
    return tuple(out)


def _sweep_value(variant: Variant) -> str | None:
    if variant.sweep is None:
        return None
    return variant.sweep[1]


def _scored(score: CaseScore, variant: Variant) -> CaseScore:
    if variant.seed is None:
        return score
    return replace(score, variation=variant.variation or ())


def _unrun(case_path: Path, error: str, variant: Variant) -> CaseScore:
    """Score a case that did not load: the identity it states, when it parses at all."""
    try:
        written = Case.model_validate(_plain(case_path, "test case"))
    except (RunnerError, ValidationError):
        return not_run(None, case_path.stem.partition("_")[0], UNKNOWN_DESIGN, 0, error, variant.sweep)
    seed = written.seed
    if variant.seed is not None:
        seed = variant.seed
    return _scored(not_run(written, written.id, written.design, seed, error, variant.sweep), variant)


def _written(case_path: Path) -> Case | None:
    try:
        return Case.model_validate(_plain(case_path, "test case"))
    except (RunnerError, ValidationError):
        return None


def sweep_runs(
    case_path: Path,
    services: Services,
    bindings: Mapping[str, str] | None,
    out_dir: Path | None,
    extra: Sequence[Sweep] = (),
) -> list[RunResult]:
    """One run per value of each sweep, each recorded with the value it used (TST-025); sweeps are separate, not a
    product. `extra` are the suite file's sweeps, run after the case's own."""
    written = _written(case_path)
    if written is None:
        return []
    results: list[RunResult] = []
    for index, sweep in enumerate([*written.sweeps, *extra]):
        for position, value in enumerate(sweep.values):
            variant = Variant(sweep=(sweep.parameter, value), sweep_index=(index, position))
            results.append(run_case(case_path, services, bindings, out_dir, variant=variant))
    return results


# ===== Variations ======================================================


def variation_seed(case_seed: int, index: int) -> int:
    """Variation `index`'s own integer seed: SeedSequence(case seed) child `index`, 64 bits (D1, TST-026)."""
    state = np.random.SeedSequence(case_seed, spawn_key=(index,)).generate_state(1, dtype=np.uint64)
    return int(state[0])


def _quantity_text(text: str, what: str) -> Quantity:
    try:
        return parse_any_quantity(text)
    except ValueError as error:
        raise RunnerError(f"{what}: {error}") from error


def _varied(item: Variation, nominals: Mapping[str, str]) -> tuple[Quantity, Quantity]:
    """A varied parameter's nominal value and spread."""
    if item.parameter not in nominals:
        raise RunnerError(f"variation {item.parameter}: no nominal value to vary about")
    nominal = _quantity_text(nominals[item.parameter], f"variation {item.parameter} nominal")
    if not isinstance(item.spread, Quantity):
        raise RunnerError(f"variation {item.parameter}: spread {item.spread} is unresolved")
    if has_offset(read_quantity(item.spread.text)):
        raise RunnerError(
            f"variation {item.parameter}: spread {item.spread.text!r} is a temperature, not a difference of two; "
            "write it in K or delta_degC"
        )
    if not dimensions_equal(nominal.dimension, item.spread.dimension):
        raise RunnerError(
            f"variation {item.parameter}: spread {item.spread.text!r} does not match nominal {nominal.text!r}"
        )
    return nominal, item.spread


def draw_variation(variations: Variations, seed: int, nominals: Mapping[str, str]) -> tuple[tuple[str, str], ...]:
    """Each varied parameter's value for the variation with this seed, in file order: nominal plus spread times one
    draw of `default_rng(seed)` (standard normal, or uniform on [-1, 1]); SI text, 17 significant digits. The draw
    depends on the seed alone, so a variation reruns alone with identical values (TST-026)."""
    generator = np.random.default_rng(seed)
    drawn: list[tuple[str, str]] = []
    problems: list[str] = []
    for item in variations.parameters:
        try:
            nominal, spread = _varied(item, nominals)
        except RunnerError as error:
            problems.append(str(error))
            continue
        if item.distribution == "normal":
            draw = float(generator.standard_normal())
        else:
            draw = float(generator.uniform(-1.0, 1.0))
        value = nominal.value + spread.value * draw
        drawn.append((item.parameter, f"{value:.17g} {si_unit(nominal.text)}".strip()))
    if len(problems) > 0:
        raise RunnerError("\n".join(problems))
    return tuple(drawn)


def nominal_values(case_path: Path, services: Services, bindings: Mapping[str, str] | None) -> dict[str, str]:
    """The nominal value of every parameter a variation may name: resolved open parameters (`${name}`), `instance:`
    entries the case or `--set` gives, and design fields read from the design file (`<section>.<item>.<field>`)."""
    prepared = prepare(case_path, dict(bindings or {}), services.designs_root, None, services.registry)
    nominals, refused = _nominals(prepared)
    if len(refused) > 0:
        raise RunnerError("\n".join(refused.values()))
    return nominals


def _nominals(prepared: Prepared) -> tuple[dict[str, str], dict[str, str]]:
    """The nominal values by parameter, and why those design fields that have no one value have none."""
    nominals: dict[str, str] = {}
    refused: dict[str, str] = {}
    for name, value in prepared.bindings:
        if name.startswith(INSTANCE_PREFIX):
            nominals[name] = value
        else:
            nominals[f"${{{name}}}"] = value
    raw = _plain(prepared.design_path, "design")
    for item in _variation_parameters(prepared.written):
        if open_name(item) is None and not item.startswith(INSTANCE_PREFIX):
            try:
                found = get_design_path(raw, item)
            except RunnerError as error:
                refused[item] = str(error)
                continue
            if isinstance(found, str):
                nominals[item] = found
    return nominals, refused


def variant_problems(
    prepared: Prepared, designs_root: Path, registry: Registry | None = None, nominal: Sequence[str] = ()
) -> list[str]:
    """What the case's own sweep and variation runs are refused for and its nominal run, whose problems are `nominal`,
    is not (TST-030): one line for each value or seed, by what prepares and starts those runs. Of the variations, those
    that draw the least and the most of each parameter: a value's bounds hold for all when they hold for these."""
    case = prepared.written
    problems: list[str] = []
    runs = [
        (f"sweeps[{index}], {sweep.parameter} = {value}", Variant(sweep=(sweep.parameter, value)))
        for index, sweep in enumerate(case.sweeps)
        for value in sweep.values
    ]
    if case.variations is not None:
        nominals, refused = _nominals(prepared)
        problems.extend(refused.values())
        for item in case.variations.parameters:
            try:
                if item.parameter not in refused:
                    _varied(item, nominals)
            except RunnerError as error:
                problems.append(str(error))
        if len(problems) == 0:
            for variant in _widest_variations(case.variations, case.seed, nominals):
                runs.append((f"variation with seed {variant.seed}", variant))
    for label, variant in runs:
        try:
            varied = prepare_variant(prepared.case_path, variant, designs_root, registry)
            lines = start_problems(varied.case, varied.design)
        except (RunnerError, DesignError) as error:
            lines = [line.removeprefix(f"{prepared.case_path}: ") for line in str(error).splitlines()]
        problems.extend(f"{label}: {line}" for line in lines if line not in nominal)
    return problems


def _widest_variations(variations: Variations, case_seed: int, nominals: Mapping[str, str]) -> list[Variant]:
    drawn: list[Variant] = []
    for index in range(variations.count):
        seed = variation_seed(case_seed, index)
        drawn.append(Variant(seed=seed, variation=draw_variation(variations, seed, nominals)))
    values = [[parse_any_quantity(value).value for _, value in variant.variation or ()] for variant in drawn]
    chosen: set[int] = set()
    for column in zip(*values, strict=True):
        chosen.update((column.index(min(column)), column.index(max(column))))
    return [drawn[index] for index in sorted(chosen)]


def _variation_parameters(case: Case) -> list[str]:
    if case.variations is None:
        return []
    return [item.parameter for item in case.variations.parameters]


def run_variation(
    case_path: Path,
    services: Services,
    seed: int,
    bindings: Mapping[str, str] | None = None,
    out_dir: Path | None = None,
    variations: Variations | None = None,
) -> RunResult:
    """One seeded variation, from its seed alone (TST-026): the drawn values and the run seed are both this seed's, so
    a rerun gives an identical result. `variations` defaults to the case's own."""
    written = _written(case_path)
    if written is None:
        return RunResult(_unrun(case_path, f"{case_path}: the test case does not load", Variant(seed=seed)))
    chosen = variations
    if chosen is None:
        chosen = written.variations
    if chosen is None:
        return RunResult(_unrun(case_path, f"{case_path}: the case defines no variations", Variant(seed=seed)))
    try:
        if variations is not None and written.variations is None:
            written = written.model_copy(update={"variations": variations})
        nominals = nominal_values(case_path, services, bindings)
        if variations is not None:
            raw = _plain(_design_file(written, services), "design")
            for item in variations.parameters:
                if open_name(item.parameter) is None and not item.parameter.startswith(INSTANCE_PREFIX):
                    found = get_design_path(raw, item.parameter)
                    if isinstance(found, str):
                        nominals[item.parameter] = found
        drawn = draw_variation(chosen, seed, nominals)
    except (RunnerError, DesignError) as error:
        return RunResult(_unrun(case_path, str(error), Variant(seed=seed)))
    return run_case(case_path, services, bindings, out_dir, variant=Variant(seed=seed, variation=drawn))


def _design_file(case: Case, services: Services) -> Path:
    return services.designs_root / case.design.name / DESIGN_FILE


def variation_runs(
    case_path: Path,
    services: Services,
    bindings: Mapping[str, str] | None,
    out_dir: Path | None,
    variations: Variations | None = None,
) -> list[RunResult]:
    """`count` variation runs, variation k with seed `variation_seed(case seed, k)` (TST-026); the case's own
    variations, else the suite file's (`variations`)."""
    written = _written(case_path)
    if written is None:
        return []
    chosen = written.variations
    suite_level: Variations | None = None
    if chosen is None:
        chosen = variations
        suite_level = variations
    if chosen is None:
        return []
    return [
        run_variation(case_path, services, variation_seed(written.seed, index), bindings, out_dir, suite_level)
        for index in range(chosen.count)
    ]


# ===== Suites ==========================================================


@dataclass(frozen=True)
class SuiteRun:
    score: SuiteScore
    runs: tuple[RunResult, ...]
    baseline_path: Path | None = None
    baseline: Baseline | None = None
    diff: BaselineDiff | None = None
    errors: tuple[str, ...] = field(default_factory=tuple)


def case_files(directory: Path) -> list[Path]:
    """The test case files of a suite folder: YAML mappings with `criteria`, in natural case-id order. A file that is
    no YAML could be one, so it is listed and its run says so; the folder's suite and baseline files have readers of
    their own."""
    found: list[tuple[tuple[str, int, str], Path]] = []
    for path in sorted(directory.glob("*.yaml")):
        unread = False
        data: Any = None
        try:
            data = yaml_loader().load(path.read_text(encoding="utf-8"))
        except Exception:
            unread = path.name not in (SUITE_FILE, BASELINE_FILE)
        if unread or (isinstance(data, dict) and "criteria" in data):
            match = re.match(r"^(.*?)([0-9]+)", path.stem)
            key = (path.stem, 0, path.name)
            if match is not None:
                key = (match.group(1), int(match.group(2)), path.name)
            found.append((key, path))
    return [path for _, path in sorted(found)]


def suite_cases(path: Path) -> tuple[str, list[Path], SuiteFile | None]:
    """The suite name and case files of a suite file, or of a directory: its `suite.yaml` when it has one, else every
    case file in it (milestone 1 form, the baseline named by the cases)."""
    suite_path = path
    if path.is_dir():
        suite_path = path / SUITE_FILE
        if not suite_path.is_file():
            return path.name, case_files(path), None
    try:
        suite = load_suite_file(suite_path)
    except SuiteError as error:
        raise RunnerError(str(error)) from error
    return suite.name, [suite_path.parent / case for case in suite.cases], suite


def run_suite(
    path: Path,
    services: Services,
    bindings: Mapping[str, str] | None = None,
    out_dir: Path | None = None,
) -> SuiteRun:
    """Every case of the suite in one batch (TST-024), plus each case's sweep runs; the summary goes to scoring with
    the suite's baseline for the regression diff (TST-027). `path` is a suite file (TST-008) or a suite folder."""
    try:
        name, paths, suite = suite_cases(path)
    except RunnerError as error:
        empty = SuiteScore(path.stem, UNKNOWN_DESIGN, ())
        return SuiteRun(empty, (), errors=(str(error),))
    runs: list[RunResult] = []
    suite_sweeps: list[Sweep] = []
    suite_variations: Variations | None = None
    if suite is not None:
        suite_sweeps = list(suite.sweeps)
        suite_variations = suite.variations
    for case_path in paths:
        runs.append(run_case(case_path, services, bindings, out_dir))
        runs.extend(sweep_runs(case_path, services, bindings, out_dir, suite_sweeps))
        runs.extend(variation_runs(case_path, services, bindings, out_dir, suite_variations))
    runs = _warned_once(runs)
    errors: list[str] = []
    read = [run.score.design for run in runs if run.score.design != UNKNOWN_DESIGN]
    designs = sorted({(design.name, design.version) for design in read})
    design = UNKNOWN_DESIGN
    if suite is not None:
        design = suite.design
        for case in runs:
            if case.score.design not in (suite.design, UNKNOWN_DESIGN):
                errors.append(
                    f"suite {name}: case {case.score.case_id} is written against "
                    f"{case.score.design.name} {case.score.design.version}, the suite file names "
                    f"{suite.design.name} {suite.design.version}"
                )
    elif len(designs) == 1:
        design = DesignRef(name=designs[0][0], version=designs[0][1])
    elif len(designs) > 1:
        errors.append(f"suite {name}: cases name more than one design: {designs}")
    elif len(runs) == 0:
        errors.append(f"suite {name}: no test case files")
    score = SuiteScore(name, design, tuple(run.score for run in runs))
    named = _named_baselines(paths)
    baseline_file: Path | None = None
    if suite is not None:
        baseline_file = (_suite_dir(path) / suite.baseline).resolve()
        for other in sorted(named - {baseline_file}):
            errors.append(f"suite {name}: a case names baseline {other}, the suite file names {baseline_file}")
    elif len(named) > 1:
        errors.append(f"suite {name}: cases name more than one baseline")
    elif len(named) == 1:
        baseline_file = named.pop()
    elif (path / BASELINE_FILE).is_file():
        baseline_file = (path / BASELINE_FILE).resolve()
    if baseline_file is None:
        return SuiteRun(score, tuple(runs), errors=tuple(errors))
    held = {digest: files for run in runs for digest, files in run.design_files.items()}
    baseline, diff = _diff(baseline_file, score, errors, held)
    return SuiteRun(score, tuple(runs), baseline_file, baseline, diff, tuple(errors))


def _suite_dir(path: Path) -> Path:
    if path.is_dir():
        return path
    return path.parent


def _named_baselines(paths: Sequence[Path]) -> set[Path]:
    named: set[Path] = set()
    for path in paths:
        try:
            written = Case.model_validate(_plain(path, "test case"))
        except (RunnerError, ValidationError):
            continue
        if written.baseline is not None:
            named.add((path.parent / written.baseline).resolve())
    return named


def _diff(
    path: Path, score: SuiteScore, errors: list[str], held: Mapping[str, FileDigests]
) -> tuple[Baseline | None, BaselineDiff | None]:
    """The new baseline from the suite's summary and its diff against the committed one (SCO-009 to SCO-011)."""
    try:
        old = load_baseline(path)
    except BaselineError as error:
        errors.append(f"baseline: {error}")
        return None, None
    try:
        new = suite_baseline(score)
    except ValidationError as error:
        errors.extend(f"baseline: suite {score.name}: {message}" for message in format_errors(error))
        return None, None
    except ScoringError as error:
        errors.append(f"baseline: {error}")
        return None, None
    try:
        diff = regression_diff(score, old, held)
    except ValueError as error:
        errors.append(f"baseline: {error}")
        return new, None
    return new, diff
