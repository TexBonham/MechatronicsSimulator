"""Component types a user adds beside the shipped ones: a new type of its own package and catalog folder runs with no
shipped file changed (LIB-007), and every plugin, shipped or added, passes one interface check (LIB-008). The rest of
LIB-008 does not hold yet: a copy of a shipped type under a user's name runs only for the types no code knows by
name."""

from __future__ import annotations

import hashlib
import json
from collections.abc import Iterator
from fractions import Fraction
from pathlib import Path
from typing import Any

import jsonschema
import pytest
from ruamel.yaml import YAML

from mechsim import _core as core
from mechsim.library.plugin import (
    SIGNAL_CATEGORIES,
    PluginError,
    import_plugin,
    resolve_signal_plugin,
    signal_component_class,
)
from mechsim.library.registry import Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, ComponentType
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.driver import EndSpec, RunConfig
from mechsim.testing.runner import prepare
from mechsim.testing.schema import ROOT
from tests.unit import test_slow_path as user_types

user_package = user_types.user_package
PLUGIN = f"{user_types.PACKAGE}.components"
SCHEMA = ROOT / "schemas" / "component.json"
SHIPPED = ("mechsim", "schemas", "designs", "test_cases")


def shipped_digests() -> dict[str, str]:
    files = [path for folder in SHIPPED for path in sorted((ROOT / folder).rglob("*")) if path.is_file()]
    return {
        path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in files
        if "__pycache__" not in path.parts
    }


# ===== LIB-007 ==============================================================


@pytest.mark.req("LIB-007")
def test_a_type_of_its_own_package_and_catalog_file_runs_with_no_shipped_file_changed(user_package: Path) -> None:
    """What the two types do in the run is `test_slow_path.py`'s closed form; here only the user's folder changes, and
    the shipped component schema already takes the user's catalog entry."""
    before = shipped_digests()
    catalog = user_types._user_catalog(user_package, f"{PLUGIN}:Ramp", f"{PLUGIN}:Threshold")
    entry = json.loads((catalog / "user.yaml").read_text(encoding="utf-8"))
    jsonschema.validate(entry, json.loads(SCHEMA.read_text(encoding="utf-8")))
    registry = load_registry(CATALOG_DIR, catalog)
    added = {"test_ramp", "test_threshold"}
    assert set(registry.type_names()) - set(default_registry().type_names()) == added
    driver = user_types._run(user_package, registry)
    assert not driver.report.errored, driver.report.error  # type: ignore[attr-defined]
    assert {kind for _, kind, _ in driver.slow_path} == added
    assert len(before) > 0
    assert shipped_digests() == before


# ===== LIB-008 ==============================================================


def interface_problem(kind: ComponentType) -> str | None:
    """Why a type's Python plugin does not implement the interface of its category: a signal-layer type's is a
    `SignalComponent` defining its methods, resolved as the run resolves it; any other's is what its module calls."""
    if kind.plugin.python is None:
        return None
    try:
        if kind.category in SIGNAL_CATEGORIES:
            signal_component_class(kind.name, kind.plugin.python, core.SignalComponent)
            resolved = resolve_signal_plugin(kind, (kind.name,), core.SignalComponent).python
        else:
            resolved = import_plugin(kind.name, kind.plugin.python)
    except PluginError as error:
        return str(error)
    if not callable(resolved):
        return f"type '{kind.name}': plugin.python '{kind.plugin.python}': not callable"
    return None


@pytest.mark.req("LIB-008")
def test_every_python_plugin_shipped_or_added_passes_the_one_interface_check(user_package: Path) -> None:
    catalog = user_types._user_catalog(user_package, f"{PLUGIN}:Ramp", f"{PLUGIN}:Threshold")
    registry = load_registry(CATALOG_DIR, catalog)
    checked = [kind for kind in map(registry.component_type, registry.type_names()) if kind.plugin.python is not None]
    signal = {kind.name for kind in checked if kind.category in SIGNAL_CATEGORIES}
    added = set(registry.type_names()) - set(default_registry().type_names())
    assert added < signal
    assert len(checked) > len(signal)
    assert [interface_problem(kind) for kind in checked] == [None] * len(checked)


@pytest.mark.req("LIB-008")
@pytest.mark.parametrize("shipped", [True, False])
def test_the_interface_check_refuses_a_shipped_type_as_it_does_an_added_one(user_package: Path, shipped: bool) -> None:
    catalog = user_types._user_catalog(user_package, f"{PLUGIN}:Ramp", f"{PLUGIN}:Threshold")
    kind = load_registry(CATALOG_DIR, catalog).component_type("test_ramp")
    if shipped:
        kind = default_registry().component_type("limit_switch")
    plugin = kind.plugin.model_copy(update={"python": f"{PLUGIN}:Incomplete"})
    problem = interface_problem(kind.model_copy(update={"plugin": plugin}))
    assert problem is not None
    assert "lacks required method(s) sample, latch_outputs" in problem


COPIES = (("gantry", ROOT / "test_cases" / "gantry" / "G2.yaml"), ("arm", ROOT / "test_cases" / "arm" / "A3.yaml"))
TICKS = 5


def _load(path: Path) -> Any:
    return YAML(typ="safe").load(path.read_text(encoding="utf-8"))


def copied(name: str, folder: Path) -> tuple[Registry, dict[str, str]]:
    """The shipped catalog with a user's copy of the type `name` and its parts, and the part names it copies."""
    (file,) = [path for path in CATALOG_DIR.glob("*.yaml") if name in {item["name"] for item in _load(path)["types"]}]
    data = _load(file)
    types = [{**item, "name": f"user_{name}"} for item in data["types"] if item["name"] == name]
    parts = [item for item in data["parts"] if item["type"] == name]
    names = {item["name"]: f"user_{item['name']}" for item in parts}
    parts = [{**item, "type": f"user_{name}", "name": names[item["name"]]} for item in parts]
    folder.mkdir(parents=True)
    (folder / "user.yaml").write_text(json.dumps({"types": types, "parts": parts}), encoding="utf-8")
    return load_registry(CATALOG_DIR, folder), names


def renamed(design: dict[str, Any], name: str, parts: dict[str, str]) -> dict[str, Any]:
    """The design with every instance of the type `name` naming the user's copy of its type and part."""
    components = [dict(item) for item in design["components"]]
    for item in components:
        if item["type"] == name:
            item.update(type=f"user_{name}", part=parts[item["part"]])
    return {**design, "components": components}


def first_ticks(design: Any, case: Path, registry: Registry, folder: Path) -> str:
    """The neutral model and the first ticks' recorded series of `design` on `registry`."""
    path = folder / "designs" / case.parent.name / "design.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(design), encoding="utf-8")
    prepared = prepare(case, None, folder / "designs", None, registry)
    build = core_builder(prepared.design, registry=registry)
    driver = CoreDriver(registry=registry)
    driver.load(build, prepared.case)
    driver.configure(RunConfig(Fraction(1000), Fraction(1000), Fraction(1000), 1, (), "native"))
    driver.set_initial_state(prepared.case.initial_state)
    report = driver.run(EndSpec(max_tick=TICKS, at_tick=TICKS))
    assert not report.errored, report.error
    assert build.physics is not None
    recording = driver.recording().recording
    rows = {name: series.values.tolist() for name, series in recording.series.items()}
    return build.physics.model_dump_json() + repr(rows)


def copies(folder: Path) -> Iterator[tuple[str, str]]:
    """Every catalog type of two shipped designs, once, as (type, "" or why its copy under a user's name differs)."""
    seen: set[str] = set()
    for name, case in COPIES:
        design = _load(ROOT / "designs" / name / "design.yaml")
        shipped = first_ticks(design, case, default_registry(), folder / name / "shipped")
        kinds = {item["type"] for item in design["components"]} - seen
        seen |= kinds
        for kind in sorted(kinds):
            place = folder / name / kind
            registry, parts = copied(kind, place / "catalog")
            why = ""
            try:
                if first_ticks(renamed(design, kind, parts), case, registry, place) != shipped:
                    why = "another result"
            except ValueError as error:
                why = str(error)
            yield kind, why


# The types the design schema's `senses` and `acts_on`, the builder's transmissions or the wiring of the C++ built-ins
# know by name, so that a user's copy is refused.
KNOWN_BY_NAME = {
    "belt_pulley",
    "brake",
    "estop_relay",
    "gear_pair",
    "limit_switch",
    "load_cell",
    "load_cell_amplifier",
    "power_supply",
    "rotary_limit_switch",
    "serial_imu",
    "step_dir_driver",
    "stepper_behavioral",
    "uart_link",
    "watchdog",
}


@pytest.mark.req("LIB-008")
def test_a_users_copy_of_a_type_not_known_by_name_runs_as_the_type_it_copies(tmp_path: Path) -> None:
    found = dict(copies(tmp_path))
    refused = {kind: why for kind, why in found.items() if why != ""}
    assert len(refused) < len(found)
    assert sorted(set(refused) - KNOWN_BY_NAME) == [], refused


@pytest.mark.req("LIB-008")
@pytest.mark.xfail(strict=True, reason="stub", raises=AssertionError)
def test_lib_008(tmp_path: Path) -> None:
    """A built-in component type and a user-added component type shall implement the same plugin interface and shall be
    checked by the same reference tests. With one interface a user's copy of a shipped type, the same plugin and values
    under another name, runs as the type it copies; it does not for the types of `KNOWN_BY_NAME`, and this stops at the
    first. No reference test takes a user's type."""
    for kind, why in copies(tmp_path):
        assert why == "", kind
