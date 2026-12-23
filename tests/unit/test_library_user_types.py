"""Component types a user adds beside the shipped ones: a new type of its own package and catalog folder runs with no
shipped file changed (LIB-007), and every plugin, shipped or added, passes one interface check (LIB-008). The kinds of
type LIB-007 holds for are named at its tests; what stands in the way of the others is in
`test_library_user_copies.py`."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import jsonschema
import pytest

from mechsim import _core as core
from mechsim.library.plugin import (
    SIGNAL_CATEGORIES,
    PluginError,
    import_plugin,
    resolve_signal_plugin,
    signal_component_class,
)
from mechsim.library.registry import default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, ComponentType
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.core_wiring import STAGES
from mechsim.testing.driver import EndSpec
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


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize("category", SIGNAL_CATEGORIES)
def test_a_new_type_of_each_signal_layer_category_runs(user_package: Path, category: str) -> None:
    """The kinds of new type the row holds for: a signal-layer type, of any of the six categories, whose Python plugin
    works on its part's values and its input ports. It does not hold for one that needs more than those: a sensor is
    not told which joint it senses and may not take a switch position, `reversed`, a body or a payload; nothing of
    another name than `brake` may act on a joint; an actuator's torque reaches a joint only through the C++ built-in
    `stepper_behavioral`.
    Outside the signal layer it holds for a structural part (`flexible_beam`'s copy) and for a tool or payload, of
    which a run reads nothing, and not for a transmission, a bearing, a rope or a fastener grade
    (`test_library_user_copies.py`)."""
    catalog = user_types._user_catalog(user_package, f"{PLUGIN}:Ramp", f"{PLUGIN}:Threshold")
    data = json.loads((catalog / "user.yaml").read_text(encoding="utf-8"))
    data["types"][1]["category"] = category
    (catalog / "user.yaml").write_text(json.dumps(data), encoding="utf-8")
    registry = load_registry(CATALOG_DIR, catalog)
    case = user_types._design(user_package)
    designs = user_package / "designs"
    path = designs / "gantry" / "design.yaml"
    design = json.loads(path.read_text(encoding="utf-8"))
    switch = design["components"][-1]
    assert switch["type"] == "test_threshold"
    if category != "sensor":
        del switch["senses"]
    path.write_text(json.dumps(design), encoding="utf-8")
    prepared = prepare(case, None, designs, None, registry)
    driver = CoreDriver(registry=registry)
    driver.load(core_builder(prepared.design, registry=registry), prepared.case)
    driver.configure(user_types.CONFIG)
    driver.set_initial_state(prepared.case.initial_state)
    ticks = user_types.TICKS
    report = driver.run(EndSpec(max_tick=ticks, at_tick=ticks))
    assert not report.errored, report.error
    # The ramp's own closed form (`test_slow_path.py`): the switch is on from step 351 to 749. The power stage runs
    # before the sensors in a layer step, so a type there reads the ramp of the step before.
    lag = 0
    if STAGES[category] == STAGES["power"]:
        lag = 1
    level = [float(value) for value in driver.recording().series("signal:switch.out").values]
    assert level == [0.0] * (351 + lag) + [1.0] * 399 + [0.0] * (ticks - 750 - lag)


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
