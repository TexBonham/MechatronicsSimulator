"""Every shipped component type copied under a user's name, the same declarations, plugin, tiers and values, in place of
the shipped one (LIB-008): it reaches the simulator through the one interface and runs as the type it copies. A type
that declares what it senses, what it acts on or its transmission form is tried in every scene that uses it, and once
per target and field it declares."""

from __future__ import annotations

import ast
import json
from collections.abc import Callable, Collection, Iterator, Mapping
from dataclasses import dataclass, field, replace
from functools import cache
from pathlib import Path
from typing import Any, get_args

import pytest
from ruamel.yaml import YAML

from mechsim.design.schema import Design
from mechsim.library.registry import BUILT_INS, Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, DECLARING_CATEGORY, Category, TransmissionForm
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.driver import BuildResult, RecordView
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT, Case
from tests.reference.screw_axis_support import axis_design
from tests.reference.test_shipped_load_types import CASE as LOADED_CASE
from tests.reference.test_shipped_load_types import DESIGN as LOADED_ARM

END = "5 ms"
USER = "user_"


def _load(path: Path) -> Any:
    return YAML(typ="safe").load(path.read_text(encoding="utf-8"))


# ===== Scenes ===============================================================


@dataclass(frozen=True)
class Scene:
    """A design, a case on it that ends after a few steps, and the design's integrity file."""

    design: dict[str, Any]
    case: dict[str, Any]
    integrity: dict[str, Any] = field(default_factory=dict)


def _cut(case: dict[str, Any], quantity: str) -> dict[str, Any]:
    reported = {"name": "reported", "check": "value", "quantity": quantity, "statistic": "final"}
    limit = {"comparison": "at_most", "limit": "1000 m"}
    kept = {key: value for key, value in case.items() if key not in ("commands", "open_parameters")}
    kept = {**kept, "end": {"at": END, "max_duration": END}, "criteria": [{**reported, **limit}]}
    used = json.dumps(kept)
    declared = [item for item in case.get("open_parameters", []) if f"${{{item['name']}}}" in used]
    return {**kept, "open_parameters": declared}


def gantry() -> Scene:
    """With the case payload on the hook, so that the design's payload rope is in the run."""
    case = _cut(_load(ROOT / "test_cases" / "gantry" / "G2.yaml"), "pose:hook.x")
    state = {**case["initial_state"], "payload": {"attached": True, "body": "hook", "mass": "1 kg"}}
    folder = ROOT / "designs" / "gantry"
    return Scene(_load(folder / "design.yaml"), {**case, "initial_state": state}, _load(folder / "integrity.yaml"))


def _sensing(base: Callable[[], Scene], kind: str, **senses: Any) -> Callable[[], Scene]:
    """The scene with every instance of the sensor `kind` given these `senses` keys, a target in place of its own."""

    def made() -> Scene:
        scene = base()
        found = [item for item in scene.design["components"] if item["type"] == kind]
        assert len(found) > 0
        for item in found:
            kept = {key: value for key, value in item["senses"].items() if "reversed" in senses and key != "reversed"}
            item["senses"] = {**kept, **senses}
        return scene

    return made


def arm() -> Scene:
    case = _cut(_load(ROOT / "test_cases" / "arm" / "A3.yaml"), "pose:wrist.x")
    return Scene(_load(ROOT / "designs" / "arm" / "design.yaml"), case)


def weighed_payload(target: str) -> Callable[[], Scene]:
    """The arm with a load cell on its wrist sensing `target`, and a payload that is let go within the run, which is
    welded and not rigid (TST-018) and so has a weld force to sense."""

    def made() -> Scene:
        scene = arm()
        mount = [{"mount": "body", "body": "wrist"}]
        cell = {"name": "cell", "type": "load_cell", "part": "load_cell_5kg_generic", "mechanical": mount}
        scene.design["components"].append({**cell, "senses": {target: "payload"}})
        drop = {"kind": "payload_change", "start": "3 ms", "target": "wrist", "mass": "0 kg"}
        # The released payload's weld leaves no exact static start, so the arm starts as it stands.
        return replace(scene, case={**scene.case, "physics": {}, "faults": [drop]})

    return made


def lead_screw() -> Scene:
    """The screw axis with its motor, wiring and controller left out: the carriage held through the screw alone."""
    design = axis_design()
    screw = [item for item in design["components"] if item["type"] == "lead_screw"]
    for key in ("wiring", "pin_bindings", "power", "operator_messages", "firmware"):
        del design[key]
    case = {**_loaded_case(), "design": {"name": design["name"], "version": design["version"]}, "initial_state": {}}
    return Scene({**design, "components": screw}, _cut(case, "pose:carriage.x"))


def geared_with_play() -> Scene:
    """The arm with free play in both gears, which leave it no exact static start."""
    scene = arm()
    gears = [item for item in scene.design["components"] if item["type"] == "gear_pair"]
    assert len(gears) == 2
    for item in gears:
        item["overrides"] = {**item.get("overrides", {}), "backlash": "0.5 deg"}
    return replace(scene, case={**scene.case, "physics": {}})


def geared_four_bar() -> Scene:
    """The four-bar linkage with a gear on its crank, from a shaft of its own: a transmission inside a closed loop."""
    design = _load(ROOT / "designs" / "four_bar" / "design.yaml")
    case = _cut(_load(ROOT / "test_cases" / "four_bar" / "F1_release.yaml"), "pose:rocker.x")
    crank, pivot = design["bodies"][0], design["joints"][0]
    disc = {"shape": "cylinder", "position": ["0 m", "0 m", "0 m"], "radius": "5 mm", "length": "10 mm"}
    shaft = {**crank, "name": "shaft", "geometry": {"kind": "primitives", "shapes": [disc]}}
    placed = {"position": ["0 m", "0 m", "0.2 m"]}
    spin = {**pivot, "name": "shaft_spin", "child": "shaft", "placement": placed}
    mounts = [{"mount": "input", "joint": "shaft_spin"}, {"mount": "output", "body": "crank"}]
    gear = {"name": "gear", "type": "gear_pair", "part": "gear_pair_generic_20to1", "mechanical": mounts}
    bodies, joints = [*design["bodies"], shaft], [*design["joints"], spin]
    return Scene({**design, "bodies": bodies, "joints": joints, "components": [gear]}, case)


def _loaded_case() -> dict[str, Any]:
    text = LOADED_CASE.replace("@joints@", "").replace("@mass@", "2.0").replace("@end@", "1")
    case: dict[str, Any] = YAML(typ="safe").load(text)
    return case


def _loaded(components: list[dict[str, Any]], **sections: Any) -> Scene:
    design: dict[str, Any] = YAML(typ="safe").load(LOADED_ARM)
    return Scene({**design, "components": components}, _cut(_loaded_case(), "pose:arm.y"), **sections)


def _mounted(kind: str, part: str) -> Callable[[], Scene]:
    mount = [{"mount": "attach", "body": "arm"}]
    return lambda: _loaded([{"name": "tool", "type": kind, "part": part, "mechanical": mount}])


def flexible_beam() -> Scene:
    scene = _loaded([])
    (body,) = scene.design["bodies"]
    body["catalog_part"] = {"type": "flexible_beam", "part": "steel_bar_10mm_1m"}
    body["flexible"] = {"supports": ["clamped", "free"], "segments": 8}
    body["geometry"]["shapes"] = [
        {"shape": "box", "position": ["0.5 m", "0 m", "0 m"], "size": ["1 m", "1 cm", "1 cm"]}
    ]
    del body["mass_properties"]
    return scene


def fastener_grade() -> Scene:
    """The arm's mount rated by the property class and size of its fasteners."""
    grades = {"mount": {"grade": "8.8", "size": "M5"}}
    return _loaded(
        [], integrity={"schema_version": 1, "checks": [{"check": "fastener", "parameters": {"grades": grades}}]}
    )


# ===== Copies ===============================================================


class RefusedError(Exception):
    """The simulator's reason for not running a design."""


@cache
def shipped_files() -> dict[str, Path]:
    """The shipped catalog file that states each type."""
    return {item["name"]: path for path in sorted(CATALOG_DIR.glob("*.yaml")) for item in _load(path)["types"]}


def part_names(kind: str) -> dict[str, str]:
    """The shipped parts of `kind` and the name each has in a user's copy."""
    parts = [item["name"] for item in _load(shipped_files()[kind])["parts"] if item["type"] == kind]
    return {name: f"{USER}{name}" for name in parts}


def write_copy(kind: str, names: Mapping[str, str], path: Path) -> None:
    """A catalog file with a user's copy of `kind` and of its parts in `names`, under the names given there."""
    data = _load(shipped_files()[kind])
    types = [{**item, "name": f"{USER}{kind}"} for item in data["types"] if item["name"] == kind]
    parts = [
        {**item, "type": f"{USER}{kind}", "name": names[item["name"]]}
        for item in data["parts"]
        if item["name"] in names
    ]
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({"types": types, "parts": parts}), encoding="utf-8")


def swapped(value: Any, kind: str, names: Mapping[str, str], key: str = "") -> Any:
    """The data with each instance of the type and each reference to one of its parts, wherever it names one, on the
    copy."""
    if isinstance(value, dict):
        return {name: swapped(item, kind, names, name) for name, item in value.items()}
    if isinstance(value, list):
        return [swapped(item, kind, names) for item in value]
    if key == "type" and value == kind:
        return f"{USER}{kind}"
    if key == "part":
        return names.get(value, value)
    if key == "grade" and value == "8.8" and kind == "fastener_grade":
        return "9.9"
    return value


def copied(kind: str, scene: Scene, folder: Path) -> tuple[Registry, Scene]:
    """The shipped catalog with a user's copy of `kind` and its parts beside it, and the scene on the copy."""
    names = part_names(kind)
    if kind == "fastener_grade":
        names = {"iso898_8_8_m5": "iso898_9_9_m5"}
    write_copy(kind, names, folder / "user.yaml")
    registry = load_registry(CATALOG_DIR, folder)
    changed = Scene(swapped(scene.design, kind, names), scene.case, swapped(scene.integrity, kind, names))
    assert changed != scene, f"the scene uses no {kind}"
    return registry, changed


def outcome(scene: Scene, registry: Registry, folder: Path, wired: bool = False) -> str:
    """What a run of the scene gives: its neutral model, recorded series, integrity, scores and report lines; `wired`
    adds the wiring, which carries every value of a part, those no run reads too."""
    home = folder / "designs" / scene.design["name"]
    home.mkdir(parents=True)
    (home / "design.yaml").write_text(json.dumps(scene.design), encoding="utf-8")
    if scene.integrity != {}:
        (home / "integrity.yaml").write_text(json.dumps(scene.integrity), encoding="utf-8")
    case = folder / "case.yaml"
    case.write_text(json.dumps(scene.case), encoding="utf-8")
    services = core_services(folder / "designs", registry)
    driver = services.driver()
    assert isinstance(driver, CoreDriver)
    held: list[Any] = []

    def build(design: Design, adapter: str = "native") -> BuildResult:
        built = services.builder(design, adapter)
        whole: Any = built
        held.append(whole.physics)
        if wired:
            held.append(whole.wiring)
        return built

    def integrity(build: BuildResult, case: Case, recording: RecordView) -> Any:
        assert services.integrity is not None
        held.append(services.integrity(build, case, recording))
        return held[-1]

    kept = replace(services, driver=lambda: driver, builder=build, integrity=integrity)
    result = run_case(case, kept, None, None)
    if result.score.error is not None:
        raise RefusedError(result.score.error.replace(str(folder), ""))
    rows = {name: series.values.tolist() for name, series in driver.recording().recording.series.items()}
    text = "\n".join(map(repr, [*held, result.score, result.report, rows]))
    return text.replace(str(folder), "").replace(USER, "")


# ===== Trials ===============================================================


@dataclass(frozen=True)
class Trial:
    """A scene and the types copied in it: those given, else each its components use that declares something, and each
    other that no earlier trial copied."""

    scene: Callable[[], Scene]
    kinds: tuple[str, ...] = ()


TRIALS = (
    Trial(gantry, ("bearing", "rope")),
    Trial(gantry),
    Trial(arm),
    Trial(lead_screw),
    Trial(geared_with_play, ("gear_pair",)),
    Trial(geared_four_bar, ("gear_pair",)),
    Trial(_mounted("hook", "hook_5kg_generic")),
    Trial(_mounted("payload", "payload_2kg_generic")),
    Trial(flexible_beam, ("flexible_beam",)),
    Trial(fastener_grade, ("fastener_grade",)),
    Trial(_sensing(arm, "incremental_encoder", reversed=True), ("incremental_encoder",)),
    Trial(_sensing(gantry, "linear_encoder", reversed=True), ("linear_encoder",)),
    Trial(_sensing(gantry, "load_cell", joint="lift_axis"), ("load_cell",)),
    Trial(weighed_payload("payload"), ("load_cell",)),
)


def declaring() -> set[str]:
    """The shipped types that declare what they sense, what they act on or their transmission form."""
    kinds = [default_registry().component_type(name) for name in default_registry().type_names()]
    return {kind.name for kind in kinds if any(getattr(kind, field) is not None for field in DECLARING_CATEGORY)}


def trials() -> list[tuple[Scene, tuple[str, ...]]]:
    """Each trial's scene and the types it copies."""
    found: list[tuple[Scene, tuple[str, ...]]] = []
    seen: set[str] = set()
    for trial in TRIALS:
        scene = trial.scene()
        kinds = trial.kinds
        if len(kinds) == 0:
            kinds = tuple(sorted({item["type"] for item in scene.design["components"]} - (seen - declaring())))
        assert len(kinds) > 0
        seen.update(kinds)
        found.append((scene, kinds))
    return found


def copies(folder: Path, only: Collection[str] | None = None) -> Iterator[tuple[str, str]]:
    """Each trial's copies as (type, "" or why the copy did not run as the type it copies), of the types `only` where
    given."""
    for number, (scene, kinds) in enumerate(trials()):
        tried = [kind for kind in kinds if only is None or kind in only]
        if len(tried) == 0:
            continue
        shipped = outcome(scene, default_registry(), folder / str(number) / "shipped", wired=True)
        for kind in tried:
            place = folder / str(number) / kind
            registry, changed = copied(kind, scene, place / "catalog")
            why = ""
            try:
                if outcome(changed, registry, place, wired=True) != shipped:
                    why = "another result"
            except RefusedError as error:
                why = str(error)
            yield kind, why


# ===== LIB-008 ==============================================================


@pytest.mark.req("LIB-008")
def test_every_shipped_type_and_every_target_field_and_form_it_declares_is_tried() -> None:
    """A type, or a declaration of one, added to the shipped ones is in no trial until one is written for it."""
    tried: set[str] = set()
    used: set[tuple[str, str]] = set()
    for scene, kinds in trials():
        tried.update(kinds)
        for item in scene.design["components"]:
            if item["type"] in kinds:
                used.update((item["type"], name) for name in item.get("senses", {}))
                used.update((item["type"], name) for name in ("acts_on",) if name in item)
    registry = default_registry()
    assert tried == set(registry.type_names())
    declared: set[tuple[str, str]] = set()
    for name in declaring():
        kind = registry.component_type(name)
        if kind.category == "sensor":
            declared.update((name, item) for item in (*kind.sensing().targets, *kind.sensing().fields()))
        if kind.acts_on is not None:
            declared.add((name, "acts_on"))
    assert len(declared) > 0
    assert sorted(declared - used) == []


@pytest.mark.req("LIB-008", "DES-043")
def test_lib_008(tmp_path: Path) -> None:
    """A built-in component type and a user-added component type shall implement the same plugin interface and shall be
    checked by the same reference tests. One interface: a user's copy of each shipped type, the same declarations,
    plugin and values under another name, gives the neutral model and the wiring of the type it copies, bit for bit but
    for the name itself, in every scene, and the same recording, integrity results and scores in a short run of it (5
    ms, no commands). So a reference test's numbers for the shipped type are the copy's: what a run reads of a type is
    in that model and that wiring, where its name is a label that nothing compares
    (`tests/invariant/test_known_by_built_in.py`)."""
    ran: set[str] = set()
    for kind, why in copies(tmp_path):
        assert why == "", kind
        ran.add(kind)
    assert ran == set(default_registry().type_names())


# ===== Where the code names a type ==========================================

# Every module of `mechsim/` that names a shipped type in a string, and the types it names. A name that is also a
# category (`bearing`, `end_effector`, `payload`, `rope`) is left out: the code means the category. The registry names
# the C++ built-ins, whose names are those of the shipped types on them; the slow path's three names label its own error
# messages, and `validate` calls a brake and a watchdog that; every other name is a transmission form's, which the
# shipped type of that form carries as well. `tests/invariant/test_known_by_built_in.py` finds what compares a type
# with one.
FORM_NAMES = set(get_args(TransmissionForm))
PLACES: dict[str, set[str]] = {
    "builder/physics.py": {"belt_pulley", "gear_pair"},
    "builder/preflight.py": {*FORM_NAMES, "brake", "watchdog"},
    "library/registry.py": {*BUILT_INS, *FORM_NAMES},
    "library/schema.py": FORM_NAMES,
    "library/slow_path/sensors.py": {"incremental_encoder", "limit_switch", "load_cell"},
    "physics/neutral.py": FORM_NAMES,
    "testing/core_wiring.py": FORM_NAMES,
}


def places() -> dict[str, set[str]]:
    names = set(default_registry().type_names()) - set(get_args(Category))
    found: dict[str, set[str]] = {}
    for path in sorted((ROOT / "mechsim").rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        held = {node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and node.value in names}
        if len(held) > 0:
            found[path.relative_to(ROOT / "mechsim").as_posix()] = held
    return found


@pytest.mark.req("LIB-008")
def test_the_code_names_a_shipped_type_in_no_other_place() -> None:
    assert places() == PLACES
