"""Every shipped component type copied under a user's name, the same plugin, tiers and values, in place of the shipped
one (LIB-008). A copy that reached the simulator through one interface would run as the
type it copies; `REFUSED` is what does not, by what refuses it. Each type is tried in every scene that uses it, and once
per `senses` target or field that belongs to a type."""

from __future__ import annotations

import ast
import json
from collections.abc import Callable, Collection, Iterator
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, get_args

import pytest
from ruamel.yaml import YAML

from mechsim.design.schema import ACTS_ON_TYPES, SENSES_FIELDS, SENSES_REQUIRED, SENSES_TARGETS, Design
from mechsim.library.registry import BUILT_INS, Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, Category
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


def copied(kind: str, scene: Scene, folder: Path) -> tuple[Registry, Scene]:
    """The shipped catalog with a user's copy of `kind` and its parts beside it, and the scene on the copy: each
    instance of the type and each reference to one of its parts, wherever the data names one."""
    (file,) = [path for path in CATALOG_DIR.glob("*.yaml") if kind in {item["name"] for item in _load(path)["types"]}]
    data = _load(file)
    names = {item["name"]: f"{USER}{item['name']}" for item in data["parts"] if item["type"] == kind}
    if kind == "fastener_grade":
        names = {"iso898_8_8_m5": "iso898_9_9_m5"}
    types = [{**item, "name": f"{USER}{kind}"} for item in data["types"] if item["name"] == kind]
    parts = [
        {**item, "type": f"{USER}{kind}", "name": names[item["name"]]}
        for item in data["parts"]
        if item["name"] in names
    ]
    folder.mkdir(parents=True)
    (folder / "user.yaml").write_text(json.dumps({"types": types, "parts": parts}), encoding="utf-8")
    registry = load_registry(CATALOG_DIR, folder)

    def swap(value: Any, key: str = "") -> Any:
        if isinstance(value, dict):
            return {name: swap(item, name) for name, item in value.items()}
        if isinstance(value, list):
            return [swap(item) for item in value]
        if key == "type" and value == kind:
            return f"{USER}{kind}"
        if key == "part":
            return names.get(value, value)
        if key == "grade" and value == "8.8" and kind == "fastener_grade":
            return "9.9"
        return value

    changed = Scene(swap(scene.design), scene.case, swap(scene.integrity))
    assert changed != scene, f"the scene uses no {kind}"
    return registry, changed


def outcome(scene: Scene, registry: Registry, folder: Path) -> str:
    """What a run of the scene gives: its neutral model, recorded series, integrity, scores and report lines."""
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
        physics: Any = built
        held.append(physics.physics)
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
    """A scene and the types copied in it: those given, else every type its components use that no earlier trial
    copied."""

    scene: Callable[[], Scene]
    kinds: tuple[str, ...] = ()


TRIALS = (
    Trial(gantry, ("bearing", "rope")),
    Trial(gantry),
    Trial(arm),
    Trial(lead_screw),
    Trial(_mounted("hook", "hook_5kg_generic")),
    Trial(_mounted("payload", "payload_2kg_generic")),
    Trial(flexible_beam, ("flexible_beam",)),
    Trial(fastener_grade, ("fastener_grade",)),
    Trial(_sensing(arm, "incremental_encoder", reversed=True), ("incremental_encoder",)),
    Trial(_sensing(gantry, "linear_encoder", reversed=True), ("linear_encoder",)),
    Trial(_sensing(gantry, "load_cell", joint="lift_axis"), ("load_cell",)),
    Trial(weighed_payload("payload"), ("load_cell",)),
)


def trials() -> list[tuple[Scene, tuple[str, ...]]]:
    """Each trial's scene and the types it copies."""
    found: list[tuple[Scene, tuple[str, ...]]] = []
    seen: set[str] = set()
    for trial in TRIALS:
        scene = trial.scene()
        kinds = trial.kinds
        if len(kinds) == 0:
            kinds = tuple(sorted({item["type"] for item in scene.design["components"]} - seen))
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
        shipped = outcome(scene, default_registry(), folder / str(number) / "shipped")
        for kind in tried:
            place = folder / str(number) / kind
            registry, changed = copied(kind, scene, place / "catalog")
            why = ""
            try:
                if outcome(changed, registry, place) != shipped:
                    why = "another result"
            except RefusedError as error:
                why = str(error)
            yield kind, why


# What refuses a copy, by the words it says so in, and the shipped types whose copies it refuses.
#
# - "design": the design does not load. `mechsim/design/schema.py` gives `senses` its targets and fields
#   (`SENSES_TARGETS`, `SENSES_FIELDS`, `SENSES_REQUIRED`) and `acts_on` (`ACTS_ON_TYPES`) by the type's name; the two
#   encoders only when an instance sets `reversed`.
# - "transmission": `mechsim/builder/physics.py` (`TRANSMISSION_TYPES`) and the neutral model's three transmission
#   types (`mechsim/physics/neutral.py`).
REASONS = {
    "design": "the design does not load",
    "transmission": "has no neutral transmission model",
}
REFUSED: dict[str, set[str]] = {
    "design": {
        "brake",
        "incremental_encoder",
        "limit_switch",
        "linear_encoder",
        "load_cell",
        "rotary_limit_switch",
        "serial_imu",
    },
    "transmission": {"belt_pulley", "gear_pair", "lead_screw"},
}
RAN = {
    "bearing",
    "end_effector",
    "estop_relay",
    "fastener_grade",
    "flexible_beam",
    "hook",
    "incremental_encoder",
    "linear_encoder",
    "load_cell",
    "load_cell_amplifier",
    "payload",
    "power_supply",
    "rope",
    "step_dir_driver",
    "stepper_behavioral",
    "uart_link",
    "watchdog",
}


def reason(why: str) -> str:
    for name, words in REASONS.items():
        if words in why:
            return name
    return why


@pytest.mark.req("LIB-008")
def test_every_shipped_type_and_every_field_tied_to_a_types_name_is_tried() -> None:
    """A type or a by-name field added to the shipped ones is in no trial until one is written for it."""
    tried: set[str] = set()
    fields: set[tuple[str, str]] = set()
    for scene, kinds in trials():
        tried.update(kinds)
        for item in scene.design["components"]:
            if item["type"] in kinds:
                fields.update((item["type"], name) for name in item.get("senses", {}))
                if "acts_on" in item:
                    fields.add((item["type"], "acts_on"))
    assert tried == set(default_registry().type_names())
    tied = {
        (kind, name)
        for table in (SENSES_TARGETS, SENSES_FIELDS, SENSES_REQUIRED)
        for kind in table
        for name in table[kind]
    }
    tied.update((kind, "acts_on") for kind in ACTS_ON_TYPES)
    assert len(tied) > 0
    assert sorted(tied - fields) == []


@pytest.mark.req("LIB-008")
def test_a_users_copy_is_refused_for_exactly_the_types_known_by_name(tmp_path: Path) -> None:
    """The others run as the type they copy, the two encoders unless `reversed` is set and the load cell where it senses
    a joint; of `end_effector`, `hook` and `payload` a run reads nothing."""
    refused: dict[str, set[str]] = {name: set() for name in REASONS}
    ran: set[str] = set()
    for kind, why in copies(tmp_path):
        if why == "":
            ran.add(kind)
        else:
            refused.setdefault(reason(why), set()).add(kind)
    assert refused == REFUSED
    assert ran == RAN


@pytest.mark.req("LIB-008")
def test_a_copy_the_designs_tables_know_runs_in_the_signal_layer_as_the_type_it_copies(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """What stops the copies refused by "design" is the design's own tables alone: told the user's name there, each
    runs, its model found by the C++ built-in it declares."""
    for table in (SENSES_TARGETS, SENSES_FIELDS, SENSES_REQUIRED):
        for kind in REFUSED["design"] & set(table):
            monkeypatch.setitem(table, f"{USER}{kind}", table[kind])  # type: ignore[arg-type]
    monkeypatch.setattr(
        "mechsim.design.schema.ACTS_ON_TYPES", (*ACTS_ON_TYPES, *(f"{USER}{kind}" for kind in ACTS_ON_TYPES))
    )
    tried = list(copies(tmp_path, REFUSED["design"]))
    assert {kind for kind, _ in tried} == REFUSED["design"]
    assert [(kind, why) for kind, why in tried if why != ""] == []


@pytest.mark.req("LIB-008")
@pytest.mark.xfail(strict=True, reason="a user's copy of the types of REFUSED does not run", raises=AssertionError)
def test_lib_008(tmp_path: Path) -> None:
    """A built-in component type and a user-added component type shall implement the same plugin interface and shall be
    checked by the same reference tests. With one interface a user's copy of a shipped type, the same plugin and values
    under another name, runs as the type it copies; it does not for the types of `REFUSED`, and this stops at the
    first. No reference test takes a user's type."""
    for kind, why in copies(tmp_path):
        assert why == "", kind


# ===== Where the code names a type ==========================================

# Every module of `mechsim/` that names a shipped type in a string, and the types it names. A name that is also a
# category (`bearing`, `end_effector`, `payload`, `rope`) is left out: the code means the category. The registry names
# the C++ built-ins, whose names are those of the shipped types on them, and `validate`'s checks go by those and word
# their advice with them; the slow path's three names label its own error messages. What compares a type with one is
# `tests/invariant/test_known_by_built_in.py`.
PLACES: dict[str, set[str]] = {
    "builder/preflight.py": {
        "belt_pulley",
        "brake",
        "estop_relay",
        "gear_pair",
        "incremental_encoder",
        "lead_screw",
        "limit_switch",
        "load_cell",
        "load_cell_amplifier",
        "power_supply",
        "serial_imu",
        "step_dir_driver",
        "stepper_behavioral",
        "uart_link",
        "watchdog",
    },
    "builder/physics.py": REFUSED["transmission"],
    "design/schema.py": REFUSED["design"],
    "library/registry.py": set(BUILT_INS),
    "library/slow_path/sensors.py": {"incremental_encoder", "limit_switch", "load_cell"},
    "physics/neutral.py": REFUSED["transmission"],
    "testing/core_wiring.py": REFUSED["transmission"],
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
