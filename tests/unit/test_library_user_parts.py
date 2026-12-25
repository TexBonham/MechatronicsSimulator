"""A user's own catalog file: parts of the shipped types beside types of their own (LIB-007), read against the run's
catalog wherever a run looks a part up, and what a type on a C++ built-in must have (LIB-008).

A user's part is held to the one thing that says what it should do: the same run with the shipped file edited to the
same value, which is how such a part had to be made before, and for a component the same value given to the shipped
part by `instance:` (LIB-016). Runs are compared bit for bit."""

from __future__ import annotations

import itertools
import json
import shutil
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from mechsim import _core as core
from mechsim.cli import main
from mechsim.facade.files import validate_file
from mechsim.facade.service import Facade, FacadeServices
from mechsim.integrity.config import BreakingRating, load_config
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.service import rules_for_build
from mechsim.integrity.tier1 import Tier1Service, breaking_load
from mechsim.library.registry import (
    BUILT_INS,
    LIMIT_SWITCH,
    STEPPER,
    UART_LINK,
    Registry,
    RegistryError,
    default_registry,
    load_registry,
)
from mechsim.library.schema import CATALOG_DIR, CatalogError, CatalogPart, ComponentType, PartEntry
from mechsim.testing.core_driver import core_builder, core_services
from mechsim.testing.core_wiring import (
    DRIVER_TO_MOTOR,
    WiringError,
    built_in_values,
    component_parameters,
    joint_places,
    tier_approximations,
)
from mechsim.testing.runner import prepare, run_case, stepper_drives
from mechsim.testing.schema import ROOT
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_library_user_copies import (
    USER,
    RefusedError,
    Scene,
    _load,
    _mounted,
    arm,
    copied,
    fastener_grade,
    flexible_beam,
    gantry,
    outcome,
)

A3 = ROOT / "test_cases" / "arm" / "A3.yaml"
DESIGNS = ROOT / "designs"


def catalog_of(kind: str) -> dict[str, Any]:
    """The shipped catalog file that states `kind`, as plain data."""
    for path in sorted(CATALOG_DIR.glob("*.yaml")):
        data: dict[str, Any] = _load(path)
        if kind in {item["name"] for item in data["types"]}:
            return data
    raise AssertionError(kind)


def write(path: Path, types: list[Any], parts: list[Any]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"types": types, "parts": parts}), encoding="utf-8")
    return path


def user_part(part: str, **values: str) -> dict[str, Any]:
    """The shipped part under a user's name with `values` in place of its own."""
    kind = default_registry().part(part).type
    (entry,) = [item for item in catalog_of(kind)["parts"] if item["name"] == part]
    return {**entry, "name": f"{USER}{part}", "values": {**entry["values"], **values}}


# ===== Loading ==============================================================


@pytest.mark.req("LIB-007")
def test_a_file_of_parts_alone_adds_a_part_of_every_shipped_type(tmp_path: Path) -> None:
    shipped = default_registry()
    first: dict[str, str] = {}
    for name in shipped.part_names():
        first.setdefault(shipped.part(name).type, name)
    assert set(first) == set(shipped.type_names())
    write(tmp_path / "mine.yaml", [], [user_part(name) for name in first.values()])
    registry = load_registry(CATALOG_DIR, tmp_path)
    assert registry.type_names() == shipped.type_names()
    assert set(registry.part_names()) - set(shipped.part_names()) == {f"{USER}{name}" for name in first.values()}
    for name in first.values():
        mine = registry.part(f"{USER}{name}")
        assert mine == shipped.part(name).model_copy(update={"name": mine.name})
        assert registry.part(name) == shipped.part(name)


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize("names", [("a", "b"), ("b", "a")])
def test_a_part_finds_its_type_in_any_file_in_any_order(tmp_path: Path, names: tuple[str, str]) -> None:
    """The type in one file of the user's folder and its part in another, which is read before it or after it."""
    data = catalog_of("rope")
    kind = {**data["types"][0], "name": "wire"}
    part = {**user_part("rope_3mm_steel_generic"), "type": "wire"}
    write(tmp_path / f"{names[0]}.yaml", [kind], [])
    write(tmp_path / f"{names[1]}.yaml", [], [part, user_part("nema17_class_generic")])
    registry = load_registry(CATALOG_DIR, tmp_path)
    assert registry.part(f"{USER}rope_3mm_steel_generic").type == "wire"
    assert registry.part(f"{USER}nema17_class_generic").type == "stepper_behavioral"
    for name in names:
        assert validate_file(tmp_path / f"{name}.yaml", DESIGNS) == ("catalog", [])


MOTOR = f"{USER}nema17_class_generic"
MISTAKES: list[tuple[str, Callable[[dict[str, Any]], object], tuple[str, ...]]] = [
    ("a type stated nowhere", lambda part: part.update(type="servo"), (MOTOR, "unknown component type 'servo'")),
    ("a wrong unit", lambda part: part["values"].update(rotor_inertia="3 kg"), (MOTOR, "rotor_inertia", "dimension")),
    ("a value out of bounds", lambda part: part["values"].update(mass="-1 kg"), (MOTOR, "mass", "minimum")),
    ("a value left out", lambda part: part["values"].pop("step_angle"), (MOTOR, "step_angle")),
    ("a name already taken", lambda part: part.update(name="nema17_class_generic"), ("nema17_class_generic", "dupl")),
]


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize(("mistake", "make", "said"), MISTAKES, ids=[item[0] for item in MISTAKES])
def test_a_mistake_in_a_users_part_is_an_error_with_the_file_and_the_part(
    tmp_path: Path, mistake: str, make: Callable[[dict[str, Any]], object], said: tuple[str, ...]
) -> None:
    part = user_part("nema17_class_generic")
    make(part)
    path = write(tmp_path / "mine.yaml", [], [user_part("nema23_class_generic"), part])
    with pytest.raises((RegistryError, CatalogError)) as raised:
        load_registry(CATALOG_DIR, tmp_path)
    kind, errors = validate_file(path, DESIGNS)
    assert kind == "catalog"
    assert len(errors) == 1
    for text in (str(raised.value), errors[0]):
        for words in (str(path), *said):
            assert words in text, (mistake, text)


@pytest.mark.req("LIB-007", "LIB-034", "FAC-010")
def test_a_refused_parts_file_is_told_one_line_an_error_in_the_files_words(tmp_path: Path) -> None:
    """The file, then the sentence: no word of the program that read it. Two errors of the form are two lines, and what
    a torque curve lacks is told with the part's own value."""
    path = tmp_path / "mine.yaml"
    curve = [{"speed": "60 rpm", "torque": "0.38 N*m"}, {"speed": "300 rpm", "torque": "0.3 N*m"}]
    part = {**user_part("nema17_class_generic", holding_torque="0.41 N*m"), "torque_speed_curve": curve}
    write(path, [], [part])
    lines = [
        f"{path}: part {MOTOR!r}: torque_speed_curve must start at speed 0: add {{speed: 0 rpm, torque: 0.41 N*m}} "
        "before its first point, the torque there being the part's holding_torque"
    ]
    assert validate_file(path, DESIGNS) == ("catalog", ["\n".join(lines)])
    first = {"speed": "0 rpm", "torque": "0.41 N*m"}
    write(path, [], [{**part, "torque_speed_curve": [first, *curve]}])
    assert validate_file(path, DESIGNS) == ("catalog", [])
    write(path, [], [{**part, "colour": "red", "tier": 1}])
    with pytest.raises(CatalogError) as raised:
        load_registry(CATALOG_DIR, tmp_path)
    fields = "description, frame_device, load_factor_table, name, placeholders, serial_device, source, tier"
    assert str(raised.value).splitlines() == [
        f"{path}: parts.0.tier: Input should be a valid string",
        f"{path}: parts.0.colour: no such field; here: {fields}, torque_speed_curve, type, values",
    ]
    write(path, [], [user_part("nema17_class_generic", mass="0.3 N", rotor_inertia="3 kg")])
    _, told = validate_file(path, DESIGNS)
    assert len(told) == 2
    for line, name in zip(told, ("mass", "rotor_inertia"), strict=True):
        assert line.startswith(f"{path}: part {MOTOR!r} parameter {name!r} expects dimension [mass]"), line
        for noise in ("validation error", "Value error", "input_value", "pydantic"):
            assert noise not in line
    with pytest.raises(RegistryError) as refused:
        default_registry().resolve_part("nema17_class_generic", {"mass": "0.3 N"})
    assert str(refused.value).startswith("part 'nema17_class_generic': parameter 'mass' expects dimension [mass]: ")


@pytest.mark.req("LIB-007", "FAC-010")
def test_every_wrong_part_of_a_file_and_every_wrong_value_of_a_part_is_told(tmp_path: Path) -> None:
    """In the file's order, a line each, none told for another's sake; beside a part whose form is wrong the others are
    told, and what can be read of that part: the value, field or part left out is not said to be missing."""
    path = tmp_path / "mine.yaml"
    curve = [{"speed": "60 rpm", "torque": "0.38 N*m"}, {"speed": "300 rpm", "torque": "0.3 N*m"}]
    motor = {**user_part("nema17_class_generic", mass="1 m", color="red"), "torque_speed_curve": curve}
    gear = user_part("gear_pair_generic_20to1", efficiency="1.5")
    hook = {**user_part("hook_generic"), "type": "hok"}
    bearing = user_part("ooznest_vslot_wheel_625_2rs", static_factor="1 N")
    heads = [
        f"part {MOTOR!r} parameter 'mass' expects dimension [mass]: ",
        f"part {MOTOR!r} sets unknown parameter 'color' of type 'stepper_behavioral'",
        f"part {MOTOR!r}: torque_speed_curve must start at speed 0: ",
        "part 'user_gear_pair_generic_20to1' parameter 'efficiency' value 1.5 above maximum 1.0",
        "part 'user_hook_generic' references unknown component type 'hok'",
        "part 'user_ooznest_vslot_wheel_625_2rs' parameter 'static_factor' expects dimension",
    ]

    def told(parts: list[Any], types: list[Any] | None = None) -> list[str]:
        write(path, types or [], parts)
        kind, lines = validate_file(path, DESIGNS)
        assert kind == "catalog"
        assert all(line.startswith(f"{path}: ") for line in lines), lines
        return [line.removeprefix(f"{path}: ") for line in lines]

    def begin(lines: list[str], wanted: list[str]) -> bool:
        return len(lines) == len(wanted) and all(a.startswith(b) for a, b in zip(lines, wanted, strict=True))

    lines = told([motor, gear, hook, bearing])
    assert begin(lines, heads), lines
    twice = told([motor, motor, gear, gear])
    assert twice[:2] == [
        f"duplicate catalog part {MOTOR!r}",
        "duplicate catalog part 'user_gear_pair_generic_20to1'",
    ]
    fast = [{"speed": "300 kg", "torque": "0.38 N*m"}, curve[1]]
    beside = told([{**motor, "finish": "black", "torque_speed_curve": fast}, gear, hook, bearing, "none"])
    assert begin(beside[3:], [heads[0], heads[1], *heads[3:]]), beside
    assert [line.partition(": ")[0] for line in beside[:3]] == [
        "parts.0.torque_speed_curve.0.speed",
        "parts.0.finish",
        "parts.4",
    ]
    part = {**gear, "values": {**gear["values"], "ratio": 20}}
    lines = told([part])
    rest = [line for line in lines if not line.startswith("parts.0.values.ratio.")]
    assert len(rest) < len(lines)
    assert begin(rest, [heads[3]]), rest
    wrong_type = {**catalog_of("rope")["types"][0], "name": "wire", "colour": "red"}
    named = {**hook, "type": "wire"}
    lines = told([gear, named], [wrong_type])
    assert lines[0].startswith("types.0.colour: no such field; ")
    assert begin(lines[1:], [heads[3]]), "a type of this file that cannot be read is not unknown"


@pytest.mark.req("LIB-007")
def test_a_file_that_states_nothing_or_a_type_already_taken_is_refused(tmp_path: Path) -> None:
    write(tmp_path / "empty" / "mine.yaml", [], [])
    with pytest.raises(CatalogError, match=r"mine\.yaml: a catalog file states at least one type or part$"):
        load_registry(CATALOG_DIR, tmp_path / "empty")
    path = write(tmp_path / "taken" / "mine.yaml", catalog_of("rope")["types"], [])
    with pytest.raises(RegistryError, match=r"duplicate component type 'rope' in .*rope\.yaml and .*mine\.yaml"):
        load_registry(CATALOG_DIR, tmp_path / "taken")
    ((message,), kind) = reversed(validate_file(path, DESIGNS))
    assert kind == "catalog"
    assert "duplicate component type 'rope'" in message


MINE = user_part("nema17_class_generic")


def wire_type() -> dict[str, Any]:
    return {**catalog_of("rope")["types"][0], "name": "wire"}


def wire_part(name: str) -> dict[str, Any]:
    return {**user_part("rope_3mm_steel_generic"), "type": "wire", "name": name}


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize(
    ("contents", "said"),
    [
        (([], [MINE]), f"duplicate catalog part '{MINE['name']}' in "),
        (([wire_type()], []), "duplicate component type 'wire' in "),
    ],
    ids=["part", "type"],
)
def test_a_name_two_files_of_a_folder_state_is_refused_for_each_of_them_as_the_folder_is(
    tmp_path: Path, contents: tuple[list[Any], list[Any]], said: str
) -> None:
    first = write(tmp_path / "a.yaml", *contents)
    second = write(tmp_path / "b.yaml", *contents)
    with pytest.raises(RegistryError) as raised:
        load_registry(CATALOG_DIR, tmp_path)
    assert str(raised.value) == f"{said}{first} and {second}"
    assert validate_file(first, DESIGNS) == ("catalog", [f"{said}{second} and {first}"])
    assert validate_file(second, DESIGNS) == ("catalog", [f"{said}{first} and {second}"])


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize(
    ("text", "said"),
    [("types: [", "YAML parse error"), (json.dumps({"types": [{"name": "wire"}], "parts": []}), "types.0.version")],
    ids=["no YAML", "no whole type"],
)
def test_a_file_beside_it_that_cannot_be_read_is_named_when_a_type_is_missing(
    tmp_path: Path, text: str, said: str
) -> None:
    """The file that states the type is at fault, not the one asked about, whose error alone would say that no file
    states it. A part whose type is known, and one that is wrong otherwise, say nothing of the file beside it."""
    beside = tmp_path / "types.yaml"
    beside.write_text(text, encoding="utf-8")
    path = write(tmp_path / "mine.yaml", [], [wire_part("my_wire")])
    message = "\n".join(validate_file(path, DESIGNS)[1])
    assert "part 'my_wire' references unknown component type 'wire'" in message
    assert str(beside) in message
    assert said in message
    write(path, [], [MINE])
    assert validate_file(path, DESIGNS) == ("catalog", [])
    write(path, [], [user_part("nema17_class_generic", mass="1 m")])
    ((message,), _) = reversed(validate_file(path, DESIGNS))
    assert "mass" in message
    assert str(beside) not in message
    write(beside, [wire_type()], [])
    write(path, [], [wire_part("my_wire")])
    assert validate_file(path, DESIGNS) == ("catalog", [])


FOLDERS: dict[str, tuple[bool, dict[str, tuple[list[Any], list[Any]]]]] = {
    "one file": (True, {"a": ([wire_type()], [wire_part("w1"), MINE])}),
    "a type in the later file": (True, {"a": ([], [wire_part("w1")]), "b": ([wire_type()], [])}),
    "two that need each other": (
        True,
        {
            "a": ([wire_type()], [{**wire_part("s1"), "type": "strand"}]),
            "b": ([{**wire_type(), "name": "strand"}], [wire_part("w1")]),
        },
    ),
    "a part twice": (False, {"a": ([], [MINE]), "b": ([wire_type()], [wire_part("w1"), MINE])}),
    "a type twice": (False, {"a": ([wire_type()], [wire_part("w1")]), "b": ([wire_type()], [])}),
    "a shipped type again": (False, {"a": (catalog_of("rope")["types"], []), "b": ([], [MINE])}),
    "a type nowhere": (False, {"a": ([], [MINE]), "b": ([], [wire_part("w1")])}),
    "a broken type": (False, {"a": ([{"name": "wire"}], []), "b": ([], [wire_part("w1")])}),
    "nothing": (False, {"a": ([], []), "b": ([], [MINE])}),
}


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize("name", sorted(FOLDERS))
def test_a_folder_loads_when_and_only_when_each_of_its_files_validates(tmp_path: Path, name: str) -> None:
    loads, files = FOLDERS[name]
    paths = [write(tmp_path / f"{file}.yaml", *contents) for file, contents in files.items()]
    errors = [error for path in paths for error in validate_file(path, DESIGNS)[1]]
    assert (len(errors) == 0) == loads, errors
    if loads:
        load_registry(CATALOG_DIR, tmp_path)
    else:
        with pytest.raises((RegistryError, CatalogError)):
            load_registry(CATALOG_DIR, tmp_path)


@pytest.mark.req("LIB-007")
def test_a_name_taken_in_a_registry_that_knows_no_files_is_an_error_that_says_so(tmp_path: Path) -> None:
    shipped = default_registry()
    kinds = {name: shipped.component_type(name) for name in shipped.type_names()}
    entries = {MINE["name"]: PartEntry.model_validate(MINE)}
    bare = Registry(kinds, entries, {MINE["name"]: CatalogPart.resolve(entries[MINE["name"]], kinds[MINE["type"]])})
    services = core_services(DESIGNS, bare)
    where = "in the catalog (the file it came from is not known) and"
    part = write(tmp_path / "part" / "mine.yaml", [], [MINE])
    kind = write(tmp_path / "type" / "mine.yaml", catalog_of("rope")["types"], [])
    for path, said in (
        (part, f"duplicate catalog part '{MINE['name']}' {where} {part}"),
        (kind, f"duplicate component type 'rope' {where} {kind}"),
    ):
        with pytest.raises(RegistryError) as raised:
            bare.joined([path])
        assert str(raised.value) == said
        assert validate_file(path, DESIGNS, services) == ("catalog", [said])


@pytest.mark.req("LIB-007")
def test_validate_takes_a_file_of_parts_and_every_shipped_file(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """A shipped file is held against the others and not against itself; another file of the folder that is no catalog
    file, or a broken one, does not count against the file asked about."""
    path = write(tmp_path / "mine.yaml", [], [user_part("nema17_class_generic")])
    (tmp_path / "broken.yaml").write_text("types: [", encoding="utf-8")
    write(tmp_path / "wrong.yaml", [{"name": "x"}], [])
    shutil.copy(DESIGNS / "arm" / "design.yaml", tmp_path / "design.yaml")
    assert main(["validate", str(path)]) == 0
    capsys.readouterr()
    for shipped in sorted(CATALOG_DIR.glob("*.yaml")):
        assert validate_file(shipped, DESIGNS) == ("catalog", [])
    user = core_services(DESIGNS, load_registry(CATALOG_DIR, write(tmp_path / "own" / "o.yaml", [], [MINE]).parent))
    assert validate_file(tmp_path / "own" / "o.yaml", DESIGNS, user) == ("catalog", [])
    again = write(tmp_path / "again.yaml", [], [MINE])
    ((message,), _) = reversed(validate_file(again, DESIGNS, user))
    assert "duplicate catalog part" in message


# ===== Runs =================================================================


def with_part(scene: Scene, part: str) -> Scene:
    """The scene on the user's part wherever it names the shipped one."""

    def swap(value: Any) -> Any:
        if isinstance(value, dict):
            return {name: swap(item) for name, item in value.items()}
        if isinstance(value, list):
            return [swap(item) for item in value]
        if value == part:
            return f"{USER}{part}"
        return value

    changed = replace(scene, design=swap(scene.design))
    assert changed != scene, part
    return changed


def edited_catalog(folder: Path, part: str, values: dict[str, str]) -> Registry:
    """The shipped catalog with its own part edited, in a copy of the folder."""
    shutil.copytree(CATALOG_DIR, folder)
    for path in sorted(folder.glob("*.yaml")):
        data = _load(path)
        for item in data["parts"]:
            if item["name"] == part:
                item["values"].update(values)
                path.write_text(json.dumps(data), encoding="utf-8")
                return load_registry(folder)
    raise AssertionError(part)


def _until(scene: Scene, end: str, commands: list[Any]) -> Scene:
    return replace(scene, case={**scene.case, "end": {"at": end, "max_duration": end}, "commands": commands})


def homing() -> Scene:
    """The arm sent home, long enough for its drivers to step."""
    return _until(arm(), "300 ms", [{"at": "0 s", "message": "home"}])


def weighing() -> Scene:
    """The gantry long enough for its amplifier's first sample to arrive."""
    return _until(gantry(), "20 ms", [])


# One part per category that has parts, with one value changed, in a scene on the shipped part. Of a tool only the
# rating check reads anything (INT-039), which these scenes do not list, and of a payload type a run reads nothing, so
# there the change shows nowhere.
CHANGED: dict[str, tuple[Callable[[], Scene], str, dict[str, str]]] = {
    "actuator": (arm, "stepperonline_23hs22_2804s", {"rotor_inertia": "60 g*cm^2"}),
    "bearing": (gantry, "ooznest_vslot_wheel_625_2rs", {"static_load_rating": "400 N"}),
    "body": (flexible_beam, "steel_bar_10mm_1m", {"density": "7000 kg/m^3"}),
    "driver": (homing, "step_dir_driver_generic", {"microsteps": "8"}),
    "front_end": (weighing, "avia_hx711_class", {"offset": "10 mV"}),
    "power": (gantry, "psu_24v_10a_generic", {"output_voltage": "22 V"}),
    "rope": (gantry, "rope_1_16in_7x19_304", {"breaking_tension": "1 kN", "end_fitting_mass": "2 g"}),
    "safety": (gantry, "brake_24v_generic", {"brake_torque": "0.001 N*m"}),
    "sensor": (arm, "encoder_600ppr_generic", {"noise": "1 deg"}),
    "transmission": (arm, "gear_pair_generic_20to1", {"stiffness": "1500 N*m/rad"}),
}
UNREAD: dict[str, tuple[Callable[[], Scene], str, dict[str, str]]] = {
    "end_effector": (_mounted("hook", "hook_5kg_generic"), "hook_5kg_generic", {"capacity": "3 kg"}),
    "payload": (_mounted("payload", "payload_2kg_generic"), "payload_2kg_generic", {"edge": "0.2 m"}),
}


@pytest.mark.req("LIB-007")
def test_every_category_that_has_parts_is_run_with_a_users_part() -> None:
    shipped = default_registry()
    tried = {**CHANGED, **UNREAD}
    assert {shipped.component_type(shipped.part(part).type).category for _, part, _ in tried.values()} == set(tried)
    held = {shipped.component_type(shipped.part(name).type).category for name in shipped.part_names()}
    assert set(tried) == held - {"fastener"}


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize("category", sorted({**CHANGED, **UNREAD}))
def test_a_users_part_of_a_shipped_type_runs_as_the_shipped_part_edited_to_its_values(
    tmp_path: Path, category: str
) -> None:
    make, part, values = {**CHANGED, **UNREAD}[category]
    scene = make()
    write(tmp_path / "user" / "mine.yaml", [], [user_part(part, **values)])
    mine = outcome(with_part(scene, part), load_registry(CATALOG_DIR, tmp_path / "user"), tmp_path / "mine")
    assert mine == outcome(scene, edited_catalog(tmp_path / "edited", part, values), tmp_path / "as_edited")
    unchanged = outcome(scene, default_registry(), tmp_path / "shipped")
    assert (mine == unchanged) == (category in UNREAD)


@pytest.mark.req("LIB-007")
def test_a_users_fastener_grade_rates_a_mount_as_the_shipped_part_edited(tmp_path: Path) -> None:
    """A fastener is named by its class and size, so the user's is a class the shipped table does not have."""
    values = {"proof_load": "8 kN"}
    write(tmp_path / "user" / "mine.yaml", [], [{**user_part("iso898_8_8_m5", **values), "name": "iso898_9_9_m5"}])
    registry = load_registry(CATALOG_DIR, tmp_path / "user")
    scene = fastener_grade()
    named = replace(scene, integrity=json.loads(json.dumps(scene.integrity).replace('"8.8"', '"9.9"')))
    with pytest.raises(RefusedError, match=r"no fastener grade '9\.9' in size 'M5'"):
        outcome(named, default_registry(), tmp_path / "none")
    mine = outcome(named, registry, tmp_path / "mine")
    assert mine == outcome(scene, edited_catalog(tmp_path / "edited", "iso898_8_8_m5", values), tmp_path / "as_edited")
    assert "8000.0" in mine


@pytest.mark.req("LIB-007", "INT-030", "INT-038")
def test_the_breaking_load_the_rules_and_the_tier_1_party_read_the_runs_catalog(tmp_path: Path) -> None:
    write(
        tmp_path / "user" / "mine.yaml",
        [],
        [{**user_part("iso898_8_8_m5", ultimate_load="9 kN"), "name": "iso898_9_9_m5"}],
    )
    registry = load_registry(CATALOG_DIR, tmp_path / "user")
    entry = BreakingRating(grade="9.9", size="M5", count=2)
    assert breaking_load("mount", entry, registry) == 18000.0
    with pytest.raises(IntegrityError, match=r"fastener break 'mount': no fastener grade '9\.9'"):
        breaking_load("mount", entry)
    folder = tmp_path / "designs" / "arm"
    folder.mkdir(parents=True)
    grades = {"mount": {"grade": "9.9", "size": "M5"}}
    checks = [{"check": "fastener", "parameters": {"grades": grades}}]
    (folder / "integrity.yaml").write_text(json.dumps({"schema_version": 1, "checks": checks}), encoding="utf-8")
    assert load_config(folder / "integrity.yaml", registry).checks[0].parameters.ratings == {"mount": 8230.0}
    with pytest.raises(IntegrityError, match=r"integrity\.yaml: .*grades\.mount: no fastener grade '9\.9'"):
        load_config(folder / "integrity.yaml")
    built = core_builder(prepare(A3).design)
    # The arm's own folder has no integrity file; this one is asked for by the designs root.
    assert rules_for_build(built, tmp_path / "designs", registry) is None
    config = Tier1Service(design_dir=lambda design: folder, registry=registry).configuration(built)
    assert config is not None
    assert config.checks[0].parameters.ratings == {"mount": 8230.0}
    with pytest.raises(IntegrityError, match=r"grades\.mount: no fastener grade '9\.9'"):
        rules_for_build(built, tmp_path / "designs")
    with pytest.raises(IntegrityError, match=r"grades\.mount: no fastener grade '9\.9'"):
        Tier1Service(design_dir=lambda design: folder).configuration(built)


@pytest.mark.req("LIB-007", "LIB-016")
@pytest.mark.parametrize(
    ("instance", "parameter", "value"),
    [("shoulder_motor", "rotor_inertia", "60 g*cm^2"), ("shoulder_gear", "stiffness", "1500 N*m/rad")],
)
def test_a_users_part_records_the_same_as_the_shipped_one_with_the_value_given_for_the_run(
    tmp_path: Path, instance: str, parameter: str, value: str
) -> None:
    """The arm's A3 cut to its first steps, with the user's part in the design and with `--set
    instance:<instance>.<parameter>=<value>` on the shipped one: every recorded series bit for bit."""
    scene = arm()
    (found,) = [item for item in scene.design["components"] if item["name"] == instance]
    part = str(found["part"])
    write(tmp_path / "user" / "mine.yaml", [], [user_part(part, **{parameter: value})])
    registry = load_registry(CATALOG_DIR, tmp_path / "user")

    def recorded(name: str, bindings: dict[str, str]) -> dict[str, bytes]:
        """The shipped arm with the instance's part `name` and `bindings`, in a folder of its own."""
        folder = tmp_path / name
        design = json.loads(json.dumps(scene.design))
        for item in design["components"]:
            if item["name"] == instance:
                item["part"] = name
        (folder / "designs" / "arm").mkdir(parents=True)
        (folder / "designs" / "arm" / "design.yaml").write_text(json.dumps(design), encoding="utf-8")
        (folder / "case.yaml").write_text(json.dumps(scene.case), encoding="utf-8")
        services = core_services(folder / "designs", registry)
        driver: Any = services.driver()
        result = run_case(folder / "case.yaml", replace(services, driver=lambda: driver), bindings, None)
        assert result.score.error is None
        return {key: series.values.tobytes() for key, series in driver.recording().recording.series.items()}

    mine = recorded(f"{USER}{part}", {})
    given = recorded(part, {f"instance:{instance}.{parameter}": value})
    assert len(mine) > 0
    assert mine == given


@pytest.mark.req("LIB-007", "DES-058", "FAC-010")
def test_what_validates_with_a_users_part_runs_and_is_archived(tmp_path: Path) -> None:
    """A design file that names the user's motor, its case and an integrity file with the user's fastener grade: each
    validates against the run's catalog, and the case then runs, by its id and with its seed and mode asked for, and is
    archived. With the shipped catalog alone each is refused by the name it does not know."""
    motor, grade = "stepperonline_23hs22_2804s", {**user_part("iso898_8_8_m5"), "name": "iso898_9_9_m5"}
    write(tmp_path / "user" / "mine.yaml", [], [user_part(motor), grade])
    registry = load_registry(CATALOG_DIR, tmp_path / "user")
    scene = with_part(arm(), motor)
    designs = tmp_path / "designs"
    design, integrity, case = designs / "arm" / "design.yaml", designs / "arm" / "integrity.yaml", tmp_path / "A3.yaml"
    checks = [{"check": "fastener", "parameters": {"grades": {"mount": {"grade": "9.9", "size": "M5"}}}}]
    design.parent.mkdir(parents=True)
    design.write_text(json.dumps(scene.design), encoding="utf-8")
    integrity.write_text(json.dumps({"schema_version": 1, "checks": checks}), encoding="utf-8")
    case.write_text(json.dumps({**scene.case, "baseline": None}), encoding="utf-8")
    unknown = {design: "unknown catalog part 'user_", case: "unknown catalog part 'user_", integrity: "'9.9'"}

    for path, words in unknown.items():
        assert validate_file(path, designs, core_services(designs, registry))[1] == [], path
        (line, *_rest) = validate_file(path, designs, core_services(designs))[1]
        assert words in line, path
    integrity.unlink()
    facade = Facade(FacadeServices(runner=core_services(designs, registry), designs_root=designs), tmp_path / "runs")
    assert facade.run_id_of(case, design) == f"A3-seed{scene.case['seed']}"
    done = facade.run_case(case, design, seed=scene.case["seed"], mode=scene.case["controller_mode"])
    assert done.error is None
    assert done.archive is not None
    assert Path(done.archive).is_file()


# ===== What was left out in silence =========================================


@pytest.mark.req("LIB-008")
def test_a_users_operator_link_and_stepper_are_in_the_link_table_and_the_sizing_scores(tmp_path: Path) -> None:
    """A type of another name on the built-in was left out of both without a word: the operator links of the wiring
    table, and the motors whose sizing (SCO-031, SCO-032) a run scores."""
    shipped = core_builder(prepare(A3).design)
    links = shipped.wiring.operator_links
    drives = stepper_drives(shipped)
    assert (len(links), len(drives)) == (1, 2)
    for kind in (UART_LINK, STEPPER, "step_dir_driver"):
        folder = tmp_path / kind
        registry, scene = copied(kind, arm(), folder / "catalog")
        (folder / "designs" / "arm").mkdir(parents=True)
        (folder / "designs" / "arm" / "design.yaml").write_text(json.dumps(scene.design), encoding="utf-8")
        (folder / "case.yaml").write_text(json.dumps(scene.case), encoding="utf-8")
        prepared = prepare(folder / "case.yaml", None, folder / "designs", None, registry)
        built = core_builder(prepared.design, registry=registry)
        assert built.wiring.operator_links == links
        assert [replace(item, part=item.part.removeprefix(USER)) for item in stepper_drives(built)] == list(drives)


# ===== What a type on a built-in must have ==================================


def on_built_in(kind: str) -> tuple[dict[str, Any], dict[str, Any]]:
    """A user's type with everything of the shipped `kind`, and its first part."""
    data = json.loads(json.dumps(catalog_of(kind)))
    (stated,) = [item for item in data["types"] if item["name"] == kind]
    part = next(item for item in data["parts"] if item["type"] == kind)
    return {**stated, "name": "mine"}, {**part, "type": "mine", "name": "mine_1"}


def without_parameter(kind: dict[str, Any], part: dict[str, Any], name: str) -> None:
    kind["parameters"] = [item for item in kind["parameters"] if item["name"] != name]
    for tier in kind["tiers"]:
        tier["parameters"] = [item for item in tier["parameters"] if item != name]
    kind["tiers"] = [tier for tier in kind["tiers"] if len(tier["parameters"]) > 0]
    kind["ratings"]["absolute_maximums"] = [
        item for item in kind["ratings"]["absolute_maximums"] if item["parameter"] != name
    ]
    if kind["ratings"].get("holding_torque") == name:
        del kind["ratings"]["holding_torque"]
    for pin in kind["electrical"]["pins"]:
        for rating in ("voltage_rating", "current_rating"):
            if pin.get(rating) == name:
                del pin[rating]
    part["values"].pop(name, None)


def refused(folder: Path, kind: dict[str, Any], part: dict[str, Any]) -> str:
    """The one error loading the pair gives, which `validate` gives as well."""
    path = write(folder / "mine.yaml", [kind], [part])
    with pytest.raises((RegistryError, CatalogError)) as raised:
        load_registry(CATALOG_DIR, folder)
    assert validate_file(path, DESIGNS) == ("catalog", str(raised.value).splitlines())
    assert str(path) in str(raised.value)
    return str(raised.value)


def _wrong_version(kind: dict[str, Any]) -> None:
    kind["version"] = "1"


def _wrong_bound(kind: dict[str, Any]) -> None:
    next(item for item in kind["parameters"] if item["name"] == "resolution")["minimum"] = 0.5


def _wrong_direction(kind: dict[str, Any]) -> None:
    next(pin for pin in kind["electrical"]["pins"] if pin["name"] == "out")["direction"] = "outwards"


def _unknown_parameter(kind: dict[str, Any]) -> None:
    kind["tiers"][0]["parameters"].append("weight")


def _in_no_tier(kind: dict[str, Any]) -> None:
    kind["parameters"].append({"name": "spare", "dimension": "[length]"})


def _no_failure_modes(kind: dict[str, Any]) -> None:
    kind["failure_modes"] = []


def _holds_a_joint(kind: dict[str, Any]) -> None:
    kind["acts_on"] = "joint"


def _reads_a_payload(kind: dict[str, Any]) -> None:
    kind["senses"]["targets"].append("payload")


def _no_place(kind: dict[str, Any]) -> None:
    kind["senses"]["required"].remove("position")


def _twice_in_a_list(kind: dict[str, Any]) -> None:
    kind["electrical"]["pins"].append(dict(kind["electrical"]["pins"][-1]))


FAULTS: dict[str, tuple[Any, str]] = {
    "version": (_wrong_version, "types.0.version: String should match pattern"),
    "bound": (_wrong_bound, "parameter 'resolution' minimum: quantity must be a string with a unit, got 0.5"),
    "direction": (_wrong_direction, "types.0.electrical.pins.{pin}.direction: Input should be 'input', 'output'"),
    "unknown parameter": (
        _unknown_parameter,
        "types.0: type 'mine' tier 'ideal' references unknown parameter 'weight'",
    ),
    "no tier": (_in_no_tier, "types.0: type 'mine' parameter 'spare' belongs to no tier"),
    "failure modes": (
        _no_failure_modes,
        "types.0: sensor type 'mine' must list the failure modes it supports under 'failure_modes', of stuck, noisy, "
        "dropped, forced_level",
    ),
    "declaration": (_holds_a_joint, "types.0: type 'mine' declares 'acts_on', which only a type of category 'safety'"),
    "target": (_reads_a_payload, "the file states target 'payload' under 'senses', which the built-in does not read"),
    "field": (_no_place, "which needs field 'position' among 'required' under 'senses'"),
    "twice": (_twice_in_a_list, "types.0: duplicate type 'mine' pin "),
}


@pytest.mark.req("LIB-007", "LIB-008")
@pytest.mark.parametrize("count", [1, 2, 3, len(FAULTS)])
def test_every_fault_of_a_type_is_told_in_one_pass(tmp_path: Path, count: int) -> None:
    """Fields of a wrong form, parts of the entry that do not fit together, and what its built-in reads of it, in every
    choice of so many. Each is told, and nothing else: what cannot be read is not missing."""
    path = tmp_path / "mine.yaml"
    for names in itertools.combinations(FAULTS, count):
        kind, part = on_built_in(LIMIT_SWITCH)
        place = [pin["name"] for pin in kind["electrical"]["pins"]].index("out")
        for name in names:
            FAULTS[name][0](kind)
        write(path, [kind], [part])
        with pytest.raises((RegistryError, CatalogError)) as raised:
            default_registry().joined([path])
        lines = str(raised.value).splitlines()
        said = [FAULTS[name][1].replace("{pin}", str(place)) for name in names]
        for text in said:
            assert len([line for line in lines if text in line]) == 1, (text, lines)
        assert [line for line in lines if not any(text in line for text in said)] == [], names
        if {"target", "field"} <= set(names):
            count -= 1
        assert len(lines) == count, "one line has all the built-in reads otherwise"
        count = len(names)
    assert validate_file(path, DESIGNS) == ("catalog", lines)


@pytest.mark.req("LIB-007", "LIB-008")
def test_a_types_fault_does_not_hide_its_parts_or_another_types(tmp_path: Path) -> None:
    first, part = on_built_in(LIMIT_SWITCH)
    second = {**json.loads(json.dumps(first)), "name": "other"}
    _no_place(first)
    second["plugin"] = {"cpp": "incremental_encoder"}
    part["values"]["weight"] = "1 kg"
    path = write(tmp_path / "mine.yaml", [first, second], [part])
    kind, lines = validate_file(path, DESIGNS)
    assert kind == "catalog"
    assert len(lines) == 3, lines
    assert "type 'mine' names the C++ built-in 'limit_switch', which needs field 'position'" in lines[0]
    assert "type 'other' names the C++ built-in 'incremental_encoder'" in lines[1]
    assert "part 'mine_1' " in lines[2]


@pytest.mark.req("LIB-007")
@pytest.mark.parametrize("section", ["mechanical", "electrical", "ratings", "thermal", "plugin", "parameters", "tiers"])
@pytest.mark.parametrize("wrong", ["absent", "a word", "empty"])
def test_a_type_without_a_section_is_told_of_it_and_of_what_else_is_wrong(
    tmp_path: Path, section: str, wrong: str
) -> None:
    """Nothing the missing section would hold is said to be missing."""
    kind, part = on_built_in(LIMIT_SWITCH)
    _holds_a_joint(kind)
    if wrong == "absent":
        del kind[section]
    elif wrong == "a word":
        kind[section] = "none"
    else:
        kind[section] = type(kind[section])()
    lines = refused(tmp_path, kind, part).splitlines()
    declared = [line for line in lines if "declares 'acts_on'" in line]
    assert len(declared) == 1, lines
    assert all(f"types.0.{section}" in line for line in lines if line not in declared), lines


SENSOR_ROWS = ("resolution", "noise", "delay", "sample_rate")


def shipped_on(built_in: str) -> list[str]:
    registry = default_registry()
    return [name for name in registry.type_names() if registry.component_type(name).plugin.cpp == built_in]


@pytest.mark.req("LIB-008")
def test_every_signal_layer_built_in_is_a_shipped_types_and_has_its_ports_from_the_core() -> None:
    """The ports are the ones the C++ component takes in, less the motor's, which its driver's coil wires carry, and the
    pins it drives are its outputs of the names of a shipped type's pins; the operator link is no component."""
    joint = core.JointCoordinate(core.CoordinateKind.angular, 0, None, [0.0, 0.0, 1.0], 0, 0.0)
    stepper = {"step_angle": 0.03, "holding_torque": 0.4, "rotor_inertia": 1e-5, "damping": 0.0, "joint": 0}
    parameters: dict[str, dict[str, Any]] = {
        "brake": {"joint": 0, "brake_torque": 1.0},
        "estop_relay": {},
        "incremental_encoder": {"coordinate": joint, "resolution": 0.01},
        "limit_switch": {"coordinate": joint, "position": 0.0, "actuate_above": True},
        "load_cell": {"capacity": 1.0, "sensitivity": 0.002, "excitation_voltage": 5.0, "overload_limit": 2.0},
        "load_cell_amplifier": {
            "gain": 100.0,
            "output_full_scale": 5.0,
            "adc_bits": 12,
            "adc_reference": 3.3,
            "bandwidth": 2.0,
        },
        "power_supply": {"voltage": 24.0},
        "serial_imu": {"body": 0, "accel_rate": "a", "gyro_rate": "g"},
        "step_dir_driver": {"microsteps": 16},
        "stepper_behavioral": {**stepper, "torque_speed": [(0.0, 0.4), (10.0, 0.1)], "transmission": 0},
        "watchdog": {"timeout": 0.1},
    }
    assert set(parameters) == set(BUILT_INS) - {UART_LINK}
    for name, values in parameters.items():
        component = core.make_signal_component(name, "x", values)
        taken = {port.removeprefix("x.") for port in component.inputs()}
        if name == STEPPER:
            assert taken == set(DRIVER_TO_MOTOR)
            taken = set()
        assert set(BUILT_INS[name].ports) == taken, name
        kinds = [default_registry().component_type(shipped) for shipped in shipped_on(name)]
        for kind in kinds:
            pins = {pin.name for pin in kind.electrical.pins if pin.direction == "output" and pin.signal_kind != "coil"}
            driven = {port.removeprefix("x.") for port in component.outputs()} & pins
            assert set(BUILT_INS[name].driven()) == driven, kind.name
    for name in BUILT_INS:
        assert len(shipped_on(name)) > 0, name


@pytest.mark.req("LIB-008")
@pytest.mark.parametrize("built_in", sorted(BUILT_INS))
def test_a_type_that_lacks_what_its_built_in_reads_is_refused_when_the_catalog_loads(
    tmp_path: Path, built_in: str
) -> None:
    """Each parameter and each port left out in turn, for each shipped type on the built-in: the error names the type,
    the built-in and what is missing. The schema asks a sensor for four of the parameters itself, before."""
    facts = BUILT_INS[built_in]
    tried = 0
    for shipped in shipped_on(built_in):
        for name in (*facts.needs, *facts.takes):
            kind, part = on_built_in(shipped)
            without_parameter(kind, part, name)
            said = refused(tmp_path / f"{shipped}_{name}", kind, part)
            assert "type 'mine'" in said
            assert f"'{name}'" in said
            if facts.category != "sensor" or name not in SENSOR_ROWS:
                assert f"the C++ built-in {built_in!r}" in said
            tried += 1
        for port in facts.ports:
            kind, part = on_built_in(shipped)
            kind["electrical"]["pins"] = [pin for pin in kind["electrical"]["pins"] if pin["name"] != port]
            said = refused(tmp_path / f"{shipped}_{port}", kind, part)
            assert f"type 'mine' names the C++ built-in {built_in!r}, which needs pin {port!r}" in said
            tried += 1
    assert tried >= len(facts.needs)


@pytest.mark.req("LIB-008")
def test_a_parameter_a_port_or_a_category_of_another_kind_than_the_built_ins_is_refused(tmp_path: Path) -> None:
    kind, part = on_built_in("watchdog")
    (timeout,) = [item for item in kind["parameters"] if item["name"] == "timeout"]
    timeout.update(dimension="1 / [time]", minimum="0 Hz")
    part["values"]["timeout"] = "20 Hz"
    assert "parameter 'timeout' as [time] (it has 1 / [time])" in refused(tmp_path / "dimension", kind, part)
    kind, part = on_built_in("watchdog")
    flags = [item for item in kind["parameters"] if item["name"] == "manual_reset"]
    flags[0].clear()
    flags[0].update(name="manual_reset", dimension="dimensionless", default="1")
    part["values"].pop("manual_reset", None)
    assert "parameter 'manual_reset' as flag (it has dimensionless)" in refused(tmp_path / "flag", kind, part)
    kind, part = on_built_in("watchdog")
    next(pin for pin in kind["electrical"]["pins"] if pin["name"] == "heartbeat")["direction"] = "output"
    assert "pin 'heartbeat' as input (it has output)" in refused(tmp_path / "pin", kind, part)
    kind, part = on_built_in("watchdog")
    kind["category"] = "driver"
    assert "category 'safety' (it has 'driver')" in refused(tmp_path / "category", kind, part)
    kind, part = on_built_in("incremental_encoder")
    noise = next(item for item in kind["parameters"] if item["name"] == "noise")
    noise.update(dimension="[length]", default="0 mm")
    if "minimum" in noise:
        noise["minimum"] = "0 mm"
    part["values"].pop("noise", None)
    assert "one dimension for all it reads of the joint" in refused(tmp_path / "mixed", kind, part)


@pytest.mark.req("LIB-008", "LIB-006")
def test_a_part_below_the_tier_of_what_its_built_in_needs_is_refused_and_below_an_effects_is_not(
    tmp_path: Path,
) -> None:
    """A user may order the tiers of a type otherwise. A brake below the tier of its torque has none to hold with; a
    switch below the tier of its bounce does not bounce (invariant 6), as the shipped one."""
    kind, part = on_built_in("brake")
    (ideal,) = kind["tiers"]
    ideal["parameters"].remove("brake_torque")
    kind["tiers"].append({"name": "holding", "parameters": ["brake_torque"]})
    said = refused(tmp_path / "needs", kind, part)
    assert "part 'mine_1' is at tier 'ideal' of type 'mine', whose C++ built-in 'brake' needs 'brake_torque'" in said
    assert "(tier 'holding')" in said
    part["tier"] = "holding"
    write(tmp_path / "at_tier" / "mine.yaml", [kind], [part])
    assert load_registry(CATALOG_DIR, tmp_path / "at_tier").part("mine_1").values["brake_torque"] == 0.5
    kind, part = on_built_in("limit_switch")
    assert part["tier"] == "ideal"
    write(tmp_path / "takes" / "mine.yaml", [kind], [part])
    assert "debounce_time" not in load_registry(CATALOG_DIR, tmp_path / "takes").part("mine_1").values


@pytest.mark.req("LIB-008")
def test_a_users_switch_may_have_the_hysteresis_the_shipped_one_does_not_state(tmp_path: Path) -> None:
    kind, part = on_built_in("limit_switch")
    kind["parameters"].append({"name": "hysteresis", "dimension": "[length]", "minimum": "0 mm"})
    kind["tiers"][0]["parameters"].append("hysteresis")
    part["values"]["hysteresis"] = "1 mm"
    write(tmp_path / "mine.yaml", [kind], [part])
    registry = load_registry(CATALOG_DIR, tmp_path)
    built = core_builder(prepare(ROOT / "test_cases" / "gantry" / "G1.yaml").design)
    switch = next(item for item in built.wiring.instances if item.core_type == LIMIT_SWITCH)
    mine = switch.model_copy(update={"type": "mine", "part": "mine_1", "parameters": registry.part("mine_1").values})
    assert built_in_values(mine)["hysteresis"] == 0.001
    assert "hysteresis" not in built_in_values(switch)


@pytest.mark.req("LIB-008")
def test_a_catalog_made_without_the_check_still_ends_in_an_error_and_never_a_default(tmp_path: Path) -> None:
    """A registry put together by hand (no file, so no check at load), and an instance of a built-in nobody wrote: the
    build's wiring names the instance, the type and what is missing."""
    built = core_builder(prepare(A3).design)
    supply = next(item for item in built.wiring.instances if item.category == "power")
    bare = supply.model_copy(update={"type": "mine", "parameters": {"mass": 1.0}})
    with pytest.raises(
        WiringError, match=f"instance '{supply.name}': part .* of type 'mine' gives no 'output_voltage'"
    ):
        built_in_values(bare)
    places = joint_places(built.physics)
    motor = next(item for item in built.wiring.instances if item.core_type == STEPPER)
    with pytest.raises(WiringError, match=r"no torque-speed curve, which the C.* built-in 'stepper_behavioral' needs"):
        component_parameters(motor.model_copy(update={"torque_speed": ()}), places, built.physics)
    with pytest.raises(WiringError, match="type 'mine' has no signal-layer model: no C\\+\\+ built-in is named 'warp'"):
        built_in_values(supply.model_copy(update={"type": "mine", "core_type": "warp"}))
    _, scene = copied("power_supply", arm(), tmp_path / "catalog")
    data = _load(tmp_path / "catalog" / "user.yaml")
    data["types"][0]["plugin"] = {"cpp": "warp"}
    write(tmp_path / "catalog" / "user.yaml", data["types"], data["parts"])
    with pytest.raises(
        RefusedError,
        match=r"names 'warp' under 'plugin.cpp', and there is no C\+\+ built-in of that name: write one",
    ):
        outcome(scene, load_registry(CATALOG_DIR, tmp_path / "catalog"), tmp_path / "run")


@pytest.mark.req("LIB-008", "SIG-031")
def test_a_users_tier_its_built_in_reads_nothing_of_is_said_not_to_be_evaluated(tmp_path: Path) -> None:
    """The shipped stepper's `electrical` tier under a name of the user's, with a line as the shipped one gets."""
    kind, part = on_built_in(STEPPER)
    assert kind["tiers"][1]["name"] == "electrical"
    kind["tiers"][1]["name"] = "windings"
    part.update(tier="windings")
    part["values"].update(phase_resistance="1 ohm", phase_inductance="2 mH")
    write(tmp_path / "mine.yaml", [kind], [part])
    registry = load_registry(CATALOG_DIR, tmp_path)
    built = core_builder(prepare(A3).design)
    motor = next(item for item in built.wiring.instances if item.core_type == STEPPER)
    mine = motor.model_copy(update={"type": "mine", "part": "mine_1"})
    wiring = built.wiring.model_copy(update={"instances": (mine,)})
    lines = tier_approximations(built.model_copy(update={"wiring": wiring}), registry)
    assert lines == [f"{motor.name}: tier windings of mine is not evaluated; results are tier behavioral's"]
    assert_plain(lines[0])
    assert "`tier: windings`, which is not simulated: results are those of `behavioral`" in lines[0].plain.printed()


def test_the_helper_leaves_a_shipped_type_as_it_is() -> None:
    kind, part = on_built_in("watchdog")
    assert isinstance(ComponentType.model_validate({**kind, "name": "watchdog"}), ComponentType)
    assert part["type"] == "mine"
