"""INV-003, INV-012, INV-013: every YAML file of the repository validates against its schema in `schemas/`, a quantity
without its unit is refused, and every schema there equals its generated text. The files are walked, never listed: a
file in a new place or of a kind without a schema fails here until it has one.

A unit left off is checked two ways: as a bare number in every quantity field of every file, and as text (`"0.5"`),
which only a loader can refuse, in one shipped file of each kind that states quantities: design, case, catalog, chip,
integrity, material, material overrides and physics model. Suites state none. Baselines are left out of the second: a
baseline's `measured` value is accepted as text without its unit."""

from __future__ import annotations

import json
import re
import shutil
import subprocess
from collections.abc import Callable, Iterator, Sequence
from pathlib import Path
from typing import Any

import jsonschema
import pytest

from mechsim.builder import build
from mechsim.design import chip
from mechsim.design import schema as design
from mechsim.design.schema import load_design, shipped_materials, validate_design_file, yaml_loader
from mechsim.facade import protocol
from mechsim.facade.files import file_kind, validate_file
from mechsim.integrity import config, fea_import
from mechsim.library import schema as component
from mechsim.library.registry import default_registry
from mechsim.materials import MaterialError, load_material_file, overrides
from mechsim.materials import schema as material
from mechsim.physics import neutral
from mechsim.testing import baseline
from mechsim.testing import schema as case
from mechsim.testing.schema import DESIGNS_ROOT, ROOT, load_test_case, validate_test_case_file

SCHEMAS = ROOT / "schemas"
# `file_kind`'s word where the schema file has another name.
SCHEMA_OF = {"case": "test_case", "catalog": "component"}
# YAML that is not simulator data: GitHub's own format, whose jobs and steps INV-019 and INV-020 check.
NOT_DATA = (".github/workflows/",)
QUANTITY = re.compile(r"\s*([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)\s+\S.*")
GENERATED: dict[str, Callable[[], str]] = {
    "baseline.json": baseline.schema_text,
    "chip.json": chip.schema_text,
    "component.json": component.schema_text,
    "design.json": design.schema_text,
    "facade_protocol.json": protocol.render_schema,
    "fea_result.json": fea_import.schema_text,
    "integrity.json": config.schema_text,
    "material.json": material.schema_text,
    "material_overrides.json": overrides.schema_text,
    "physics_model.json": neutral.schema_text,
    "suite.json": case.suite_schema_text,
    "test_case.json": case.schema_text,
}


def data_files() -> list[Path]:
    """Every YAML file git tracks or would track (new files included), the ones in NOT_DATA aside."""
    listing = subprocess.run(
        ["git", "-C", str(ROOT), "ls-files", "--cached", "--others", "--exclude-standard", "*.yaml", "*.yml"],
        capture_output=True,
        text=True,
        check=True,
    )
    names = sorted(set(listing.stdout.splitlines()))
    return [ROOT / name for name in names if not name.startswith(NOT_DATA) and (ROOT / name).is_file()]


def schema_errors(path: Path) -> list[str]:
    kind = file_kind(path)
    if kind is None:
        return [f"{path}: no kind of data file (mechsim.facade.files.file_kind), so no schema checks it"]
    schema = SCHEMAS / f"{SCHEMA_OF.get(kind, kind)}.json"
    if not schema.is_file():
        return [f"{path}: kind {kind!r} has no schema {schema.name}"]
    data = yaml_loader().load(path.read_text(encoding="utf-8"))
    return [f"{path}: {error.message}" for error in _validator(schema).iter_errors(data)]


def _validator(schema: Path) -> Any:
    return jsonschema.Draft202012Validator(json.loads(schema.read_text(encoding="utf-8")))


def quantities(node: Any, path: tuple[str | int, ...] = ()) -> Iterator[tuple[tuple[str | int, ...], str]]:
    """Every `<number> <unit>` string of a loaded file with its place."""
    if isinstance(node, dict):
        for key, value in node.items():
            yield from quantities(value, (*path, key))
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from quantities(value, (*path, index))
    elif isinstance(node, str) and QUANTITY.fullmatch(node) is not None:
        yield path, node


def field_of(path: Sequence[str | int]) -> tuple[str, ...]:
    """The place with its list indices folded, so one field of every item of a list is one field."""
    return tuple(re.sub(r"^\d+$", "*", str(step)) for step in path)


def number_of(text: str) -> str:
    match = QUANTITY.fullmatch(text)
    assert match is not None, text
    return match.group(1)


def put(data: Any, path: Sequence[str | int], value: Any) -> None:
    for step in path[:-1]:
        data = data[step]
    data[path[-1]] = value


# ===== INV-012: every YAML file against its schema ==========================


@pytest.mark.req("INV-012", "INV-003")
def test_every_yaml_file_of_the_repository_validates_against_its_schema() -> None:
    files = data_files()
    tops = {path.relative_to(ROOT).parts[0] for path in files}
    assert tops >= {"chips", "designs", "mechsim", "test_cases"}
    kinds = {file_kind(path) for path in files}
    assert kinds >= {"baseline", "case", "catalog", "chip", "design", "integrity", "material", "suite"}
    print(f"{len(files)} YAML files of {len(kinds)} kinds")
    assert [error for path in files for error in schema_errors(path)] == []


@pytest.mark.req("INV-012", "INV-003")
@pytest.mark.parametrize(
    ("source", "old", "new", "message"),
    [
        ("designs/pendulum/design.yaml", "    type: revolute\n", "    type: hinge\n", "hinge"),
        ("designs/pendulum/design.yaml", "name: pendulum\n", "name: pendulum\nextra: 1\n", "extra"),
        ("chips/stm32_placeholder/chip.yaml", "name: ", "title: ", "'title' was unexpected"),
        ("test_cases/pendulum/P1_period.yaml", "seed: 0\n", "seed: zero\n", "'zero'"),
    ],
)
def test_a_file_that_breaks_its_schema_is_reported(
    source: str, old: str, new: str, message: str, tmp_path: Path
) -> None:
    path = tmp_path / source
    path.parent.mkdir(parents=True)
    text = (ROOT / source).read_text(encoding="utf-8")
    path.write_text(text, encoding="utf-8")
    assert schema_errors(path) == []
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")
    assert any(message in error for error in schema_errors(path)), schema_errors(path)


@pytest.mark.req("INV-012")
def test_a_yaml_file_of_no_kind_is_reported(tmp_path: Path) -> None:
    path = tmp_path / "notes.yaml"
    path.write_text("anything: 1\n", encoding="utf-8")
    assert len(schema_errors(path)) == 1


# ===== INV-003: units explicit in files, SI inside ==========================


@pytest.mark.req("INV-003")
def test_every_quantity_of_the_shipped_files_is_refused_as_a_bare_number() -> None:
    """Each quantity field a shipped file writes (one place per field and kind, list indices folded), given its number
    without the unit, breaks the file's schema."""
    fields: set[tuple[str, tuple[str, ...]]] = set()
    accepted: list[str] = []
    for path in data_files():
        kind = str(file_kind(path))
        validator = _validator(SCHEMAS / f"{SCHEMA_OF.get(kind, kind)}.json")
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
        for place, text in list(quantities(data)):
            field = (kind, field_of(place))
            if field in fields:
                continue
            fields.add(field)
            put(data, place, float(number_of(text)))
            if validator.is_valid(data):
                accepted.append(f"{path}: {place}")
            put(data, place, text)
    print(f"{len(fields)} quantity fields")
    assert {kind for kind, _ in fields} >= {"case", "catalog", "chip", "design", "integrity", "material"}
    assert accepted == []


def validate_data_file(path: Path) -> list[str]:
    """The loader's errors, by the file's kind; a shipped material is known by its folder, which a copy has left."""
    if path.parent.parts[-2:] == ("materials", "data"):
        try:
            load_material_file(path)
        except MaterialError as error:
            return [str(error)]
        return []
    return validate_file(path, DESIGNS_ROOT)[1]


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("source", "validate"),
    [
        ("designs/pendulum/design.yaml", validate_design_file),
        ("test_cases/pendulum/P1_period.yaml", validate_test_case_file),
        ("mechsim/library/catalog/belt_pulley.yaml", validate_data_file),
        ("chips/stm32_placeholder/chip.yaml", validate_data_file),
        ("designs/gantry/integrity.yaml", validate_data_file),
        ("mechsim/materials/data/pla_printed.yaml", validate_data_file),
        ("schemas/examples/material_overrides.example.yaml", validate_data_file),
        ("schemas/examples/physics_model.pendulum.yaml", validate_data_file),
    ],
)
def test_a_quantity_written_as_text_without_its_unit_is_refused(
    source: str, validate: Callable[[Path], list[str]], tmp_path: Path
) -> None:
    """`"0.5"` for `"0.5 m"` passes a schema's text pattern, so the loader's dimension check decides it. Percentages
    are left out: a ratio needs no unit, as `test_a_ratio_is_a_bare_number_or_a_percentage` has it. The catalog file's
    copy has type and part names of its own: beside the shipped file its names are taken (LIB-007)."""
    path = tmp_path / source
    path.parent.mkdir(parents=True)
    data = yaml_loader().load((ROOT / source).read_text(encoding="utf-8"))
    if source.startswith("mechsim/library/catalog/"):
        for item in [*data["types"], *data["parts"]]:
            item["name"] = f"user_{item['name']}"
        for part in data["parts"]:
            part["type"] = f"user_{part['type']}"
    places = [(place, text) for place, text in quantities(data) if not text.endswith(" percent")]
    assert len(places) > 0
    for place, text in places:
        path.write_text(json.dumps(data), encoding="utf-8")
        assert validate(path) == []
        put(data, place, number_of(text))
        path.write_text(json.dumps(data), encoding="utf-8")
        assert validate(path) != [], place
        put(data, place, text)


def _pendulum_case(folder: Path, written: str, other: str) -> Path:
    path = folder / "P1_period.yaml"
    text = (ROOT / "test_cases" / "pendulum" / "P1_period.yaml").read_text(encoding="utf-8")
    assert text.count(written) == 1
    path.write_text(text.replace(written, other), encoding="utf-8")
    return path


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(
    ("written", "message"),
    [
        ('"0.05"', "position '0.05' must be a length or an angle"),
        ("5 percent", "position '5 percent' must be a length or an angle"),
        ("3 Hz", "position '3 Hz' must be a length or an angle"),
    ],
)
def test_an_angle_written_without_an_angle_unit_is_refused(written: str, message: str, tmp_path: Path) -> None:
    """The start angle of the pendulum, whose degrees would otherwise run as radians."""
    path = _pendulum_case(tmp_path, "position: 0.05 rad\n", f"position: {written}\n")
    assert any(message in error for error in validate_test_case_file(path)), validate_test_case_file(path)


@pytest.mark.req("INV-003")
@pytest.mark.parametrize(("written", "value"), [('"0.1"', 0.1), ("10 percent", 0.1), ("0.1 percent", 0.001)])
def test_a_ratio_is_a_bare_number_or_a_percentage(written: str, value: float, tmp_path: Path) -> None:
    """`"0.1"` states the ratio 0.1: a ratio has no unit to leave out (INV-003)."""
    path = _pendulum_case(tmp_path, "relative_limit: 0.1 percent\n", f"relative_limit: {written}\n")
    assert validate_test_case_file(path) == []
    limits = [getattr(item, "relative_limit", None) for item in load_test_case(path).criteria]
    # A percentage is the number times 1 / 100, one rounding; the literal is the nearest double: 1 ulp apart at most.
    assert [limit for limit in limits if limit is not None] == [pytest.approx(value, rel=2.0**-52)]


@pytest.mark.req("INV-003")
def test_a_ratio_written_as_an_angle_is_refused(tmp_path: Path) -> None:
    path = _pendulum_case(tmp_path, "relative_limit: 0.1 percent\n", "relative_limit: 3 deg\n")
    message = "quantity '3 deg' is an angle; expected a ratio (a bare number or a percentage)"
    assert any(message in error for error in validate_test_case_file(path)), validate_test_case_file(path)


@pytest.mark.req("INV-003")
def test_the_same_quantities_in_other_units_build_the_same_model(tmp_path: Path) -> None:
    """SI inside: the pendulum with its lengths in millimetres and its mass in grams builds the neutral model it builds
    from metres and kilograms. 0.5 and 0.25 are exact in binary, 500 and 250 divide exactly by 1000, so the values are
    equal and not merely close."""
    source = ROOT / "designs" / "pendulum" / "design.yaml"
    text = source.read_text(encoding="utf-8")
    other = text
    for old, new in (("length: 0.5 m\n", "length: 500 mm\n"), ("[0.25 m,", "[250 mm,"), ("mass: 1 kg", "mass: 1000 g")):
        assert old in other, old
        other = other.replace(old, new)
    path = tmp_path / "pendulum" / "design.yaml"
    path.parent.mkdir()
    path.write_text(other, encoding="utf-8")
    models = []
    for file in (source, path):
        built = build(load_design(file), default_registry(), shipped_materials()).physics
        assert built is not None
        models.append(neutral.to_yaml(built.model_copy(update={"design": None})))
    assert models[0] == models[1]


# ===== INV-013: every schema equals its generated text ======================


def stale_schemas(directory: Path) -> list[str]:
    """The schema files of `directory` that no model generates, are missing, or differ from their generated text."""
    names = {path.name for path in directory.glob("*.json")}
    problems = [f"{name}: no model generates it" for name in sorted(names - set(GENERATED))]
    for name, text in sorted(GENERATED.items()):
        if name not in names:
            problems.append(f"{name}: missing")
        elif (directory / name).read_text(encoding="utf-8") != text():
            problems.append(f"{name}: not the generated text")
    return problems


@pytest.mark.req("INV-013")
def test_every_schema_equals_the_one_its_model_generates() -> None:
    assert len(GENERATED) > 0
    assert stale_schemas(SCHEMAS) == []


@pytest.mark.req("INV-013")
def test_an_edited_a_missing_and_an_unknown_schema_are_each_reported(tmp_path: Path) -> None:
    for name in GENERATED:
        shutil.copyfile(SCHEMAS / name, tmp_path / name)
    assert stale_schemas(tmp_path) == []
    edited = json.loads((tmp_path / "design.json").read_text(encoding="utf-8"))
    edited["additionalProperties"] = True
    (tmp_path / "design.json").write_text(json.dumps(edited, indent=2) + "\n", encoding="utf-8")
    (tmp_path / "suite.json").unlink()
    (tmp_path / "wire.json").write_text("{}\n", encoding="utf-8")
    assert stale_schemas(tmp_path) == [
        "wire.json: no model generates it",
        "design.json: not the generated text",
        "suite.json: missing",
    ]
