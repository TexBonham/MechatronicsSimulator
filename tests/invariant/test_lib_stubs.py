"""Invariant tier, component library spec (LIB): every shipped type against the reference tests that cite LIB-021, and
the tiers of the types outside the signal layer (LIB-006; the signal-layer types are `test_signal_tiers.py`'s). LIB-021
does not hold for every type yet: its strict-xfail stub carries the whole check, so it fails on the types left."""

from __future__ import annotations

import ast
import re
from collections.abc import Callable, Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest

from mechsim.builder.physics import Collector, _transmission
from mechsim.builder.structure import payload_rope_element
from mechsim.design.schema import load_design
from mechsim.integrity.plugin import BearingPart
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CATALOG_DIR, CatalogPart, ComponentType, PartEntry, load_catalog_file
from traceability import collect_requirements, marker_ids, split_row

ROOT = Path(__file__).resolve().parents[2]
REFERENCE = ROOT / "tests" / "reference"
ROW = "LIB-021"
# Catalog type -> the C++ built-in class its reference tests construct.
M2_BUILT_INS = {
    "load_cell": "LoadCell",
    "load_cell_amplifier": "LoadCellAmplifier",
    "serial_imu": "SerialImu",
    "brake": "Brake",
}


# ===== LIB-021: the reference tests that cite the row =======================


@dataclass
class ReferenceTest:
    """A reference-tier test citing LIB-021: the rows it cites, the types it says it is the reference of, and what it
    builds (the strings its code and helpers hold, or the C++ built-in classes it constructs). One marked xfail as a
    whole records a type that misses its reference: the type is still owed one that passes."""

    name: str
    rows: set[str]
    types: set[str] = field(default_factory=set)
    builds: set[str] = field(default_factory=set)
    expected_failure: bool = False


def reference_test_cases() -> list[str]:
    """Every Catch2 TEST_CASE in a reference-tier source (`test_reference_*.cpp`, the targets labelled reference)."""
    cases: list[str] = []
    for source in sorted((ROOT / "core").rglob("tests/test_reference_*.cpp")):
        cases += source.read_text(encoding="utf-8").split("TEST_CASE(")[1:]
    return cases


def built_in_class(name: str) -> str:
    return "".join(word.capitalize() for word in name.split("_"))


def cpp_references(text: str, location: str, types: list[str]) -> list[ReferenceTest]:
    """The TEST_CASEs of one source tagged LIB-021. A type is a case's when the case, or a helper above the first
    one, constructs the built-in named after it."""
    helpers, *cases = text.split("TEST_CASE(")
    found: list[ReferenceTest] = []
    for case in cases:
        head = case.split(") {")[0]
        rows = set(re.findall(r"\[([A-Z]{2,5}-\d{3})\]", head))
        if ROW not in rows:
            continue
        built = {name for name in types if re.search(rf"\b{built_in_class(name)} \w+[({{]", helpers + case)}
        found.append(ReferenceTest(f"{location}: {head.splitlines()[0]}", rows, built, built))
    return found


def _imports(tree: ast.Module) -> dict[str, tuple[Path, str]]:
    names: dict[str, tuple[Path, str]] = {}
    for node in tree.body:
        if isinstance(node, ast.ImportFrom) and (node.module or "").startswith("tests."):
            source = ROOT.joinpath(*(node.module or "").split(".")).with_suffix(".py")
            for item in node.names:
                names[item.asname or item.name] = (source, item.name)
    return names


def _bindings(tree: ast.Module) -> dict[str, ast.AST]:
    names: dict[str, ast.AST] = {}
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            names[node.name] = node
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    names[target.id] = node
    return names


def _outside_value_reads(node: ast.AST) -> Iterator[ast.AST]:
    """The nodes of `node` but for the arguments of `value(<part>, <parameter>)`: a test that copies a part's number
    into what it runs has not built the part."""
    yield node
    if isinstance(node, ast.Call) and ast.unparse(node.func) == "value":
        return
    for child in ast.iter_child_nodes(node):
        yield from _outside_value_reads(child)


def strings_used(path: Path, name: str, seen: set[tuple[Path, str]]) -> set[str]:
    """Every string the module-level `name` of `path` holds, itself or through the module-level names it uses, across
    the test support modules it imports; none that only a read of a part's value takes."""
    if (path, name) in seen or not path.is_file():
        return set()
    seen.add((path, name))
    tree = ast.parse(path.read_text(encoding="utf-8"))
    imported = _imports(tree)
    if name in imported:
        return strings_used(*imported[name], seen)
    bound = _bindings(tree).get(name)
    if bound is None:
        return set()
    used: set[str] = set()
    for node in _outside_value_reads(bound):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            used.add(node.value)
        if isinstance(node, ast.Name):
            used |= strings_used(path, node.id, seen)
    return used


def python_references(path: Path) -> list[ReferenceTest]:
    """The tests of one module citing LIB-021; its types are the names a docstring lists as "LIB-021: `x`, `y`"."""
    found: list[ReferenceTest] = []
    for node in ast.parse(path.read_text(encoding="utf-8")).body:
        if not isinstance(node, ast.FunctionDef) or not node.name.startswith("test_"):
            continue
        rows: set[str] = set()
        expected_failure = False
        for decorator in node.decorator_list:
            if isinstance(decorator, ast.Call) and ast.unparse(decorator.func) == "pytest.mark.req":
                rows |= set(marker_ids(decorator, path.name, []) or [])
            if ast.unparse(decorator).startswith("pytest.mark.xfail"):
                expected_failure = True
        if ROW not in rows:
            continue
        listed = re.search(rf"{ROW}: ((?:`\w+`(?:,\s+)?)+)", ast.get_docstring(node) or "")
        types: set[str] = set()
        if listed is not None:
            types = set(re.findall(r"`(\w+)`", listed.group(1)))
        builds = strings_used(path, node.name, set())
        found.append(ReferenceTest(f"{path.name}: {node.name}", rows, types, builds, expected_failure))
    return found


def rows_with_a_tolerance() -> set[str]:
    """The requirements whose Tolerance cell states one, and the rows a spec's tolerance or oracles note names."""
    requirements, _ = collect_requirements(ROOT)
    lines = {path: path.read_text(encoding="utf-8").splitlines() for path in {ROOT / r.path for r in requirements}}
    rows: set[str] = set()
    for requirement in requirements:
        cell = split_row(lines[ROOT / requirement.path][requirement.line - 1])[-1]
        if cell != "n/a" and not cell.startswith("not set"):
            rows.add(requirement.req_id)
    for text in lines.values():
        for line in text:
            cells = [cell.strip() for cell in line.strip().strip("|").split(" | ")]
            if len(cells) > 1 and re.match(r".*(tolerance|oracles)", cells[0]) and not cells[1].startswith("not set"):
                rows |= set(re.findall(r"\b[A-Z]{2,5}-\d{3}\b", cells[0])) - {ROW}
    return rows


def milestone_2_note() -> str:
    """The lib.md row stating the milestone 2 types' tolerances under LIB-021 itself; it names its test file."""
    text = (ROOT / "docs" / "spec" / "lib.md").read_text(encoding="utf-8")
    (note,) = [line for line in text.splitlines() if line.startswith("| Milestone 2 reference tolerances (LIB-021)")]
    return note


def reference_tests() -> list[ReferenceTest]:
    types = default_registry().type_names()
    found: list[ReferenceTest] = []
    for path in sorted(REFERENCE.glob("test_*.py")):
        found += python_references(path)
    for path in sorted((ROOT / "core").rglob("tests/test_reference_*.cpp")):
        found += cpp_references(path.read_text(encoding="utf-8"), path.name, types)
    return found


def names_of(kind: str) -> set[str]:
    registry = default_registry()
    return {kind, *(name for name in registry.part_names() if registry.part(name).type == kind)}


def problems(test: ReferenceTest, stated: set[str], note: str) -> list[str]:
    """Why a test citing LIB-021 is not the reference test of the types it names."""
    found: list[str] = []
    if len(test.types) == 0:
        found.append(f"{test.name}: names no type")
    for kind in sorted(test.types):
        if not default_registry().has_type(kind):
            found.append(f"{test.name}: {kind} is not a shipped type")
        elif len(names_of(kind) & test.builds) == 0:
            found.append(f"{test.name}: builds no {kind}")
    if len(test.rows & stated) == 0 and test.name.split(":")[0] not in note:
        found.append(f"{test.name}: cites no row with a stated tolerance")
    return found


@pytest.mark.req("LIB-021")
@pytest.mark.parametrize(("component_type", "built_in"), sorted(M2_BUILT_INS.items()))
def test_lib_021_milestone_2_types_have_a_reference_test(component_type: str, built_in: str) -> None:
    """Each milestone 2 type has a reference-tier test tagged LIB-021 that constructs its built-in and compares it with
    a closed form (the tolerances sit in the test's derivation comment, LIB-021)."""
    catalog = (ROOT / "mechsim" / "library" / "catalog" / f"{component_type}.yaml").read_text(encoding="utf-8")
    assert f"cpp: {component_type}" in catalog
    constructs = re.compile(rf"\b{built_in} \w+\(")
    tagged = [case for case in reference_test_cases() if "[LIB-021]" in case.split(") {")[0]]
    assert any(constructs.search(case) for case in tagged), f"no LIB-021 reference test constructs {built_in}"


@pytest.mark.req("LIB-021")
def test_a_test_citing_lib_021_builds_the_shipped_types_it_names_and_has_a_stated_tolerance() -> None:
    tests = reference_tests()
    stated = rows_with_a_tolerance()
    note = milestone_2_note()
    assert {test.name.split(":")[0].rpartition(".")[2] for test in tests} == {"py", "cpp"}
    assert [problem for test in tests for problem in problems(test, stated, note)] == []


@pytest.mark.req("LIB-021")
@pytest.mark.parametrize(
    ("test", "message"),
    [
        (ReferenceTest("test_x.py: test_y", {"INT-013"}, set(), {"bearing"}), "names no type"),
        (
            ReferenceTest("test_x.py: test_y", {"INT-013"}, {"hydraulic_ram"}, {"hydraulic_ram"}),
            "is not a shipped type",
        ),
        (ReferenceTest("test_x.py: test_y", {"INT-013"}, {"bearing"}, {"gear_pair"}), "builds no bearing"),
        (
            ReferenceTest("test_x.py: test_y", {"LIB-001", ROW}, {"bearing"}, {"bearing"}),
            "no row with a stated tolerance",
        ),
    ],
)
def test_a_citation_of_lib_021_that_shows_nothing_is_found(test: ReferenceTest, message: str) -> None:
    (problem,) = problems(test, rows_with_a_tolerance(), milestone_2_note())
    assert message in problem


# The shipped types still owed a reference test (lib.md, "Milestone 2 reference tolerances"), exactly: a type added to
# the catalog without one, one whose citing test goes, and an entry that has one by now each fail. `end_effector` and
# `hook` have only an expected failure: a run reads nothing of either (test_shipped_load_types.py). A case states its
# payload's mass itself, so no run reads a `payload` part either; the test there holds the case payload's physics.
OWED_A_REFERENCE_TEST = {"end_effector", "hook", "payload"}


def without_a_reference_test() -> list[str]:
    covered = {kind for test in reference_tests() for kind in test.types if not test.expected_failure}
    return [name for name in default_registry().type_names() if name not in covered]


@pytest.mark.req("LIB-021")
def test_every_type_but_those_owed_one_has_a_reference_test() -> None:
    missing = set(without_a_reference_test())
    assert missing < set(default_registry().type_names())
    assert missing == OWED_A_REFERENCE_TEST


@pytest.mark.req("LIB-021")
@pytest.mark.parametrize(
    ("mark", "expected"),
    [
        ("", False),
        ('@pytest.mark.xfail(strict=True, reason="missing mass")\n', True),
        ("@pytest.mark.xfail\n", True),
        ('@pytest.mark.parametrize("x", [pytest.param(1, marks=pytest.mark.xfail), 2])\n', False),
    ],
)
def test_an_expected_failure_is_not_a_types_reference_test(tmp_path: Path, mark: str, expected: bool) -> None:
    module = tmp_path / "test_x.py"
    citing = '@pytest.mark.req("LIB-021")\ndef test_y() -> None:\n    """LIB-021: `hook`."""\n    build("hook")\n'
    module.write_text(mark + citing, encoding="utf-8")
    (test,) = python_references(module)
    assert (test.types, test.expected_failure) == ({"hook"}, expected)


@pytest.mark.req("LIB-021")
def test_a_part_whose_number_is_only_copied_is_not_built(tmp_path: Path) -> None:
    module = tmp_path / "test_x.py"
    citing = '@pytest.mark.req("LIB-021")\ndef test_y() -> None:\n    """LIB-021: `payload`."""\n    '
    for body, built in (('run(value(PART, "mass"))', False), ('run(f"{value(PART, 1)}", PART)', True)):
        module.write_text(f'PART = "payload_2kg_generic"\n{citing}{body}\n', encoding="utf-8")
        (test,) = python_references(module)
        assert ("payload_2kg_generic" in test.builds) == built
        assert ("test_x.py: test_y: builds no payload" in problems(test, set(), "test_x.py")) != built


@pytest.mark.req("LIB-021")
@pytest.mark.xfail(strict=True, reason="three types have no reference test: no run reads them", raises=AssertionError)
def test_lib_021() -> None:
    """Every shipped component type shall have a reference test that compares it with an analytical result or a
    datasheet curve within a tolerance stated in this spec. Fails on the types without one, which it names."""
    assert without_a_reference_test() == []


# ===== LIB-006: tiers of the types outside the signal layer =================

GANTRY = load_design(ROOT / "designs" / "gantry" / "design.yaml")


def _drive(kind: ComponentType, entry: PartEntry) -> Any:
    """The neutral transmission the builder makes of the part between the gantry's x motor shaft and x axis, or the
    builder's failures."""
    belt = next(item for item in GANTRY.components if item.type == "belt_pulley")
    shaft = next(item for item in belt.mechanical if item.joint is not None)
    clamp = next(item for item in belt.mechanical if item.body is not None)
    bindings = []
    for mount in kind.mechanical.mounts:
        source = clamp
        if mount.kind == "shaft":
            source = shaft
        bindings.append(source.model_copy(update={"mount": mount.name}))
    instance = belt.model_copy(update={"type": kind.name, "part": entry.name, "mechanical": bindings, "overrides": {}})
    collector = Collector()
    registry = Registry({kind.name: kind}, {entry.name: entry}, {})
    made = _transmission(instance, registry, {joint.child: joint for joint in GANTRY.joints}, collector)
    if made is None:
        return [failure.split("; choose a part at tier")[0] for failure in collector.failures]
    return made


def _rope(kind: ComponentType, entry: PartEntry) -> Any:
    (rope,) = GANTRY.ropes
    return payload_rope_element(rope, CatalogPart.resolve(entry, kind).values)


def _bearing(kind: ComponentType, entry: PartEntry) -> Any:
    return BearingPart.from_values(entry.name, CatalogPart.resolve(entry, kind).values)


# What the rest of the simulator reads of a part, per category with a tiered type outside the signal layer.
PRODUCTS: dict[str, Callable[[ComponentType, PartEntry], Any]] = {
    "transmission": _drive,
    "rope": _rope,
    "bearing": _bearing,
}


def tiered_parts() -> list[tuple[ComponentType, PartEntry]]:
    """Every shipped part of every shipped type outside the signal layer that names more than one tier."""
    found: list[tuple[ComponentType, PartEntry]] = []
    for path in sorted(CATALOG_DIR.glob("*.yaml")):
        catalog = load_catalog_file(path)
        for kind in catalog.types:
            if len(kind.tiers) > 1 and kind.category not in SIGNAL_CATEGORIES:
                parts = [entry for entry in catalog.parts if entry.type == kind.name]
                assert len(parts) > 0, f"type {kind.name}: no shipped part"
                assert kind.category in PRODUCTS, f"type {kind.name}: no result of category {kind.category} is compared"
                found.extend((kind, entry) for entry in parts)
    assert len(found) > 0
    return found


def lower(kind: ComponentType, entry: PartEntry, tier: int) -> PartEntry:
    """The part at tier `tier` of its type, listing no value of a higher tier."""
    name = kind.tiers[tier].name
    values = {key: value for key, value in entry.values.items() if key in kind.tier_parameters(name)}
    return entry.model_copy(update={"tier": name, "values": values, "placeholders": []})


def without_higher_tiers(kind: ComponentType, tier: int) -> ComponentType:
    """The type as it was before its tiers above `tier` were added: neither the tiers nor their parameters."""
    kept = set(kind.tier_parameters(kind.tiers[tier].name))
    return kind.model_copy(
        update={
            "tiers": kind.tiers[: tier + 1],
            "parameters": [parameter for parameter in kind.parameters if parameter.name in kept],
        }
    )


# A drive's builder needs `stiffness`, a compliant tier's value, so its rigid tier alone builds nothing to compare.
NO_RIGID_TIER = {"belt_pulley", "gear_pair", "lead_screw"}


def changed_by_a_higher_tier() -> list[str]:
    changed: list[str] = []
    compared = 0
    for kind, entry in tiered_parts():
        product = PRODUCTS[kind.category]
        for tier in range(len(kind.tiers) - 1):
            part = lower(kind, entry, tier)
            listing = part.model_copy(update={"values": dict(entry.values)})
            if listing.values == part.values:
                continue
            compared += 1
            if product(kind, listing) != product(kind, part):
                changed.append(f"{part.name} at {part.tier}")
    if compared == 0:
        raise ValueError("no shipped part lists a value of a tier above its own")
    return changed


@pytest.mark.req("LIB-006")
def test_a_type_without_its_higher_tiers_gives_a_lower_tier_part_the_same_result() -> None:
    compared: set[str] = set()
    for kind, entry in tiered_parts():
        for tier in range(len(kind.tiers) - 1):
            part = lower(kind, entry, tier)
            product = PRODUCTS[kind.category]
            result = product(kind, part)
            assert result == product(without_higher_tiers(kind, tier), part), (part.name, part.tier)
            if not isinstance(result, list):
                compared.add(kind.name)
    assert {kind.name for kind, _ in tiered_parts()} - compared == NO_RIGID_TIER
    assert len(compared) > 0


@pytest.mark.req("LIB-006")
def test_lib_006() -> None:
    """Adding a higher fidelity tier to a component type shall leave the results of every lower tier of that type
    unchanged: outside the signal layer a part at a lower tier that lists a higher tier's values runs as the lower
    tier, as sig.md has it for the signal types."""
    assert changed_by_a_higher_tier() == []
