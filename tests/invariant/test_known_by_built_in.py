"""LIB-008: no code of `mechsim/` asks a component type its name. A user's type runs on a shipped model by the C++
built-in its catalog entry declares (`core_type`, `plugin.cpp`) or by its category, so a comparison with a shipped
type's name, or a table looked up by one, leaves the user's type out, often without a word. The code is parsed: a name
in a message, a docstring or an annotation is no finding."""

from __future__ import annotations

import ast
from collections.abc import Iterator, Mapping
from itertools import pairwise
from typing import get_args

import pytest

from mechsim.library.registry import default_registry
from mechsim.library.schema import Category
from mechsim.testing.schema import ROOT

PACKAGE = ROOT / "mechsim"
# What answers which built-in a type is: `core_type(instance)`, and the fields it and a catalog entry read it from.
LOOKUPS = ("core_type", "cpp")

# Where a type's name is still compared, by module and function, and why. All of it is brief M8-U2's: the design's
# `senses` and `acts_on` tables and the transmissions' three neutral forms.
DESIGN = "the design's `senses` and `acts_on` are given by the type's name until its catalog entry says them"
FORM = "the neutral model's transmission form, not a component type, until a type's catalog entry names its form"
TRANSMISSION = "a transmission is built by its type's name until its catalog entry names its neutral form"
ALLOWED: dict[tuple[str, str], str] = {
    ("builder/physics.py", "_damped"): FORM,
    ("builder/physics.py", "_scan_pending"): TRANSMISSION,
    ("builder/physics.py", "_transmission"): TRANSMISSION,
    ("builder/physics.py", "build_physics"): TRANSMISSION,
    ("design/schema.py", "_check_acts_on"): DESIGN,
    ("design/schema.py", "_check_senses"): DESIGN,
    ("physics/neutral.py", "_transmission_problems"): FORM,
    ("testing/core_wiring.py", "brake_parameters"): FORM,
    ("testing/core_wiring.py", "driven_per_shaft_radian"): FORM,
}


def type_names() -> frozenset[str]:
    """The shipped types' names. One that is a category as well (`bearing`, `rope`) is left out: the code means the
    category."""
    return frozenset(default_registry().type_names()) - frozenset(get_args(Category))


# ===== Finder ===============================================================


def strings(node: ast.AST | None, constants: Mapping[str, frozenset[str]]) -> frozenset[str]:
    """The strings an expression may hold: a literal, a module constant by its name, or a collection of them (a
    table's keys)."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return frozenset({node.value})
    if isinstance(node, ast.Name):
        return constants.get(node.id, frozenset())
    if isinstance(node, ast.Attribute):
        return constants.get(node.attr, frozenset())
    parts: list[ast.AST | None] = []
    if isinstance(node, ast.Tuple | ast.List | ast.Set):
        parts = list(node.elts)
    elif isinstance(node, ast.Dict):
        parts = list(node.keys)
    elif isinstance(node, ast.BinOp):
        parts = [node.left, node.right]
    elif isinstance(node, ast.Starred):
        parts = [node.value]
    elif isinstance(node, ast.Call):
        parts = list(node.args)
    return frozenset().union(*(strings(part, constants) for part in parts))


def module_constants(trees: Mapping[str, ast.Module]) -> dict[str, frozenset[str]]:
    """The strings of every module-level name of the package, by the name; imports keep it. Repeated until nothing is
    added, since a constant may be built of others."""
    found: dict[str, frozenset[str]] = {}
    while True:
        before = dict(found)
        for tree in trees.values():
            for node in tree.body:
                targets: list[ast.expr] = []
                if isinstance(node, ast.Assign):
                    targets = node.targets
                elif isinstance(node, ast.AnnAssign):
                    targets = [node.target]
                for target in targets:
                    if isinstance(target, ast.Name):
                        held = strings(node.value, found)  # type: ignore[attr-defined]
                        found[target.id] = found.get(target.id, frozenset()) | held
        if found == before:
            return found


def asks_the_built_in(node: ast.AST, local: Mapping[str, list[ast.expr]]) -> bool:
    if isinstance(node, ast.Call):
        return asks_the_built_in(node.func, {})
    if isinstance(node, ast.Attribute):
        return node.attr in LOOKUPS
    if isinstance(node, ast.Name):
        if node.id in local:
            return all(asks_the_built_in(value, {}) for value in local[node.id])
        return node.id in LOOKUPS
    return False


def scopes(tree: ast.Module) -> Iterator[tuple[str, list[ast.AST]]]:
    """Each function with the nodes of its own, and the module's as `""`; a nested function's are its parent's."""
    inside: set[int] = set()
    for item in tree.body:
        members: list[ast.AST] = [item]
        prefix = ""
        if isinstance(item, ast.ClassDef):
            members = list(item.body)
            prefix = f"{item.name}."
        for member in members:
            if isinstance(member, ast.FunctionDef | ast.AsyncFunctionDef):
                nodes = list(ast.walk(member))
                inside.update(map(id, nodes))
                yield f"{prefix}{member.name}", nodes
    yield "", [node for node in ast.walk(tree) if id(node) not in inside]


def named_comparisons(tree: ast.Module, constants: Mapping[str, frozenset[str]], names: frozenset[str]) -> set[str]:
    """The functions of a module that compare something other than a declared built-in with a type's name: by `==`,
    `!=`, `in` or `match`, or by looking it up in a table keyed by such names."""
    found: set[str] = set()
    for scope, nodes in scopes(tree):
        local: dict[str, list[ast.expr]] = {}
        for node in nodes:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name):
                        local.setdefault(target.id, []).append(node.value)
        pairs: list[tuple[ast.AST, ast.AST]] = []
        for node in nodes:
            if isinstance(node, ast.Compare):
                sides = [node.left, *node.comparators]
                for left, right in pairwise(sides):
                    pairs += [(left, right), (right, left)]
            elif isinstance(node, ast.Subscript):
                pairs.append((node.slice, node.value))
            elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "get":
                pairs += [(argument, node.func.value) for argument in node.args[:1]]
            elif isinstance(node, ast.Match):
                patterns = [item for case in node.cases for item in ast.walk(case.pattern)]
                pairs += [(node.subject, item.value) for item in patterns if isinstance(item, ast.MatchValue)]
        for asked, against in pairs:
            named = not strings(against, constants).isdisjoint(names) and len(strings(asked, constants)) == 0
            if named and not asks_the_built_in(asked, local):
                found.add(scope)
    return found


def package_findings() -> set[tuple[str, str]]:
    trees = {
        path.relative_to(PACKAGE).as_posix(): ast.parse(path.read_text(encoding="utf-8"))
        for path in sorted(PACKAGE.rglob("*.py"))
    }
    constants = module_constants(trees)
    names = type_names()
    return {(module, scope) for module, tree in trees.items() for scope in named_comparisons(tree, constants, names)}


# ===== Tests ================================================================


@pytest.mark.req("LIB-008")
def test_a_types_name_is_compared_nowhere_but_where_brief_m8_u2_takes_it_out() -> None:
    assert package_findings() == set(ALLOWED)


@pytest.mark.req("LIB-008")
@pytest.mark.parametrize(
    ("body", "caught"),
    [
        ('return item.type == "brake"', True),
        ('return "brake" != item.type', True),
        ("return item.type == STEPPER", True),
        ("return item.type != registry.STEPPER", True),
        ('return item.type in ("watchdog", "brake")', True),
        ("return item.type in TABLE", True),
        ("return TABLE[item.type]", True),
        ("return TABLE.get(item.type, 0)", True),
        ("kind = item.type\n    return kind == STEPPER", True),
        ("kind = core_type(item)\n    kind = item.type\n    return kind == STEPPER", True),
        ('match item.type:\n        case "brake":\n            return 1', True),
        ("return core_type(item) == STEPPER", False),
        ("return wiring.core_type(item) in TABLE", False),
        ("return kind.plugin.cpp == STEPPER", False),
        ("return TABLE[core_type(item)]", False),
        ("kind = core_type(item)\n    return kind == STEPPER", False),
        ('return item.category == "rope"', False),
        ('raise ValueError(f"a brake {item.type}: brake")', False),
        ('return TABLE["brake"]', False),
    ],
)
def test_the_finder_sees_a_comparison_in_each_form_and_no_message(body: str, caught: bool) -> None:
    source = f'STEPPER = "stepper_behavioral"\nTABLE = {{STEPPER: 1, "brake": 2}}\n\n\ndef asks(item):\n    {body}\n'
    tree = ast.parse(source)
    found = named_comparisons(tree, module_constants({"module": tree}), type_names())
    assert found == {"asks"} & {name for name in ("asks",) if caught}
