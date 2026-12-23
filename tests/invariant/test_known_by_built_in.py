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
WIRING, CHECKS = "testing/core_wiring.py", "builder/preflight.py"
# What answers which built-in a type is: `core_type(instance)`, the fields it and a catalog entry read it from, and the
# `built_in(name)` of `validate`'s checks, which gives the declared one (`builder/preflight.py`).
LOOKUPS = ("core_type", "cpp", "built_in")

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


Held = Mapping[str, frozenset[str]]
Bound = Mapping[str, list[ast.expr]]
# A table's methods that give its keys, and those that look their first argument up in it; between them, the method that
# gives the instances on a built-in, and so no name (`validate`'s `view.of(built_in)`).
GIVES_KEYS = ("keys", "items", "copy")
GIVES_INSTANCES = ("of",)
LOOKS_UP = ("get", "pop", "count", "index", "setdefault", "remove", "discard", "__contains__", "__getitem__")


def strings(node: ast.AST | None, constants: Held, local: Held) -> frozenset[str]:
    """The strings an expression may hold: a literal, a constant by its name (`local`, a function's own names, before
    the modules'), or a collection of them (a table's keys). A comprehension holds those of what it goes over."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return frozenset({node.value})
    if isinstance(node, ast.Name):
        if node.id in local:
            return local[node.id]
        return constants.get(node.id, frozenset())
    if isinstance(node, ast.Attribute):
        return constants.get(node.attr, frozenset())
    parts: list[ast.AST | None] = []
    if isinstance(node, ast.Tuple | ast.List | ast.Set):
        parts = list(node.elts)
    elif isinstance(node, ast.Dict):
        parts = list(node.keys)
    elif isinstance(node, ast.DictComp):
        parts = [node.key, *(generator.iter for generator in node.generators)]
    elif isinstance(node, ast.SetComp | ast.ListComp | ast.GeneratorExp):
        parts = [node.elt, *(generator.iter for generator in node.generators)]
    elif isinstance(node, ast.BinOp):
        parts = [node.left, node.right]
    elif isinstance(node, ast.Starred):
        parts = [node.value]
    elif isinstance(node, ast.Call):
        if isinstance(node.func, ast.Attribute) and node.func.attr in GIVES_INSTANCES:
            return frozenset()
        parts = list(node.args)
        if isinstance(node.func, ast.Attribute) and node.func.attr in GIVES_KEYS:
            parts.append(node.func.value)
    return frozenset().union(*(strings(part, constants, local) for part in parts))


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
                        held = strings(node.value, found, {})  # type: ignore[attr-defined]
                        found[target.id] = found.get(target.id, frozenset()) | held
        if found == before:
            return found


def bindings(nodes: list[ast.AST]) -> dict[str, list[ast.expr]]:
    """What a function's own names are bound to: the values assigned to each, and for a loop's variable what the loop
    goes over (of a table's `items()`, the first of the pair)."""
    found: dict[str, list[ast.expr]] = {}

    def bind(target: ast.AST, value: ast.expr) -> None:
        if isinstance(target, ast.Name):
            found.setdefault(target.id, []).append(value)
        elif isinstance(target, ast.Tuple | ast.List):
            values = [value] * len(target.elts)
            if isinstance(value, ast.Tuple | ast.List) and len(value.elts) == len(target.elts):
                values = value.elts
            elif isinstance(value, ast.Call) and isinstance(value.func, ast.Attribute) and value.func.attr == "items":
                values = [value, *[ast.Constant(None)] * (len(target.elts) - 1)]
            for item, held in zip(target.elts, values, strict=True):
                bind(item, held)

    for node in nodes:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                bind(target, node.value)
        elif isinstance(node, ast.AnnAssign | ast.NamedExpr) and node.value is not None:
            bind(node.target, node.value)
        elif isinstance(node, ast.For | ast.comprehension):
            bind(node.target, node.iter)
    return found


def local_strings(bound: Bound, constants: Held) -> dict[str, frozenset[str]]:
    """The strings each of a function's own names may hold, one of them through another."""
    found: dict[str, frozenset[str]] = {name: frozenset() for name in bound}
    while True:
        before = dict(found)
        for name, values in bound.items():
            found[name] = frozenset().union(*(strings(value, constants, before) for value in values))
        if found == before:
            return found


def asks_the_built_in(node: ast.AST, bound: Bound) -> bool:
    if isinstance(node, ast.BoolOp):
        asked = [value for value in node.values if not (isinstance(value, ast.Constant) and value.value == "")]
        return len(asked) > 0 and all(asks_the_built_in(value, bound) for value in asked)
    if isinstance(node, ast.Call):
        return asks_the_built_in(node.func, {})
    if isinstance(node, ast.Attribute):
        return node.attr in LOOKUPS
    if isinstance(node, ast.Name):
        if node.id in bound:
            return all(asks_the_built_in(value, {}) for value in bound[node.id])
        return node.id in LOOKUPS
    return False


def a_type_name(node: ast.AST, bound: Bound) -> bool:
    """Whether an expression is some component's `.type`, or a name it was given to."""
    if isinstance(node, ast.Name):
        return any(a_type_name(value, {}) for value in bound.get(node.id, []))
    return isinstance(node, ast.Attribute) and node.attr == "type"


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


def named_comparisons(tree: ast.Module, constants: Held, names: frozenset[str]) -> set[str]:
    """The functions of a module that compare something other than a declared built-in with a type's name: by `==`,
    `!=`, `in` or `match`, by looking it up in a table keyed by such names, or by handing a `.type` and such a name to
    one call."""
    found: set[str] = set()
    for scope, nodes in scopes(tree):
        bound = bindings(nodes)
        if scope == "":
            bound = {}
        local = local_strings(bound, constants)
        pairs: list[tuple[ast.AST, ast.AST]] = []
        for node in nodes:
            if isinstance(node, ast.Compare):
                sides = [node.left, *node.comparators]
                for left, right in pairwise(sides):
                    pairs += [(left, right), (right, left)]
            elif isinstance(node, ast.Subscript):
                pairs.append((node.slice, node.value))
            elif isinstance(node, ast.Call):
                given = [*node.args, *(keyword.value for keyword in node.keywords)]
                pairs += [(one, other) for one in given if a_type_name(one, bound) for other in given]
                if isinstance(node.func, ast.Attribute) and node.func.attr in LOOKS_UP:
                    pairs += [(argument, node.func.value) for argument in node.args[:1]]
            elif isinstance(node, ast.Match):
                patterns = [item for case in node.cases for item in ast.walk(case.pattern)]
                pairs += [(node.subject, item.value) for item in patterns if isinstance(item, ast.MatchValue)]
        for asked, against in pairs:
            values: list[ast.AST] = [asked]
            if isinstance(asked, ast.Name) and asked.id in bound:
                values = list(bound[asked.id])
            literal = all(isinstance(v, ast.Constant) or len(strings(v, constants, local)) > 0 for v in values)
            named = not strings(against, constants, local).isdisjoint(names)
            if named and not literal and not asks_the_built_in(asked, bound):
                found.add(scope)
    return found


def package_trees() -> dict[str, ast.Module]:
    return {
        path.relative_to(PACKAGE).as_posix(): ast.parse(path.read_text(encoding="utf-8"))
        for path in sorted(PACKAGE.rglob("*.py"))
    }


def package_findings() -> set[tuple[str, str]]:
    trees = package_trees()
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
        ("return RAILS[item.type]", True),
        ("return item.type in KINDS", True),
        ('table = {"brake": 1}\n    return table[item.type]', True),
        ('kinds: tuple[str, ...] = ("brake",)\n    return item.type in kinds', True),
        ("table = {name: 1 for name in TABLE}\n    return table.get(item.type)", True),
        ("return any(item.type == name for name in TABLE)", True),
        ("for name, value in TABLE.items():\n        if item.type == name:\n            return value", True),
        ("return item.type in TABLE.keys()", True),
        ('return ("watchdog", "brake").count(item.type)', True),
        ("return list(TABLE).index(item.type)", True),
        ("return TABLE.pop(item.type)", True),
        ("return RAILS.get(item.type)", True),
        ("return is_kind(item.type, STEPPER)", True),
        ("kind = item.type\n    return is_kind(name=STEPPER, given=kind)", True),
        ("kind = STEPPER\n    kind = item.type\n    return kind == STEPPER", True),
        ('return TABLE.get(item.type or "")', True),
        ("return TABLE.get(core_type(item) or item.type)", True),
        ("return [item for item in view.of(STEPPER) if item.type == STEPPER]", True),
        ("return view.built_in(item) == STEPPER", False),
        ('return TABLE.get(view.built_in(item) or "")', False),
        ("found = view.of(STEPPER)\n    return found[item.index]", False),
        ("return RAILS[core_type(item)]", False),
        ("return any(core_type(item) == name for name in TABLE)", False),
        ("return is_kind(core_type(item), STEPPER)", False),
        ("return [name for name in TABLE if RAILS.get(name) is None]", False),
        ('table = {"steel": 1}\n    return table[item.type]', False),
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
    """Forms it does not find: `item.type.startswith("brake")`, an intersection of two sets, `getattr` by a name built
    of the type's, a helper that is given the component and the name and compares inside, and the names that are
    categories as well (`type_names`)."""
    header = """STEPPER = "stepper_behavioral"
TABLE = {STEPPER: 1, "brake": 2}
RAILS = {name: port for name, port in TABLE.items()}
KINDS = frozenset(name for name in TABLE)
"""
    tree = ast.parse(f"{header}\n\ndef asks(item):\n    {body}\n")
    found = named_comparisons(tree, module_constants({"module": tree}), type_names())
    assert found == {"asks"} & {name for name in ("asks",) if caught}


@pytest.mark.req("LIB-008")
@pytest.mark.parametrize(
    ("module", "scope", "now", "before"),
    [
        (WIRING, "signal_layer", "RAIL_INPUTS[core_type(instances[name])]", "RAIL_INPUTS[instances[name].type]"),
        (
            WIRING,
            "signal_layer",
            "if core_type(instances[name]) in RAIL_INPUTS",
            "if instances[name].type in RAIL_INPUTS",
        ),
        (WIRING, "signal_layer", "BUILT_IN_STAGES.get(core_type(instance), ", "BUILT_IN_STAGES.get(instance.type, "),
        (CHECKS, "_unfed", "if view.built_in(name) == AMPLIFIER:", "if view.kinds[name].name == AMPLIFIER:"),
        (CHECKS, "_View.label", 'WORDS.get(self.built_in(name) or "", ', 'WORDS.get(self.kinds[name].name or "", '),
    ],
)
def test_the_finder_sees_a_name_put_back_in_a_modules_own_text(module: str, scope: str, now: str, before: str) -> None:
    """Of the signal layer the lines brief M8-U1 took out (its rail table is a comprehension over the registry's table
    of built-ins); of `validate`'s checks two questions put to the type's name in place of its built-in."""
    text = (PACKAGE / module).read_text(encoding="utf-8")
    assert text.count(now) == 1
    constants = module_constants(package_trees())
    allowed = {scope for name, scope in ALLOWED if name == module}
    found = named_comparisons(ast.parse(text.replace(now, before)), constants, type_names())
    assert found - allowed == {scope}
