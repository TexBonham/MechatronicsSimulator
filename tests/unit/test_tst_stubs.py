"""The test runner's random draws (TST-029): the source of `mechsim/testing/`, read as syntax trees, uses no random
source but generators seeded from a run's own seed, and the draws repeat with the seed and differ between seeds with
every global source of randomness closed."""

from __future__ import annotations

import ast
import random
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import mechsim.testing.runner as runner
from mechsim.testing.runner import Services, draw_variation, module_seeds, variation_runs
from mechsim.testing.schema import ROOT, Variations
from tests.unit.test_runner import BIND, VARIATIONS, FreshDrivers, machine
from tests.unit.test_runner_fakes import MACHINE_CASE, FakeBuilder

TESTING = ROOT / "mechsim" / "testing"
SEEDED = ("numpy.random.SeedSequence", "numpy.random.default_rng")
ENTROPY_MODULES = ("random", "secrets", "uuid")
ENTROPY_CALLS = ("os.urandom", "os.getrandom")


# ===== Every random source in a module ======================================


def _imported(tree: ast.Module) -> dict[str, str]:
    """Each name an import binds in `tree`, with the dotted path it stands for."""
    names: dict[str, str] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for item in node.names:
                if item.asname is None:
                    top = item.name.split(".")[0]
                    names[top] = top
                else:
                    names[item.asname] = item.name
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module is not None:
            for item in node.names:
                names[item.asname or item.name] = f"{node.module}.{item.name}"
    return names


def _dotted(node: ast.AST, names: dict[str, str]) -> str | None:
    if isinstance(node, ast.Name):
        return names.get(node.id)
    if isinstance(node, ast.Attribute):
        base = _dotted(node.value, names)
        if base is not None:
            return f"{base}.{node.attr}"
    return None


def _within(path: str, module: str) -> bool:
    return path == module or path.startswith(f"{module}.")


Function = ast.FunctionDef | ast.AsyncFunctionDef
Scope = Function | ast.Module
# Calls that turn the run's seed into another, by function and why the result is still the run's.
SEED_FUNCTIONS = {"variation_seed": "a variation's own seed, a SeedSequence child of the case's (TST-026)"}


def _is_seed(name: str) -> bool:
    return name == "seed" or name.endswith("_seed")


def _parameters(scope: Scope) -> list[str]:
    if isinstance(scope, ast.Module):
        return []
    listed = scope.args
    return [item.arg for item in (*listed.posonlyargs, *listed.args, *listed.kwonlyargs)]


def _scopes(tree: ast.Module) -> dict[ast.AST, Scope]:
    """The function, or the module, each node of `tree` stands in; a parameter's default stands outside its own."""
    found: dict[ast.AST, Scope] = {}

    def walk(node: ast.AST, scope: Scope) -> None:
        body: list[ast.stmt] = []
        if isinstance(node, Function):
            body = node.body
        for child in ast.iter_child_nodes(node):
            inside = scope
            if isinstance(node, Function) and child in body:
                inside = node
            found[child] = inside
            walk(child, inside)

    walk(tree, tree)
    return found


class Seeds:
    """Where each generator's seed in one module comes from. It is the run's when it is, by plain assignments alone,
    a parameter or a field named `seed` or `*_seed`, or a call of `SEED_FUNCTIONS`; every caller in the module must
    then pass the run's seed for that parameter, by the same rule."""

    def __init__(self, tree: ast.Module, names: dict[str, str]) -> None:
        self._names = names
        self._scopes = _scopes(tree)
        self._calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]
        self.seeded: list[str] = []
        self.refused: list[str] = []
        asked: set[tuple[str, str]] = set()
        waiting: list[tuple[ast.Call, str, list[ast.expr]]] = []
        for call in self._calls:
            target = _dotted(call.func, names)
            if target in SEEDED:
                self.seeded.append(target)
                waiting.append((call, target, self._first(call)))
                others = [
                    *call.args[1:],
                    *(item.value for item in call.keywords if item.arg not in ("seed", "entropy")),
                ]
                if any(isinstance(node, ast.Call) for other in others for node in ast.walk(other)):
                    self.refused.append(f"{call.lineno}: {target} takes a call beside its seed")
        while len(waiting) > 0:
            call, target, given = waiting.pop()
            scope = self._scopes[call]
            reached: set[str] = set()
            if len(given) != 1 or not self._traced(given[0], scope, reached):
                shown = ", ".join(ast.unparse(item) for item in given) or "nothing"
                self.refused.append(f"{call.lineno}: {target} seeded by {shown}, not by the run's seed")
                continue
            if isinstance(scope, ast.Module):
                continue
            for parameter in sorted(reached):
                if (scope.name, parameter) not in asked:
                    asked.add((scope.name, parameter))
                    waiting += self._callers(scope, parameter)

    def _first(self, call: ast.Call) -> list[ast.expr]:
        return [*call.args[:1], *(item.value for item in call.keywords if item.arg in ("seed", "entropy"))]

    def _callers(self, function: Function, parameter: str) -> list[tuple[ast.Call, str, list[ast.expr]]]:
        listed = _parameters(function)
        place = listed.index(parameter)
        found: list[tuple[ast.Call, str, list[ast.expr]]] = []
        for call in self._calls:
            at = place
            if isinstance(call.func, ast.Attribute) and call.func.attr == function.name:
                at -= len({"self", "cls"} & set(listed[:1]))
            elif not (isinstance(call.func, ast.Name) and call.func.id == function.name):
                continue
            given = [*call.args[at : at + 1], *(item.value for item in call.keywords if item.arg == parameter)]
            found.append((call, f"{function.name}({parameter})", given))
        return found

    def _traced(self, value: ast.expr, scope: Scope, reached: set[str], within: tuple[str, ...] = ()) -> bool:
        if isinstance(value, ast.Attribute):
            base = value.value
            while isinstance(base, ast.Attribute):
                base = base.value
            return _is_seed(value.attr) and isinstance(base, ast.Name) and base.id not in self._names
        if isinstance(value, ast.Call):
            known = isinstance(value.func, ast.Name) and value.func.id in SEED_FUNCTIONS
            return known and len(value.args) > 0 and self._traced(value.args[0], scope, reached, within)
        if not isinstance(value, ast.Name) or value.id in within:
            return False
        bound = [node for node, own in self._scopes.items() if own is scope and self._binds(node, value.id)]
        assigned = [node for node in bound if isinstance(node, ast.Assign)]
        parameter = value.id in _parameters(scope)
        if len(bound) != 2 * len(assigned) or not (parameter or len(assigned) > 0):
            return False
        if parameter:
            if not _is_seed(value.id):
                return False
            reached.add(value.id)
        return all(self._traced(node.value, scope, reached, (*within, value.id)) for node in assigned)

    def _binds(self, node: ast.AST, name: str) -> bool:
        """A plain assignment to the name, or the name as any target: two nodes for the first, one for another."""
        if isinstance(node, ast.Assign):
            target = node.targets[0]
            return len(node.targets) == 1 and isinstance(target, ast.Name) and target.id == name
        return isinstance(node, ast.Name) and node.id == name and isinstance(node.ctx, ast.Store)


def _uses(node: ast.AST, names: dict[str, str]) -> Iterator[str]:
    if isinstance(node, ast.Call):
        target = _dotted(node.func, names)
        if target in SEEDED:
            for argument in [*node.args, *(item.value for item in node.keywords)]:
                yield from _uses(argument, names)
            return
        for argument in node.args:
            if isinstance(argument, ast.Constant) and argument.value in (*ENTROPY_MODULES, "numpy.random"):
                yield f"{node.lineno}: {ast.unparse(node)} imports a random source by name"
    if isinstance(node, ast.Import):
        for item in node.names:
            if item.name in ENTROPY_MODULES:
                yield f"{node.lineno}: import {item.name}"
    if isinstance(node, ast.ImportFrom):
        star = node.module == "numpy.random" and node.names[0].name == "*"
        if star or node.module in ENTROPY_MODULES:
            yield f"{node.lineno}: from {node.module} import {node.names[0].name}"
    path = _dotted(node, names)
    if path is not None:
        entropy = path in ENTROPY_CALLS or any(_within(path, module) for module in ENTROPY_MODULES)
        # A `Generator` in an annotation draws nothing: making one takes a bit generator, itself refused here.
        if entropy or (_within(path, "numpy.random") and path != "numpy.random.Generator"):
            yield f"{getattr(node, 'lineno', 0)}: {path}"
        return
    for child in ast.iter_child_nodes(node):
        yield from _uses(child, names)


def random_sources(source: str) -> tuple[list[str], list[str]]:
    """The uses of a random source in `source` that are not a generator seeded from the run, and the seeded ones."""
    tree = ast.parse(source)
    names = _imported(tree)
    seeds = Seeds(tree, names)
    return [*_uses(tree, names), *seeds.refused], seeds.seeded


@pytest.mark.req("TST-029")
def test_the_runner_reads_no_random_source_but_generators_seeded_from_its_run() -> None:
    modules = sorted(TESTING.rglob("*.py"))
    assert TESTING / "runner.py" in modules
    found: list[str] = []
    seeded: list[str] = []
    for path in modules:
        others, own = random_sources(path.read_text(encoding="utf-8"))
        found.extend(f"{path.relative_to(ROOT).as_posix()}:{line}" for line in others)
        seeded.extend(own)
    assert found == []
    assert set(seeded) == set(SEEDED)
    assert set(SEED_FUNCTIONS) <= {name for name, value in vars(runner).items() if callable(value)}


@pytest.mark.req("TST-029")
@pytest.mark.parametrize(
    "source",
    [
        "import random\n",
        "from random import gauss as g\n",
        "import secrets as s\ns.randbits(8)\n",
        "import uuid\n",
        "import os\nos.urandom(8)\n",
        "import os as o\nseed = o.getrandom(8)\n",
        "import numpy as np\nnp.random.normal()\n",
        "import numpy as np\ndraw = np.random.uniform\n",
        "import numpy as np\nsource = np.random\n",
        "import numpy as np\nnp.random.default_rng()\n",
        "import numpy as np\nnp.random.default_rng(None)\n",
        "import numpy as np\nnp.random.default_rng(7)\n",
        "import numpy as np\nmake = np.random.default_rng\n",
        "import numpy as np\nnp.random.SeedSequence(spawn_key=(1,))\n",
        "import time\nimport numpy as np\nnp.random.default_rng(time.time_ns())\n",
        "import numpy as np\ndef f(seed):\n    np.random.default_rng(seed + np.random.randint(9))\n",
        "import numpy.random as r\nr.rand()\n",
        "from numpy import random\nrandom.rand()\n",
        "from numpy.random import default_rng\ndefault_rng()\n",
        "from numpy.random import *\n",
        "import numpy as np\ndef f(seed):\n    return np.random.Generator(np.random.PCG64(seed))\n",
        "import importlib\nimportlib.import_module('random')\n",
        "__import__('numpy.random')\n",
        "import numpy as np\ndef f(name):\n    return np.random.default_rng(hash(name))\n",
        "import numpy as np\ndef f():\n    return np.random.default_rng(id(f))\n",
        "import numpy as np\nSEED = 7\nrng = np.random.default_rng(SEED)\n",
        "import numpy as np\nseed = 7\nrng = np.random.default_rng(seed)\n",
        "import numpy as np\ndef f():\n    return np.random.default_rng(seed)\n",
        "import numpy as np\ndef f(name):\n    return np.random.default_rng(name)\n",
        "import time\nimport numpy as np\ndef f():\n    seed = time.time_ns()\n    np.random.default_rng(seed)\n",
        "import numpy as np\ndef f(seed, name):\n    seed = hash(name)\n    return np.random.default_rng(seed)\n",
        "import numpy as np\ndef f(seed):\n    seed += 1\n    return np.random.default_rng(seed)\n",
        "import numpy as np\ndef f(seed):\n    for seed in range(3):\n        np.random.default_rng(seed)\n",
        "import numpy as np\ndef f(name):\n    a = b\n    b = a\n    return np.random.default_rng(a)\n",
        "import settings\nimport numpy as np\nrng = np.random.default_rng(settings.seed)\n",
        "import numpy as np\ndef f(seed, name):\n    np.random.SeedSequence(seed, spawn_key=(hash(name),))\n",
        "import numpy as np\ndef f(seed):\n    np.random.default_rng(seed)\ndef g(name):\n    f(hash(name))\n",
        "import numpy as np\nclass A:\n    def f(self, seed):\n        np.random.default_rng(seed)\n"
        "    def g(self, name):\n        self.f(hash(name))\n",
        "import numpy as np\ndef f(seed=7):\n    np.random.default_rng(seed)\ndef g():\n    f()\n",
        "import numpy as np\ndef f(x, seed):\n    np.random.default_rng(seed)\ndef g(seed):\n    f(1, seed)\ng(3)\n",
    ],
)
def test_the_scan_finds_a_random_source_outside_the_runs_seed(source: str) -> None:
    others, _ = random_sources(source)
    assert len(others) > 0


@pytest.mark.req("TST-029")
@pytest.mark.parametrize(
    "source",
    [
        "import numpy as np\ndef f(seed):\n    return np.random.default_rng(seed).normal()\n",
        "import numpy as np\ndef f(seed, k):\n    return np.random.SeedSequence(seed, spawn_key=(k,))\n",
        "from numpy.random import default_rng as make\ndef f(seed):\n    return make(seed=seed)\n",
        "import numpy as np\ndef f(generator: np.random.Generator):\n    return generator.normal()\n",
        "import numpy as np\ndef f(case):\n    own = case.seed\n    return np.random.default_rng(own)\n",
        "import numpy as np\ndef f(seed):\n    np.random.default_rng(seed)\n"
        "def g(case):\n    f(variation_seed(case.seed, 1))\n",
    ],
)
def test_the_scan_accepts_a_generator_seeded_from_the_run(source: str) -> None:
    others, _ = random_sources(source)
    assert others == []


# ===== The draws ============================================================


def _closed(*arguments: Any, **named: Any) -> Any:
    raise AssertionError("a draw from a global random source")


@pytest.fixture
def no_global_source(monkeypatch: pytest.MonkeyPatch) -> None:
    """Every module-level draw of `random` and `numpy.random` raises; generator and seed classes stay."""
    closed = 0
    for module in (random, np.random):
        for name in dir(module):
            value = getattr(module, name)
            if name.startswith("_") or name == "default_rng" or isinstance(value, type) or not callable(value):
                continue
            monkeypatch.setattr(module, name, _closed)
            closed += 1
    assert closed > 0


def _variations(distribution: str) -> Variations:
    parameters = [
        {"parameter": "${mass}", "distribution": distribution, "spread": "0.1 kg"},
        {"parameter": "${length}", "distribution": distribution, "spread": "0.01 m"},
    ]
    return Variations.model_validate({"count": 2, "parameters": parameters})


@pytest.mark.req("TST-029")
@pytest.mark.usefixtures("no_global_source")
@pytest.mark.parametrize("distribution", ["normal", "uniform"])
def test_the_draws_are_the_seeds_alone(distribution: str) -> None:
    # tst.md, "Seed of each seeded variation": value = nominal + spread x draw, the draws in file order from
    # `default_rng(seed)`; 17 significant digits return the double exactly.
    variations = _variations(distribution)
    nominals = {"${mass}": "1 kg", "${length}": "0.5 m"}
    drawn = {seed: draw_variation(variations, seed, nominals) for seed in (0, 1, 2**64 - 1)}
    for seed, values in drawn.items():
        assert draw_variation(variations, seed, nominals) == values
        own = np.random.default_rng(seed)
        if distribution == "normal":
            expected = [float(own.standard_normal()), float(own.standard_normal())]
        else:
            expected = [float(own.uniform(-1.0, 1.0)), float(own.uniform(-1.0, 1.0))]
        assert [float(text.split()[0]) for _, text in values] == [1.0 + 0.1 * expected[0], 0.5 + 0.01 * expected[1]]
    assert len(set(drawn.values())) == len(drawn)


@pytest.mark.req("TST-029")
@pytest.mark.usefixtures("no_global_source")
def test_module_seeds_are_the_runs_children() -> None:
    names = ("physics", "x_encoder", "recorder")
    seeds = module_seeds(7, names)
    children = np.random.SeedSequence(7).spawn(len(names))
    assert seeds == tuple(
        (name, int(child.generate_state(1, dtype=np.uint64)[0])) for name, child in zip(names, children, strict=True)
    )
    assert module_seeds(7, names) == seeds
    assert not {seed for _, seed in seeds} & {seed for _, seed in module_seeds(8, names)}


@pytest.mark.req("TST-029")
def test_whole_variation_runs_draw_from_no_global_source(tmp_path: Path, request: pytest.FixtureRequest) -> None:
    designs, case = machine(tmp_path, MACHINE_CASE + VARIATIONS)
    request.getfixturevalue("no_global_source")
    results = variation_runs(case, Services(FreshDrivers(), FakeBuilder(), designs_root=designs), BIND, None)
    again = variation_runs(case, Services(FreshDrivers(), FakeBuilder(), designs_root=designs), BIND, None)
    drawn = [result.score.variation for result in results]
    assert len(set(drawn)) == 3
    assert [result.score.variation for result in again] == drawn
