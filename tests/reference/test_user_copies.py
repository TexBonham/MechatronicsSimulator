"""The reference tests of the shipped component types (LIB-021), run as they stand on a user's copy of each type: the
same data under another name (LIB-008). A copy that gave another number than the type it copies would miss the closed
form.

The run's catalog holds the user's type and parts in the place of the shipped ones, which it does not have, and each
design a test builds, and each argument that names the type or a part of it, names the user's. That it is the copy that
ran is shown by taking it out: the same test then stops at the type or part that is missing.

Five types are not here, for no catalog is read in their reference tests, and so no name: `brake`,
`incremental_encoder`, `load_cell`, `load_cell_amplifier` and `serial_imu` are tested in C++
(`core/signals/tests/test_reference_*.cpp`) on the built-in they name, which their copy names as well. `payload` has no
reference test, for no run reads it.
"""

from __future__ import annotations

import importlib
import inspect
import itertools
import re
import sys
from collections.abc import Callable, Iterator, Mapping
from functools import partial
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest

from mechsim.design.schema import Design
from mechsim.library.registry import Registry, default_registry
from tests.unit.test_library_user_copies import USER, part_names, shipped_files, swapped, write_copy

HERE = Path(__file__).resolve().parent
TESTED_IN_CPP = {"brake", "incremental_encoder", "load_cell", "load_cell_amplifier", "serial_imu"}
READ_BY_NO_RUN = {"payload"}
# These read a part's numbers for the closed form, the shipped part's, or the copy's where a case names it (the rope's),
# and build nothing with the catalog they read.
CLOSED_FORMS = {
    "tests.reference.screw_axis_support",
    "tests.reference.test_integrity_bearing",
    "tests.reference.test_shipped_load_types",
}
Reference = Callable[..., None]


# ===== The reference tests ==================================================


def _marks(holder: Any, name: str) -> list[Any]:
    marks = getattr(holder, "pytestmark", [])
    if not isinstance(marks, list):
        marks = [marks]
    return [mark for mark in marks if mark.name == name]


def modules() -> list[ModuleType]:
    paths = [path for path in sorted(HERE.glob("test_*.py")) if path.name != Path(__file__).name]
    return [importlib.import_module(f"tests.reference.{path.stem}") for path in paths]


def citing(module: ModuleType) -> dict[str, Reference]:
    """Each test that cites LIB-021 by its own mark, its class's or the module's."""
    found: dict[str, Reference] = {}
    for name, held in vars(module).items():
        holders: list[Any] = [module]
        tests = {name: held}
        if inspect.isclass(held):
            holders, tests = [module, held], {f"{name}.{item}": value for item, value in vars(held).items()}
        for test, function in tests.items():
            marks = [mark for holder in (*holders, function) for mark in _marks(holder, "req")]
            if test.rpartition(".")[2].startswith("test_") and any("LIB-021" in mark.args for mark in marks):
                found[test] = function
    return found


def types_of(function: Reference) -> list[str]:
    listed = re.search(r"LIB-021: ((?:`\w+`(?:,\s+)?)+)", function.__doc__ or "")
    if listed is None:
        return []
    return re.findall(r"`(\w+)`", listed.group(1))


def references() -> list[tuple[str, Reference]]:
    """Each test function that cites LIB-021, once for each type its docstring says it is of."""
    tests = [item for module in modules() for item in citing(module).items() if "." not in item[0]]
    return [(kind, function) for _, function in tests for kind in types_of(function)]


def not_found(module: ModuleType) -> list[str]:
    """The tests of the module that cite LIB-021 and are not run on a copy: a method, or no type in the docstring."""
    return [name for name, function in citing(module).items() if "." in name or len(types_of(function)) == 0]


def calls(kind: str, function: Reference) -> list[dict[str, Any]]:
    """The arguments of each of the test's cases; of a test of several types, which it takes by name, those of
    `kind`."""
    choices: list[list[dict[str, Any]]] = []
    for mark in _marks(function, "parametrize"):
        names, values = mark.args
        if isinstance(names, str):
            names, values = (names,), [(value,) for value in values]
        choices.append([dict(zip(names, value, strict=True)) for value in values])
    found = [{name: value for part in chosen for name, value in part.items()} for chosen in itertools.product(*choices)]
    several = [other for other, test in references() if test is function]
    if len(several) == 1:
        return found
    return [arguments for arguments in found if kind in arguments.values()]


# ===== The copy =============================================================


def _named(value: Any, words: Mapping[str, str]) -> Any:
    if isinstance(value, tuple):
        return tuple(_named(item, words) for item in value)
    if isinstance(value, str):
        return words.get(value, value)
    return value


def _same(registry: Registry) -> Registry:
    return registry


def _forget() -> None:
    """The runs that tests of one module share are made anew, on the catalog of the moment."""
    for name, module in list(sys.modules.items()):
        if name.startswith("tests.reference."):
            for held in vars(module).values():
                if held is not default_registry and hasattr(held, "cache_clear"):
                    held.cache_clear()


class Copy:
    """A user's copy of `kind`: in the place of the shipped type for the simulator (`registry`; `without` has neither),
    beside it for the closed forms, which may ask for a part of either."""

    def __init__(self, kind: str, folder: Path) -> None:
        shipped, file = default_registry(), folder / "user.yaml"
        self.kind = kind
        self.names = part_names(kind)
        if kind == "fastener_grade":
            # A class and size find their part by its name (LIB-039), which the user's then has too.
            self.names = {name: name for name in self.names}
        write_copy(kind, self.names, file)
        self.without = shipped.without(shipped_files()[kind])
        self.registry = self.without.joined([file])
        assert not self.registry.has_type(kind)
        self.beside = shipped
        if kind != "fastener_grade":
            self.beside = shipped.joined([file])

    def put(self, patch: pytest.MonkeyPatch, registry: Registry) -> None:
        validate = Design.model_validate

        def on_the_copy(data: Any, **options: Any) -> Design:
            return validate(swapped(data, self.kind, self.names), **options)

        patch.setattr(Design, "model_validate", staticmethod(on_the_copy))
        for name, module in list(sys.modules.items()):
            if name == __name__ or not name.startswith(("mechsim.", "tests.reference.")):
                continue
            if vars(module).get("default_registry") is default_registry:
                given = registry
                if name in CLOSED_FORMS:
                    given = self.beside
                patch.setattr(module, "default_registry", partial(_same, given))

    def run(self, function: Reference, arguments: Mapping[str, Any], folder: Path) -> None:
        words = {self.kind: f"{USER}{self.kind}", **self.names}
        given = {name: _named(value, words) for name, value in arguments.items()}
        if "tmp_path" in inspect.signature(function).parameters:
            folder.mkdir()
            given["tmp_path"] = folder
        print(f"{self.kind}: {function.__name__} {given}")
        _forget()
        function(**given)


@pytest.fixture
def forgetting() -> Iterator[None]:
    yield
    _forget()


# ===== LIB-008 ==============================================================


@pytest.mark.req("LIB-008")
def test_every_shipped_type_with_a_reference_test_in_python_is_tried() -> None:
    found = {kind for kind, _ in references()}
    assert found.isdisjoint(TESTED_IN_CPP | READ_BY_NO_RUN)
    assert found | TESTED_IN_CPP | READ_BY_NO_RUN == set(default_registry().type_names())
    assert all(len(calls(kind, function)) > 0 for kind, function in references())
    assert [f"{module.__name__}: {name}" for module in modules() for name in not_found(module)] == []


def _made(docstring: str | None = None) -> Reference:
    def function() -> None:
        pass

    function.__doc__ = docstring
    return function


@pytest.mark.req("LIB-008")
def test_a_reference_test_that_is_not_run_on_a_copy_is_named() -> None:
    of_a_type, cited = "LIB-021: `hook`.", pytest.mark.req("LIB-021")
    module = ModuleType("test_made")
    held = {
        "test_found": cited(_made(of_a_type)),
        "test_of_no_type": cited(_made()),
        "test_of_another_row": _made(of_a_type),
        "TestMarked": cited(type("TestMarked", (), {"test_method": _made(of_a_type)})),
        "TestOne": type("TestOne", (), {"test_method": cited(_made(of_a_type)), "test_other": _made(of_a_type)}),
    }
    vars(module).update(held)
    missed = ["test_of_no_type", "TestMarked.test_method", "TestOne.test_method"]
    assert not_found(module) == missed
    assert set(citing(module)) == {"test_found", *missed}
    vars(module).update(pytestmark=cited, test_unmarked=_made())
    assert not_found(module) == [*missed, "TestOne.test_other", "test_unmarked"]
    assert "test_of_another_row" in citing(module)


@pytest.mark.req("LIB-008")
@pytest.mark.usefixtures("forgetting")
@pytest.mark.parametrize(("kind", "function"), [pytest.param(*item, id=item[0]) for item in references()])
def test_a_users_copy_of_a_type_passes_the_types_reference_test(tmp_path: Path, kind: str, function: Reference) -> None:
    copy = Copy(kind, tmp_path / "catalog")
    cases = calls(kind, function)
    missing = f"{USER}|no fastener grade"
    with pytest.MonkeyPatch.context() as patch:
        copy.put(patch, copy.without)
        for number, arguments in enumerate(cases):
            with pytest.raises(Exception, match=missing):
                copy.run(function, arguments, tmp_path / f"missing-{number}")
    with pytest.MonkeyPatch.context() as patch:
        copy.put(patch, copy.registry)
        for number, arguments in enumerate(cases):
            copy.run(function, arguments, tmp_path / str(number))
