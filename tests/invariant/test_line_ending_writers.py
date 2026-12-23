"""INV-021: the text-write spellings a scan can see in `mechsim/` and `tools/` must pass an explicit, non-None
`newline` (round 6 ruling 18); fresh files and write-backs go through `mechsim/textfiles.py`, which writes bytes. What
a scan cannot see (a `write_bytes` of unnormalised text, a handle from elsewhere) is left to the per-writer unit cases
in `tests/unit/test_line_endings.py`."""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT

SCANNED = ("mechsim", "tools")

# Reviewed calls the scan flags that are no text writes, by repository path and the line's text: reads through an
# object's own `open(path)` (not `Path.open(mode)`).
ALLOWED: frozenset[tuple[str, str]] = frozenset(
    {("mechsim/facade/service.py", "metadata, view = reader.open(archive)")}
)

TEMPORARY = frozenset({"NamedTemporaryFile", "TemporaryFile", "SpooledTemporaryFile"})
BUFFERS = frozenset({"StringIO"})


def _name(function: ast.expr) -> str:
    if isinstance(function, ast.Attribute):
        return function.attr
    if isinstance(function, ast.Name):
        return function.id
    return ""


def _owner(function: ast.expr) -> str:
    if isinstance(function, ast.Attribute) and isinstance(function.value, ast.Name):
        return function.value.id
    return ""


def _argument(call: ast.Call, keyword: str, position: int) -> ast.expr | None:
    for item in call.keywords:
        if item.arg == keyword:
            return item.value
    if len(call.args) > position:
        return call.args[position]
    return None


def _literal(mode: ast.expr | None) -> str | None:
    if isinstance(mode, ast.Constant) and isinstance(mode.value, str):
        return mode.value
    return None


def _text_write(mode: ast.expr | None, default: str) -> bool:
    text = default
    if mode is not None:
        literal = _literal(mode)
        if literal is None:
            return True
        text = literal
    return "b" not in text and any(letter in text for letter in "wax+")


def _has_newline(call: ast.Call) -> bool:
    for item in call.keywords:
        if item.arg == "newline":
            return not (isinstance(item.value, ast.Constant) and item.value.value is None)
    return False


def _buffers(tree: ast.Module) -> set[str]:
    """Names bound to a `StringIO` or to an instance of a class the module defines (its own text buffer)."""
    classes = {node.name for node in ast.walk(tree) if isinstance(node, ast.ClassDef)}
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Call):
            called = _name(node.value.func)
            if called in BUFFERS or called in classes:
                names.update(target.id for target in node.targets if isinstance(target, ast.Name))
    return names


def _flagged(call: ast.Call, buffers: set[str]) -> bool:
    function = call.func
    name = _name(function)
    owner = _owner(function)
    if name == "dump":
        if owner == "json":
            return True
        target = _argument(call, "stream", 1)
        if target is None:
            return False
        return not (isinstance(target, ast.Name) and target.id in buffers)
    if _has_newline(call):
        return False
    if name == "write_text" and isinstance(function, ast.Attribute):
        return True
    if name == "open" and (isinstance(function, ast.Name) or owner == "io"):
        return _text_write(_argument(call, "mode", 1), "r")
    if name == "fdopen" and owner == "os":
        return _text_write(_argument(call, "mode", 1), "r")
    if name in TEMPORARY:
        return _text_write(_argument(call, "mode", 0), "w+b")
    if name == "open" and isinstance(function, ast.Attribute):
        mode = _argument(call, "mode", 0)
        if mode is None:
            return False
        literal = _literal(mode)
        if literal is None:
            return True
        return _text_write(mode, "r")
    return False


def unsafe_writes(source: str) -> list[int]:
    """Lines of `source` holding a text write the scan can see without an explicit non-None `newline`."""
    tree = ast.parse(source)
    buffers = _buffers(tree)
    return [node.lineno for node in ast.walk(tree) if isinstance(node, ast.Call) and _flagged(node, buffers)]


def scan_file(path: Path) -> list[int]:
    return unsafe_writes(path.read_text(encoding="utf-8"))


@pytest.mark.req("INV-021")
@pytest.mark.parametrize(
    ("source", "expected"),
    [
        ('p.write_text("x", encoding="utf-8")', [1]),
        ('p.write_text("x", encoding="utf-8", newline="\\n")', []),
        ('p.write_text("x", newline=None)', [1]),
        ('open(p, "w", encoding="utf-8")', [1]),
        ('open(p, mode="a")', [1]),
        ('open(p, "x")', [1]),
        ('open(p, "r+")', [1]),
        ('open(p, "w", newline="")', []),
        ('open(p, "w", newline=None)', [1]),
        ('open(p, "wb")', []),
        ("open(p)", []),
        ('open(p, "r")', []),
        ("open(p, chosen)", [1]),
        ('io.open(p, "w")', [1]),
        ('io.open(p, "w", newline="\\n")', []),
        ('io.open(p, "rb")', []),
        ('os.fdopen(fd, "w")', [1]),
        ('os.fdopen(fd, "wb")', []),
        ("os.fdopen(fd)", []),
        ('tempfile.NamedTemporaryFile("w")', [1]),
        ('NamedTemporaryFile(mode="w+", delete=False)', [1]),
        ("tempfile.NamedTemporaryFile()", []),
        ('tempfile.TemporaryFile("w+b")', []),
        ('SpooledTemporaryFile(mode="w")', [1]),
        ('p.open("w")', [1]),
        ('p.open(mode="a", encoding="utf-8")', [1]),
        ('p.open("w", newline="")', []),
        ('p.open("a+b")', []),
        ('p.open("r")', []),
        ("p.open()", []),
        ("p.open(chosen)", [1]),
        ("p.open(mode=chosen)", [1]),
        ("json.dump(data, handle)", [1]),
        ("json.dumps(data)", []),
        ("yaml.dump(data, path)", [1]),
        ("yaml.dump(data, stream=handle)", [1]),
        ("stream = io.StringIO()\nyaml.dump(data, stream)", []),
        ("class Buffer:\n    pass\nbuffer = Buffer()\nloader.dump(data, buffer)", []),
        ("yaml.dump(data)", []),
        ("p.write_bytes(b'x')", []),
        ("p.read_text()", []),
    ],
)
def test_the_scan_flags_text_writes_without_a_newline(source: str, expected: list[int], tmp_path: Path) -> None:
    fixture = tmp_path / "fixture.py"
    fixture.write_bytes(source.encode("utf-8"))
    assert scan_file(fixture) == expected


@pytest.mark.req("INV-021")
def test_no_text_write_without_a_newline_in_mechsim_or_tools() -> None:
    found: list[str] = []
    for top in SCANNED:
        for path in sorted((ROOT / top).rglob("*.py")):
            relative = path.relative_to(ROOT).as_posix()
            text = path.read_text(encoding="utf-8").splitlines()
            for line in scan_file(path):
                if (relative, text[line - 1].strip()) not in ALLOWED:
                    found.append(f"{relative}:{line}")
    assert found == [], "text writes without newline (use mechsim.textfiles): " + ", ".join(found)
