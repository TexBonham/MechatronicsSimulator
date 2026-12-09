"""INV-021: no text-mode write in `mechsim/` or `tools/` without an explicit `newline` (round 6 ruling 18). Fresh
files and write-backs go through `mechsim/textfiles.py`, which writes bytes; a new text-mode writer fails here."""

from __future__ import annotations

import ast

import pytest

from mechsim.testing.schema import ROOT

SCANNED = ("mechsim", "tools")

# Reviewed text-mode writes without `newline`, by repository path and line: none today.
ALLOWED: frozenset[tuple[str, int]] = frozenset()


def _mode(call: ast.Call, position: int) -> ast.expr | None:
    for keyword in call.keywords:
        if keyword.arg == "mode":
            return keyword.value
    if len(call.args) > position:
        return call.args[position]
    return None


def _method_mode(call: ast.Call) -> ast.expr | None:
    # `Path.open(mode)` takes the mode first; any other object's `open(x)` (an archive reader's) takes a path, so a
    # first argument that is not a string literal is no mode.
    mode = _mode(call, 0)
    if mode is None or any(keyword.arg == "mode" for keyword in call.keywords):
        return mode
    if isinstance(mode, ast.Constant) and isinstance(mode.value, str):
        return mode
    return None


def _writes_text(mode: ast.expr | None) -> bool:
    if mode is None:
        return False
    if not isinstance(mode, ast.Constant) or not isinstance(mode.value, str):
        return True
    text = mode.value
    return "b" not in text and any(letter in text for letter in "wax+")


def _flagged(call: ast.Call) -> bool:
    if any(keyword.arg == "newline" for keyword in call.keywords):
        return False
    function = call.func
    if isinstance(function, ast.Attribute):
        if function.attr == "write_text":
            return True
        if function.attr == "open":
            return _writes_text(_method_mode(call))
        return False
    if isinstance(function, ast.Name) and function.id == "open":
        return _writes_text(_mode(call, 1))
    return False


def unsafe_writes(source: str) -> list[int]:
    """Lines of `source` holding a text-mode write that passes no `newline`: `<x>.write_text(...)`, `open(path,
    mode)` or `<x>.open(mode)` (a string literal first, or `mode=`) with a write, append, exclusive or update mode
    without `b` (a mode that is not a literal counts as a write)."""
    return [node.lineno for node in ast.walk(ast.parse(source)) if isinstance(node, ast.Call) and _flagged(node)]


@pytest.mark.req("INV-021")
@pytest.mark.parametrize(
    ("source", "expected"),
    [
        ('p.write_text("x", encoding="utf-8")', [1]),
        ('p.write_text("x", encoding="utf-8", newline="\\n")', []),
        ('open(p, "w", encoding="utf-8")', [1]),
        ('open(p, mode="a")', [1]),
        ('open(p, "x")', [1]),
        ('open(p, "r+")', [1]),
        ('open(p, "w", newline="")', []),
        ('open(p, "wb")', []),
        ("open(p)", []),
        ('open(p, "r")', []),
        ("open(p, chosen)", [1]),
        ('p.open("w")', [1]),
        ('p.open(mode="a", encoding="utf-8")', [1]),
        ('p.open("w", newline="")', []),
        ('p.open("a+b")', []),
        ("p.open()", []),
        ("reader.open(archive)", []),
        ("p.open(mode=chosen)", [1]),
        ("p.write_bytes(b'x')", []),
        ("p.read_text()", []),
    ],
)
def test_the_scan_flags_text_mode_writes_without_a_newline(source: str, expected: list[int]) -> None:
    assert unsafe_writes(source) == expected


@pytest.mark.req("INV-021")
def test_no_text_mode_write_without_a_newline_in_mechsim_or_tools() -> None:
    found: list[str] = []
    for top in SCANNED:
        for path in sorted((ROOT / top).rglob("*.py")):
            relative = path.relative_to(ROOT).as_posix()
            for line in unsafe_writes(path.read_text(encoding="utf-8")):
                if (relative, line) not in ALLOWED:
                    found.append(f"{relative}:{line}")
    assert found == [], "text-mode writes without newline (use mechsim.textfiles): " + ", ".join(found)
