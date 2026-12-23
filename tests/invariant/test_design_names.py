"""INV-002: nothing design-specific in code. No code under `core/`, `mechsim/`, `schemas/`, `chips/`, `web/`,
`board_interface/` or `tools/` names a shipped design: its folder, a path to it, or a body, joint, component or rope
only a design file names. Every folder of `designs/` is searched, so a new design is covered when it ships; ACC-044's
search also covers the arm's firmware names and the words for its shape.

What is not searched, with the reason: comments, docstrings, Markdown and YAML or JSON prose (a value with a space in
it), which steer no run; the C++ tests' folders, whose fixtures are cases, and vendored code. A design built only for a
case but named by none of these words is what review still looks for."""

from __future__ import annotations

import ast
import io
import json
import re
import subprocess
import tokenize
from collections.abc import Iterator, Mapping
from pathlib import Path
from typing import Any

import pytest

from mechsim.design.schema import yaml_loader
from mechsim.library.registry import default_registry
from mechsim.testing.schema import ROOT

TOPS = ("board_interface", "chips", "core", "mechsim", "schemas", "tools", "web", "CMakeLists.txt", "CMakePresets.json")
NOT_SEARCHED = ("tests", "third_party", "vendor")
# Instance names that are also ordinary words or terms of the code; each is searched only where it could select a
# design: in a path (`designs/arm`) or, for a folder's name, as a whole string literal.
COMMON = {
    "arm": "a moment arm, and the ARM processor in the chip and toolchain files",
    "bar": "the web client's timeline bar",
    "base": "a base rate, a base class, a file's base directory",
    "bob": "a pendulum's bob in the engine tests' names",
    "estop": "the viewer's marker word for the E-stop relay's events",
    "frame": "a coordinate frame, a serial frame",
    "imu": "the serial IMU component's own messages",
    "line": "a line of a file, an interrupt line",
    "link": "a URDF link, an operator link",
    "operator_link": "the signal layer's operator link and its source files",
    "pivot": "elimination's pivot in the clearance rule's linear solve",
}
# (file, name) -> why the mention names no shipped design.
EXEMPT = {
    ("core/engine/CMakeLists.txt", "pendulum"): "the engine's own pendulum tests, listed by name for their label",
    ("mechsim/integrity/checks/resonance.py", "x_axis"): "the example in the `series` field's description",
    ("schemas/examples/integrity.yaml", "x_axis"): "a worked example of the schema, read by tests only",
    ("schemas/examples/physics_model.pendulum.yaml", "pendulum"): "a worked example of the schema, read by tests only",
}
IDENTIFIER = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")


def shipped_designs() -> dict[str, set[str]]:
    """Each design folder's name with the names its file gives its bodies, joints, components and ropes."""
    found: dict[str, set[str]] = {}
    for path in sorted((ROOT / "designs").glob("*/design.yaml")):
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
        sections = ("bodies", "joints", "components", "ropes")
        found[path.parent.name] = {str(item["name"]) for key in sections for item in data.get(key) or []}
    return found


def vocabulary(designs: Mapping[str, set[str]]) -> set[str]:
    """The names to search as whole identifiers: the library's component types are its own words, not a design's."""
    library = set(default_registry().type_names())
    names = set(designs).union(*designs.values())
    return names - library - set(COMMON)


def python_code(text: str) -> str:
    lines = text.splitlines()
    for node in ast.walk(ast.parse(text)):
        if not isinstance(node, ast.Module | ast.ClassDef | ast.FunctionDef | ast.AsyncFunctionDef):
            continue
        if ast.get_docstring(node, clean=False) is None:
            continue
        docstring = node.body[0]
        for number in range(docstring.lineno, (docstring.end_lineno or docstring.lineno) + 1):
            lines[number - 1] = ""
    for token in tokenize.generate_tokens(io.StringIO(text).readline):
        if token.type == tokenize.COMMENT:
            row, column = token.start
            lines[row - 1] = lines[row - 1][:column]
    return "\n".join(lines)


def braced_code(text: str) -> str:
    plain = re.sub(r"/\*.*?\*/", lambda match: "\n" * match.group(0).count("\n"), text, flags=re.DOTALL)
    return re.sub(r"(?<!:)//.*", "", plain)


def _words(node: Any) -> Iterator[str]:
    if isinstance(node, dict):
        for key, value in node.items():
            yield str(key)
            yield from _words(value)
    elif isinstance(node, list):
        for value in node:
            yield from _words(value)
    elif isinstance(node, str) and " " not in node.strip():
        yield node


def code_of(path: Path) -> str:
    """The file's text without its comments and prose."""
    text = path.read_text(encoding="utf-8", errors="replace")
    if path.suffix == ".py":
        return python_code(text)
    if path.suffix in (".c", ".cpp", ".cs", ".css", ".h", ".hpp", ".js", ".ld"):
        return braced_code(text)
    if path.suffix in (".yaml", ".yml"):
        return "\n".join(_words(yaml_loader().load(text)))
    if path.suffix == ".json":
        return "\n".join(_words(json.loads(text)))
    if path.suffix == ".html":
        return re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)
    return re.sub(r"(^|\s)#.*", "", text, flags=re.MULTILINE)


def searched_files(root: Path) -> list[Path]:
    listing = subprocess.run(
        ["git", "-C", str(root), "ls-files", "--cached", "--others", "--exclude-standard", "--", *TOPS],
        capture_output=True,
        text=True,
        check=True,
    )
    files = [Path(name) for name in sorted(set(listing.stdout.splitlines()))]
    return [
        path
        for path in files
        if path.suffix != ".md" and not set(path.parts) & set(NOT_SEARCHED) and (root / path).is_file()
    ]


def mentions(path: Path, designs: Mapping[str, set[str]]) -> set[str]:
    """The names of shipped designs in the file's name and code: whole identifiers of the vocabulary, a folder's name as
    a word of an identifier (`gantry_mode`), a folder's name as a whole string literal, a path to a design's data."""
    text = f"{path.name}\n{code_of(path)}"
    names = vocabulary(designs)
    found = names & set(IDENTIFIER.findall(text))
    for folder in designs:
        literal = rf"[\"'`]{folder}[\"'`]"
        place = rf"(?:designs|test_cases|app)/{folder}\b"
        if re.search(f"{literal}|{place}", text) is not None:
            found.add(folder)
        if folder in names and re.search(rf"(?<![a-z]){folder}(?![a-z])", text, re.IGNORECASE) is not None:
            found.add(folder)
    return found


@pytest.mark.req("INV-002")
def test_no_code_names_a_shipped_design() -> None:
    designs = shipped_designs()
    assert set(designs) == {path.name for path in (ROOT / "designs").iterdir() if path.is_dir()}
    assert "lift_motor" in vocabulary(designs)
    assert "gantry" in vocabulary(designs)
    files = searched_files(ROOT)
    assert {path.parts[0] for path in files} == set(TOPS)
    found = {(path.as_posix(), name) for path in files for name in mentions(ROOT / path, designs)}
    print(f"{len(files)} files searched for {len(vocabulary(designs))} names of {len(designs)} designs")
    assert sorted(found - set(EXEMPT)) == []
    assert sorted(set(EXEMPT) - found) == [], "an exemption without a mention"


@pytest.mark.req("INV-002")
def test_every_common_word_is_a_name_of_a_shipped_design() -> None:
    designs = shipped_designs()
    assert set(COMMON) <= set(designs).union(*designs.values())


@pytest.mark.req("INV-002")
def test_the_spec_row_lists_the_common_words_that_are_not_searched() -> None:
    text = (ROOT / "docs" / "spec" / "inv.md").read_text(encoding="utf-8")
    (row,) = [line for line in text.splitlines() if line.startswith("| INV-002 |")]
    listed = re.search(r"its `COMMON` list: ([^)]*)\)", row)
    assert listed is not None
    assert listed.group(1).split(", ") == [f"`{word}`" for word in COMMON]


@pytest.mark.req("INV-002")
@pytest.mark.parametrize(
    ("name", "text", "expected"),
    [
        ("a.py", "if design.name == 'gantry':\n    pass\n", {"gantry"}),
        ("a.py", "if design.name == 'arm':\n    pass\n", {"arm"}),
        ("a.py", "GANTRY_MODE = 1\n", {"gantry"}),
        ("a.py", "gain = {'lift_motor': 2.0}\n", {"lift_motor"}),
        ("a.py", "path = 'designs/arm/design.yaml'\n", {"arm"}),
        ("a.py", '"""The gantry\'s lift_motor."""\nx = 1  # gantry\n', set()),
        ("a.cpp", "// gantry\n/* lift_motor */\ndouble arm = 0.0;\n", set()),
        ("a.cpp", 'if (name == "x_motor_shaft") {}\n', {"x_motor_shaft"}),
        ("a.js", "const joint = `trolley`;\n", {"trolley"}),
        ("a.json", '{"enum": ["rail_x"], "description": "as rail_y of the gantry"}', {"rail_x"}),
        ("a.yaml", "name: payload_rope\nnotes: the gantry team's rail_y\n", {"payload_rope"}),
        ("a.cmake", "# gantry\nset(app shoulder_gear)\n", {"shoulder_gear"}),
        ("gantry_view.py", "x = 1\n", {"gantry"}),
        ("a.py", "load_cell = 'watchdog'\n", set()),
    ],
)
def test_each_kind_of_mention_is_found_and_prose_is_not(
    name: str, text: str, expected: set[str], tmp_path: Path
) -> None:
    path = tmp_path / name
    path.write_text(text, encoding="utf-8")
    assert mentions(path, shipped_designs()) == expected
