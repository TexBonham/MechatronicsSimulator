"""Import-boundary checker for invariants 5 (engines behind adapters) and 9 (headless core).

Usage: python3 tools/check_imports.py [--root ROOT] [paths...]

Parses every .py file under the given paths (default: the repository) with ast and reports each import that crosses a
boundary in RULES as ``path:line: message``; scans every C and C++ source and header for an ``#include`` that crosses
a boundary in INCLUDE_RULES (the Renode client, ADR 0019 decision 5, CTL-017). Exits 1 when any violation is found, 0
otherwise. Standard library only.
"""

from __future__ import annotations

import argparse
import ast
import re
import sys
from collections.abc import Iterable, Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Rule:
    """A module family and where it may be imported.

    A module matches when its dotted name equals an entry of ``modules`` or starts with that entry plus a dot. A file
    location matches a prefix when its repository-relative POSIX path starts with it. An empty ``allowed_under`` means
    the module is allowed everywhere except under ``forbidden_under``; the prefix ``""`` forbids it anywhere.
    """

    modules: tuple[str, ...]
    allowed_under: tuple[str, ...]
    forbidden_under: tuple[str, ...]
    reason: str


RULES: tuple[Rule, ...] = (
    Rule(
        modules=("mujoco", "mechsim.physics.mujoco"),
        allowed_under=(),
        forbidden_under=("",),
        reason="the MuJoCo bridge was retired (ADR 0004, PHY-026)",
    ),
    Rule(
        modules=("PySide6", "PySide2", "PyQt5", "PyQt6", "OpenGL", "pyqtgraph", "tkinter", "vispy", "glfw", "pygame"),
        allowed_under=("mechsim/viewer/",),
        forbidden_under=(),
        reason="the core is headless; Qt and display modules belong to the viewer (invariant 9)",
    ),
    Rule(
        modules=("hppfcl", "fcl", "pycollision"),
        allowed_under=("tests/",),
        forbidden_under=(),
        reason="reference collision libraries are test-only differential oracles (R-05)",
    ),
    Rule(
        modules=("mechsim.viewer",),
        allowed_under=("mechsim/viewer/", "mechsim/facade/", "tests/"),
        forbidden_under=(),
        reason="only the viewer, the facade serving it (VIE-014) and the tests depend on the viewer (invariant 9)",
    ),
    Rule(
        modules=("mechsim._core_ext.engine", "mechsim._core.engine", "mechsim.physics.native._engine"),
        allowed_under=("mechsim/physics/native/", "tests/"),
        forbidden_under=(),
        reason="the own engine stays behind the native adapter (invariant 5)",
    ),
    Rule(
        modules=("OCP", "coacd"),
        allowed_under=("mechsim/design/step/", "tests/"),
        forbidden_under=(),
        reason="the STEP extra mechsim[cad] stays behind mechsim/design/step/ (DES-017; occt.py and hulls.py)",
    ),
    Rule(
        modules=("tests",),
        allowed_under=(),
        forbidden_under=("mechsim/",),
        reason="the mechsim package never depends on its test suite",
    ),
)


@dataclass(frozen=True)
class IncludeRule:
    """C and C++ headers, by file name, and where an ``#include`` of them may stand (prefixes as in ``Rule``)."""

    headers: tuple[str, ...]
    allowed_under: tuple[str, ...]
    reason: str


INCLUDE_RULES: tuple[IncludeRule, ...] = (
    IncludeRule(
        headers=("renode_api.h",),
        allowed_under=(
            "core/controller/renode/src/",
            "core/controller/renode/third_party/external_control_client/",
            "chips/",
        ),
        reason=(
            "the Renode client stays inside the emulated runtime's sources, and a chip's standalone smoke client "
            "(ADR 0019 decision 5, CTL-017)"
        ),
    ),
)

C_SUFFIXES: frozenset[str] = frozenset({".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl"})

INCLUDE_DIRECTIVE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*[<"]([^>"]+)[>"]', re.MULTILINE)

SKIPPED_DIRS: frozenset[str] = frozenset({"build", "node_modules", "__pycache__"})

DYNAMIC_IMPORT_FUNCTIONS: frozenset[str] = frozenset({"__import__", "import_module"})


@dataclass(frozen=True, order=True)
class Violation:
    path: str
    line: int
    message: str

    def __str__(self) -> str:
        return f"{self.path}:{self.line}: {self.message}"


def module_matches(name: str, module: str) -> bool:
    return name == module or name.startswith(module + ".")


def location_matches(location: str, prefixes: Iterable[str]) -> bool:
    return any(location.startswith(prefix) for prefix in prefixes)


def is_allowed(rule: Rule, location: str) -> bool:
    if location_matches(location, rule.forbidden_under):
        return False
    if not rule.allowed_under:
        return True
    return location_matches(location, rule.allowed_under)


def describe(rule: Rule) -> str:
    if rule.allowed_under:
        where = "allowed only under " + ", ".join(rule.allowed_under)
    elif "" in rule.forbidden_under:
        where = "forbidden anywhere"
    else:
        where = "forbidden under " + ", ".join(rule.forbidden_under)
    return f"{where}: {rule.reason}"


def broken_rules(name: str, location: str, rules: Sequence[Rule]) -> list[Rule]:
    return [
        rule
        for rule in rules
        if any(module_matches(name, module) for module in rule.modules) and not is_allowed(rule, location)
    ]


def dynamic_import_target(node: ast.Call) -> str | None:
    func = node.func
    if isinstance(func, ast.Name):
        func_name = func.id
    elif isinstance(func, ast.Attribute):
        func_name = func.attr
    else:
        return None
    if func_name not in DYNAMIC_IMPORT_FUNCTIONS or not node.args:
        return None
    first = node.args[0]
    if not isinstance(first, ast.Constant) or not isinstance(first.value, str):
        return None
    if first.value.startswith("."):
        return None
    return first.value


def imported_names(node: ast.AST) -> Iterator[tuple[str, list[str]]]:
    """Yield (reported name, candidate dotted names) for each absolute module an import node pulls in."""
    if isinstance(node, ast.Import):
        for alias in node.names:
            yield alias.name, [alias.name]
    elif isinstance(node, ast.ImportFrom):
        if node.level > 0 or node.module is None:
            return
        yield node.module, [node.module] + [f"{node.module}.{alias.name}" for alias in node.names if alias.name != "*"]
    elif isinstance(node, ast.Call):
        target = dynamic_import_target(node)
        if target is not None:
            yield target, [target]


def check_source(source: str | bytes, location: str, rules: Sequence[Rule] = RULES) -> list[Violation]:
    try:
        tree = ast.parse(source, filename=location)
    except (SyntaxError, ValueError) as error:
        line = 0
        if isinstance(error, SyntaxError) and error.lineno is not None:
            line = error.lineno
        return [Violation(location, line, f"cannot parse file: {error}")]
    violations: set[Violation] = set()
    for node in ast.walk(tree):
        line = getattr(node, "lineno", 0)
        for reported, candidates in imported_names(node):
            for candidate in candidates:
                for rule in broken_rules(candidate, location, rules):
                    shown = reported
                    if not any(module_matches(reported, module) for module in rule.modules):
                        shown = candidate
                    violations.add(Violation(location, line, f"import of '{shown}' {describe(rule)}"))
    return sorted(violations)


def check_include_source(source: str, location: str, rules: Sequence[IncludeRule] = INCLUDE_RULES) -> list[Violation]:
    """Each ``#include`` directive whose header's file name a rule names, outside the rule's allowed locations."""
    violations: list[Violation] = []
    for match in INCLUDE_DIRECTIVE.finditer(source):
        header = match.group(1).strip()
        name = header.rsplit("/", 1)[-1]
        line = source.count("\n", 0, match.start()) + 1
        for rule in rules:
            if name in rule.headers and not location_matches(location, rule.allowed_under):
                where = "allowed only under " + ", ".join(rule.allowed_under)
                violations.append(Violation(location, line, f"include of '{header}' {where}: {rule.reason}"))
    return violations


def relative_location(path: Path, root: Path) -> str:
    resolved = path.resolve()
    try:
        return resolved.relative_to(root.resolve()).as_posix()
    except ValueError:
        return resolved.as_posix()


def iter_files(path: Path, suffixes: frozenset[str]) -> Iterator[Path]:
    if path.is_file():
        if path.suffix in suffixes:
            yield path
        return
    for child in sorted(path.iterdir()):
        if child.is_dir():
            if child.name.startswith(".") or child.name in SKIPPED_DIRS:
                continue
            yield from iter_files(child, suffixes)
        elif child.suffix in suffixes:
            yield child


def iter_python_files(path: Path) -> Iterator[Path]:
    yield from iter_files(path, frozenset({".py"}))


def check_file(path: Path, root: Path, rules: Sequence[Rule] = RULES) -> list[Violation]:
    location = relative_location(path, root)
    try:
        source = path.read_bytes()
    except OSError as error:
        return [Violation(location, 0, f"cannot read file: {error.strerror}")]
    return check_source(source, location, rules)


def check_include_file(path: Path, root: Path, rules: Sequence[IncludeRule] = INCLUDE_RULES) -> list[Violation]:
    location = relative_location(path, root)
    try:
        source = path.read_text(encoding="utf-8", errors="replace")
    except OSError as error:
        return [Violation(location, 0, f"cannot read file: {error.strerror}")]
    return check_include_source(source, location, rules)


def check_paths(
    paths: Iterable[Path],
    root: Path,
    rules: Sequence[Rule] = RULES,
    include_rules: Sequence[IncludeRule] = INCLUDE_RULES,
) -> list[Violation]:
    violations: list[Violation] = []
    for path in paths:
        if not path.exists():
            violations.append(Violation(relative_location(path, root), 0, "no such file or directory"))
            continue
        for file in iter_python_files(path):
            violations.extend(check_file(file, root, rules))
        for file in iter_files(path, C_SUFFIXES):
            violations.extend(check_include_file(file, root, include_rules))
    return sorted(violations)


def default_root() -> Path:
    return Path(__file__).resolve().parent.parent


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check import boundaries (invariants 5 and 9).")
    parser.add_argument("paths", nargs="*", type=Path, help="files or directories to check (default: the repository)")
    parser.add_argument("--root", type=Path, default=default_root(), help="repository root that rule paths refer to")
    args = parser.parse_args(argv)
    root: Path = args.root
    paths: list[Path] = args.paths
    if not paths:
        paths = [root]
    violations = check_paths(paths, root)
    for violation in violations:
        print(violation)
    if violations:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
