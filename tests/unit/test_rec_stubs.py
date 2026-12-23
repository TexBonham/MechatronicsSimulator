"""The recording is what integrity, scoring, the viewer and the exports read (REC-001): the import graph of
`mechsim/`, read as syntax trees, gives a way to the run itself (the core, the engine adapters, the driver and its
wiring, the facade's live run) to the modules of `RUNS` alone, so to none of them nor to an export of any name, and the
runner hands them the driver's recording and never the driver. The
exception, the tier 1 party, is C++ (`core/integrity/`, INT-023): the driver makes it, and `mechsim/integrity/tier1.py`
only states its limits."""

from __future__ import annotations

import ast
import subprocess
import sys
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest

import mechsim._core as core
import mechsim.testing.runner as runner
from mechsim.scoring import score as scoring
from mechsim.testing.driver import BuildResult, RecordView
from mechsim.testing.schema import ROOT, Case
from tests.unit.test_runner import ANGLE, BIND, machine, steady
from tests.unit.test_runner_fakes import FakeArchiver, FakeBuilder, FakeRecording, InMemoryFakeDriver

READERS = ("mechsim.integrity", "mechsim.scoring", "mechsim.viewer")
CORE = "mechsim._core"
# The compiled core itself, which `mechsim._core` loads: no source file, so no node of its own in the graph.
EXTENSION = "mechsim._core_ext"
RUN_STATE = (CORE, EXTENSION, "mechsim.testing.core_driver", "mechsim.testing.core_wiring", "mechsim.facade.live")
# The builder solves a flexible member's chain from design data with two functions of the core (BLD-015), which hold
# no run; the design rules (INT-038) import the builder.
CHAIN = "mechsim.builder.structure"
CHAIN_SOLVES = {"constrained_deflection", "constrained_lowest_eigenvalue"}
# The modules that may reach the run, exactly, and why; every other one reads a recording or nothing of a run.
RUNS = {
    "mechsim.cli": "starts runs through the facade",
    "mechsim.facade.core_wiring": "makes the facade's core services",
    "mechsim.facade.files": "names the core to tell its absence from a broken import",
    "mechsim.facade.server": "serves the facade, live runs with it",
    "mechsim.facade.service": "the facade: starts runs and streams the live ones",
    "mechsim.library.slow_path": "the Python components, which are part of the signal layer",
    "mechsim.library.slow_path.base": "the same",
    "mechsim.library.slow_path.sensors": "the same",
}


# ===== Import graph =========================================================


def module_files(root: Path) -> dict[str, Path]:
    files: dict[str, Path] = {}
    for path in sorted((root / "mechsim").rglob("*.py")):
        parts = path.relative_to(root).with_suffix("").parts
        if parts[-1] == "__init__":
            parts = parts[:-1]
        files[".".join(parts)] = path
    return files


def _named(node: ast.AST, module: str, package: bool) -> Iterator[str]:
    """The dotted names one syntax node imports, wherever it stands (a function's own import counts), or gives as a
    string that names a module."""
    if isinstance(node, ast.Import):
        yield from (item.name for item in node.names)
    if isinstance(node, ast.ImportFrom):
        base = node.module or ""
        if node.level > 0:
            parts = module.split(".")
            if not package:
                parts = parts[:-1]
            parts = parts[: len(parts) - node.level + 1]
            if node.module is not None:
                parts.append(node.module)
            base = ".".join(parts)
        yield base
        yield from (f"{base}.{item.name}" for item in node.names)
    if isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value.startswith("mechsim."):
        yield node.value


def imports(module: str, files: dict[str, Path]) -> set[str]:
    """The modules of `files` that `module` imports, with every package each one sits in."""
    path = files[module]
    found: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        for name in _named(node, module, path.name == "__init__.py"):
            parts = name.split(".")
            found.update(".".join(parts[:count]) for count in range(1, len(parts) + 1))
    return (found & {*files, EXTENSION}) - {module}


def readers(files: dict[str, Path]) -> list[str]:
    """Every module of the reader packages, and every export wherever it sits."""
    inside = [name for name in files if any(name == top or name.startswith(f"{top}.") for top in READERS)]
    return sorted({*inside, *(name for name in files if name.split(".")[-1].startswith("export"))})


def run_state(files: dict[str, Path]) -> set[str]:
    """The modules that hold a run: those of `RUN_STATE` and every engine adapter, a package of `mechsim.physics`."""
    adapters = [name for name, path in files.items() if name.startswith("mechsim.physics.") and path.stem == "__init__"]
    held = {name for name in files if name in RUN_STATE or any(name == a or name.startswith(f"{a}.") for a in adapters)}
    return {*held, EXTENSION}


def ways_to_the_run(root: Path) -> dict[str, list[str]]:
    """The import chains from each module to one that holds a run, but the builder's chain solve in the core."""
    files = module_files(root)
    held = run_state(files)
    graph = {name: sorted(imports(name, files)) for name in files}
    found: dict[str, list[str]] = {}
    for start in sorted(set(files) - held):
        before: dict[str, str] = {start: ""}
        queue = [start]
        while len(queue) > 0:
            module = queue.pop(0)
            for name in graph[module]:
                if name in before or (module == CHAIN and name == CORE):
                    continue
                before[name] = module
                if name in held:
                    chain = [name]
                    while before[chain[-1]] != "":
                        chain.append(before[chain[-1]])
                    found.setdefault(start, []).append(" <- ".join(chain))
                    continue
                queue.append(name)
    return found


@pytest.mark.req("REC-001")
def test_no_reader_of_a_run_imports_what_holds_it() -> None:
    files = module_files(ROOT)
    assert core.EXTENSION == EXTENSION
    assert set(RUN_STATE) - {EXTENSION} <= set(files)
    assert {"mechsim.physics.native", "mechsim.physics.native.adapter"} <= run_state(files)
    found = readers(files)
    assert set(READERS) <= set(found)
    assert {"mechsim.integrity.export", "mechsim.record.export"} <= set(found)
    assert set(found) & set(RUNS) == set()
    ways = ways_to_the_run(ROOT)
    assert {name: chains for name, chains in ways.items() if name not in RUNS} == {}
    assert set(ways) == set(RUNS)


@pytest.mark.req("REC-001")
def test_the_builder_takes_only_the_chain_solves_from_the_core() -> None:
    tree = ast.parse(module_files(ROOT)[CHAIN].read_text(encoding="utf-8"))
    taken = {
        node.attr
        for node in ast.walk(tree)
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Call) and ast.unparse(node.value) == "_core()"
    }
    calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and ast.unparse(node) == "_core()"]
    assert taken == CHAIN_SOLVES
    assert len(calls) == len(CHAIN_SOLVES)


@pytest.mark.req("REC-001")
def test_the_readers_load_without_the_run() -> None:
    files = module_files(ROOT)
    names = readers(files)
    held = sorted(run_state(files))
    code = "\n".join(
        [
            "import importlib, sys",
            f"for name in {names!r}:",
            "    importlib.import_module(name)",
            f"print(sorted(set(sys.modules) & set({held!r})))",
        ]
    )
    done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT, check=False)
    assert done.returncode == 0, done.stderr
    assert done.stdout.strip() == "[]"


@pytest.mark.req("REC-001")
@pytest.mark.parametrize(
    ("place", "source"),
    [
        ("scoring/score.py", "from mechsim.testing.core_driver import CoreDriver\n"),
        ("scoring/score.py", "from mechsim.testing import core_driver as driver\n"),
        ("scoring/score.py", "def score():\n    import mechsim._core as core\n"),
        ("integrity/checks/strength.py", "import mechsim.physics.native.adapter\n"),
        ("integrity/checks/strength.py", "from ...physics import native\n"),
        ("viewer/replay.py", "from mechsim.facade.live import Live\n"),
        ("viewer/replay.py", "import importlib\nimportlib.import_module('mechsim.testing.core_wiring')\n"),
        ("scoring/score.py", "def score():\n    import mechsim._core_ext as core\n"),
        ("scoring/score.py", "from mechsim import _core_ext\n"),
        ("builder/structure.py", "from mechsim import _core_ext\n"),
        ("record/export.py", "from mechsim.library.slow_path.base import state\n"),
        ("facade/export_report.py", "from mechsim._core import Kernel\n"),
        ("facade/report_export.py", "from mechsim._core import Kernel\n"),
        ("record/csv_writer.py", "from mechsim._core import Kernel\n"),
    ],
)
def test_a_reader_with_a_way_to_the_run_is_found(tmp_path: Path, place: str, source: str) -> None:
    held = ("_core", "testing/core_driver", "testing/core_wiring", "facade/live", "physics/native/adapter")
    modules = {f"{name}.py": "" for name in held}
    modules["library/slow_path/base.py"] = "from mechsim.testing.core_driver import state\n"
    modules["builder/structure.py"] = "import importlib\nimportlib.import_module('mechsim._core')\n"
    modules["scoring/statistics.py"] = "from mechsim.builder.structure import deflection\n"
    for name, text in modules.items():
        path = tmp_path / "mechsim" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    changed = tmp_path / "mechsim" / place
    changed.parent.mkdir(parents=True, exist_ok=True)
    if not changed.exists():
        changed.write_text("", encoding="utf-8")
    for folder in {path.parent for path in (tmp_path / "mechsim").rglob("*.py")}:
        (folder / "__init__.py").write_text("", encoding="utf-8")
    assert set(ways_to_the_run(tmp_path)) <= set(RUNS)
    changed.write_text(source, encoding="utf-8")
    name = ".".join(["mechsim", *Path(place).with_suffix("").parts])
    assert name in set(ways_to_the_run(tmp_path)) - set(RUNS)


# ===== What the runner hands the readers ====================================


@pytest.mark.req("REC-001")
def test_the_runner_hands_its_readers_the_recording_and_never_the_driver(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    given: dict[str, tuple[Any, ...]] = {}
    recordings: list[Any] = []

    class Driver(InMemoryFakeDriver):
        def recording(self) -> FakeRecording:
            recording = super().recording()
            recordings.append(recording)
            return recording

    driver = Driver(script=steady, units={ANGLE: "rad"}, reported={"homed": False})

    def score(*arguments: Any) -> Any:
        given["scoring"] = arguments
        return scoring.score_run(*arguments)

    def integrity(build: BuildResult, case: Case, recording: RecordView) -> None:
        given["integrity"] = (build, case, recording)

    class Archiver(FakeArchiver):
        def write(self, *arguments: Any) -> str:
            given["recorder"] = arguments
            return super().write(*arguments)

    monkeypatch.setattr(runner, "score_run", score)
    designs, case = machine(tmp_path)
    services = runner.Services(lambda: driver, FakeBuilder(), Archiver(), designs, integrity=integrity)
    result = runner.run_case(case, services, BIND, tmp_path / "out")
    assert result.score.ran, result.score
    assert set(given) == {"scoring", "integrity", "recorder"}
    (recording,) = recordings
    for name, arguments in given.items():
        assert any(argument is recording for argument in arguments), name
        assert not any(argument is driver for argument in arguments), name
