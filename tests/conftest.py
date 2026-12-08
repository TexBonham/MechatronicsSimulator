"""Session-wide fixtures shared by the test tiers."""

import hashlib
import json
import os
import pickle
from collections.abc import Iterator, Mapping
from pathlib import Path
from typing import Any

import pytest

from mechsim.design.chip import CHIPS_DIR
from mechsim.design.schema import yaml_loader
from mechsim.library.schema import CATALOG_DIR
from mechsim.materials.schema import DATA_DIR
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.core_wiring import exclusive_lock, set_build_session, tree_key
from mechsim.testing.runner import RunResult, Services, run_case
from mechsim.testing.schema import DESIGNS_ROOT, ROOT

RUN_LOG = "case-runs.log"


def _files(directory: Path) -> Iterator[Path]:
    if not directory.is_dir():
        return
    for path in sorted(directory.rglob("*")):
        if path.is_file():
            yield path


def _plain(path: Path) -> Any:
    if not path.is_file():
        return None
    return yaml_loader().load(path.read_text(encoding="utf-8"))


def content_key(
    case: Path,
    bindings: Mapping[str, str] | None = None,
    designs_root: Path = DESIGNS_ROOT,
    catalog: Path = CATALOG_DIR,
    materials: Path = DATA_DIR,
    chips: Path = CHIPS_DIR,
    root: Path = ROOT,
) -> str:
    """The run store's key for a whole-case run (TST-045, round 5 ruling 97): a SHA-256 over the case file's bytes,
    every file in the directory of the design it names (the design file, `integrity.yaml` and anything else beside
    it), the catalog file of every component type the design uses, the shipped materials, the chip directory the
    firmware names, the firmware tree's identity as the host build cache computes it (`tree_key`), the baseline file
    the case names, and the sorted binding pairs. The case file's own path is not in it."""
    digest = hashlib.sha256()

    def add(label: str, data: bytes) -> None:
        digest.update(f"{label}\0{len(data)}\0".encode())
        digest.update(data)

    add("case", case.read_bytes())
    written = _plain(case)
    design_name = ""
    baseline = None
    if isinstance(written, Mapping):
        design = written.get("design")
        if isinstance(design, Mapping):
            design_name = str(design.get("name", ""))
        baseline = written.get("baseline")
    if baseline is not None:
        baseline_path = case.parent / str(baseline)
        if baseline_path.is_file():
            add("baseline", baseline_path.read_bytes())
    design_dir = designs_root / design_name
    for path in _files(design_dir):
        add(f"design:{path.relative_to(design_dir).as_posix()}", path.read_bytes())
    document = _plain(design_dir / "design.yaml")
    types: set[str] = set()
    chip = None
    firmware_path = None
    if isinstance(document, Mapping):
        for component in document.get("components") or []:
            if isinstance(component, Mapping) and "type" in component:
                types.add(str(component["type"]))
        firmware = document.get("firmware")
        if isinstance(firmware, Mapping):
            chip = firmware.get("chip")
            firmware_path = firmware.get("path")
    for name in sorted(types):
        path = catalog / f"{name}.yaml"
        if path.is_file():
            add(f"catalog:{name}", path.read_bytes())
    for path in _files(materials):
        add(f"materials:{path.relative_to(materials).as_posix()}", path.read_bytes())
    if chip is not None:
        chip_dir = chips / str(chip)
        for path in _files(chip_dir):
            add(f"chip:{path.relative_to(chip_dir).as_posix()}", path.read_bytes())
    if firmware_path is not None:
        add("firmware", tree_key(root / str(firmware_path)).encode())
    given: Mapping[str, str] = {}
    if bindings is not None:
        given = bindings
    for name, value in sorted(given.items()):
        add("binding", f"{name}={value}".encode())
    return digest.hexdigest()


class CaseRuns:
    """Whole-case runs shared by the session (brief M3-X2d, TST-046). A run is keyed by `content_key` (the case's
    content, everything it references and the `bindings`, the CLI's `--set` pairs), so two calls with the same
    content share one run and any differing byte or pair gets its own; no archive is written.

    `get` gives the run with its live `CoreDriver`, run once per process on first use; `result` gives the
    `RunResult` alone, read from the on-disk store under `store` (pytest's base temp directory shared by every
    xdist worker) when any process of the session has run that key, else run here. Every run writes its result to
    the store under an exclusive file lock, once per key. Every test that takes `case_runs` is put in one xdist
    group (`pytest_collection_modifyitems`), so under `--dist loadgroup` the driver consumers' runs happen once per
    session, not once per worker. A test that needs a run of its own (run-twice determinism, a run into a folder, a
    run of an edited copy) calls `run_case` itself and never goes through this cache."""

    def __init__(self, store: Path) -> None:
        self._store = store
        self._runs: dict[str, tuple[RunResult, CoreDriver]] = {}
        self._results: dict[str, RunResult] = {}

    def _run(self, key: str, case: Path, bindings: Mapping[str, str] | None) -> tuple[RunResult, CoreDriver]:
        driver = CoreDriver()
        services = core_services()
        result = run_case(case, Services(lambda: driver, services.builder), bindings, None)
        self._store.mkdir(parents=True, exist_ok=True)
        with (self._store / RUN_LOG).open("a", encoding="utf-8") as log:
            log.write(f"{os.getpid()} {key} {case.name}\n")
        path = self._store / f"{key}.pickle"
        with exclusive_lock(self._store / f"{key}.lock"):
            if not path.is_file():
                partial = path.with_suffix(f".{os.getpid()}.part")
                partial.write_bytes(pickle.dumps(result))
                partial.replace(path)
        return result, driver

    def get(self, case: Path, bindings: Mapping[str, str] | None = None) -> tuple[RunResult, CoreDriver]:
        key = content_key(case, bindings)
        if key not in self._runs:
            self._runs[key] = self._run(key, case, bindings)
        return self._runs[key]

    def result(self, case: Path, bindings: Mapping[str, str] | None = None) -> RunResult:
        key = content_key(case, bindings)
        if key in self._runs:
            return self._runs[key][0]
        if key not in self._results:
            path = self._store / f"{key}.pickle"
            self._store.mkdir(parents=True, exist_ok=True)
            with exclusive_lock(self._store / f"{key}.run.lock"):
                if not path.is_file():
                    self._runs[key] = self._run(key, case, bindings)
                    return self._runs[key][0]
            loaded = pickle.loads(path.read_bytes())
            assert isinstance(loaded, RunResult)
            self._results[key] = loaded
        return self._results[key]


def shared_temp(factory: pytest.TempPathFactory, config: pytest.Config) -> Path:
    """pytest's base temp directory as every process of the session sees it: under xdist each worker's base temp is
    a child of the controller's."""
    base = factory.getbasetemp()
    if hasattr(config, "workerinput"):
        return base.parent
    return base


def pytest_configure(config: pytest.Config) -> None:
    workerinput = getattr(config, "workerinput", None)
    if workerinput is not None:
        set_build_session(str(workerinput["testrunuid"]))


def _base_temp(config: pytest.Config) -> Path | None:
    factory = getattr(config, "_tmp_path_factory", None)
    if factory is None:
        return None
    return shared_temp(factory, config)


def run_group(item: pytest.Item) -> str | None:
    """The tests that share a session's whole-case runs: every test taking `case_runs` (one live run per case and
    process), and every test taking acceptance's module fixture `native_gantry` (G12 and G15 run once per module)."""
    names = getattr(item, "fixturenames", ())
    if "case_runs" in names:
        return "case_runs"
    if "native_gantry" in names:
        return "native_gantry"
    return None


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    groups: dict[str, str] = {}
    for item in items:
        group = run_group(item)
        if group is not None:
            item.add_marker(pytest.mark.xdist_group(group))
            groups[item.nodeid] = group
    workerinput = getattr(config, "workerinput", None)
    base = _base_temp(config)
    if workerinput is not None and base is not None:
        directory = base / GROUPS
        directory.mkdir(parents=True, exist_ok=True)
        (directory / f"{workerinput['workerid']}.json").write_text(json.dumps(groups), encoding="utf-8")


GROUPS = "xdist-groups"


def pytest_xdist_make_scheduler(config: pytest.Config, log: Any) -> Any:
    """`--dist loadgroup` with the groups of `run_group`. xdist 3.8 marks a group by rewriting `Item._nodeid`, which
    pytest 9.2 no longer reads (its node id is `Item._id`), so its own loadgroup scheduler sees no group and spreads
    a group's tests over every worker. Each worker writes the groups it collected under the session's base temp
    directory; this scheduler reads them when it first splits a node id (every worker has collected by then). A test
    in no group is its own scope, so the rest distribute as under `load`."""
    if config.getvalue("dist") != "loadgroup":
        return None
    from xdist.scheduler import LoadScopeScheduling

    base = _base_temp(config)

    class RunGroupScheduling(LoadScopeScheduling):  # type: ignore[misc]
        def __init__(self, config: pytest.Config, log: Any = None) -> None:
            super().__init__(config, log)
            self._groups: dict[str, str] | None = None

        def _split_scope(self, nodeid: str) -> str:
            if "@" in nodeid:
                return nodeid.rsplit("@", 1)[-1]
            if self._groups is None:
                self._groups = {}
                if base is not None:
                    for path in sorted((base / GROUPS).glob("*.json")):
                        self._groups.update(json.loads(path.read_text(encoding="utf-8")))
            return self._groups.get(nodeid, nodeid)

    return RunGroupScheduling(config, log)


def pytest_terminal_summary(terminalreporter: Any, config: pytest.Config) -> None:
    if hasattr(config, "workerinput"):
        return
    factory = getattr(config, "_tmp_path_factory", None)
    if factory is None:
        return
    log = Path(factory.getbasetemp()) / "case-runs" / RUN_LOG
    count = 0
    if log.is_file():
        count = len(log.read_text(encoding="utf-8").splitlines())
    terminalreporter.write_line(f"whole-case runs through case_runs this session: {count}")


@pytest.fixture(scope="session")
def case_runs(tmp_path_factory: pytest.TempPathFactory, pytestconfig: pytest.Config) -> CaseRuns:
    """The session's cache of whole-case runs (`CaseRuns`)."""
    return CaseRuns(shared_temp(tmp_path_factory, pytestconfig) / "case-runs")
