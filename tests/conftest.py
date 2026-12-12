"""Session-wide fixtures shared by the test tiers."""

import hashlib
import json
import os
import warnings
from collections.abc import Iterator, Mapping
from pathlib import Path
from typing import Any

import pytest

from mechsim.design.chip import CHIPS_DIR
from mechsim.design.schema import yaml_loader
from mechsim.library.schema import CATALOG_DIR
from mechsim.materials.schema import DATA_DIR
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.core_wiring import set_build_session, tree_key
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
    """The session cache's key for a whole-case run (TST-046, round 5 ruling 97): a SHA-256 over the case file's bytes,
    every file in the directory of the design it names (the design file, `integrity.yaml` and anything else beside
    it), the catalog file of every component type the design uses, the shipped materials, the chip directory the
    firmware names, the firmware tree's identity as the host build cache computes it (`tree_key`: its resolved path,
    not its content), the baseline file the case names, and the sorted binding pairs. The case file's own path is
    not in it."""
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
    content share one run and any differing byte or pair gets its own; no archive is written. `get` gives the run
    with its live `CoreDriver`, run once per process on first use; the cache lives for one session. Every run appends
    one line to `<directory>/case-runs.log`, the count the terminal summary prints. Every test that takes
    `case_runs` is in one run group (`run_group`), so under `-n` its runs happen once per session, not once per
    worker. A test that needs a run of its own (run-twice determinism, a run into a folder, a run of an edited copy)
    calls `run_case` itself and never goes through this cache."""

    def __init__(self, directory: Path) -> None:
        self._directory = directory
        self._runs: dict[str, tuple[RunResult, CoreDriver]] = {}

    def get(self, case: Path, bindings: Mapping[str, str] | None = None) -> tuple[RunResult, CoreDriver]:
        key = content_key(case, bindings)
        if key not in self._runs:
            driver = CoreDriver()
            services = core_services()
            result = run_case(case, Services(lambda: driver, services.builder), bindings, None)
            self._directory.mkdir(parents=True, exist_ok=True)
            with (self._directory / RUN_LOG).open("a", encoding="utf-8") as log:
                log.write(f"{os.getpid()} {key} {case.name}\n")
            self._runs[key] = (result, driver)
        return self._runs[key]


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
RENODE_PATH = "MECHSIM_RENODE_PATH"
REQUIRE_RENODE = "MECHSIM_REQUIRE_RENODE"


def renode_skip_reason(environ: Mapping[str, str]) -> str | None:
    """Why a `renode` test cannot run here, or None: the one reason every such test skips with (brief M4-R2d)."""
    if environ.get(RENODE_PATH, "") != "":
        return None
    return f"renode: {RENODE_PATH} is not set (the pinned Renode release of tools/renode.lock)"


def pytest_runtest_setup(item: pytest.Item) -> None:
    """A `renode` test without Renode skips by name, so the jobs without it skip them all with one reason; with
    MECHSIM_REQUIRE_RENODE=1 (a job that installs Renode) the same condition fails instead of passing as a skip."""
    if item.get_closest_marker("renode") is None:
        return
    reason = renode_skip_reason(os.environ)
    if reason is None:
        return
    if os.environ.get(REQUIRE_RENODE) == "1":
        pytest.fail(f"{REQUIRE_RENODE}=1 and {reason}")
    pytest.skip(reason)


def load_groups(directory: Path, workers: list[str]) -> dict[str, str]:
    """The node id -> run group map the workers wrote (`<directory>/<worker>.json`). A worker whose file is missing
    is one warning naming every missing file; its tests then fall back to one scope each (spread as under `load`)."""
    groups: dict[str, str] = {}
    missing: list[str] = []
    for worker in workers:
        path = directory / f"{worker}.json"
        if not path.is_file():
            missing.append(str(path))
            continue
        groups.update(json.loads(path.read_text(encoding="utf-8")))
    if missing:
        warnings.warn(f"run groups not written by every worker, missing: {', '.join(missing)}", stacklevel=2)
    return groups


def group_scope(nodeid: str, groups: Mapping[str, str]) -> str:
    """The scheduling scope of a test: an xdist group suffix if xdist left one, else its run group, else itself."""
    if "@" in nodeid:
        return nodeid.rsplit("@", 1)[-1]
    return groups.get(nodeid, nodeid)


def pytest_xdist_make_scheduler(config: pytest.Config, log: Any) -> Any:
    """`--dist loadgroup` with the groups of `run_group` (TST-047). xdist 3.8 marks a group by rewriting
    `Item._nodeid`, which pytest 9.2 no longer reads (its node id is `Item._id`), so its own loadgroup scheduler sees
    no group and spreads a group's tests over every worker. Each worker writes the groups it collected under the
    session's base temp directory; this scheduler reads them once, when it first splits a node id (every worker has
    collected by then). A test in no group is its own scope, so the rest distribute as under `load`."""
    if config.getvalue("dist") != "loadgroup":
        return None
    from xdist.scheduler import LoadScopeScheduling

    base = _base_temp(config)

    class RunGroupScheduling(LoadScopeScheduling):  # type: ignore[misc]
        def __init__(self, config: pytest.Config, log: Any = None) -> None:
            super().__init__(config, log)
            self._groups: dict[str, str] | None = None

        def _split_scope(self, nodeid: str) -> str:
            if self._groups is None:
                self._groups = {}
                if base is not None:
                    workers = [f"gw{index}" for index in range(self.numnodes)]
                    self._groups = load_groups(base / GROUPS, workers)
            return group_scope(nodeid, self._groups)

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
