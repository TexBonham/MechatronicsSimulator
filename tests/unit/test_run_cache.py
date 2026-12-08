"""The firmware host build lock (TST-045) and the session's whole-case run store (TST-046)."""

import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from mechsim.testing import core_wiring
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.core_wiring import set_build_session, shared_build
from mechsim.testing.runner import Services, run_case
from mechsim.testing.schema import ROOT
from tests.conftest import RUN_LOG, CaseRuns, content_key

PENDULUM_CASE = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"

# Each child records its arrival, then asks for the build. The builder waits until both children have arrived and
# then holds the build for 0.5 s, so the second child is at the lock while the first builds: without the lock both
# would build. Every builder call appends one line to the count file both children share.
CHILD = textwrap.dedent(
    """
    import sys, time
    from pathlib import Path
    from mechsim.testing.core_wiring import set_build_session, shared_build

    directory, calls, arrivals = (Path(arg) for arg in sys.argv[1:4])
    if sys.argv[4]:
        set_build_session(sys.argv[4])

    def build():
        with calls.open("a") as log:
            log.write("build\\n")
        deadline = time.monotonic() + 30.0
        while len(arrivals.read_text().splitlines()) < int(sys.argv[5]) and time.monotonic() < deadline:
            time.sleep(0.01)
        time.sleep(0.5)
        directory.mkdir(parents=True, exist_ok=True)
        library = directory / "libapp.so"
        library.write_text("built")
        return str(library)

    with arrivals.open("a") as log:
        log.write("arrived\\n")
    print(shared_build(directory, build))
    """
)


def _children(tmp_path: Path, count: int, session: str) -> list[str]:
    directory = tmp_path / "build" / "app-1000-tree"
    arrivals = tmp_path / f"arrivals-{session}-{count}"
    arrivals.write_text("")
    processes = [
        subprocess.Popen(
            [sys.executable, "-c", CHILD, str(directory), str(tmp_path / "calls"), str(arrivals), session, str(count)],
            stdout=subprocess.PIPE,
            text=True,
        )
        for _ in range(count)
    ]
    outputs = []
    for process in processes:
        out, _ = process.communicate(timeout=120)
        assert process.returncode == 0
        outputs.append(out.strip())
    return outputs


def _calls(tmp_path: Path) -> int:
    path = tmp_path / "calls"
    if not path.is_file():
        return 0
    return len(path.read_text().splitlines())


@pytest.mark.req("TST-045")
def test_two_processes_asking_for_one_build_at_once_build_once(tmp_path: Path) -> None:
    outputs = _children(tmp_path, 2, "session-a")
    assert _calls(tmp_path) == 1
    assert outputs[0] == outputs[1]
    assert Path(outputs[0]).read_text() == "built"


@pytest.mark.req("TST-045")
def test_a_request_after_the_build_finished_in_the_same_session_builds_nothing(tmp_path: Path) -> None:
    _children(tmp_path, 1, "session-a")
    assert _calls(tmp_path) == 1
    _children(tmp_path, 1, "session-a")
    assert _calls(tmp_path) == 1


@pytest.mark.req("TST-045")
def test_another_session_or_no_session_builds_again(tmp_path: Path) -> None:
    _children(tmp_path, 1, "session-a")
    _children(tmp_path, 1, "session-b")
    assert _calls(tmp_path) == 2
    _children(tmp_path, 1, "")
    assert _calls(tmp_path) == 3
    _children(tmp_path, 1, "")
    assert _calls(tmp_path) == 4


@pytest.mark.req("TST-045")
def test_a_stamp_whose_library_is_gone_builds_again(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(core_wiring, "_BUILD_SESSION", [])
    set_build_session("s")
    directory = tmp_path / "app"
    built: list[int] = []

    def build() -> str:
        built.append(1)
        directory.mkdir(exist_ok=True)
        (directory / "lib.so").write_text("x")
        return str(directory / "lib.so")

    assert shared_build(directory, build) == str(directory / "lib.so")
    assert shared_build(directory, build) == str(directory / "lib.so")
    assert len(built) == 1
    (directory / "lib.so").unlink()
    shared_build(directory, build)
    assert len(built) == 2


@pytest.mark.req("TST-045")
def test_a_failed_build_leaves_no_stamp(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(core_wiring, "_BUILD_SESSION", [])
    set_build_session("s")
    directory = tmp_path / "app"

    def fail() -> str:
        raise RuntimeError("build failed")

    with pytest.raises(RuntimeError, match="build failed"):
        shared_build(directory, fail)
    assert not directory.with_name("app.done").exists()


# ===== Content key ==========================================================


def _tree(tmp_path: Path) -> dict[str, Path]:
    designs = tmp_path / "designs"
    (designs / "d").mkdir(parents=True)
    (designs / "d" / "design.yaml").write_text(
        "name: d\ncomponents:\n  - name: m\n    type: motor\nfirmware:\n  path: fw\n  chip: c\n"
    )
    (designs / "d" / "integrity.yaml").write_text("members: []\n")
    catalog = tmp_path / "catalog"
    catalog.mkdir()
    (catalog / "motor.yaml").write_text("type: motor\n")
    (catalog / "unused.yaml").write_text("type: unused\n")
    materials = tmp_path / "materials"
    materials.mkdir()
    (materials / "petg.yaml").write_text("name: petg\n")
    chips = tmp_path / "chips"
    (chips / "c").mkdir(parents=True)
    (chips / "c" / "pins.yaml").write_text("pins: []\n")
    cases = tmp_path / "cases"
    cases.mkdir()
    (cases / "C1.yaml").write_text("id: C1\ndesign:\n  name: d\n  version: 0.1.0\nbaseline: baseline.yaml\n")
    (cases / "baseline.yaml").write_text("entries: []\n")
    return {"designs": designs, "catalog": catalog, "materials": materials, "chips": chips, "root": tmp_path}


def _key(tree: dict[str, Path], case: Path, bindings: dict[str, str] | None = None) -> str:
    return content_key(case, bindings, tree["designs"], tree["catalog"], tree["materials"], tree["chips"], tree["root"])


def _edit(path: Path) -> None:
    data = path.read_bytes()
    path.write_bytes(data[:-2] + bytes([data[-2] ^ 1]) + data[-1:])


@pytest.mark.req("TST-046")
@pytest.mark.parametrize(
    "edited",
    [
        "cases/C1.yaml",
        "cases/baseline.yaml",
        "designs/d/design.yaml",
        "designs/d/integrity.yaml",
        "catalog/motor.yaml",
        "materials/petg.yaml",
        "chips/c/pins.yaml",
    ],
)
def test_one_byte_of_a_referenced_file_changes_the_key(tmp_path: Path, edited: str) -> None:
    tree = _tree(tmp_path)
    case = tmp_path / "cases" / "C1.yaml"
    before = _key(tree, case)
    _edit(tmp_path / edited)
    assert _key(tree, case) != before


@pytest.mark.req("TST-046")
def test_a_catalog_file_the_design_does_not_use_leaves_the_key(tmp_path: Path) -> None:
    tree = _tree(tmp_path)
    case = tmp_path / "cases" / "C1.yaml"
    before = _key(tree, case)
    _edit(tmp_path / "catalog" / "unused.yaml")
    assert _key(tree, case) == before


@pytest.mark.req("TST-046")
def test_bindings_order_does_not_change_the_key_but_their_values_do(tmp_path: Path) -> None:
    tree = _tree(tmp_path)
    case = tmp_path / "cases" / "C1.yaml"
    forward = _key(tree, case, {"a": "1", "b": "2"})
    assert _key(tree, case, {"b": "2", "a": "1"}) == forward
    assert _key(tree, case, {"a": "1", "b": "3"}) != forward
    assert _key(tree, case, {"a": "1"}) != forward
    assert _key(tree, case, {}) == _key(tree, case, None)


@pytest.mark.req("TST-046")
def test_the_firmware_tree_identity_is_in_the_key(tmp_path: Path) -> None:
    tree = _tree(tmp_path)
    case = tmp_path / "cases" / "C1.yaml"
    moved = dict(tree)
    moved["root"] = tmp_path / "elsewhere"
    assert _key(moved, case) != _key(tree, case)


@pytest.mark.req("TST-046")
def test_two_paths_share_a_key_only_when_every_referenced_file_matches(tmp_path: Path) -> None:
    tree = _tree(tmp_path)
    case = tmp_path / "cases" / "C1.yaml"
    other = tmp_path / "copy"
    other.mkdir()
    (other / "C1_copy.yaml").write_bytes(case.read_bytes())
    (other / "baseline.yaml").write_bytes((tmp_path / "cases" / "baseline.yaml").read_bytes())
    assert _key(tree, other / "C1_copy.yaml") == _key(tree, case)
    (other / "baseline.yaml").write_text("entries: [changed]\n")
    assert _key(tree, other / "C1_copy.yaml") != _key(tree, case)


# ===== Store ================================================================


@pytest.mark.req("TST-046")
def test_a_stored_result_equals_a_fresh_run_of_the_pendulum(tmp_path: Path) -> None:
    """Invariant 4: the result read back from the store is the fresh run's, score for score, with no second run."""
    store = tmp_path / "store"
    first = CaseRuns(store).result(PENDULUM_CASE)
    assert len((store / RUN_LOG).read_text().splitlines()) == 1
    read = CaseRuns(store).result(PENDULUM_CASE)
    assert len((store / RUN_LOG).read_text().splitlines()) == 1
    driver = CoreDriver()
    fresh = run_case(PENDULUM_CASE, Services(lambda: driver, core_services().builder), None, None)
    print(f"pendulum score: fresh {fresh.score.status}, stored {read.score.status}")
    assert read.score == fresh.score
    assert read.score == first.score
    assert read.report == fresh.report
    assert read.metadata == fresh.metadata


@pytest.mark.req("TST-046")
def test_get_after_result_in_the_same_process_reuses_the_run_and_its_driver(tmp_path: Path) -> None:
    runs = CaseRuns(tmp_path / "store")
    result, driver = runs.get(PENDULUM_CASE)
    assert runs.result(PENDULUM_CASE) is result
    assert runs.get(PENDULUM_CASE)[1] is driver
    assert len((tmp_path / "store" / RUN_LOG).read_text().splitlines()) == 1
