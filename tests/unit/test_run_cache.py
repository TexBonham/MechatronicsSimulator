"""The firmware host build lock (TST-045), the session's whole-case run key (TST-046) and the run groups (TST-047)."""

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

from mechsim.testing import core_wiring
from mechsim.testing.core_wiring import WiringError, exclusive_lock, set_build_session, shared_build
from mechsim.testing.schema import ROOT
from tests.conftest import content_key, group_scope, load_groups

# Each child records its arrival, then asks for the build. The builder waits until both children have arrived and
# then holds the build for 0.5 s, so the second child is at the lock while the first builds: without the lock both
# would build. Every builder call appends one line to the count file both children share.
CHILD = textwrap.dedent(
    """
    import sys, time
    from pathlib import Path
    from mechsim.testing.core_wiring import WiringError, exclusive_lock, set_build_session, shared_build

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
    with exclusive_lock(directory.with_name("app.lock"), wait=0.0):
        pass


@pytest.mark.req("TST-045")
def test_a_lock_held_past_the_wait_is_an_error_naming_the_file(tmp_path: Path) -> None:
    lock = tmp_path / "app.lock"
    expected = r"host build lock .*app\.lock still held after 0\.2 s"
    with exclusive_lock(lock), pytest.raises(WiringError, match=expected), exclusive_lock(lock, wait=0.2):
        pass
    with exclusive_lock(lock, wait=0.0):
        pass


@pytest.mark.req("TST-045")
def test_a_lock_failure_other_than_contention_is_raised(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import errno

    def broken(*args: object) -> None:
        raise OSError(errno.EBADF, "bad file descriptor")

    if sys.platform == "win32":
        import msvcrt

        monkeypatch.setattr(msvcrt, "locking", broken)
    else:
        import fcntl

        monkeypatch.setattr(fcntl, "flock", broken)
    with pytest.raises(OSError, match="bad file descriptor"), exclusive_lock(tmp_path / "app.lock"):
        pass


# ===== Content key ==========================================================


MARK = "# revision a"


def _write(path: Path, text: str) -> None:
    """A fixture file with LF line endings on every platform and a trailing comment `_edit` can change by content."""
    path.write_text(f"{text}{MARK}\n", encoding="utf-8", newline="\n")


def _tree(tmp_path: Path) -> dict[str, Path]:
    designs = tmp_path / "designs"
    (designs / "d").mkdir(parents=True)
    _write(
        designs / "d" / "design.yaml",
        "name: d\ncomponents:\n  - name: m\n    type: motor\nfirmware:\n  path: fw\n  chip: c\n",
    )
    _write(designs / "d" / "integrity.yaml", "members: []\n")
    catalog = tmp_path / "catalog"
    catalog.mkdir()
    _write(catalog / "motor.yaml", "type: motor\n")
    _write(catalog / "unused.yaml", "type: unused\n")
    materials = tmp_path / "materials"
    materials.mkdir()
    _write(materials / "petg.yaml", "name: petg\n")
    chips = tmp_path / "chips"
    (chips / "c").mkdir(parents=True)
    _write(chips / "c" / "pins.yaml", "pins: []\n")
    cases = tmp_path / "cases"
    cases.mkdir()
    _write(cases / "C1.yaml", "id: C1\ndesign:\n  name: d\n  version: 0.1.0\nbaseline: baseline.yaml\n")
    _write(cases / "baseline.yaml", "entries: []\n")
    return {"designs": designs, "catalog": catalog, "materials": materials, "chips": chips, "root": tmp_path}


def _key(tree: dict[str, Path], case: Path, bindings: dict[str, str] | None = None) -> str:
    return content_key(case, bindings, tree["designs"], tree["catalog"], tree["materials"], tree["chips"], tree["root"])


def _edit(path: Path) -> None:
    """One byte changed by content, not by offset: the fixture's comment `revision a` becomes `revision b`, so the
    file still parses and every reference in it is unchanged."""
    data = path.read_bytes()
    assert data.count(MARK.encode()) == 1
    path.write_bytes(data.replace(MARK.encode(), MARK.encode()[:-1] + b"b"))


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
    _write(other / "baseline.yaml", "entries: [changed]\n")
    assert _key(tree, other / "C1_copy.yaml") != _key(tree, case)


# ===== Run groups ===========================================================

GROUP_CONFTEST = textwrap.dedent(
    """
    import os
    import pytest
    from tests.conftest import pytest_collection_modifyitems, pytest_xdist_make_scheduler

    @pytest.fixture
    def case_runs():
        return os.getpid()
    """
)


@pytest.mark.req("TST-047")
def test_two_tests_of_one_group_run_on_one_worker(tmp_path: Path) -> None:
    project = tmp_path / "project"
    project.mkdir()
    (project / "conftest.py").write_text(GROUP_CONFTEST)
    (project / "pytest.ini").write_text("[pytest]\n")
    tests = ["def test_grouped_a(case_runs):\n    pass\n", "def test_grouped_b(case_runs):\n    pass\n"]
    tests += [f"def test_free_{index}():\n    pass\n" for index in range(8)]
    (project / "test_groups.py").write_text("\n\n".join(tests))
    run = subprocess.run(
        [
            sys.executable,
            "-m",
            "pytest",
            "-n",
            "2",
            "--dist",
            "loadgroup",
            "-v",
            "-p",
            "no:cacheprovider",
            "--basetemp",
            str(tmp_path / "base"),
            "test_groups.py",
        ],
        cwd=project,
        capture_output=True,
        text=True,
        env={**os.environ, "PYTHONPATH": str(ROOT)},
        check=False,
    )
    assert run.returncode == 0, run.stdout[-3000:] + run.stderr[-3000:]
    workers = {}
    for line in run.stdout.splitlines():
        for name in ("test_grouped_a", "test_grouped_b"):
            if f"::{name}" in line and "PASSED" in line:
                workers[name] = line.split("]")[0]
    print(f"grouped tests ran on {workers}")
    assert len(workers) == 2
    assert workers["test_grouped_a"] == workers["test_grouped_b"]


@pytest.mark.req("TST-047")
def test_a_missing_groups_file_warns_once_and_falls_back_to_one_scope_per_test(tmp_path: Path) -> None:
    (tmp_path / "gw0.json").write_text('{"t.py::a": "case_runs", "t.py::b": "case_runs"}')
    with pytest.warns(UserWarning, match="gw1.json") as records:
        groups = load_groups(tmp_path, ["gw0", "gw1", "gw2"])
    assert len(records) == 1
    assert "gw2.json" in str(records[0].message)
    assert group_scope("t.py::a", groups) == "case_runs"
    assert group_scope("t.py::b", groups) == "case_runs"
    assert group_scope("t.py::c", groups) == "t.py::c"


@pytest.mark.req("TST-047")
def test_every_groups_file_present_gives_no_warning_and_an_xdist_suffix_wins(
    tmp_path: Path, recwarn: pytest.WarningsRecorder
) -> None:
    (tmp_path / "gw0.json").write_text('{"t.py::a": "case_runs"}')
    (tmp_path / "gw1.json").write_text("{}")
    groups = load_groups(tmp_path, ["gw0", "gw1"])
    assert len(recwarn) == 0
    assert group_scope("t.py::a", groups) == "case_runs"
    assert group_scope("t.py::z@native_gantry", groups) == "native_gantry"


@pytest.mark.req("TST-046")
def test_the_key_does_not_depend_on_the_path_separator(tmp_path: Path) -> None:
    tree = _tree(tmp_path)
    (tmp_path / "designs" / "d" / "parts").mkdir()
    _write(tmp_path / "designs" / "d" / "parts" / "p.yaml", "name: p\n")
    case = tmp_path / "cases" / "C1.yaml"
    forward = Path(str(case).replace("\\", "/"))
    backward = Path(str(case).replace("/", os.sep))
    assert _key(tree, forward) == _key(tree, backward) == _key(tree, case)
