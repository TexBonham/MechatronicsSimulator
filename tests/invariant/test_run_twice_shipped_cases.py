"""INV-014 and INV-004: every shipped test case run twice from its file, with its own seed and controller mode, gives
byte-identical archives. The cases are walked: each is run twice here, in the long tier unless it takes about a second
or two, or is named in REPEATED_ELSEWHERE with the test that already runs it twice.

Not covered, and why: emulated mode beyond G1 and G2 (CTL-022, `tests/invariant/test_ctl_stubs.py`, run in the Renode
job), since an emulated run takes minutes and the job has 60; the further values of a case's sweep and its seeded
variations, which are runs of the same code with other numbers (a variation rerun alone is TST-026's)."""

from __future__ import annotations

import ast
import re
from pathlib import Path

import pytest

from mechsim.record import archives_identical
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

CASES_ROOT = ROOT / "test_cases"
TESTS = ROOT / "tests"
# Case -> (file under tests/, function) of the test that runs it twice in native mode and cites INV-014.
REPEATED_ELSEWHERE = {
    "arm/A1": ("acceptance/test_arm_stubs.py", "test_acc_045_arm_case_repeats"),
    "gantry/G1": ("acceptance/test_acc_stubs.py", "test_acc_045"),
    "gantry/G3": (
        "invariant/test_run_twice_determinism.py",
        "test_rec_022_gantry_g3_run_twice_gives_identical_archives",
    ),
    "gantry/G12": ("acceptance/test_acc_stubs.py", "test_native_gantry_cases_repeat_bit_identically"),
    "gantry/G15": ("acceptance/test_acc_stubs.py", "test_native_gantry_cases_repeat_bit_identically"),
    "pendulum/P1_period": (
        "invariant/test_run_twice_determinism.py",
        "test_rec_022_real_run_twice_gives_identical_archives",
    ),
}
# A second or two each; every other case, a new one included, runs in the long tier.
FAST = ("cantilever_beam/B1_cantilever", "pendulum/P2_damping_sweep", "simple_beam/B2_simply_supported")


def shipped_cases() -> list[str]:
    """Every case file directly in a folder of `test_cases/`, as `<folder>/<stem>`: the suite and baseline files are not
    cases, and `bridge_baselines/` holds baselines of the retired bridge."""
    paths = sorted(CASES_ROOT.glob("*/*.yaml"))
    return [f"{path.parent.name}/{path.stem}" for path in paths if path.name not in ("suite.yaml", "baseline.yaml")]


def cases_run_here() -> list[object]:
    cases: list[object] = []
    for name in shipped_cases():
        if name in REPEATED_ELSEWHERE:
            continue
        marks = [pytest.mark.long_run]
        if name in FAST:
            marks = []
        cases.append(pytest.param(name, marks=marks, id=name))
    return cases


def cites(path: Path, function: str, requirement: str, case: str) -> bool:
    """Whether `function` in the test file carries `requirement` in a decorator and names `case` in its source, as a
    whole name: `G12` does not name G1, `P1_period` names P1."""
    named = re.compile(rf"(?<![A-Za-z0-9]){re.escape(case)}(?![A-Za-z0-9])")
    text = path.read_text(encoding="utf-8")
    for node in ast.parse(text).body:
        if isinstance(node, ast.FunctionDef) and node.name == function:
            constants = [item.value for mark in node.decorator_list for item in ast.walk(mark) if _is_text(item)]
            start = min(mark.lineno for mark in node.decorator_list)
            source = "\n".join(text.splitlines()[start - 1 : node.end_lineno])
            return requirement in constants and named.search(source) is not None
    return False


def _is_text(node: ast.AST) -> bool:
    return isinstance(node, ast.Constant) and isinstance(node.value, str)


@pytest.mark.req("INV-014")
def test_every_shipped_case_runs_twice_somewhere() -> None:
    cases = shipped_cases()
    folders = {name.split("/")[0] for name in cases}
    assert folders == {path.parent.name for path in (ROOT / "designs").glob("*/design.yaml")}
    assert set(REPEATED_ELSEWHERE) | set(FAST) <= set(cases)
    assert not set(REPEATED_ELSEWHERE) & set(FAST)
    assert len(cases_run_here()) + len(REPEATED_ELSEWHERE) == len(cases)
    for name, (file, function) in REPEATED_ELSEWHERE.items():
        assert cites(TESTS / file, function, "INV-014", name.split("/")[1].split("_")[0]), (name, file, function)


@pytest.mark.req("INV-014")
def test_a_named_test_that_does_not_cite_the_row_or_run_the_case_is_not_taken(tmp_path: Path) -> None:
    path = tmp_path / "test_x.py"
    path.write_text(
        '@pytest.mark.req("INV-014")\ndef test_one():\n    run("G7")\n\n\n'
        '@pytest.mark.req("ACC-045")\ndef test_two():\n    run("G7")\n\n\n'
        '@pytest.mark.req("INV-014")\ndef test_four():\n    run("G12")\n    run("P1_period")\n',
        encoding="utf-8",
    )
    assert cites(path, "test_one", "INV-014", "G7")
    assert not cites(path, "test_one", "INV-014", "G8")
    assert not cites(path, "test_two", "INV-014", "G7")
    assert not cites(path, "test_three", "INV-014", "G7")
    assert not cites(path, "test_four", "INV-014", "G1")
    assert not cites(path, "test_four", "INV-014", "G2")
    assert cites(path, "test_four", "INV-014", "G12")
    assert cites(path, "test_four", "INV-014", "P1")


@pytest.mark.req("INV-014", "INV-004")
@pytest.mark.parametrize("name", cases_run_here())
def test_a_shipped_case_run_twice_gives_byte_identical_archives(name: str, tmp_path: Path) -> None:
    """The comparison reads every byte of the archive: every series, event, attribute and coupling digest. That it sees
    one changed value is REC-022's `test_rec_022_one_changed_value_is_detected`, and another seed ACC-045's."""
    case = CASES_ROOT / f"{name}.yaml"
    first = run_case(case, core_services(), None, tmp_path / "first")
    second = run_case(case, core_services(), None, tmp_path / "second")
    assert first.archive is not None, first.score.error
    assert second.archive is not None, second.score.error
    assert first.report is not None
    assert not first.report.errored, first.report.error
    report = archives_identical(first.archive, second.archive)
    print(f"{name} twice: {first.archive.stat().st_size} bytes, identical={report.identical}")
    assert report.identical, report.first_difference
    assert first.report == second.report
    assert first.score.criteria == second.score.criteria
    # About 100 MB for a gantry case; pytest keeps the last three sessions' folders.
    first.archive.unlink()
    second.archive.unlink()
