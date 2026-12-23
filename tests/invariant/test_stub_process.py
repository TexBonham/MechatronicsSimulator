"""INV-017: a stub that passes without being converted fails the run. Every expected failure of the suite is strict, and
pytest under the repository's own configuration fails a run with a passing one."""

from __future__ import annotations

import ast
import re
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT

TESTS = ROOT / "tests"
STUB = """import pytest


@pytest.mark.req("INV-017")
@pytest.mark.xfail(strict=True, reason="stub")
def test_stub() -> None:
    {body}
"""


def expected_failures(text: str) -> tuple[int, list[int]]:
    """How many strict `pytest.mark.xfail(...)` a test file has, and the lines of the expected failures that are not:
    a mark without a literal `strict=True`, a bare mark, and a call of `pytest.xfail`, which no setting makes strict."""
    strict = 0
    loose: list[int] = []
    called: set[int] = set()
    for node in ast.walk(ast.parse(text)):
        if isinstance(node, ast.Call) and ast.unparse(node.func) == "pytest.mark.xfail":
            called.add(id(node.func))
            values = [ast.unparse(item.value) for item in node.keywords if item.arg == "strict"]
            if values == ["True"]:
                strict += 1
            else:
                loose.append(node.lineno)
        elif isinstance(node, ast.Attribute) and ast.unparse(node) in ("pytest.mark.xfail", "pytest.xfail"):
            if id(node) not in called:
                loose.append(node.lineno)
    return strict, sorted(loose)


@pytest.mark.req("INV-017")
def test_every_expected_failure_of_the_suite_is_strict() -> None:
    strict = 0
    loose: list[str] = []
    files = sorted(TESTS.rglob("*.py"))
    assert {path.relative_to(TESTS).parts[0] for path in files} >= {"unit", "reference", "acceptance", "invariant"}
    for path in files:
        count, lines = expected_failures(path.read_text(encoding="utf-8"))
        strict += count
        loose += [f"{path.relative_to(ROOT)}:{line}" for line in lines]
    print(f"{strict} strict expected failures in {len(files)} files")
    assert strict > 0
    assert loose == []


@pytest.mark.req("INV-017")
def test_no_cpp_test_may_fail_quietly() -> None:
    """Catch2's `[!mayfail]` passes either way; its `[!shouldfail]` fails a test that passes, as a strict stub does."""
    files = [
        path
        for top in ("core", "firmware", "chips")
        for path in (ROOT / top).rglob("*.cpp")
        if "tests" in path.parts and "build" not in path.relative_to(ROOT).parts
    ]
    texts = [path.read_text(encoding="utf-8") for path in files]
    assert any("TEST_CASE(" in text for text in texts)
    assert [path.name for path, text in zip(files, texts, strict=True) if "[!mayfail]" in text] == []


@pytest.mark.req("INV-017")
@pytest.mark.parametrize(
    ("text", "expected"),
    [
        ('@pytest.mark.xfail(strict=True, reason="stub")\ndef test_a(): ...\n', (1, [])),
        ('@pytest.mark.xfail(reason="stub")\ndef test_a(): ...\n', (0, [1])),
        ("@pytest.mark.xfail(strict=False)\ndef test_a(): ...\n", (0, [1])),
        ("@pytest.mark.xfail(strict=STRICT)\ndef test_a(): ...\n", (0, [1])),
        ("@pytest.mark.xfail\ndef test_a(): ...\n", (0, [1])),
        ('def test_a():\n    pytest.xfail("later")\n', (0, [2])),
        ("cases = [pytest.param(1, marks=pytest.mark.xfail(strict=True))]\n", (1, [])),
    ],
)
def test_an_expected_failure_that_is_not_strict_is_found(text: str, expected: tuple[int, list[int]]) -> None:
    assert expected_failures(text) == expected


def run_stub(folder: Path, configuration: str, body: str) -> subprocess.CompletedProcess[str]:
    """pytest in its own process on one stub under the given pyproject.toml, without this run's workers."""
    (folder / "pyproject.toml").write_text(configuration, encoding="utf-8")
    (folder / "tests").mkdir(exist_ok=True)
    (folder / "tests" / "test_stub.py").write_text(STUB.format(body=body), encoding="utf-8")
    command = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests/test_stub.py"]
    return subprocess.run(command, cwd=folder, capture_output=True, text=True, check=False)


@pytest.mark.req("INV-017")
def test_a_passing_stub_fails_the_run_and_a_failing_one_does_not(tmp_path: Path) -> None:
    configuration = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert tomllib.loads(configuration)["tool"]["pytest"]["ini_options"]["xfail_strict"] is True
    failing = run_stub(tmp_path, configuration, "raise NotImplementedError")
    assert failing.returncode == 0, failing.stdout + failing.stderr
    assert "1 xfailed" in failing.stdout
    passing = run_stub(tmp_path, configuration, "assert True")
    assert passing.returncode == 1, passing.stdout + passing.stderr
    assert re.search(r"1 failed", passing.stdout) is not None
    assert "[XPASS(strict)] stub" in passing.stdout


@pytest.mark.req("INV-017")
def test_a_passing_expected_failure_without_strict_passes_the_run_only_without_the_setting(tmp_path: Path) -> None:
    """The setting covers a mark written without `strict`; the same test under a configuration without it passes."""
    configuration = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert configuration.count("xfail_strict = true\n") == 1
    for setting, code in ((configuration, 1), (configuration.replace("xfail_strict = true\n", ""), 0)):
        run_stub(tmp_path, setting, "assert True")
        path = tmp_path / "tests" / "test_stub.py"
        path.write_text(path.read_text(encoding="utf-8").replace("strict=True, ", ""), encoding="utf-8")
        command = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests/test_stub.py"]
        result = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True, check=False)
        assert result.returncode == code, result.stdout + result.stderr
    shutil.rmtree(tmp_path / "tests")
