"""TST-049: the C++ tests labelled `long` are left out of the Windows debug test step only (brief M4-P2a). Reads the
workflows and `core/engine/CMakeLists.txt` and checks the rule as written there."""

from __future__ import annotations

import json
import re
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.testing.schema import ROOT

ENGINE = ROOT / "core" / "engine"
WORKFLOWS = ("cpp", "python", "firmware", "emulated")
WINDOWS_DEBUG = 'ctest --preset windows-debug -LE "reference|long" --parallel 4'


def _cmake() -> str:
    return (ENGINE / "CMakeLists.txt").read_text(encoding="utf-8")


def _cmake_list(name: str) -> list[str]:
    match = re.search(r"set\(" + name + r"\n(.*?)\n\)", _cmake(), re.S)
    assert match is not None, name
    return [line.strip()[1:-1].replace('\\"', '"').strip('"') for line in match.group(1).split("\n") if line.strip()]


def _test_cases() -> list[str]:
    names: list[str] = []
    for path in sorted((ENGINE / "tests").glob("*.cpp")):
        for match in re.finditer(r'TEST_CASE\(\s*"((?:[^"\\]|\\.)*)"', path.read_text(encoding="utf-8")):
            names.append(match.group(1).replace('\\"', '"'))
    return names


def _jobs(name: str) -> dict[str, Any]:
    document = YAML(typ="safe", pure=True).load((ROOT / ".github" / "workflows" / f"{name}.yml").read_text("utf-8"))
    jobs: dict[str, Any] = document["jobs"]
    return jobs


def _ctest_lines() -> list[tuple[str, str, str]]:
    found: list[tuple[str, str, str]] = []
    for workflow in WORKFLOWS:
        for job_name, job in _jobs(workflow).items():
            for step in job["steps"]:
                for line in str(step.get("run", "")).split("\n"):
                    if line.strip().startswith("ctest"):
                        found.append((f"{workflow}/{job_name}", str(step.get("name", "")), line.strip()))
    return found


def _labels() -> set[str]:
    labels: set[str] = set()
    for top in ("core", "firmware"):
        for cmake in sorted((ROOT / top).rglob("CMakeLists.txt")):
            text = cmake.read_text(encoding="utf-8")
            for match in re.finditer(r'LABELS\s+\\?"([^"\\]+)\\?"', text):
                labels.update(part for part in match.group(1).split(";") if part != "")
            for match in re.finditer(r"LABELS\s+([A-Za-z0-9_-]+)", text):
                labels.add(match.group(1))
    return labels


@pytest.mark.req("TST-049")
def test_the_long_label_is_on_the_tests_the_engine_lists_name() -> None:
    cmake = _cmake()
    long_tests = _cmake_list("MECHSIM_ENGINE_LONG_TESTS")
    reference_long = _cmake_list("MECHSIM_ENGINE_REFERENCE_LONG_TESTS")
    assert len(long_tests) > 0
    assert len(reference_long) > 0
    assert (
        'catch_discover_tests(mechsim_engine_tests TEST_SPEC "${mechsim_engine_long_spec}" PROPERTIES LABELS long)'
        in cmake
    )
    assert 'catch_discover_tests(mechsim_engine_tests TEST_SPEC "${mechsim_engine_short_spec}")' in cmake
    assert 'list(TRANSFORM MECHSIM_ENGINE_LONG_TESTS PREPEND "~" OUTPUT_VARIABLE mechsim_engine_short_terms)' in cmake
    assert '"set_tests_properties([==[${name}]==] PROPERTIES LABELS \\"reference;long\\")\\n")' in cmake
    cases = _test_cases()
    for spec in long_tests:
        name = spec.strip('"')
        if name.endswith("*"):
            assert any(case.startswith(name[:-1]) for case in cases), spec
        else:
            assert name in cases, spec
    for name in reference_long:
        assert name in cases, name


@pytest.mark.req("TST-049")
def test_only_the_windows_debug_step_excludes_the_long_label() -> None:
    lines = _ctest_lines()
    windows_debug = [
        line for job, step, line in lines if job == "cpp/cpp-windows" and step.startswith("Test windows-debug")
    ]
    assert windows_debug == [WINDOWS_DEBUG]
    others = [(job, line) for job, step, line in lines if line != WINDOWS_DEBUG]
    assert len(others) > 0
    for job, line in others:
        assert "-LE" not in line, (job, line)
        assert "--label-exclude" not in line, (job, line)
    expression = re.search(r'-LE "([^"]+)"', WINDOWS_DEBUG)
    assert expression is not None
    labels = _labels()
    assert {"long", "reference"} <= labels
    excluded = {label for label in labels if re.search(expression.group(1), label) is not None}
    assert excluded == {"long", "reference"}


@pytest.mark.req("TST-049")
def test_no_cmake_test_preset_filters_or_excludes_labels() -> None:
    presets = json.loads((ROOT / "CMakePresets.json").read_text(encoding="utf-8"))
    tests = presets["testPresets"]
    assert len(tests) > 0
    for preset in tests:
        assert "filter" not in preset, preset["name"]
        assert "label" not in json.dumps(preset).lower(), preset["name"]
