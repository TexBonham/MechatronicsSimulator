"""The named tolerances the reference tests assert equal the numbers in the spec's Tolerance cells (T4, INV-018).

A tolerance is changed in two places: the row's cell in docs/spec and its constant. Changing one alone fails here. Rows
without a constant in the two files are not checked.
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.physics.neutral import RunConfig
from tests.reference import spec_tolerances
from traceability import collect_requirements, default_root, split_row

ROOT = default_root()
CPP_CONSTANTS = ROOT / "core" / "engine" / "tests" / "spec_tolerances.hpp"
ENGINE_DEFAULTS = ROOT / "core" / "engine" / "include" / "mechsim" / "engine" / "multibody_model.hpp"

# "1e-9", "2 %", "2 percent" or, for a round-off, "64 units of 2^-53". A signed number is a stated error of the model,
# not a tolerance.
_NUMBER = re.compile(
    r"(?<![\d.+\-^])(?:(\d+(?:\.\d+)?)\s*(?:%|percent)|(\d+(?:\.\d+)?e-\d+|\d+(?:\.\d+)?(?= units of 2\^-\d+)))"
)


def stated(cell: str) -> set[float]:
    numbers = set()
    for percent, plain in _NUMBER.findall(cell):
        if percent:
            numbers.add(float(percent) / 100.0)
        else:
            numbers.add(float(plain))
    return numbers


def named() -> dict[str, set[float]]:
    rows: dict[str, set[float]] = defaultdict(set)
    for name, value in vars(spec_tolerances).items():
        if not name.startswith("__"):
            prefix, number = name.split("_")[:2]
            rows[f"{prefix}-{number}"].add(value)
    header = CPP_CONSTANTS.read_text(encoding="utf-8")
    constants = re.findall(r"^constexpr double ([a-z]+)_(\d{3})_\w+ = ([^;]+);", header, re.MULTILINE)
    assert len(constants) == header.count("constexpr")
    for prefix, number, value in constants:
        rows[f"{prefix.upper()}-{number}"].add(float(value))
    defaults = re.findall(r"default_drift_threshold_\w+ = ([^;]+);", ENGINE_DEFAULTS.read_text(encoding="utf-8"))
    assert len(defaults) == 2
    run = RunConfig()
    rows["ENG-024"] = {float(value) for value in defaults} | {run.drift_threshold_linear, run.drift_threshold_angular}
    return dict(rows)


@pytest.mark.req("INV-018")
@pytest.mark.parametrize(("row", "values"), sorted(named().items()))
def test_a_named_tolerance_is_the_specs(row: str, values: set[float]) -> None:
    requirements, _violations = collect_requirements(ROOT)
    (found,) = [requirement for requirement in requirements if requirement.req_id == row]
    cell = split_row((ROOT / found.path).read_text(encoding="utf-8").splitlines()[found.line - 1])[-1]
    assert stated(cell) == values, f"{row}: the spec's cell reads {cell!r}, the tests assert {values}"


@pytest.mark.req("INV-018")
@pytest.mark.parametrize(
    ("cell", "numbers"),
    [
        ("set (owner 2026-12-23): 1e-9 relative", {1e-9}),
        ("within 1 % of m*g/K_n, no motion above 1e-6 m after 1 s, slide within 2.5 percent", {0.01, 1e-6, 0.025}),
        ("2 percent from N = 8; tip -1 / (4 N^2), first mode +2.49 percent", {0.02}),
        ("to 4 units of 2^-52 of 1 m times k, or 2 units off", {4.0}),
        ("n/a", set()),
    ],
)
def test_the_numbers_read_from_a_cell(cell: str, numbers: set[float]) -> None:
    assert stated(cell) == numbers


def criteria(case: str) -> dict[str, dict[str, Any]]:
    document = YAML(typ="safe").load((ROOT / "test_cases" / case).read_text(encoding="utf-8"))
    return {criterion["name"]: criterion for criterion in document["criteria"]}


@pytest.mark.req("INV-018")
@pytest.mark.parametrize(
    ("case", "criterion", "tolerance"),
    [
        ("rope_pendulum/R1_period.yaml", "period", spec_tolerances.ACC_037_PERIOD),
        ("rope_pendulum/R1_period.yaml", "amplitude_after_20_periods", spec_tolerances.ACC_037_AMPLITUDE),
        ("cantilever_beam/B1_cantilever.yaml", "settled_deflection", spec_tolerances.ACC_040),
        ("cantilever_beam/B1_cantilever.yaml", "first_frequency", spec_tolerances.ACC_041_FREQUENCY),
        ("simple_beam/B2_simply_supported.yaml", "settled_deflection", spec_tolerances.ACC_042),
        ("simple_beam/B2_simply_supported.yaml", "first_frequency", spec_tolerances.ACC_043_FREQUENCY),
    ],
)
def test_a_case_files_relative_limit_is_the_rows(case: str, criterion: str, tolerance: float) -> None:
    assert float(criteria(case)[criterion]["relative_limit"]) == tolerance


@pytest.mark.req("INV-018")
def test_the_settle_cases_limits_follow_acc_039() -> None:
    """ACC-039's band about t_s = 2 M ln(50) / c, its lower end half a damped period earlier, to the file's 1 us."""
    m, k, c = 1.0175, 5e5, 50.0
    settle = 2.0 * m * math.log(50.0) / c
    half_period = math.pi / math.sqrt(k / m - (c / (2.0 * m)) ** 2)
    found = criteria("rope_spring/S1_settle.yaml")
    lower = settle * (1.0 - spec_tolerances.ACC_039) - half_period
    upper = settle * (1.0 + spec_tolerances.ACC_039)
    assert found["settle_not_early"]["limit"] == f"{lower:.6f} s"
    assert found["settle_not_late"]["limit"] == f"{upper:.6f} s"
