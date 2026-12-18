"""CTL acceptance tier: G1 to G4 with the same firmware in native and emulated mode (CTL-015; ADR 0019; brief M4-R2d).

CTL-015's cross-mode tolerance is not set (the owner's, `docs/spec/ctl.md`), so the test asserts each case's own pass
criteria in both modes, as native mode is judged, and records every difference with its size: each criterion's
measured value and worst time, each recorded pin signal, and each controller, operator and fault event's tick (where
a period's transmitted UART bytes land, ADR 0019 decision 3); and the wall time of each emulated case against R2's
prediction of 7.5 to 12.5 minutes for the four (ADR 0019 decision 6); and each emulated case's worst tick against the
board layer's bound e = T/10, so the margin shows at every run, a worst tick over the 80 % budget a failure (brief
M4-K4d, M5-K5b; the board layer's flag stays the failure at the bound)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from mechsim.record import RunArchive
from mechsim.record.layout import NAMED_GROUPS
from mechsim.testing.schema import ROOT, load_test_case
from tests.acceptance.emulated_support import (
    TimedRun,
    over_budget,
    plant_events,
    reached_end,
    run_mode,
    tick_budget_cycles,
)

CASES = ("G1", "G2", "G3", "G4")
PREDICTED_S = (7.5 * 60.0, 12.5 * 60.0)
PINS = NAMED_GROUPS[0]
SHIFTS = (1, -1, 2, -2)


def _criteria_lines(name: str, native: TimedRun, emulated: TimedRun) -> list[str]:
    lines: list[str] = []
    for ours, theirs in zip(native.result.score.criteria, emulated.result.score.criteria, strict=True):
        assert ours.name == theirs.name
        difference = math.nan
        if ours.measured is not None and theirs.measured is not None:
            difference = theirs.measured - ours.measured
        lines.append(
            f"| {name} | {ours.name} | {ours.status} / {theirs.status} | {ours.measured!r} | {theirs.measured!r} | "
            f"{difference!r} {ours.unit} | {ours.worst_time!r} / {theirs.worst_time!r} |"
        )
    return lines


def _shift(first: np.ndarray, second: np.ndarray, rows: np.ndarray) -> int | None:
    """The whole-row shift k (1 or 2 rows either way) under which every differing row of `second` holds `first`'s value
    k rows earlier, as the one-tick startup hold moves a level (CTL-029); None when the differences are values."""
    for k in SHIFTS:
        earlier = rows - k
        if np.all((earlier >= 0) & (earlier < len(first))) and np.array_equal(second[rows], first[earlier]):
            return k
    return None


def _pin_lines(name: str, native: Path, emulated: Path) -> list[str]:
    """Every recorded pin signal (the archive's pin group): rows differing, the largest difference with its row, time
    and the two values there, and whether the differences are a whole-tick shift or values (printed; CTL-015's
    pin-output half waits for the owner's tolerance)."""
    lines: list[str] = []
    with RunArchive(native) as ours, RunArchive(emulated) as theirs:
        assert ours.named(PINS) == theirs.named(PINS)
        seconds = np.asarray(ours.series("time/seconds").values)
        for signal in ours.named(PINS):
            first = np.asarray(ours.series(f"{PINS}/{signal}").values)
            second = np.asarray(theirs.series(f"{PINS}/{signal}").values)
            assert first.shape == second.shape, signal
            rows = np.nonzero(first != second)[0]
            if len(rows) == 0:
                lines.append(f"| {name} | {signal} | 0 of {len(first)} | 0 | | | none |")
                continue
            sizes = np.abs(second[rows].astype(float) - first[rows].astype(float))
            at = int(rows[int(np.argmax(sizes))])
            kind = "value"
            shift = _shift(first, second, rows)
            if shift is not None:
                kind = f"whole-tick shift, emulated {shift} row(s) late"
            lines.append(
                f"| {name} | {signal} | {len(rows)} of {len(first)} | {float(np.max(sizes))!r} | row {at}, "
                f"{float(seconds[at]):.3f} s | {float(first[at])!r} / {float(second[at])!r} | {kind} |"
            )
    return lines


def _event_lines(name: str, native: Path, emulated: Path) -> list[str]:
    ours = plant_events(native)
    theirs = plant_events(emulated)
    lines = [f"| {name} | events | {len(ours)} native, {len(theirs)} emulated | | |"]
    for index in range(max(len(ours), len(theirs))):
        left = "-"
        right = "-"
        shift = "-"
        if index < len(ours):
            left = f"{ours[index].time} {ours[index].kind} {ours[index].detail}"
        if index < len(theirs):
            right = f"{theirs[index].time} {theirs[index].kind} {theirs[index].detail}"
        if index < len(ours) and index < len(theirs):
            shift = str(theirs[index].time - ours[index].time)
        lines.append(f"| {name} | event {index} | {left} | {right} | {shift} ticks |")
    return lines


@pytest.mark.req("CTL-015")
@pytest.mark.renode
def test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded(tmp_path: Path) -> None:
    criteria = ["| Case | Criterion | Status native / emulated | Native | Emulated | Difference | Worst time |"]
    pins = ["| Case | Pin signal | Rows differing | Largest difference | At | Native / emulated there | Kind |"]
    events = ["| Case | Event | Native (tick kind detail) | Emulated | Shift |"]
    walls: list[str] = []
    ticks: list[str] = []
    total = 0.0
    failures: list[str] = []
    for name in CASES:
        native = run_mode(name, "native", tmp_path / name / "native")
        emulated = run_mode(name, "emulated", tmp_path / name / "emulated")
        total += emulated.wall_s
        walls.append(f"{name}: emulated {emulated.wall_s:.1f} s, native {native.wall_s:.1f} s")
        assert emulated.worst is not None, name
        ticks.append(f"{name}: {emulated.worst.summary()}; budget {tick_budget_cycles()} cycles (80 %)")
        if over_budget(emulated.worst.tick_cycles):
            failures.append(
                f"{name} emulated: {emulated.worst.summary()}, over the {tick_budget_cycles()}-cycle budget"
            )
        for mode, run in (("native", native), ("emulated", emulated)):
            score = run.result.score
            if score.status != "pass":
                failures.append(f"{name} {mode}: {score.status} {score.error} {score.criteria}")
        criteria += _criteria_lines(name, native, emulated)
        pins += _pin_lines(name, native.archive, emulated.archive)
        events += _event_lines(name, native.archive, emulated.archive)
    print("\n".join(["", *criteria, "", *pins, "", *events, "", *walls, "", *ticks]))
    print(
        f"emulated wall time for G1 to G4: {total:.1f} s ({total / 60.0:.2f} min) against R2's prediction "
        f"{PREDICTED_S[0]:.0f} to {PREDICTED_S[1]:.0f} s"
    )
    assert failures == []


@pytest.mark.req("CTL-015")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: the pin-output half of CTL-015 needs the owner's cross-mode tolerance (not set); the differences "
        "are recorded by test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded"
    ),
)
def test_ctl_015_recorded_pin_outputs_within_the_cross_mode_tolerance() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-035")
@pytest.mark.req("CTL-015")
@pytest.mark.renode
def test_g12_emulated_keeps_the_tick_budget_and_prints_its_swing_criteria(tmp_path: Path) -> None:
    """G12 emulated in the emulated job (brief M5-K5): the gantry firmware's worst tick at most 80 % of the board
    layer's bound e = T/10, 5120 of 6400 cycles at 1 kHz (fw.md Open parameters, tick budget), from the session's
    `worst-tick.txt`; the run proven emulated as CTL-015's runs are (one Renode session of this process holding a
    non-empty `renode.log`, the archive's mode); the run reached the case's end time, so a run ended early cannot pass
    the budget on fewer ticks (brief M5-K5b); homing reached READY. The swing criteria are printed, not judged:
    the settle criteria fail on the placeholder limits (G12 header)."""
    run = run_mode("G12", "emulated", tmp_path / "G12")
    score = run.result.score
    assert run.worst is not None
    lines = [
        "",
        f"G12 emulated: {run.worst.summary()}; budget {tick_budget_cycles()} cycles (80 %)",
        f"G12 emulated: wall {run.wall_s:.1f} s, status {score.status}, end {score.end_reason} at {score.end_time!r} s",
        "| Criterion | Status | Measured | Limit | Worst time |",
    ]
    lines += [
        f"| {item.name} | {item.status} | {item.measured!r} {item.unit} | {item.limit} | {item.worst_time!r} |"
        for item in score.criteria
    ]
    print("\n".join(lines))
    assert score.error is None, score.error
    end = load_test_case(ROOT / "test_cases" / "gantry" / "G12.yaml").end.at
    assert end is not None
    assert reached_end(score.end_reason, score.end_time, end), (score.end_reason, score.end_time, end)
    assert [item.status for item in score.criteria if item.name == "ready_after_homing"] == ["pass"]
    assert not over_budget(run.worst.tick_cycles), run.worst.summary()
