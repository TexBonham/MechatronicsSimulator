"""CTL acceptance tier: G1 to G4 with the same firmware in native and emulated mode (CTL-015; ADR 0019; brief M4-R2d).

CTL-015's cross-mode tolerance is not set (the owner's, `docs/spec/ctl.md`): the ruling of 2026-12-22, every recorded
pin's whole series equal row for row or exactly one tick late, does not hold on G2 to G4 (brief M6-F1), so its half
stays a stub and the test asserts each case's own pass criteria in both modes, as native mode is judged, and records
every difference with its size: each criterion's measured value and worst time, each recorded pin signal's whole-series
comparison (the lines starting with CTL-015, one a case and one a pin that differs, brief M6-F1), and each controller,
operator and fault event's tick (where a period's transmitted UART bytes land, ADR 0019 decision 3); and the wall time
of each emulated case against R2's prediction of 7.5 to 12.5 minutes for the four (ADR 0019 decision 6); and each
emulated case's worst tick against the board layer's bound e = T/10, so the margin shows at every run, a worst tick
over the 80 % budget a failure (brief M4-K4d, M5-K5b; the board layer's flag stays the failure at the bound)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from mechsim.testing.schema import ROOT, load_test_case
from tests.acceptance.emulated_support import (
    PinAgreement,
    TimedRun,
    over_budget,
    pin_agreements,
    plant_events,
    reached_end,
    run_mode,
    tick_budget_cycles,
)

CASES = ("G1", "G2", "G3", "G4")
PREDICTED_S = (7.5 * 60.0, 12.5 * 60.0)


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


def _score_line(name: str, native: TimedRun, emulated: TimedRun, pins: list[PinAgreement]) -> str:
    """A case's one CI log line (brief M6-F1 item 5): both modes' criteria against the case's own limits, and how many
    pins agree at each whole-series shift against the bound, none at neither."""
    passed = []
    for run in (native, emulated):
        criteria = run.result.score.criteria
        count = sum(item.status == "pass" for item in criteria)
        passed.append(f"{run.result.score.status} {count}/{len(criteria)}")
    shifts = [pin.shift for pin in pins]
    return (
        f"CTL-015 {name}: criteria native {passed[0]}, emulated {passed[1]} (bound: all pass); {len(pins)} pins: "
        f"{shifts.count(0)} equal row for row, {shifts.count(1)} one tick late, {shifts.count(None)} neither (bound 0)"
    )


def _pin_lines(name: str, pins: list[PinAgreement]) -> list[str]:
    """One CI log line for every pin whose series are not equal row for row."""
    return [pin.line(name) for pin in pins if pin.shift != 0]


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
    pins: list[str] = []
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
        agreements = pin_agreements(native.archive, emulated.archive)
        pins += [_score_line(name, native, emulated, agreements), *_pin_lines(name, agreements)]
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
        "stub: the pin-output half of CTL-015 waits for the owner: the ruling of 2026-12-22 (whole series equal row "
        "for row or exactly one tick late) does not hold on G2, G3 and G4 (brief M6-F1), where what a later command "
        "or the physics starts keeps its tick while homing runs one tick late; the CTL-015 lines of "
        "test_ctl_015_g1_to_g4_pass_in_both_modes_and_every_difference_is_recorded name the pins with their rows"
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
