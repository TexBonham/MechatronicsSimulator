"""INV-007: one failing run per cause of the row, each through the runner as a user's run goes: constraint drift, a
solver that does not converge, an emulator that dies. Each ends at the failing step with a report naming the party, the
cause and the time, every criterion in error without a measured value, and no recorded sample of the failed step.

The kernel's half with scripted parties is KER-016's (`core/kernel/tests/test_physics_party.cpp`); the emulated
runtime's other faults (a firmware fault, a stalled or closed connection) are CTL-031's and CTL-034's
(`core/controller/renode/tests/test_renode_runtime.cpp`); the command line's exit code is FAC-012's."""

from __future__ import annotations

import os
import signal
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from mechsim.builder.result import BuildResult
from mechsim.design.schema import Design
from mechsim.physics.neutral import PhysicsModel, PointConstraint
from mechsim.record import RunArchive
from mechsim.scoring.score import SuiteScore, report_text
from mechsim.testing import core_driver, core_wiring
from mechsim.testing.core_driver import RecordArchiver, core_builder, core_services
from mechsim.testing.runner import RunResult, run_case
from mechsim.testing.schema import ROOT
from tests.acceptance.emulated_support import mode_case

CASES = ROOT / "test_cases"
KILL_TICK = 50


def _run(case: str, change: Callable[[PhysicsModel], PhysicsModel], out: Path) -> RunResult:
    def builder(design: Design, adapter: str = "native") -> BuildResult:
        result = core_builder(design, adapter)
        assert result.physics is not None
        return result.model_copy(update={"physics": change(result.physics)})

    return run_case(CASES / f"{case}.yaml", replace(core_services(), builder=builder), None, out)


def assert_ended_with_a_report(result: RunResult, party: str, cause: str) -> int:
    """The run's end tick, once everything the row asks of a failed run holds."""
    score = result.score
    assert result.report is not None
    assert result.report.errored
    assert (score.status, score.end_reason) == ("error", "run_error")
    assert score.error is not None
    assert score.error.startswith(f"{party}: ")
    assert cause in score.error
    assert len(score.criteria) > 0
    assert {(criterion.status, criterion.measured) for criterion in score.criteria} == {("error", None)}
    text = report_text(SuiteScore("s", score.design, (score,)))
    assert "1 runs: 0 passed, 0 failed, 1 errored" in text
    assert f"ended: run_error at {score.end_time:.12g} s" in text
    assert f"error: {score.error.splitlines()[0]}" in text
    assert result.archive is not None
    with RunArchive(result.archive) as archive:
        ticks = [int(record.time) for record in archive.records()]
    # A row is written once every party has stepped and carries the time its step ends at, so the step that failed at
    # tick n, meant to end at n + 1, leaves the rows of 1 to n.
    assert ticks == list(range(1, result.report.end_tick + 1))
    return int(result.report.end_tick)


@pytest.mark.req("INV-007")
def test_constraint_drift_beyond_the_limit_ends_the_run_with_a_report(tmp_path: Path) -> None:
    """P1's link with its centre of mass, 0.25 m from the pivot, also held at a world point 0.249 m from it: no angle
    closes the loop, so the residual is at least the 1 mm the two radii differ by, 1000 times the default threshold of
    1e-6 m, and the first step ends the run."""

    def loop(model: PhysicsModel) -> PhysicsModel:
        held = PointConstraint.model_validate(
            {
                "type": "point",
                "name": "loop",
                "body_a": "link",
                "body_b": "world",
                "anchor_a": ("0.25 m", "0 m", "0 m"),
                "anchor_b": ("0 m", "-0.249 m", "0 m"),
            }
        )
        return model.model_copy(update={"constraints": (held,)})

    result = _run("pendulum/P1_period", loop, tmp_path)
    assert assert_ended_with_a_report(result, "physics", "drift exceeds the threshold") == 0


@pytest.mark.req("INV-007")
def test_a_solver_that_does_not_converge_ends_the_run_with_a_report(tmp_path: Path) -> None:
    """A2 with the solver held to one iteration: the first step at which a joint limit or a brake changes the set of
    active rows needs a second one, after steps that ran, so the run ends in its middle."""

    def one_iteration(model: PhysicsModel) -> PhysicsModel:
        return model.model_copy(update={"run": model.run.model_copy(update={"iteration_cap": 1})})

    result = _run("arm/A2", one_iteration, tmp_path)
    end = assert_ended_with_a_report(result, "physics", "did not converge within 1 iterations")
    print(f"A2 with one solver iteration ended at tick {end}")
    assert end > 0


@pytest.mark.req("INV-007")
def test_a_run_that_reached_its_end_does_not_pass_for_a_reported_failure(tmp_path: Path) -> None:
    """The checks above see an error that was swallowed: the same case without the fault, a failing run that reported
    its end time, and a failing run scored with a number."""
    with pytest.raises(AssertionError):
        assert_ended_with_a_report(_run("arm/A1", lambda model: model, tmp_path / "whole"), "physics", "")

    def one_iteration(model: PhysicsModel) -> PhysicsModel:
        return model.model_copy(update={"run": model.run.model_copy(update={"iteration_cap": 1})})

    failed = _run("arm/A2", one_iteration, tmp_path / "failed")
    assert failed.report is not None
    silent = replace(failed, report=replace(failed.report, reason="end_time", error=None))
    with pytest.raises(AssertionError):
        assert_ended_with_a_report(silent, "physics", "")
    first = replace(failed.score.criteria[0], measured=0.0)
    numbered = replace(failed, score=replace(failed.score, criteria=(first, *failed.score.criteria[1:])))
    with pytest.raises(AssertionError):
        assert_ended_with_a_report(numbered, "physics", "")


def _renode_children() -> list[int]:
    """This process's child processes whose command line names Renode."""
    found = []
    for entry in Path("/proc").glob("[0-9]*"):
        try:
            status = (entry / "stat").read_text(encoding="utf-8")
            command = (entry / "cmdline").read_bytes().lower()
        except OSError:
            continue
        parent = int(status.rpartition(")")[2].split()[1])
        if parent == os.getpid() and b"renode" in command:
            found.append(int(entry.name))
    return found


@pytest.mark.req("INV-007")
@pytest.mark.renode
def test_an_emulator_killed_in_a_run_ends_it_with_a_report(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """G1 emulated, Renode killed at tick 50 by a party of the run: the controller's next step ends the run."""
    killed: list[int] = []

    class Killing(core_wiring.RunnerParty):  # type: ignore[misc]
        def step(self, t: Any, dt: Any) -> None:
            super().step(t, dt)
            if t.count() == KILL_TICK:
                killed.extend(_renode_children())
                for process in killed:
                    os.kill(process, signal.SIGKILL)

    monkeypatch.setattr(core_driver, "RunnerParty", Killing)
    case = mode_case("G1", "emulated", tmp_path / "case")
    services = core_services()
    assert isinstance(services.archiver, RecordArchiver)
    services = replace(services, archiver=services.archiver.for_run(services.designs_root, [case]))
    result = run_case(case, services, None, tmp_path / "run")
    assert len(killed) > 0, result.score.error
    print(result.score.error)
    end = assert_ended_with_a_report(result, "controller", "Renode")
    # The kill lands inside tick 50; the runtime's exchange of that tick or of the next one finds the process gone.
    assert end in (KILL_TICK, KILL_TICK + 1)
