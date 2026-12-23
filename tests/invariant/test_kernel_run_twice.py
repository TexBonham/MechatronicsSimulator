"""KER-014: two runs with the same design, test case, seed and controller mode give identical recordings. The kernel's
own rows are compared bit for bit by `core/kernel/tests/test_cosim_kernel.cpp`; here the whole run is made twice, each
time in a fresh process, so nothing one process fixes for both (addresses, string hashing, module state) can hide a
difference. Emulated mode's pair is CTL-022's."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from mechsim.record import RunArchive, archives_identical
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

CASE = """id: KER014
title: A short gantry run with a command, a sensor fault and an E-stop press
design:
  name: gantry
  version: 0.1.0
controller_mode: native
seed: {seed}
initial_state:
  joints:
    - joint: x_axis
      position: 0.1 m
      velocity: 0 m/s
    - joint: y_axis
      position: 0.1 m
      velocity: 0 m/s
    - joint: lift_axis
      position: 0.1 m
      velocity: 0 m/s
commands:
  - at: 0.02 s
    message: home
    payload: {{}}
faults:
  - kind: sensor_noisy
    target: x_encoder
    standard_deviation: 0.001 rad
    start: 0.05 s
    duration: 0.05 s
  - kind: estop_press
    target: estop
    start: 0.12 s
    duration: 0.05 s
end:
  at: 0.2 s
  max_duration: 0.2 s
criteria:
  - name: answered
    check: event
    event: message:status
    expect: present
"""
RUN = """import sys
from pathlib import Path
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
result = run_case(Path(sys.argv[1]), core_services(), None, Path(sys.argv[2]))
assert result.report is not None and not result.report.errored, result.report
print(result.archive)
"""


def _case(directory: Path, seed: int) -> Path:
    path = directory / f"seed{seed}" / "KER014.yaml"
    path.parent.mkdir(exist_ok=True)
    path.write_text(CASE.format(seed=seed), encoding="utf-8")
    return path


def _recorded(case: Path, directory: Path, hash_seed: str) -> Path:
    """The archive of `case` run in a process of its own with its own string hashing."""
    result = subprocess.run(
        [sys.executable, "-c", RUN, str(case), str(directory)],
        cwd=ROOT,
        env={**os.environ, "PYTHONHASHSEED": hash_seed},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    return Path(result.stdout.strip().splitlines()[-1])


@pytest.mark.req("KER-014")
def test_ker_014_two_runs_in_separate_processes_record_the_same(tmp_path: Path) -> None:
    case = _case(tmp_path, 14)
    first = _recorded(case, tmp_path / "first", "1")
    second = _recorded(case, tmp_path / "second", "2")
    assert first != second
    report = archives_identical(first, second)
    assert report.identical, report.first_difference
    with RunArchive(first) as archive:
        crossings = {name for name, _ in archive.coupling()}
        kinds = {(event.source, event.kind) for _, event in archive.recording().events}
    assert {
        "physics.outputs",
        "signals.pin_inputs",
        "signals.rails",
        "signals.physics_inputs",
        "signals.operator_commands",
        "controller.pin_outputs",
    } <= crossings
    assert len(kinds) >= 2, kinds


@pytest.mark.req("KER-014")
def test_ker_014_another_seed_records_something_else(tmp_path: Path) -> None:
    """The comparison is not blind: the noise fault draws from the seed, so another seed changes a recorded series
    (the archives' attributes differ too, but they carry the seed itself)."""
    archives: list[Path] = []
    for seed in (14, 15):
        result = run_case(_case(tmp_path, seed), core_services(), None, tmp_path / f"run{seed}")
        assert result.report is not None
        assert not result.report.errored, result.report.error
        assert result.archive is not None
        archives.append(result.archive)
    assert not archives_identical(*archives).identical
    with RunArchive(archives[0]) as first, RunArchive(archives[1]) as second:
        names = first.series_names()
        assert names == second.series_names()
        changed = [
            name
            for name in names
            if np.asarray(first.series(name).values).tobytes() != np.asarray(second.series(name).values).tobytes()
        ]
    print(f"KER-014: seed 15 changes {len(changed)} of {len(names)} series: {changed}")
    assert {"signals/pins/x_encoder.channel_a", "coupling/digest/signals.pin_inputs"} <= set(changed)
    assert len(changed) < len(names)
