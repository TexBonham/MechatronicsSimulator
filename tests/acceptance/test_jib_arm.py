"""ACC-056: the jib arm (`tests/fixtures/jib/`) that the reader of milestone 9's guide built from it: a geared stepper
that raises a flexible tube with a bucket on a hook at its end. What its report advises can be done, and what the engine
refuses says what to do."""

from __future__ import annotations

import re
import shutil
from collections.abc import Iterator
from pathlib import Path

import h5py
import numpy as np
import pytest

from mechsim.cli import EXIT_ERROR, EXIT_PASS
from mechsim.physics.native import translate
from mechsim.record.reader import RecordArchiveReader
from mechsim.run_lines import note_text
from tests.acceptance.test_user_machine import CRITERION, FIXTURES, _call, _own_builds

DESIGN = "design.yaml"
FILES = (DESIGN, "parts/jib_parts.yaml", "integrity.yaml", "cases/J1.yaml", "cases/J2.yaml")
NAMED = re.compile(
    r"(?:substeps: |raise `substeps` as a line above says, or to |about |: (?=\d+ `substeps` surely))(\d+)"
)
# J1 without what only a whole run has: its first 5 ms.
SHORT = """end: {at: 5 ms, max_duration: 5 ms}
criteria:
  - name: starts_low
    check: value
    quantity: joint:shoulder.position
    statistic: final
    comparison: at_most
    limit: 0 deg
"""
STRENGTH = """criteria:
  - name: tube_three_times_strong
    check: value
    quantity: safety_factor:tube
    statistic: minimum
    comparison: at_least
    limit: "3"
"""
WIRE_PART = """  - name: jib_wire_2mm
    type: rope
    tier: drag
    description: 300 mm of 2 mm steel wire rope between hook and bucket.
    source: Chosen, no data sheet; the shipped 1/16 in 7x19 rope scaled to 2 mm by the square of the diameter.
    values:
      axial_stiffness: 170 kN
      damping: 50 N*s
      mass_per_length: 0.0177 kg/m
      breaking_tension: 3.39 kN
      rest_length: 300 mm
      end_fitting_mass: 1 g
      diameter: 2 mm
"""
WIRE = """ropes:
  - name: wire
    part: jib_wire_2mm
    from: {body: hook, point: [0 mm, -70 mm, 0 mm]}
    to: {payload: payload}
    segments: 8
"""


@pytest.fixture(scope="module")
def builds() -> Iterator[Path]:
    with _own_builds() as folder:
        yield folder


@pytest.fixture
def jib(tmp_path: Path, builds: Path) -> Path:
    shutil.copytree(FIXTURES / "jib", tmp_path / "jib")
    return tmp_path / "jib"


def _run(folder: Path, case: str) -> tuple[int, str]:
    return _call("run", folder / "cases" / f"{case}.yaml", "--design", folder / DESIGN, "--out", folder / "runs")


def _at(folder: Path, substeps: int, short: bool = False, case: str = "J1") -> tuple[int, str]:
    """The case run at this number of `substeps`, `short` for its first 5 ms only."""
    name = f"{case}S{substeps}"
    text = (folder / "cases" / f"{case}.yaml").read_text(encoding="utf-8")
    for right, wrong in (("substeps: 10}", f"substeps: {substeps}}}"), (f"id: {case}\n", f"id: {name}\n")):
        assert text.count(right) == 1
        text = text.replace(right, wrong)
    if short:
        text = text.partition("end: ")[0] + SHORT
    (folder / "cases" / f"{name}.yaml").write_text(text, encoding="utf-8")
    return _run(folder, name)


def _line(said: str, start: str) -> str:
    (line,) = [line.strip() for line in said.splitlines() if line.strip().startswith(start)]
    print(line)
    return line


@pytest.mark.req("ACC-056")
def test_the_jib_arm_is_valid_and_passes_and_passes_at_the_most_substeps_its_report_advises(jib: Path) -> None:
    code, said = _call("validate", *(jib / name for name in FILES), "--design", jib / DESIGN)
    assert code == EXIT_PASS, said
    assert said.count(": valid ") == len(FILES), said
    names = {
        case: re.findall(r"^  - name: (\w+)$", (jib / "cases" / f"{case}.yaml").read_text(encoding="utf-8"), re.M)
        for case in ("J1", "J2")
    }
    assert {case: len(found) for case, found in names.items()} == {"J1": 13, "J2": 6}
    told: dict[str, str] = {}
    for case, found in names.items():
        code, told[case] = _run(jib, case)
        assert code == EXIT_PASS, told[case]
        assert [(status, name) for status, name, _ in CRITERION.findall(told[case])] == [("pass", n) for n in found]
    advice = _line(told["J1"], "approximation: Flexible body 'tube' (75 %): ringing dies out too soon: ")
    assert "Run again with `physics: {substeps: 13}`, the most that is sure to run: " in advice
    for case in ("J2", "J1"):
        code, said = _at(jib, 13, case=case)
        assert code == EXIT_PASS, said
        assert [(status, name) for status, name, _ in CRITERION.findall(said)] == [("pass", n) for n in names[case]]
    # There is no surer number to go to, and the line says that.
    line = _line(said, "approximation: Flexible body 'tube' (80 %): ringing dies out too soon: ")
    assert "More `substeps` can end the run, so this is as fine as it surely goes: " in line
    assert "un again" not in line


@pytest.mark.req("ACC-056")
def test_one_more_than_the_most_is_refused_with_the_body_the_joint_and_the_most(jib: Path) -> None:
    code, said = _at(jib, 14)
    assert code != EXIT_PASS
    error = _line(said, "error: physics: ")
    assert (
        "flexible body 'tube', which carries joint 'hook_pivot': the time step of 0.0714 ms is too short for how this "
        "body carries its load. Every number up to `physics: {substeps: 13}` runs (member 0: "
    ) in error
    assert "ENG-052" in error


@pytest.mark.req("ACC-056")
@pytest.mark.parametrize("substeps", [1, 10, 13, 14, 28])
def test_every_number_of_substeps_that_the_report_names_runs(jib: Path, substeps: int) -> None:
    _, said = _at(jib, substeps, short=True)
    lines = [line for line in said.splitlines() if line.startswith(("  approximation:", "    ", "  error:"))]
    named = {int(number) for line in lines for number in NAMED.findall(line)}
    print(substeps, sorted(named))
    assert len(named) > 0 or substeps == 13
    for number in sorted(named):
        code, answer = _at(jib, number, short=True)
        assert code == EXIT_PASS, (number, answer)


@pytest.mark.req("ACC-056", "ENG-054", "PHY-038")
def test_hung_on_a_steel_wire_it_starts_from_its_static_state(jib: Path) -> None:
    """The reader's own change, which ended at "no stiffness, support or limit holds it": the wire's eight pieces
    stretch by 3 um each under the bucket, less than the solve's 6 um difference (static_start.hpp, Ropes)."""
    _hang_on_the_wire(jib)
    code, said = _at(jib, 9, short=True)
    assert code == EXIT_PASS, said
    note = _line(said, "note: As `static_start` asks, the machine is at rest from the start: ")
    change = re.search(r"for that '(?:tube|hook)' moved most from where the case puts it, by ([\d.]+) rad\.", note)
    assert change is not None
    # By hand: half the gear's play of 0.2 degrees, 0.00175 rad, and the torque over its 1500 N m/rad: ((1.5 + 0.05) kg
    # x 0.4 m + 0.1555 kg x 0.2 m) x 9.81 m/s^2 x cos 10 deg = 6.29 N m, 0.00419 rad. The rotor's own give, seen through
    # 20 squared, is under 0.0002 rad, and the reader's start lets the hook and the wire turn by as much.
    assert 0.0059 <= float(change.group(1)) <= 0.0062


def _moments_at_the_wall(archive: Path, start: float) -> tuple[float, float]:
    """The largest moment from `start` on in the tube at the wall and in the joint that holds it there, N m."""
    with h5py.File(archive, "r") as h5:
        judged = h5["time/seconds"][:] >= start
        joints = h5["physics/joints/reaction_moment"]
        shoulder = list(h5["physics/joint_positions"].attrs["names"]).index("shoulder")
        tube = np.abs(h5["physics/members/start_moment"][:, 0, 2])[judged].max()
        joint = np.abs(joints[:, shoulder, 2])[judged].max()
    return float(tube), float(joint)


def _hang_on_the_wire(jib: Path) -> None:
    with (jib / DESIGN).open("a", encoding="utf-8") as design:
        design.write(WIRE)
    with (jib / "parts" / "jib_parts.yaml").open("a", encoding="utf-8") as parts:
        parts.write(WIRE_PART)


@pytest.mark.req("ACC-056", "PHY-035", "SCO-013")
def test_on_the_wire_each_line_keeps_the_number_that_runs_and_none_names_one_beyond_a_gap(jib: Path) -> None:
    """The second reader's finding (brief M9-P3): the engine takes 1 to 12, 19 to 23, 25, 26, 28, 30 to 78 and more
    beyond, and the 460 that the shaft's line wants took the tube's 28, which runs, down to the first gap."""
    _hang_on_the_wire(jib)
    # The brake that catches the shaft in the power failure is what is too quick for any number advised.
    code, whole = _at(jib, 1, case="J2")
    assert code != EXIT_ERROR, whole
    runs: dict[int, str] = {}
    for substeps in (12, 13, 27, 28, 56):
        code, runs[substeps] = _at(jib, substeps, short=True)
        assert (code == EXIT_ERROR) == (substeps in (13, 27)), runs[substeps]
    tube = "approximation: Flexible body 'tube' "
    said = [line.strip() for line in whole.splitlines()]
    (ringing,) = [line for line in said if line.startswith(tube) and "ringing dies out too soon" in line]
    assert "Run again with `physics: {substeps: 28}` and trust what stays." in ringing
    (shaft,) = [line for line in said if line.startswith("approximation: Motor shaft ") and "ringing" in line]
    assert "Nothing to do unless vibration matters: 12 `substeps` surely run, more may not; " in shaft
    snatch = _line(whole, "approximation: Rope 'wire': after slack the first pull reads too low, ")
    assert "take the most `substeps` a line names, at least `physics: {substeps: 4}`." in snatch
    for refused in (13, 27):
        assert "Every number up to `physics: {substeps: 12}` runs (" in _line(runs[refused], "error: physics: ")
        # Nothing was judged, which is no "nothing to do".
        assert any("this run judged no bending under a load" in line for line in runs[refused].splitlines())
    # In a run beyond the sure count that the engine took nothing sends the reader back.
    for beyond in (28, 56):
        assert "un again" not in runs[beyond]
        assert "surely run" not in runs[beyond]


@pytest.mark.req("ACC-056", "PHY-035", "SCO-013")
def test_after_a_blow_the_report_says_how_far_the_bending_can_be_trusted(jib: Path) -> None:
    """The power failure half way up (J2) and one on the way down (at 1.2 s), at the sure count. The load does not swing
    with the tube, which rings alone past what the load bends it to: at the wall it reads more than the joint there
    carries, which is all that a real one, swinging with its load, can have."""
    code, said = _at(jib, 13, case="J2")
    assert code == EXIT_PASS
    line = _line(said, "approximation: Flexible body 'tube' (2")
    assert (
        "): the body rang and bent the number in brackets times as far as the load's pull, held steady, would." in line
    )
    assert "right to that factor at best, too high or too low." in line
    # What the archive holds of the notes is the detail, and read back it is printed as the run's report was.
    metadata, _ = RecordArchiveReader().open(jib / "runs" / "J2S13-seed1.h5")
    kept = {note.partition(" ")[0]: note for note in metadata.report.notes}
    assert "m or rad (body 2 (tube) dof 0 (velocity index 1))" in kept["static"]
    assert kept["strength"].startswith("strength of 'tube': may read low under a carried couple at a foot point ")
    assert ", load factor 1), above the capacity of 3 kg" in kept["rated"]
    for note in kept.values():
        assert note_text(note) == note or f"  note: {note_text(note)}\n" in said
    assert sum(note_text(note) != note for note in kept.values()) == 3
    tube, joint = _moments_at_the_wall(jib / "runs" / "J2S13-seed1.h5", 4.0)
    print(f"J2 at 13: the tube at the wall {tube:.4g} N m, the joint that holds it {joint:.4g} N m")
    assert joint < tube

    text = (jib / "cases" / "J2.yaml").read_text(encoding="utf-8")
    text = text.partition("criteria:")[0].replace("start: 4 s, end: 7 s", "start: 1.2 s, end: 2 s")
    text = text.replace("end: {at: 7 s, max_duration: 7 s}", "end: {at: 2 s, max_duration: 2 s}")
    (jib / "cases" / "J2.yaml").write_text(text + STRENGTH, encoding="utf-8")
    code, said = _at(jib, 13, case="J2")
    assert code == EXIT_ERROR, said
    lines = [line.strip() for line in said.splitlines() if "Flexible body 'tube': " in line]
    (after,) = [line for line in lines if "near the body's own frequency" in line]
    assert "Bending and stress are not valid after that, and nothing judges them." in after
    assert lines[lines.index(after) + 1] == f"approximation: Flexible body 'tube': {translate.STRESS_BY_HAND}"
