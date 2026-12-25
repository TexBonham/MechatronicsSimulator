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


def _at(folder: Path, substeps: int, short: bool = False, case: str = "J1", fine: bool = False) -> tuple[int, str]:
    """The case run at this number of `substeps`, `short` for its first 5 ms only, `fine` at the physics step that the
    line on its motor asks for (SIG-033)."""
    name = f"{case}S{substeps}"
    text = (folder / "cases" / f"{case}.yaml").read_text(encoding="utf-8")
    for right, wrong in (("substeps: 10}", f"substeps: {substeps}}}"), (f"id: {case}\n", f"id: {name}\n")):
        assert text.count(right) == 1
        text = text.replace(right, wrong)
    if fine:
        text = text.replace("seed: 1\n", "seed: 1\nrates: {physics_step: 0.2 ms}\n")
        assert "rates: " in text
    if short:
        text = text.partition("end: ")[0] + SHORT
    (folder / "cases" / f"{name}.yaml").write_text(text, encoding="utf-8")
    return _run(folder, name)


def _line(said: str, start: str) -> str:
    (line,) = [line.strip() for line in said.splitlines() if line.strip().startswith(start)]
    print(line)
    return line


@pytest.mark.req("ACC-056")
def test_the_jib_arm_is_valid_and_passes_and_passes_at_the_substeps_its_report_advises(jib: Path) -> None:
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
    # A stepper turns it, so its report asks for a finer physics step first; there the ringing is followed.
    motor = _line(told["J1"], "approximation: Motor 'arm_motor': lost steps and `torque_margin` can be wrong ")
    assert "Judge both with `rates: {physics_step: 0.2 ms}`, not more `substeps`; if `static_start` fails, " in motor
    advice = _line(told["J1"], "approximation: Flexible body 'tube' (75 %): ringing dies out too soon: ")
    assert translate.MOTOR_FIRST in advice
    assert "un again" not in told["J1"]
    code, said = _at(jib, 10, fine=True)
    assert code == EXIT_PASS, said
    assert [(status, name) for status, name, _ in CRITERION.findall(said)] == [("pass", n) for n in names["J1"]]
    assert "un again" not in said
    assert "approximation: Motor 'arm_motor'" not in said
    # After a blow the tube rings without its load, and a finer step would only prolong that.
    _line(told["J2"], "approximation: Flexible body 'tube': a blow made the body ring alone, ")
    assert "un again" not in told["J2"]


@pytest.mark.req("ACC-056", "ENG-052")
def test_the_hooks_load_settles_over_the_counts_that_round_off_once_refused(jib: Path) -> None:
    """14 and more ended at the first step in "the time step is too short for how this body carries its load": the
    check's eigenvalues were round-off. The load on the hook when the brake catches: 3.08, 3.03, 3.01 kg."""
    loads: list[float] = []
    for substeps in (14, 28, 50):
        _, said = _at(jib, substeps, case="J2")
        assert "error: " not in said
        note = _line(said, "note: rated load of 'bucket_hook': FLAGGED: ")
        found = re.search(r"pulls as hard as ([\d.]+) kg at rest", note)
        assert found is not None
        loads.append(float(found.group(1)))
    assert max(loads) <= 1.03 * min(loads), loads


@pytest.mark.req("ACC-056")
@pytest.mark.parametrize("substeps", [1, 2, 6, 20])
def test_every_number_of_substeps_that_the_report_names_runs(jib: Path, substeps: int) -> None:
    """At the physics step that the line on its motor asks for; in steps of 1 ms no number is named (SIG-033)."""
    named: dict[bool, set[int]] = {}
    for fine in (False, True):
        _, said = _at(jib, substeps, short=True, fine=fine)
        assert "error: " not in said
        lines = [line for line in said.splitlines() if line.startswith(("  approximation:", "    ", "  error:"))]
        named[fine] = {int(number) for line in lines for number in NAMED.findall(line)}
    print(substeps, sorted(named[True]))
    assert named[False] == set()
    assert len(named[True]) > 0
    for number in sorted(named[True]):
        code, answer = _at(jib, number, short=True, fine=True)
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


@pytest.mark.req("ACC-056", "ENG-052", "SCO-013")
def test_on_the_wire_every_count_runs_and_each_line_keeps_its_own(jib: Path) -> None:
    """The second reader's machine: round-off refused 13 to 18, 24, 27, 29 and more, and took the 28 that the tube's
    line asks for down to 12."""
    _hang_on_the_wire(jib)
    code, whole = _at(jib, 1, case="J2")
    assert code != EXIT_ERROR, whole
    assert "surely run" not in whole
    snatch = _line(whole, "approximation: Rope 'wire': after slack the first pull reads too low, ")
    assert snatch.endswith(translate.MOTOR_FIRST)
    code, whole = _at(jib, 1, case="J2", fine=True)
    assert code != EXIT_ERROR, whole
    lines = [line for line in whole.splitlines() if line.startswith(("  approximation:", "    "))]
    named = {int(number) for line in lines for number in NAMED.findall(line)}
    print(sorted(named))
    assert named >= {5, 6}
    for substeps in sorted(named | {13, 14, 15, 27, 28, 83}):
        for fine in (False, True):
            code, said = _at(jib, substeps, short=True, fine=fine)
            assert code == EXIT_PASS, (substeps, fine, said)


@pytest.mark.req("ACC-056", "PHY-035", "SCO-013")
def test_after_a_blow_the_report_says_how_far_the_bending_can_be_trusted(jib: Path) -> None:
    """The power failure half way up (J2) and one on the way down (at 1.2 s), at 13 `substeps`. The load does not swing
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
    (after,) = [line for line in lines if "the body rang far more than the load explains" in line]
    assert "Bending and stress are not valid after that, and nothing judges them." in after
    assert lines[lines.index(after) + 1] == f"approximation: Flexible body 'tube': {translate.STRESS_BY_HAND}"
