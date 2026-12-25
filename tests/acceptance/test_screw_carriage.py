"""ACC-057: a carriage on a lead screw (`tests/fixtures/carriage/`), whose motor starts at its full pace. What its
report advises leads to the right answer: by hand the motor keeps every step."""

from __future__ import annotations

import math
import re
import shutil
from collections.abc import Iterator
from pathlib import Path

import pytest

from mechsim.cli import EXIT_FAIL, EXIT_PASS
from mechsim.record.archive import RunArchive
from tests.acceptance.test_user_machine import CRITERION, FIXTURES, _call, _own_builds

DESIGN = "design.yaml"
CASE = "C1"
CRITERIA = ["no_lost_steps", "torque_to_spare", "ends_at_30_mm"]
COUNT = re.compile(r"substeps: (\d+)")
# The tolerance of ACC-057's row (docs/spec/acc.md): how far the least torque margin at the advised step and counts lies
# from the one at half that step and as many counts, N m.
ACC_057_MARGIN = 0.02

pytestmark = pytest.mark.req("ACC-057")


@pytest.fixture(scope="module")
def carriage(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Path]:
    folder = tmp_path_factory.mktemp("carriage") / "carriage"
    shutil.copytree(FIXTURES / "carriage", folder)
    with _own_builds():
        yield folder


def _at(folder: Path, step: str, substeps: int) -> tuple[int, str, dict[str, tuple[str, float]], Path]:
    """The case run at this physics step in ms and number of `substeps`: the code, the report, each criterion's status
    and value, and the recording."""
    name = f"{CASE}T{step.replace('.', '')}S{substeps}"
    text = (folder / "cases" / f"{CASE}.yaml").read_text(encoding="utf-8")
    text = text.replace(f"id: {CASE}\n", f"id: {name}\n")
    text += f"rates: {{physics_step: {step} ms}}\nphysics: {{substeps: {substeps}}}\n"
    case = folder / "cases" / f"{name}.yaml"
    case.write_text(text, encoding="utf-8")
    code, said = _call("run", case, "--design", folder / DESIGN, "--out", folder / "runs")
    found: dict[str, tuple[str, float]] = {}
    for status, criterion, rest in CRITERION.findall(said):
        value = re.match(r"measured ([-+\d.e]+)", rest)
        assert value is not None, rest
        found[criterion] = (status, float(value.group(1)))
    print(name, code, found)
    assert list(found) == CRITERIA, said
    return code, said, found, folder / "runs" / f"{name}-seed1.h5"


def _by_hand() -> tuple[float, float]:
    """How far the shaft falls behind its command in steps, and the torque that pulls it, N m, when the command starts
    at full pace. Seen from the command the rotor starts at -omega, 8 of 16 microsteps a tick, and the detent
    T sin(pi d / (2 s)) stops it: J omega^2 / 2 = T (2 s / pi) (1 - cos(pi d / (2 s))), J the rotor and the carriage
    through the screw."""
    step, holding = math.radians(1.8), 1.9
    omega = 0.5 * step / 1e-3
    inertia = 900e-7 + 1.1 * (8e-3 / (2.0 * math.pi)) ** 2
    phase = math.acos(1.0 - (0.5 * inertia * omega**2) / (holding * 2.0 * step / math.pi))
    return 2.0 * phase / math.pi, holding * math.sin(phase)


def test_by_hand_the_motor_keeps_every_step() -> None:
    """Half a step behind and 1.353 N m: under the 2 steps at which it pulls out and under what the curve leaves at
    twice the pace, 1.4 N m at 300 rpm, which the rotor reaches when it swings past its command."""
    behind, torque = _by_hand()
    print(f"{behind:.4f} steps behind, {torque:.4f} N m")
    assert behind == pytest.approx(0.504, abs=0.002)
    assert torque == pytest.approx(1.354, abs=0.005)
    assert behind < 1.0
    assert torque < 1.4


def test_what_the_report_advises_leads_to_a_motor_that_keeps_every_step(carriage: Path) -> None:
    case = carriage / "cases" / f"{CASE}.yaml"
    code, said = _call(
        "validate", carriage / DESIGN, carriage / "parts" / "carriage_parts.yaml", case, "--design", carriage / DESIGN
    )
    assert code == EXIT_PASS, said
    code, said, _, _ = _at(carriage, "1", 1)
    assert code == EXIT_PASS, said
    lines = [line.strip() for line in said.splitlines() if line.strip().startswith("approximation: ")]
    assert lines[0] == (
        "approximation: Motor 'screw_motor': lost steps and `torque_margin` can be wrong at this time step. Judge both "
        "with `rates: {physics_step: 0.2 ms}`, not more `substeps`."
    )
    assert COUNT.search(said) is None, said
    code, said, found, _ = _at(carriage, "0.2", 1)
    assert code == EXIT_PASS, said
    assert "approximation: Motor 'screw_motor'" not in said
    advised = 1
    while COUNT.search(said) is not None:
        named = max(int(number) for number in COUNT.findall(said))
        assert named > advised, said
        advised = named
        code, said, found, _ = _at(carriage, "0.2", advised)
        assert code == EXIT_PASS, said
    code, said, finer, _ = _at(carriage, "0.1", advised)
    assert code == EXIT_PASS, said
    assert abs(found["torque_to_spare"][1] - finer["torque_to_spare"][1]) <= ACC_057_MARGIN


@pytest.mark.req("SIG-033", "PHY-034", "SCO-013")
def test_more_substeps_in_steps_of_1_ms_lose_a_step_that_the_motor_keeps(carriage: Path) -> None:
    """Why the report names no number of `substeps` there. Once the drive is renewed within the physics step, this fails
    and the line on the motor can go."""
    code, _, found, _ = _at(carriage, "1", 30)
    assert code == EXIT_FAIL
    assert found["no_lost_steps"][0] == "fail"


@pytest.mark.req("SIG-038")
@pytest.mark.parametrize(("step", "substeps"), [("0.5", 10), ("0.2", 30), ("0.1", 1), ("0.05", 5)])
def test_at_a_finer_physics_step_the_pulses_of_a_tick_come_evenly_and_none_is_lost(
    carriage: Path, step: str, substeps: int
) -> None:
    """All at once in the tick's first physics step they were a jump that lost 500 steps at 0.1 ms."""
    code, said, _, recording = _at(carriage, step, substeps)
    assert code == EXIT_PASS, said
    with RunArchive(recording) as archive:
        pulses = [float(value) for value in archive.series("signals/pins/screw_driver.step").values]
    assert sum(pulses) == 12000.0
    parts = round(1.0 / float(step))
    first = next(row for row, count in enumerate(pulses) if count > 0.0)
    begin = first - first % parts + 1
    if first < begin:
        begin -= parts
    tick = pulses[begin : begin + parts]
    assert sum(tick) == 8.0, tick
    assert max(tick) - min(tick) <= 1.0, tick
