"""ACC-055: a machine of the user's own, in a folder outside the repository, from the command line alone. Two of them,
each made from `designs/GUIDE.md`: `tests/fixtures/lift/`, the belt lift of its first reader, with parts of its own,
and `tests/fixtures/turntable/`, the turntable that the reviewer of milestone 8's gate made, with a gearbox type and a
sensor type of its own."""

from __future__ import annotations

import io
import math
import re
import shutil
import subprocess
import tempfile
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.cli import EXIT_FAIL, EXIT_PASS, main
from mechsim.record.archive import RunArchive
from mechsim.testing import core_wiring

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "tests" / "fixtures"
DESIGN, HEADER = "design.yaml", "firmware/channels.h"
CRITERION = re.compile(r"^  (pass|fail|error) +(\w+): (.*)$", re.MULTILINE)

pytestmark = pytest.mark.req("ACC-055")


@dataclass(frozen=True)
class Machine:
    """A folder of `tests/fixtures/`, its files by their paths in it, and what its case is held to by hand."""

    name: str
    parts: str
    case: str
    source: str
    criteria: int
    numbers: Callable[[RunArchive], None]
    others: tuple[str, ...] = ()

    @property
    def files(self) -> tuple[str, ...]:
        return (DESIGN, self.parts, self.case, *self.others)


@dataclass(frozen=True)
class Taken:
    """A machine that went through the guide's commands: what each said, and the repository's status."""

    machine: Machine
    folder: Path
    said: dict[str, str]
    status_before: str | None
    status_after: str | None


# ===== The hand numbers =====================================================


def _compare(name: str, target: float, measured: float, bound: float) -> None:
    off = abs(measured / target - 1.0)
    print(f"{name}: closed form {target:.9g}, measured {measured:.9g}, off by {off:.2g} of it, bound {bound}")
    assert measured == pytest.approx(target, rel=bound, abs=0.0), name


def _check_the_lifts_numbers(archive: RunArchive) -> None:
    """At rest at the end of the run, against the lift's own numbers: m = 1.2 kg carriage and gripper + 0.5 kg part,
    g = 9.81 m/s^2, r = 40 mm a turn = 0.04 / 2 pi m a radian, k = 90 N/mm.

    Torque of the motor: the belt loses nothing at rest, so m g r. The loss is there while the shaft creeps to its last
    place, a share (1 / eta - 1) omega / omega_s that fades as e^(-t / tau): omega_s = 1e-4 rad/s (ruling 47),
    tau = m g r (1 / eta - 1) / (omega_s K) and K = pi T_hold / (2 step) = 95 N m/rad, so tau = 0.588 s. The case holds
    from 3.41 s to 7 s, 3.59 s. The move's ring keeps 0.49 of its swing in a period of 27 ms and is given 1.1 s to die,
    40 periods, 0.49^40 = 4e-13; in the 2.49 s left the loss fades to 0.0526 x e^(-4.23) = 7.7e-4: ACC-055 asks 1e-3.

    Stretch of the belt and pull on the grip: the forces that hold two masses at rest, m g and 0.5 kg x g, off by the
    creep's acceleration alone, r omega_s e^(-4.23) / tau = 1.6e-8 m/s^2, 1.6e-9 of g: ACC-055 asks 1e-6."""
    gravity, radius = 9.81, 0.040 / (2.0 * math.pi)
    moving, held, stiffness = 1.2 + 0.5, 0.5, 90e3
    held_at = archive.series("physics/joint_positions").names.index("payload_fixed")
    torque = archive.series("signals/actuator_efforts/lift_motor.torque").values[-1]
    stretch = archive.series("physics/transmissions/stretch").values[-1][0]
    pull = math.hypot(*(float(value) for value in archive.series("physics/joints/reaction_force").values[-1][held_at]))
    measured = (float(torque), float(stretch), pull)
    targets = (moving * gravity * radius, moving * gravity / stiffness, held * gravity)
    names = ("holding torque, N m", "belt stretch, m", "pull on the grip, N")
    for name, target, value, bound in zip(names, targets, measured, (1e-3, 1e-6, 1e-6), strict=True):
        _compare(name, target, value, bound)


def _check_the_turntables_numbers(archive: RunArchive) -> None:
    """A pulse is 1.8 deg / 16 at the motor and a tenth of that at the table, d = 2 pi / 32000 rad. The firmware homes
    down at 4 pulses a tick, steps of 0.045 deg, until it reads the switch, then sends 10664 pulses up at 8 a tick.

    Home angle, the end angle less 10664 d, against the switch at -0.3 rad = -17.189 deg. The switch reads the angle
    rounded down to 0.1 deg, so it closes below -17.1 deg, 380 steps. The table trails its command by the motor's drag
    over its detent, 2e-3 N m s x 7.85 rad/s / 22.5 N m/rad = 0.09 of a step, so it passes there within the 381st; the
    firmware hears of it 0 to 2 ticks later (`tests/reference/test_shipped_signal_types.py`) and has sent as many steps
    more: 381 to 383 steps, -0.29924 to -0.30081 rad.

    End angle: the pulses sent up less those sent down, times d, for nothing loads the table about its upright axis. Its
    slowest mode, 697 rad/s on the detent, keeps 1 / sqrt(1 + 0.697^2) = 0.82 of its swing a step: nothing is left of it
    1.28 s after the last pulse, and the rounding of 1700 additions is within 1e-12 of it: ACC-055 asks 1e-9.

    Torque of the motor. This firmware has no ramp: it turns from 4 pulses a tick down to 8 up in two ticks, and the
    torque is largest there. With J = 68 g cm^2 the rotor's, I = m r^2 / 2 the table's (r = 80 mm, 10 mm thick, 2690
    kg/m^3), n = 1 / 10 and eta = 0.85 it is J a_m + n I a_t, and the gearbox's loss n (1 / eta - 1) I a_t', a_t' the
    table's acceleration a step earlier, for the engine takes the loss of a step from the force it starts with
    (ENG-056, an approximation line of the run). The accelerations are the second differences of the recorded angles,
    exact for backward Euler. An angle below 4 rad is rounded by at most 2.2e-16, four of them over (1 ms)^2 are 9e-10
    rad/s^2, 1e-13 of the torque: ACC-055 asks 1e-9."""
    ratio, pulse, step = 10.0, 2.0 * math.pi / 32000.0, 1e-3
    down, up = archive.series("signals/pins/table_driver.dir").values, archive.series("signals/pins/table_driver.step")
    sent_down = float(sum(count for level, count in zip(down, up.values, strict=True) if level == 0))
    sent_up = float(sum(count for level, count in zip(down, up.values, strict=True) if level == 1))
    assert sent_up == 10664.0
    angles = archive.series("physics/joint_positions")
    motor, table = (angles.values[:, angles.names.index(name)] for name in ("motor_spin", "table_joint"))
    end = float(table[-1])
    home = (end - sent_up * pulse) / (4.0 * pulse)
    print(f"home angle {home * 4.0 * pulse:.9g} rad, {home:.9g} steps, window -383 to -381 steps, the switch -0.3 rad")
    assert home == pytest.approx(-sent_down / 4.0, rel=1e-9, abs=0.0)
    assert -383.0 <= round(home) <= -381.0
    _compare("end angle, rad", (sent_up - sent_down) * pulse, end, 1e-9)
    torque = archive.series("signals/actuator_efforts/table_motor.torque").values
    at = int(np.argmax(np.abs(torque)))

    def acceleration(angle: Any, row: int) -> float:
        return float(angle[row] - 2.0 * angle[row - 1] + angle[row - 2]) / step**2

    inertia = 2690.0 * math.pi * 0.08**4 * 0.01 / 2.0
    rotor = 68e-7 * acceleration(motor, at)
    load = inertia * acceleration(table, at) / ratio
    loss = (1.0 / 0.85 - 1.0) * inertia * acceleration(table, at - 1) / ratio
    print(f"torque at {at + 1} ms: rotor {rotor:.6g}, table {load:.6g}, loss {loss:.6g} N m")
    _compare("largest torque, N m", rotor + load + loss, float(torque[at]), 1e-9)


LIFT = Machine(
    "lift",
    "parts/lift_parts.yaml",
    "cases/M1.yaml",
    "firmware/lift.c",
    9,
    _check_the_lifts_numbers,
    ("integrity.yaml",),
)
TURNTABLE = Machine(
    "turntable", "parts/table_parts.yaml", "cases/T1.yaml", "firmware/turntable.c", 4, _check_the_turntables_numbers
)
EMULATED = "emulated/T2.yaml"


# ===== The guide's commands =================================================


def _call(*words: str | Path) -> tuple[int, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main([str(word) for word in words], None, out, err)
    return code, out.getvalue() + err.getvalue()


def _status() -> str | None:
    """`git status --porcelain` of the repository; None where there is no git or no repository of it."""
    git = shutil.which("git")
    if git is None:
        return None
    # Without the option git may write its index anew, which another test's git would find locked.
    words = [git, "--no-optional-locks", "-C", str(ROOT), "status", "--porcelain"]
    result = subprocess.run(words, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        return None
    return result.stdout


def _copy(machine: Machine, folder: Path) -> Path:
    shutil.copytree(FIXTURES / machine.name, folder / machine.name)
    return folder / machine.name


def _validation(machine: Machine, folder: Path) -> list[str | Path]:
    return ["validate", *(folder / name for name in machine.files), "--design", folder / DESIGN]


@contextmanager
def _own_builds() -> Iterator[Path]:
    """A folder of the test's own for the firmware's builds and the runs' work."""
    # Not below the test's folder: with CMake's own the path comes near the 260 characters a Windows compiler takes.
    builds = Path(tempfile.mkdtemp(prefix="fw-"))
    try:
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(core_wiring, "NATIVE_BUILD_DIR", builds)
            yield builds
    finally:
        shutil.rmtree(builds, ignore_errors=True)


@pytest.fixture(scope="module", params=(LIFT, TURNTABLE), ids=lambda machine: machine.name)
def taken(request: pytest.FixtureRequest, tmp_path_factory: pytest.TempPathFactory) -> Taken:
    """The machine taken through the guide's commands in their order, its pin header written by the first."""
    machine: Machine = request.param
    folder = _copy(machine, tmp_path_factory.mktemp("user"))
    (folder / HEADER).unlink()
    assert ROOT not in folder.resolve().parents
    design, runs, cases = folder / DESIGN, folder / "runs", folder / "cases"
    suite: list[str | Path] = ["suite", cases, "--design", design, "--out", runs]
    commands: dict[str, list[str | Path]] = {
        "channels": ["channels", design],
        "validate": _validation(machine, folder),
        "run": ["run", folder / machine.case, "--design", design, "--out", runs],
        "write": [*suite, "--write-baseline", cases / "baseline.yaml"],
        "suite": suite,
    }
    before = _status()
    said: dict[str, str] = {}
    with _own_builds():
        for name, words in commands.items():
            code, said[name] = _call(*words)
            assert code == EXIT_PASS, f"{name}\n{said[name]}"
    return Taken(machine, folder, said, before, _status())


def _criteria(said: str) -> list[tuple[str, str]]:
    return [(status, name) for status, name, _ in CRITERION.findall(said)]


# ===== ACC-055 ==============================================================


def test_the_machine_goes_from_its_files_to_a_pass_and_a_baseline(taken: Taken) -> None:
    """One test, for each test of this fixture may be on another worker, which runs the machine again."""
    machine, folder = taken.machine, taken.folder
    _check_what_the_commands_said(taken)
    with RunArchive(folder / "runs" / f"{Path(machine.case).stem}-seed1.h5") as archive:
        machine.numbers(archive)
        held = dict(archive.identity.design_folder)
    assert held == {name: (folder / name).read_bytes() for name in (HEADER, machine.source, machine.parts)}


def _check_what_the_commands_said(taken: Taken) -> None:
    machine, folder, said = taken.machine, taken.folder, taken.said
    fixture = FIXTURES / machine.name
    assert (folder / HEADER).read_text(encoding="utf-8") == (fixture / HEADER).read_text(encoding="utf-8")
    assert said["validate"].count(": valid ") == len(machine.files), said["validate"]
    names = re.findall(r"^  - name: (\w+)$", (fixture / machine.case).read_text(encoding="utf-8"), re.MULTILINE)
    assert len(names) == machine.criteria
    for command in ("run", "write", "suite"):
        assert _criteria(said[command]) == [("pass", name) for name in names], said[command]
    entries = (folder / "cases" / "baseline.yaml").read_text(encoding="utf-8")
    assert entries.count("status: pass") == len(names)
    diff = said["suite"].partition("Regression diff against the baseline:\n")[2]
    changes = re.findall(rf"^  ([\w ]+): {Path(machine.case).stem}/(\w+) ", diff, re.MULTILINE)
    assert sorted(changes) == sorted(("unchanged", name) for name in names), diff


def test_no_file_of_the_repository_is_touched(taken: Taken) -> None:
    if taken.status_before is None:
        pytest.skip("no git, or the repository's files stand here without its history")
    assert taken.status_after == taken.status_before


@pytest.mark.renode
def test_the_turntable_on_the_emulated_chip_prints_the_native_runs_values(tmp_path: Path) -> None:
    """The case's twin differs in its name, its title and its controller mode. No baseline: that holds native runs."""
    folder = _copy(TURNTABLE, tmp_path)
    design, printed = folder / DESIGN, []
    with _own_builds() as builds:
        for case, sessions in ((TURNTABLE.case, 0), (EMULATED, 1)):
            code, said = _call("validate", folder / case, "--design", design)
            assert code == EXIT_PASS, said
            code, said = _call("run", folder / case, "--design", design, "--out", folder / "runs")
            assert code == EXIT_PASS, said
            printed.append(CRITERION.findall(said))
            # What only the emulated runtime leaves (`emulated_support.py`).
            logs = [path for path in builds.rglob("renode.log") if path.stat().st_size > 0]
            assert len(logs) == sessions, logs
            print(*printed[-1], sep="\n")
    with RunArchive(folder / "runs" / "T2-seed1.h5") as archive:
        TURNTABLE.numbers(archive)
    assert len(printed[0]) == TURNTABLE.criteria
    assert printed[1] == printed[0]


PINS = (
    "  - {signal: table_driver.dir, pin: PJ0, mode: digital_output}\n",
    "  - {signal: table_driver.enable, pin: PJ1, mode: digital_output}\n",
)
SENSES = "    senses:\n      targets: [joint]\n      required: [position, actuate_above]\n"
SENSED = "    senses: {joint: table_joint, position: -0.3 rad, actuate_above: false}\n"


@pytest.mark.parametrize(
    ("machine", "file", "right", "wrong", "said"),
    [
        (LIFT, LIFT.parts, "ratio: 40 mm/turn", "ratio: 40 mm", ("lift_parts.yaml", "my_belt_40mm", "ratio")),
        (
            LIFT,
            LIFT.parts,
            "- {speed: 0 rpm, torque: 1.9 N*m}",
            "",
            ("lift_parts.yaml", "my_stepper_1n9", "torque_speed_curve"),
        ),
        (LIFT, LIFT.case, "body: carriage", "body: gripper", ("M1.yaml", "payload", "gripper")),
        (
            TURNTABLE,
            TURNTABLE.parts,
            "transmission: gear_pair",
            "transmission: belt_pulley",
            ("table_parts.yaml", "planetary_gearbox", "transmission form 'belt_pulley'", "'ratio'", "'gear_pair'"),
        ),
        (
            TURNTABLE,
            DESIGN,
            "".join(PINS),
            "".join(reversed(PINS)),
            ("design.yaml", "channels.h", "a pin", "mechsim channels"),
        ),
        (
            TURNTABLE,
            TURNTABLE.parts,
            SENSES,
            "",
            ("table_parts.yaml", "hall_home_sensor", "'position'", "'actuate_above'", "'senses'"),
        ),
        (TURNTABLE, DESIGN, SENSED, "", ("design.yaml", "home_sensor", "must name the joint it senses")),
    ],
    ids=[
        "a belt's ratio without its angle",
        "a torque curve from 60 rpm",
        "the part held by the tool",
        "a gearbox that moves as a belt",
        "two pins swapped under an old header",
        "a sensor type that says of nothing it senses",
        "a sensor that names no joint",
    ],
)
def test_a_mistake_is_refused_by_name(
    tmp_path: Path, machine: Machine, file: str, right: str, wrong: str, said: tuple[str, ...]
) -> None:
    folder = _copy(machine, tmp_path)
    path = folder / file
    text = path.read_text(encoding="utf-8")
    assert text.count(right) == 1
    path.write_text(text.replace(right, wrong), encoding="utf-8")
    code, answer = _call(*_validation(machine, folder))
    assert code == EXIT_FAIL, answer
    assert f"{path.name}: valid" not in answer
    assert [word for word in said if word not in answer] == [], answer
