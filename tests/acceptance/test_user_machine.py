"""ACC-055: a machine of the user's own, in a folder outside the repository, from the command line alone. The machine is
`tests/fixtures/lift/`, the belt lift that the first reader of `designs/GUIDE.md` made with nothing but that page."""

from __future__ import annotations

import io
import math
import re
import shutil
import subprocess
import tempfile
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import pytest

from mechsim.cli import EXIT_FAIL, EXIT_PASS, main
from mechsim.record.archive import RunArchive
from mechsim.testing import core_wiring

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "tests" / "fixtures" / "lift"
DESIGN, PARTS, CASE, INTEGRITY = "design.yaml", "parts/lift_parts.yaml", "cases/M1.yaml", "integrity.yaml"
HEADER = "firmware/channels.h"
CRITERION = re.compile(r"^  (pass|fail|error) +(\w+): ", re.MULTILINE)

pytestmark = pytest.mark.req("ACC-055")


@dataclass(frozen=True)
class Lift:
    folder: Path
    said: dict[str, str]
    status_before: str | None
    status_after: str | None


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


def _copy(folder: Path) -> Path:
    shutil.copytree(FIXTURE, folder / "lift")
    return folder / "lift"


def _validation(lift: Path) -> list[str | Path]:
    return ["validate", *(lift / name for name in (DESIGN, PARTS, CASE, INTEGRITY)), "--design", lift / DESIGN]


@pytest.fixture(scope="module")
def lift(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Lift]:
    """The lift taken through the guide's commands in their order, its pin header written by the first."""
    folder = _copy(tmp_path_factory.mktemp("user"))
    (folder / HEADER).unlink()
    assert ROOT not in folder.resolve().parents
    design, runs, cases = folder / DESIGN, folder / "runs", folder / "cases"
    suite: list[str | Path] = ["suite", cases, "--design", design, "--out", runs]
    commands: dict[str, list[str | Path]] = {
        "channels": ["channels", design],
        "validate": _validation(folder),
        "run": ["run", folder / CASE, "--design", design, "--out", runs],
        "write": [*suite, "--write-baseline", cases / "baseline.yaml"],
        "suite": suite,
    }
    before = _status()
    # Not below the test's folder: with CMake's own the path comes near the 260 characters a Windows compiler takes.
    builds = Path(tempfile.mkdtemp(prefix="fw-"))
    said: dict[str, str] = {}
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(core_wiring, "NATIVE_BUILD_DIR", builds)
        for name, words in commands.items():
            code, said[name] = _call(*words)
            assert code == EXIT_PASS, f"{name}\n{said[name]}"
    yield Lift(folder, said, before, _status())
    shutil.rmtree(builds, ignore_errors=True)


def test_the_machine_goes_from_its_files_to_a_pass_and_a_baseline(lift: Lift) -> None:
    """One test, for each test of this fixture may be on another worker, which runs the machine again."""
    _check_what_the_commands_said(lift)
    with RunArchive(lift.folder / "runs" / "M1-seed1.h5") as archive:
        _check_the_hand_numbers(archive)
        held = dict(archive.identity.design_folder)
    assert held == {name: (lift.folder / name).read_bytes() for name in (HEADER, "firmware/lift.c", PARTS)}


def _check_what_the_commands_said(lift: Lift) -> None:
    assert (lift.folder / HEADER).read_text(encoding="utf-8") == (FIXTURE / HEADER).read_text(encoding="utf-8")
    assert lift.said["validate"].count(": valid ") == 4, lift.said["validate"]
    names = re.findall(r"^  - name: (\w+)$", (FIXTURE / CASE).read_text(encoding="utf-8"), re.MULTILINE)
    assert len(names) == 9
    for command in ("run", "write", "suite"):
        assert CRITERION.findall(lift.said[command]) == [("pass", name) for name in names], lift.said[command]
    entries = (lift.folder / "cases" / "baseline.yaml").read_text(encoding="utf-8")
    assert entries.count("status: pass") == len(names)
    diff = lift.said["suite"].partition("Regression diff against the baseline:\n")[2]
    changes = re.findall(r"^  ([\w ]+): M1/(\w+) ", diff, re.MULTILINE)
    assert sorted(changes) == sorted(("unchanged", name) for name in names), diff


def _check_the_hand_numbers(archive: RunArchive) -> None:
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
        off = abs(value / target - 1.0)
        print(f"{name}: closed form {target:.9g}, measured {value:.9g}, off by {off:.2g} of it, bound {bound}")
        assert value == pytest.approx(target, rel=bound, abs=0.0), name


def test_no_file_of_the_repository_is_touched(lift: Lift) -> None:
    if lift.status_before is None:
        pytest.skip("no git, or the repository's files stand here without its history")
    assert lift.status_after == lift.status_before


@pytest.mark.parametrize(
    ("file", "right", "wrong", "said"),
    [
        (PARTS, "ratio: 40 mm/turn", "ratio: 40 mm", ("lift_parts.yaml", "my_belt_40mm", "ratio")),
        (PARTS, "- {speed: 0 rpm, torque: 1.9 N*m}", "", ("lift_parts.yaml", "my_stepper_1n9", "torque_speed_curve")),
        (CASE, "body: carriage", "body: gripper", ("M1.yaml", "payload", "gripper")),
    ],
    ids=["a belt's ratio without its angle", "a torque curve from 60 rpm", "the part held by the tool"],
)
def test_a_mistake_is_refused_by_name(tmp_path: Path, file: str, right: str, wrong: str, said: tuple[str, ...]) -> None:
    folder = _copy(tmp_path)
    path = folder / file
    text = path.read_text(encoding="utf-8")
    assert text.count(right) == 1
    path.write_text(text.replace(right, wrong), encoding="utf-8")
    code, answer = _call(*_validation(folder))
    assert code == EXIT_FAIL, answer
    assert f"{path.name}: valid" not in answer
    assert [word for word in said if word not in answer] == [], answer
