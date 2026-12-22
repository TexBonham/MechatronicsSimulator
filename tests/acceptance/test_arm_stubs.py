"""Acceptance tests of the second design, the two-joint arm (briefs M5-A1, M5-A2): ACC-044 (acceptance criterion 5),
ACC-045 on an arm case, ACC-046 to ACC-054 and DES-055 against the arm's cases `test_cases/arm/A1.yaml` to `A9.yaml`
through the real stack (arm design, builder, native adapter, kernel, signal layer, native arm firmware, recorder,
scoring). Each case's criteria are its row's tolerance; the tests here add what a case cannot state: the end point's
excursion as a distance, the drop from the pose at the fault, the FK sum of ACC-047, the refusals counted. The
oracles are the rows' closed forms in `docs/spec/acc.md`; `designs/arm/README.md` lists them. A1 and the run-twice
check (2 s runs) are in the fast tier; the whole-run checks of A2 to A9 carry the long-run marker as the gantry's G2
to G16 do. FW-070, the arm firmware's worst tick on the H7, is measured on A3 run in both modes in the emulated job
(brief M5-K5c: A3 emulated had latched estop on its first command until the arm's digital pins were bound in the
H7 board layer's line order). FW-062's homing back-off is measured natively from the lower limits, where no arm case
starts (brief M6-F1 review).
"""

import math
import re
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from mechsim.design.schema import validate_design_file
from mechsim.record import RunArchive
from mechsim.record.layout import PINS
from mechsim.testing.baseline import diff_baselines, load_baseline
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.runner import RunResult, Variant, run_case, run_suite
from mechsim.testing.schema import ROOT, load_suite_file, load_test_case, validate_test_case_file
from tests.acceptance.emulated_support import (
    ARM,
    EVIDENCE,
    over_budget,
    plant_events,
    reached_end,
    run_mode,
    tick_budget_cycles,
)
from tests.conftest import CaseRuns

DESIGN = ROOT / "designs" / "arm" / "design.yaml"
FIRMWARE = ROOT / "firmware" / "app" / "arm"
CASES = tuple(f"A{index}" for index in range(1, 10))
# Link lengths (designs/arm/design.yaml: the elbow 0.30 m along link 1, the wrist mount 0.25 m along link 2).
L1 = 0.30
L2 = 0.25
# pose:wrist is the displacement from the reference configuration, both joints at zero with the wrist at (L1 + L2, 0).
REACH = L1 + L2


def _run(case_runs: CaseRuns, case: str, bindings: dict[str, str] | None = None) -> tuple[RunResult, CoreDriver]:
    result, driver = case_runs.get(ARM / f"{case}.yaml", bindings)
    assert result.report is not None, result.score
    assert not result.report.errored, f"{case}: {result.report.error}"
    return result, driver


def _passes(result: RunResult) -> None:
    """Every criterion of the case passes, each printed with its measured value."""
    for criterion in result.score.criteria:
        print(f"{result.score.case_id} {criterion.name}: measured {criterion.measured} ({criterion.limit})")
        assert criterion.status == "pass", criterion
    assert result.score.status == "pass"


def _series(driver: CoreDriver, reference: str) -> tuple[np.ndarray, np.ndarray]:
    series = driver.recording().series(reference)
    return np.asarray(series.times, dtype=float), np.asarray(series.values, dtype=float)


def _end_point(driver: CoreDriver) -> tuple[np.ndarray, np.ndarray]:
    """Times and the end point's (x, y) from the shoulder axis: pose:wrist plus the reference configuration's wrist."""
    times, x = _series(driver, "pose:wrist.x")
    _, y = _series(driver, "pose:wrist.y")
    return times, np.column_stack((x + REACH, y))


def _row(times: np.ndarray, at: float) -> int:
    """The row stamped at `at` (rows stamped at the end of their step, KER-009)."""
    index = int(np.argmin(np.abs(times - at)))
    assert abs(times[index] - at) < 5e-4, (at, times[index])
    return index


def _excursion(driver: CoreDriver, start: float, end: float) -> float:
    """The end point's largest distance in [start, end] from its position at `start`."""
    times, points = _end_point(driver)
    first = _row(times, start)
    inside = (times >= start) & (times <= end)
    return float(np.max(np.linalg.norm(points[inside] - points[first], axis=1)))


def _drop(driver: CoreDriver, start: float, end: float) -> float:
    """How far the end point falls in (start, end] below its height at `start` (the pre-fault pose)."""
    times, points = _end_point(driver)
    first = _row(times, start)
    after = (times > start) & (times <= end)
    return float(points[first, 1] - np.min(points[after, 1]))


def _events(driver: CoreDriver, kind: str, start: float = 0.0, end: float = math.inf) -> list[tuple[float, str]]:
    return [
        (float(event.time), event.detail)
        for event in driver.recording().events()
        if event.kind == kind and start <= event.time <= end
    ]


# ===== Fast tier: A1, the run twice, the files ===============================
@pytest.mark.req("ACC-046")
def test_acc_046_arm_target_before_homing(case_runs: CaseRuns) -> None:
    """A1: a target at power on before homing moves nothing and is refused with not_homed; both brakes stay engaged.

    Criterion (ACC-046, the G1 pattern): no step pulse on either driver for the whole run, both release outputs low,
    and the end point within the 1 mm hold band of its first sample. The case states the band per coordinate (half
    the peak-to-peak at most 0.5 mm); here the end point's distance from its first sample, at most 1 mm. One refusal,
    its fault not_homed, and the controller's first reported fault is not_homed (cleared to none after its status)."""
    result, driver = _run(case_runs, "A1")
    _passes(result)
    excursion = _excursion(driver, 0.001, 2.0)
    print(f"A1: end-point excursion {excursion * 1e3:.4f} mm against the 1 mm band")
    assert excursion <= 1e-3
    assert [detail for _, detail in _events(driver, "refused")] == ["not_homed"]
    faults = _events(driver, "controller_fault")
    print(f"A1: controller faults {faults}")
    assert faults[0][1] == "not_homed"
    assert {detail for _, detail in faults} <= {"not_homed", "none"}


@pytest.mark.req("ACC-045")
@pytest.mark.req("INV-014")
def test_acc_045_arm_case_repeats(tmp_path: Path) -> None:
    """Acceptance criterion 6 on the second design: A1, the shortest arm case, run twice with its seed into two folders
    gives the same archive digest (the one the baseline records), every recorded series' values and every event
    identical, and the same report and criteria (INV-014's pattern); another seed gives another archive, so the
    comparison sees a change."""

    def run(out: Path, variant: Variant | None) -> tuple[RunResult, CoreDriver]:
        driver = CoreDriver()
        result = run_case(ARM / "A1.yaml", replace(core_services(), driver=lambda: driver), None, out, variant=variant)
        assert result.report is not None, result.score
        assert not result.report.errored, result.report.error
        assert result.score.run is not None
        return result, driver

    first, one = run(tmp_path / "first", None)
    second, two = run(tmp_path / "second", None)
    reseeded, _ = run(tmp_path / "reseeded", Variant(seed=2))
    assert first.score.run is not None
    assert second.score.run is not None
    assert reseeded.score.run is not None
    print(
        f"ACC-045 (arm): A1 archive {first.score.run.archive_sha256} twice, seed 2 {reseeded.score.run.archive_sha256}"
    )
    assert first.score.run.archive_sha256 == second.score.run.archive_sha256
    a = one.recording().recording
    b = two.recording().recording
    assert sorted(a.series) == sorted(b.series)
    for path, series in a.series.items():
        assert np.asarray(series.values).tobytes() == np.asarray(b.series[path].values).tobytes(), path
    assert a.events == b.events
    assert first.report == second.report
    assert first.score.criteria == second.score.criteria
    assert reseeded.score.run.archive_sha256 != first.score.run.archive_sha256


@pytest.mark.req("DES-055")
def test_des_055_arm_ships_with_its_cases() -> None:
    """The arm ships as data with its cases: `designs/arm/design.yaml` validates; `test_cases/arm/suite.yaml` names the
    arm and runs A1 to A9 in order against its baseline; every case validates, names the arm and the suite's baseline;
    the baseline holds every criterion of every case, each passing. Running them is ACC-044's."""
    assert validate_design_file(DESIGN) == []
    suite = load_suite_file(ARM / "suite.yaml")
    assert (suite.name, suite.design.name, suite.baseline) == ("arm", "arm", "baseline.yaml")
    assert list(suite.cases) == [f"{case}.yaml" for case in CASES]
    baseline = load_baseline(ARM / "baseline.yaml")
    recorded = {(entry.case, entry.criterion) for entry in baseline.entries}
    assert {entry.status for entry in baseline.entries} == {"pass"}
    expected: set[tuple[str, str]] = set()
    for case in CASES:
        path = ARM / f"{case}.yaml"
        assert validate_test_case_file(path) == [], case
        loaded = load_test_case(path)
        assert (loaded.id, loaded.design.name, loaded.baseline) == (case, "arm", "baseline.yaml")
        expected |= {(case, criterion.name) for criterion in loaded.criteria}
    assert recorded == expected


# ===== Long tier: A2 to A9 ===================================================
@pytest.mark.req("ACC-047")
@pytest.mark.long_run
def test_acc_047_arm_homing_origins(case_runs: CaseRuns) -> None:
    """A2: after `home` each joint's origin lies within 1 cm at the end point of its true origin, the switch angle.

    A homed joint stops on its switch's trip and takes the switch's angle as its origin (FW-062), so its true angle at
    the end is its origin error. The row's FK oracle: abs(d theta_1)(l_1 + l_2) + abs(d theta_2) l_2 <= 1 cm; the
    switch resolution 0.1 deg bounds it at 1.745e-3 x 0.8 = 1.40 mm (printed)."""
    result, driver = _run(case_runs, "A2")
    _passes(result)
    _, shoulder = _series(driver, "joint:shoulder.position")
    _, elbow = _series(driver, "joint:elbow.position")
    d1 = abs(float(shoulder[-1]) + 1.6)
    d2 = abs(float(elbow[-1]) + 2.4)
    error = d1 * (L1 + L2) + d2 * L2
    print(f"A2: origin errors {d1:.6f} rad, {d2:.6f} rad; FK sum {error * 1e3:.4f} mm (1 cm; resolution bound 1.40 mm)")
    assert error <= 0.01


@pytest.mark.req("ACC-048")
@pytest.mark.long_run
def test_acc_048_arm_move_to_target(case_runs: CaseRuns) -> None:
    """A3: target (0.40, 0.10) m at the design load, the end point's final position within 1 cm of the target, as a
    distance (the case states each coordinate)."""
    result, driver = _run(case_runs, "A3")
    _passes(result)
    _, points = _end_point(driver)
    miss = float(np.hypot(points[-1, 0] - 0.40, points[-1, 1] - 0.10))
    print(f"A3: final end point ({points[-1, 0]:.6f}, {points[-1, 1]:.6f}) m, {miss * 1e3:.4f} mm from the target")
    assert miss <= 0.01


@pytest.mark.req("ACC-049")
@pytest.mark.long_run
def test_acc_049_arm_workspace_refusal(case_runs: CaseRuns) -> None:
    """A4: each of the five commands outside the reach or the joint ranges is refused with outside_workspace and
    nothing moves: five refusals in [13, 15] s, each with fault outside_workspace, no step pulse (the case) and the end
    point within 1 mm, as a distance, of its position at the first command."""
    result, driver = _run(case_runs, "A4")
    _passes(result)
    assert [detail for _, detail in _events(driver, "refused", 13.0, 15.0)] == ["outside_workspace"] * 5
    excursion = _excursion(driver, 13.0, 15.0)
    print(f"A4: end-point excursion from 13 s {excursion * 1e3:.6f} mm against 1 mm")
    assert excursion <= 1e-3


@pytest.mark.req("ACC-050")
@pytest.mark.long_run
def test_acc_050_arm_extended_hold(case_runs: CaseRuns) -> None:
    """A5: the extended pose held at the design load. The arm arrives by 19.405 s (the case's windows assume it: the
    elbow's 2.4 rad at 0.4 rad/s and 1 rad/s^2 from 13 s and the command's tick), and the end point moves at most 1 cm,
    as a distance, over the 5 s after its arrival. The shaft load torques against tau / n are the reference tier's
    (`tests/reference/test_arm_references.py`); the case judges them through the torque margin."""
    result, driver = _run(case_runs, "A5")
    _passes(result)
    arrival = max(time for time, _ in _events(driver, "motion_end"))
    drift = _excursion(driver, arrival, arrival + 5.0)
    print(f"A5: arrival {arrival:.3f} s; drift over the next 5 s {drift * 1e3:.4f} mm against 1 cm")
    assert arrival <= 19.405
    assert drift <= 0.01


@pytest.mark.req("ACC-051")
@pytest.mark.long_run
def test_acc_051_arm_power_loss_brakes(case_runs: CaseRuns) -> None:
    """A6: on motor power loss at the A5 pose both brakes engage (coils on the rail, 20 ms engage delay) and the end
    point drops at most 1 cm below its pre-loss pose (the last row before the loss, 25 s); the drop is the evidence of
    engagement (ACC-051, the G9 pattern): with the drivers off nothing else holds the arm."""
    result, driver = _run(case_runs, "A6")
    _passes(result)
    drop = _drop(driver, 25.0, 28.0)
    faults = _events(driver, "controller_fault", 25.0)
    print(
        f"A6: drop {drop * 1e3:.4f} mm from the pre-loss pose against 1 cm; controller faults after the loss {faults}"
    )
    assert drop <= 0.01


@pytest.mark.req("ACC-052")
@pytest.mark.long_run
def test_acc_052_arm_estop_mid_move(case_runs: CaseRuns) -> None:
    """A7: the E-stop mid-move cuts the rail within 20 ms and latches estop (the case); the end point drops at most 1
    cm below its height at the press, and estop is the only fault."""
    result, driver = _run(case_runs, "A7")
    _passes(result)
    drop = _drop(driver, 16.3, 18.0)
    print(f"A7: drop {drop * 1e3:.4f} mm from the press against 1 cm")
    assert drop <= 0.01
    assert [detail for _, detail in _events(driver, "controller_fault")] == ["estop"]


@pytest.mark.req("ACC-053")
@pytest.mark.long_run
def test_acc_053_arm_encoder_stuck(case_runs: CaseRuns) -> None:
    """A8: the stuck shoulder encoder latches encoder_mismatch, the only fault, by the derived 16.761 s and not before
    the stop at the deceleration limit, 0.4 s after a trip no earlier than the stick: 16.3 + 0.4 - 0.001 (the Q16 ramp
    may end a tick early) + 0.001 (the stamp) = 16.700 s (ACC-053); no step follows and both release outputs are low
    (the case)."""
    result, driver = _run(case_runs, "A8")
    _passes(result)
    faults = _events(driver, "controller_fault")
    print(f"A8: controller faults {faults}")
    assert [detail for _, detail in faults] == ["encoder_mismatch"]
    assert 16.700 <= faults[0][0] <= 16.761


@pytest.mark.req("ACC-054")
@pytest.mark.long_run
def test_acc_054_arm_overload_stall(case_runs: CaseRuns) -> None:
    """A9: the 2.5 kg payload, lifted through horizontal, ends in encoder_mismatch latched before the move would end
    (14.405 s); the shoulder never reaches horizontal. The bounds against the outcome are the reference tier's."""
    result, driver = _run(case_runs, "A9")
    _passes(result)
    faults = _events(driver, "controller_fault")
    times, shoulder = _series(driver, "joint:shoulder.position")
    peak = float(np.max(shoulder[times >= 9.5]))
    print(f"A9: controller faults {faults}; shoulder peak {peak:.4f} rad after the lift command")
    assert [detail for _, detail in faults] == ["encoder_mismatch"]
    assert faults[0][0] < 14.405
    assert peak < 0.0


# ===== Acceptance criterion 5 =================================================
# The arm's own identifiers: each name in designs/arm/design.yaml that holds an underscore or a digit and that no other
# design uses, its paths, its firmware target and the macros its own firmware files define (not a bare ARM_ prefix,
# which a CPU macro such as ARM_MATH_CM7 shares). Plain words a design shares with physics prose (base, wrist, the
# "moment arm") are not the design; the words an arm-specific module would use (ARM_WORDS, brief M5-A2b) are searched
# in code files, where the one existing hit is allowed by path: `core/engine/tests/test_joints.cpp`, a comment naming a
# hanging double pendulum's coordinates "shoulder, elbow relative". File names are searched too, for the pattern, the
# words and arm as a word of the name.
ARM_PATHS = r"designs/arm\b|test_cases/arm\b|app/arm\b|fw_arm\b|\barm_config\b"
SEARCHED = (
    ".py",
    ".pyi",
    ".cpp",
    ".hpp",
    ".h",
    ".c",
    ".json",
    ".yaml",
    ".yml",
    ".md",
    ".txt",
    ".cmake",
    ".toml",
    ".repl",
    ".resc",
    ".ld",
)
CODE = (".py", ".pyi", ".cpp", ".hpp", ".h", ".c", ".cmake", ".repl", ".resc", ".ld")
ARM_WORDS = re.compile(r"two[-_ ]joint|two[-_ ]link|shoulder|elbow", re.IGNORECASE)
ARM_WORDS_ALLOWED = {ROOT / "core" / "engine" / "tests" / "test_joints.cpp"}
ARM_IN_NAME = re.compile(r"(?<![a-z])arm(?![a-z])", re.IGNORECASE)


def _design_names(path: Path) -> set[str]:
    from ruamel.yaml import YAML

    data = YAML(typ="safe").load(path.read_text(encoding="utf-8"))
    return {item["name"] for key in ("bodies", "joints", "components") for item in data.get(key) or []}


def _arm_pattern() -> re.Pattern[str]:
    others: set[str] = set()
    for path in (ROOT / "designs").glob("*/design.yaml"):
        if path.parent.name != "arm":
            others |= _design_names(path)
    own = sorted(name for name in _design_names(DESIGN) - others if re.search(r"[_0-9]", name))
    assert "shoulder_gear" in own, own
    assert "link1" in own, own
    for source in ("arm_config.h", "arm.c"):
        text = (FIRMWARE / source).read_text(encoding="utf-8")
        own += re.findall(r"^#define\s+([A-Za-z_][A-Za-z0-9_]*)", text, re.MULTILINE)
    assert "ARM_STEPS_PER_JOINT_REV" in own, own
    return re.compile(r"\b(" + "|".join(re.escape(name) for name in own) + r")\b|" + ARM_PATHS)


def _arm_mentions(top: Path, pattern: re.Pattern[str]) -> list[str]:
    """Every file name and line under `top` (vendored `third_party/` code aside) the search finds, as `<path>: <match>`
    and `<path>:<line>: <match>`: the pattern in names and searched files, the arm's words in names and code files
    (outside ARM_WORDS_ALLOWED), arm as a word of a name."""
    found: list[str] = []
    for path in sorted(top.rglob("*")):
        if not path.is_file() or "third_party" in path.parts or path.suffix == ".pyc":
            continue
        relative = path.relative_to(top)
        for name_search in (pattern, ARM_WORDS, ARM_IN_NAME):
            match = name_search.search(path.name)
            if match is not None:
                found.append(f"{relative}: {match.group(0)}")
                break
        if path.suffix not in SEARCHED:
            continue
        words = path.suffix in CODE and path not in ARM_WORDS_ALLOWED
        for number, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
            match = pattern.search(line)
            if match is None and words:
                match = ARM_WORDS.search(line)
            if match is not None:
                found.append(f"{relative}:{number}: {match.group(0)}")
    return found


def test_arm_mention_check_sees_a_mention(tmp_path: Path) -> None:
    """The criterion 5 search finds each kind of mention it looks for and passes ordinary physics prose."""
    pattern = _arm_pattern()
    probe = tmp_path / "probe"
    probe.mkdir()
    (probe / "a.py").write_text("x = 'shoulder_gear'\n", encoding="utf-8")
    (probe / "b.cpp").write_text("// see designs/arm/design.yaml\n", encoding="utf-8")
    (probe / "c.h").write_text("#if ARM_STEPS_PER_JOINT_REV > 0\n", encoding="utf-8")
    (probe / "d.md").write_text("the moment arm of the base about the shoulder and elbow\n", encoding="utf-8")
    (probe / "e.cpp").write_text("double elbow_up = 0.0;\n", encoding="utf-8")
    (probe / "f.h").write_text("#define ARM_MATH_CM7 1\n", encoding="utf-8")
    (probe / "g.c").write_text("/* a Two-Link chain */\n", encoding="utf-8")
    (probe / "planar_arm.repl").write_text("cpu: CPU.CortexM\n", encoding="utf-8")
    (probe / "alarm.ld").write_text("MEMORY {}\n", encoding="utf-8")
    (probe / "third_party").mkdir()
    (probe / "third_party" / "e.h").write_text("int link1;\n", encoding="utf-8")
    found = [line.rpartition(": ")[2] for line in _arm_mentions(probe, pattern)]
    assert found == ["shoulder_gear", "designs/arm", "ARM_STEPS_PER_JOINT_REV", "elbow", "Two-Link", "arm"]


@pytest.mark.req("ACC-044")
@pytest.mark.long_run
def test_acc_044_second_design_from_library_and_data(tmp_path: Path) -> None:
    """Acceptance criterion 5: a second, different design (the two-joint arm) built and tested using only the library
    and data files.

    The arm's suite (`test_cases/arm/suite.yaml`, A1 to A9) runs in native mode through the shipped services and every
    criterion of every case passes, nothing newly failing, missing or added against its baseline; the arm is data and
    firmware only: `designs/arm/` and every case validate, the firmware app includes nothing outside
    `firmware/app/arm/` but the board interface header (invariant 8; the runs build it from there), and no file under
    `core/`, `mechsim/` or `schemas/` names the arm (its paths, its firmware target and config prefix, or a name
    only its design file uses), so the code path it ran on is the general one."""
    run = run_suite(ARM / "suite.yaml", core_services(), None, tmp_path)
    assert run.errors == ()
    assert len(run.runs) == len(CASES)
    for result in run.runs:
        assert result.archive is not None, result.score
        _passes(result)
    assert run.diff is not None
    assert run.diff.newly_failing == ()
    assert run.diff.missing == ()
    assert run.diff.added == ()
    assert run.baseline is not None
    assert diff_baselines(load_baseline(ARM / "baseline.yaml"), run.baseline).newly_failing == ()
    assert validate_design_file(DESIGN) == []
    for case in CASES:
        assert validate_test_case_file(ARM / f"{case}.yaml") == [], case
    includes = set()
    for source in sorted(FIRMWARE.iterdir()):
        includes |= set(re.findall(r'^#include\s+[<"]([^>"]+)[>"]', source.read_text(encoding="utf-8"), re.MULTILINE))
    local = {path.name for path in FIRMWARE.iterdir()}
    assert includes - local == {"mechsim_board.h"}, includes
    pattern = _arm_pattern()
    for top in ("core", "mechsim", "schemas"):
        assert _arm_mentions(ROOT / top, pattern) == [], top


# ===== Evidence: FW-062's back-off on the engine (brief M6-F1 review, M1) ====
def _arm_config(name: str) -> int:
    text = (FIRMWARE / "arm_config.h").read_text(encoding="utf-8")
    found = re.search(rf"^#define {name} \(?(-?\d+)\)?$", text, re.MULTILINE)
    assert found is not None, name
    return int(found.group(1))


def _microsteps(urad: int) -> float:
    return urad * 1e-6 * _arm_config("ARM_STEPS_PER_JOINT_REV") / (2.0 * math.pi)


@pytest.mark.req("FW-062")
@pytest.mark.parametrize(("name", "latched"), [("ARM_LIMIT_FW062", []), ("ARM_STOP_FW062", ["homing_failed"])])
def test_fw_062_back_off_from_the_lower_limits_keeps_its_bound_on_the_engine(
    name: str, latched: list[str], tmp_path: Path
) -> None:
    """The run homes to READY with no fault after its last `home`, from rest on both lower limits and after a failed
    approach has driven both joints into their lower stops (`cases/`, evidence in no suite). Each joint's issued
    back-off, the microsteps under a positive direction since that `home` (nothing else turns a joint positive), is
    at most its bound and, the lag that the bound's margin covers taken either way, at least the span from the lower
    limit to the switch less that margin, so it is a back-off over the span and not one cut short."""
    run = run_mode(name, "native", tmp_path, EVIDENCE)
    score = run.result.score
    assert score.error is None, score.error
    events = plant_events(run.archive)
    # The firmware's command code of `home` (ARM_COMMAND_HOME) is 2.
    home = [event.time for event in events if (event.kind, event.detail) == ("command", "2")][-1]
    assert [event.detail for event in events if event.kind == "fault_latched"] == latched
    assert all(event.time < home for event in events if event.kind == "fault_latched")
    lines = []
    misses = []
    with RunArchive(run.archive) as archive:
        for joint in ("shoulder", "elbow"):
            steps, direction, switch = (
                np.asarray(archive.series(f"{PINS}/{joint}{pin}").values)[home:]
                for pin in ("_driver.step", "_driver.dir", "_home.out")
            )
            issued = int(steps[direction > 0.5].sum())
            macro = f"ARM_HOMING_BACKOFF_{joint.upper()}_URAD"
            bound = _microsteps(_arm_config(macro))
            span = _microsteps(
                _arm_config(f"ARM_{joint.upper()}_HOME_URAD") - _arm_config(f"ARM_{joint.upper()}_LOWER_LIMIT_URAD")
            )
            lines.append(
                f"FW-062 {name} {joint}: back-off {issued} microsteps issued (bound {bound:.0f}, span {span:.0f})"
            )
            if switch[0] < 0.5 or not span - (bound - span) <= issued <= round(bound):
                misses.append(lines[-1])
    print("\n".join(["", *lines]))
    assert misses == []
    assert score.status == "pass", score.criteria


# ===== Emulated: FW-070 and A3 in both modes (brief M5-K5c) ==================
@pytest.mark.req("FW-070")
@pytest.mark.req("ACC-048")
@pytest.mark.renode
def test_fw_070_arm_tick_budget_on_the_h7_with_a3_passing_in_both_modes(tmp_path: Path) -> None:
    """A3 (ACC-048) run natively and on the H7 under Renode with the same firmware, in the emulated job: each run ends
    at the case's end time with every criterion passing (homing to READY, the arrival, the end point within 1 cm), the
    emulated one proven emulated (one Renode session of this process holding a non-empty `renode.log`, the archive's
    mode), and its worst tick, the target's command and solve ticks included, at most 80 % of the board layer's bound
    e = T/10, 5120 of 6400 cycles at 1 kHz (FW-070), from the session's `worst-tick.txt`."""
    end = load_test_case(ARM / "A3.yaml").end.at
    assert end is not None
    lines = ["", "| Mode | Status | End | Wall s | Criteria |"]
    runs = {mode: run_mode("A3", mode, tmp_path / mode, ARM) for mode in ("native", "emulated")}
    for mode, run in runs.items():
        score = run.result.score
        measured = ", ".join(f"{item.name} {item.status} {item.measured!r} {item.unit}" for item in score.criteria)
        lines.append(
            f"| {mode} | {score.status} | {score.end_reason} at {score.end_time!r} s | {run.wall_s:.1f} | {measured} |"
        )
    worst = runs["emulated"].worst
    assert worst is not None
    lines.append(f"A3 emulated: {worst.summary()}; budget {tick_budget_cycles()} cycles (80 %)")
    print("\n".join(lines))
    assert runs["native"].worst is None
    for mode, run in runs.items():
        score = run.result.score
        assert score.error is None, (mode, score.error)
        assert reached_end(score.end_reason, score.end_time, end), (mode, score.end_reason, score.end_time, end)
        assert [item.name for item in score.criteria] == ["ready_after_homing", "arrived", "final_x", "final_y"]
        assert [item.status for item in score.criteria] == ["pass"] * 4, (mode, score.criteria)
        assert score.status == "pass", mode
    assert not over_budget(worst.tick_cycles), worst.summary()


@pytest.mark.req("FW-070")
@pytest.mark.renode
def test_fw_070_counted_worst_path_on_the_h7_within_the_budget(tmp_path: Path) -> None:
    """The arm firmware's counted worst path (FW-070) driven on the H7 under Renode by `cases/ARM_FW070.yaml`, evidence
    in no suite: on one tick T the solve's last stage refuses the range of one target, the next target's whole line
    leaves the receive queue and is accepted, and the status line is due. The recording shows each part of it, the same
    in both modes: the refusal and the second `target` command logged on T; `home` completed on T - 1, so all of that
    target's line, longer than the bytes that arrived on T, was taken on T; the status and joint lines both sent on T,
    received on T + 1; the target accepted, its two profiles starting after the three solve ticks (FW-065). The run's
    worst tick is that tick (period T + 1, the tick at t = 0 being period 1, `home` waiting out the startup hold), at
    most 80 % of the board layer's bound e = T/10, 5120 of 6400 cycles at 1 kHz."""
    path = EVIDENCE / "ARM_FW070.yaml"
    end = load_test_case(path).end.at
    assert end is not None
    runs = {mode: run_mode("ARM_FW070", mode, tmp_path / mode, EVIDENCE) for mode in ("native", "emulated")}
    for mode, run in runs.items():
        score = run.result.score
        assert score.error is None, (mode, score.error)
        assert reached_end(score.end_reason, score.end_time, end), (mode, score.end_reason, score.end_time, end)
        assert score.status == "pass", (mode, score.criteria)
    logged = {mode: [(e.time, e.kind, e.detail) for e in plant_events(run.archive)] for mode, run in runs.items()}
    assert logged["emulated"] == logged["native"]
    events = logged["emulated"]
    refusals = [time for time, kind, detail in events if (kind, detail) == ("refused", "outside_workspace")]
    assert len(refusals) == 1, refusals
    tick = refusals[0]
    # The firmware's command codes (ARM_COMMAND_*): 1 target, 2 home.
    assert [time for time, kind, detail in events if (kind, detail) == ("command", "1")] == [tick - 3, tick]
    assert (tick - 1, "command", "2") in events
    with RunArchive(runs["emulated"].archive) as archive:
        arrived = int(archive.series(f"{PINS}/operator_link.uart_rx").values[tick])
    assert 0 < arrived < len("target 0.401234 -0.101234\n")
    sent = [detail for time, kind, detail in events if (time, kind) == (tick + 1, "operator_status")]
    assert len(sent) == 2, sent
    assert "fault=2" in sent[0]
    assert sent[1].startswith("current joint angles")
    assert [time for time, kind, _ in events if kind == "motion_start"][-2:] == [tick + 4, tick + 4]
    worst = runs["emulated"].worst
    assert worst is not None
    print(
        f"\nFW-070 worst path at tick {tick}, {arrived} bytes arriving: {worst.summary()}; budget "
        f"{tick_budget_cycles()} cycles (80 %); emulated wall {runs['emulated'].wall_s:.1f} s"
    )
    assert worst.tick_period == tick + 1, worst.summary()
    assert not over_budget(worst.tick_cycles), worst.summary()
