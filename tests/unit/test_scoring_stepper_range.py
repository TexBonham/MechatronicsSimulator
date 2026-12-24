"""The report line of a stepper that left the range its model holds in (SCO-033, LIB-022)."""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import replace
from fractions import Fraction
from pathlib import Path
from typing import Any

import pytest

from mechsim.scoring.score import COARSEST_MICROSTEPS, LAST_SPEED_SHARE, StepperDrive, range_line, score_run
from mechsim.testing.core_driver import core_services
from mechsim.testing.driver import RunReport, Series
from mechsim.testing.runner import prepare, run_case, stepper_drives
from tests.unit.test_runner_fakes import FakeRecording, recording_from
from tests.unit.test_scoring import ENDED, case_with, value

ROOT = Path(__file__).resolve().parents[2]
G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
LAST = 80.0
CURVE = ((0.0, 0.40), (40.0, 0.30), (LAST, 0.20))
FINE = StepperDrive("m", "small_part", "spin", math.radians(1.8), 0.4, CURVE, "drv", 16, "belt")
MEANS = "Steps it lost and torque it lacked in this run may not be so on the machine"
HEAD = "motor 'm' (part small_part) left the range its model holds in (SCO-033, LIB-022): "


def coarse(microsteps: int) -> str:
    return (
        f"it is driven at {microsteps} microsteps, coarser than 16, where its torque at low speed reads up to a fifth "
        "too low, and at full step it cannot run at all"
    )


class _NoSamples(FakeRecording):
    """A run that broke off in its first step, as the reader gives it: a series has no column to read."""

    def __init__(self) -> None:
        super().__init__([], [], {})

    def series(self, reference: str) -> Series:
        raise IndexError(reference)


def run_at(*speeds: float) -> Any:
    times = [0.5 * index for index in range(len(speeds))]
    return recording_from(times, {"joint:spin.velocity": list(speeds), "signal:s.v": [0.0] * len(speeds)}, "V")


def notes(motors: Sequence[StepperDrive], recording: Any, report: RunReport = ENDED) -> tuple[str, ...]:
    score = score_run(case_with(value("final", "at_most", "1 V")), recording, report, stepper_drives=motors)
    if not report.errored:
        assert score.status == "pass"
    return tuple(score.notes)


@pytest.mark.req("SCO-033", "LIB-022")
def test_the_two_limits_are_the_specs() -> None:
    text = (ROOT / "docs" / "spec" / "lib.md").read_text(encoding="utf-8").splitlines()
    (row,) = [line for line in text if line.startswith("| LIB-022 |")]
    assert re.findall(r"driven at (\d+) microsteps or finer", row) == [str(COARSEST_MICROSTEPS)]
    (last,) = [line for line in text if line.startswith("| Stepper pull-out at a curve's last speed")]
    (percent,) = re.findall(r"at or above (\d+) % of the last speed", last)
    assert float(percent) / 100.0 == pytest.approx(LAST_SPEED_SHARE, rel=1e-15)


@pytest.mark.req("SCO-033", "LIB-022")
@pytest.mark.parametrize("microsteps", [1, 2, 8, 15])
def test_a_motor_driven_coarser_than_16_microsteps_is_named(microsteps: int) -> None:
    assert notes([replace(FINE, microsteps=microsteps)], run_at(0.0, 10.0)) == (f"{HEAD}{coarse(microsteps)}. {MEANS}",)


@pytest.mark.req("SCO-033", "LIB-022")
@pytest.mark.parametrize("microsteps", [16, 32, 256])
def test_a_motor_driven_at_16_microsteps_or_finer_below_its_last_speed_is_not(microsteps: int) -> None:
    assert notes([replace(FINE, microsteps=microsteps)], run_at(0.0, 10.0)) == ()


@pytest.mark.req("SCO-033", "LIB-022")
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_a_shaft_at_99_percent_of_the_last_speed_or_above_is_named_with_its_peak(sign: float) -> None:
    # 80 rad/s: the limit is 79.2; 99.5 % is 79.6 and 98 % is 78.4. The peak is the largest size, either way round, and
    # its first time.
    fast = notes([FINE], run_at(0.0, sign * 79.6, 10.0, sign * 79.6))
    assert fast == (
        f"{HEAD}its shaft reached 79.6 rad/s at 0.5 s, at or above 79.2 rad/s, 99 % of its torque-speed curve's last "
        "speed, 80 rad/s, above which the model gives the motor no torque: one that is driven is lost there at any "
        "load. "
        f"{MEANS}",
    )
    assert notes([FINE], run_at(0.0, sign * 78.4)) == ()
    limit = LAST_SPEED_SHARE * LAST
    assert len(notes([FINE], run_at(0.0, sign * limit))) == 1
    assert notes([FINE], run_at(0.0, sign * math.nextafter(limit, 0.0))) == ()
    assert len(notes([FINE], run_at(0.0, sign * 200.0))) == 1


@pytest.mark.req("SCO-033")
def test_each_motor_has_one_line_with_all_it_left() -> None:
    both = replace(FINE, microsteps=8)
    other = replace(FINE, motor="n", shaft_joint="spin", microsteps=2)
    first, second, third = notes([both, other, FINE], run_at(79.6))
    assert first.startswith(f"{HEAD}{coarse(8)}; its shaft reached 79.6 rad/s at 0 s")
    assert second.startswith("motor 'n' (part small_part)")
    assert third.startswith(f"{HEAD}its shaft")
    assert notes([], run_at(79.6)) == ()


@pytest.mark.req("SCO-033")
def test_what_the_run_does_not_have_is_not_judged_and_an_unread_speed_is_said() -> None:
    # No step and direction driver: no microsteps to judge (the description's 1 is a default).
    assert notes([replace(FINE, driver=None, microsteps=1)], run_at(0.0, 10.0)) == ()
    assert notes([replace(FINE, torque_speed=())], run_at(0.0, 500.0)) == ()
    assert range_line(FINE, _NoSamples()) is None
    assert range_line(replace(FINE, microsteps=8), _NoSamples()) == f"{HEAD}{coarse(8)}. {MEANS}"
    bare = recording_from([0.0], {"signal:s.v": [0.0]}, "V")
    unread = "the run recorded no shaft speed of it to check against its torque-speed curve's last speed"
    assert notes([FINE], bare) == (f"motor 'm' (part small_part): {unread} (SCO-033)",)
    assert notes([replace(FINE, microsteps=8)], bare) == (f"{HEAD}{coarse(8)}; {unread}. {MEANS}",)


@pytest.mark.req("SCO-033")
def test_a_sample_that_is_no_number_hides_no_peak() -> None:
    nan, inf = math.nan, math.inf
    peak = "its shaft reached 79.6 rad/s at "
    for speeds, when in (((nan, 79.6, 10.0), "0.5"), ((79.6, 10.0, nan), "0"), ((10.0, nan, -79.6, inf), "1")):
        (line,) = notes([FINE], run_at(*speeds))
        assert f"{peak}{when} s" in line, speeds
    assert notes([FINE], run_at(nan, 10.0)) == ()
    for speeds in ((nan,), (nan, nan)):
        (line,) = notes([FINE], run_at(*speeds))
        assert "the run recorded no shaft speed of it to check" in line


@pytest.mark.req("SCO-033")
def test_a_run_that_broke_off_says_it_too() -> None:
    failed = RunReport("run_error", 2, Fraction(1), "boom")
    assert len(notes([FINE], run_at(0.0, 79.6), failed)) == 1


@pytest.mark.req("SCO-033", "LIB-022")
def test_a_shipped_motor_at_99_5_percent_of_its_curve_is_named_and_at_98_percent_not() -> None:
    motors = {item.motor: item for item in stepper_drives(core_services().builder(prepare(G1, {}).design))}
    assert len(motors) == 3
    for motor in motors.values():
        last = motor.torque_speed[-1][0]
        for share, said in ((0.995, True), (0.98, False)):
            recording = recording_from([0.0], {f"joint:{motor.shaft_joint}.velocity": [share * last]})
            line = range_line(motor, recording)
            assert (line is not None) == said, (motor.motor, share, line)


@pytest.mark.req("SCO-033", "LIB-022")
def test_a_run_with_one_driver_at_8_microsteps_names_that_motor_alone() -> None:
    # The gantry's G1, a hold, its x driver set to 8 microsteps; the y and lift drivers stay at 16.
    result = run_case(G1, core_services(), {"instance:x_driver.microsteps": "8"}, None)
    assert result.report is not None
    assert not result.report.errored, result.report.error
    lines = [note for note in result.score.notes if "SCO-033" in note]
    print(lines)
    (line,) = lines
    assert line.startswith("motor 'x_motor' (part ")
    assert coarse(8) in line
