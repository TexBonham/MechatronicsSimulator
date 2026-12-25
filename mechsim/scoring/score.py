"""Scoring a run (SCO-001 to SCO-008, SCO-013, SCO-016, SCO-017, SCO-020 to SCO-025) and a suite (SCO-009 to
SCO-012).

Every criterion is evaluated from the recording alone, with the measure and limit the case states. A run that ended in
a run error is scored as errored, every criterion with it (SCO-007, TST-023). A criterion that cannot be evaluated
(series not recorded, empty window, too few zero crossings, unresolved limit) is an error, never a pass.
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from itertools import pairwise
from typing import Any, Literal, Protocol, runtime_checkable

from mechsim.design.schema import OpenValue
from mechsim.integrity.checks.rating import ROUND_OFF
from mechsim.record.validity import NOT_VALID_KIND, CarriedValidity, flagged
from mechsim.run_lines import Approximation, Plain, note_text, number_text, report_lines
from mechsim.scoring.statistics import StatisticError, compare, statistic, window_indices, within
from mechsim.testing.baseline import (
    Baseline,
    BaselineDiff,
    Change,
    Entry,
    FileDigests,
    RunIdentity,
    diff_baselines,
    entry_key,
)
from mechsim.testing.driver import (
    FAULT_KIND,
    INTEGRITY_KIND,
    MESSAGE_KIND,
    IntegrityCrossing,
    IntegrityResults,
    RecordedEvent,
    RecordView,
    RunReport,
    Series,
    StructuralError,
)
from mechsim.testing.foreign_lines import with_known
from mechsim.testing.schema import (
    Case,
    DesignRef,
    EventCriterion,
    HoldBandCriterion,
    IntervalCriterion,
    NoMotionCriterion,
    NoOverlapCriterion,
    Quantity,
    SettleCriterion,
    ValueCriterion,
    Window,
)

CriterionStatus = Literal["pass", "fail", "error"]
CaseStatus = Literal["pass", "fail", "error"]
# How the cause of a criterion that a run's error leaves unjudged opens, before that error.
RUN_ERROR = "run error: "


# ===== Errors and result types ==============================================
class ScoringError(ValueError):
    """Scoring could not produce what was asked (for example a baseline from a run without an archive)."""


class _UnevaluableError(Exception):
    pass


@dataclass(frozen=True)
class CriterionResult:
    """Measured value beside the limit, pass or fail, time of the worst case (SCO-002 to SCO-004)."""

    name: str
    status: CriterionStatus
    limit: str
    measured: float | None = None
    unit: str = ""
    worst_time: float | None = None
    note: str | None = None

    def measured_text(self) -> str | None:
        if self.measured is None:
            return None
        return f"{self.measured:.12g} {self.unit}".strip()

    def printed_text(self) -> str | None:
        """`measured_text` as a report prints it: a signal's level or a rail's state without its unit, 1."""
        if self.measured is not None and self.unit == "1":
            return f"{self.measured:.12g}"
        return self.measured_text()


@dataclass(frozen=True)
class CaseScore:
    """One scored run with the identity the report states (SCO-013); `ran` is False for a run stopped before t = 0."""

    case_id: str
    status: CaseStatus
    criteria: tuple[CriterionResult, ...]
    design: DesignRef
    seed: int
    controller_mode: str | None
    ran: bool
    end_reason: str | None = None
    end_time: float | None = None
    error: str | None = None
    sweep: tuple[str, str] | None = None
    run: RunIdentity | None = None
    approximations: tuple[str, ...] = ()
    variation: tuple[tuple[str, str], ...] | None = None
    crossings: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()


@dataclass(frozen=True)
class SuiteScore:
    name: str
    design: DesignRef
    cases: tuple[CaseScore, ...]

    @property
    def status(self) -> CaseStatus:
        """Passed only when every run passes (SCO-006); any error makes the suite errored."""
        statuses = [case.status for case in self.cases]
        if "error" in statuses:
            return "error"
        if "fail" in statuses or len(statuses) == 0:
            return "fail"
        return "pass"


# ===== Criteria =========================================================


def score_run(
    case: Case,
    recording: RecordView,
    report: RunReport,
    limits: dict[str, str] | None = None,
    sweep: tuple[str, str] | None = None,
    run: RunIdentity | None = None,
    integrity: IntegrityResults | None = None,
    gravity: Sequence[float] | None = None,
    stepper_drives: Sequence[StepperDrive] = (),
    remarks: Sequence[str] = (),
) -> CaseScore:
    """Score one run of a resolved case. `limits` maps criterion name to the limit text of the case as written
    (its `${}` forms), which the baseline keeps; by default the resolved criterion's own text. Structural criteria
    read `integrity` (SCO-014); a recorded tier 1 crossing fails the case (SCO-015). `gravity` (the design's, m/s^2)
    gives the down direction `swing:` quantities are measured from (SCO-030); without it they are unevaluable.
    `stepper_drives` describe the run's stepper motors for `missed_steps:` and `torque_margin:` (SCO-031, SCO-032);
    a value criterion reading one names the motor's part in its report line. Those quantities judge the case's
    span from the last rest sample at or before the case's evaluation start (its `integrity.evaluate_from`, TST-044;
    rulings 91, 93), and the steps lost and the least margin before it are one note line per motor a criterion reads.
    Every motor that left the stepper model's range is one more (SCO-033), whether a criterion reads it or not.
    `remarks` are the integrity checks' lines that the report prints and the archive does not hold (INT-039)."""
    not_valid = flagged(tuple(recording.validity))
    start = 0.0
    if case.integrity is not None:
        start = case.integrity.start_seconds()
    steppers = _StepperView(_SwingView(recording, gravity), stepper_drives, recording, start)
    view = _StructuralView(steppers, integrity, not_valid)
    recording = view
    results: list[CriterionResult] = []
    for criterion in case.criteria:
        limit = _limit_text(criterion, limits)
        if report.errored:
            results.append(CriterionResult(criterion.name, "error", limit, note=f"{RUN_ERROR}{report.error}"))
            continue
        view.read_not_valid = None
        try:
            result = _evaluate(criterion, recording, limit)
            part = None
            if isinstance(criterion, ValueCriterion):
                part = steppers.part(criterion.quantity)
            if part is not None and result.note is None:
                result = replace(result, note=f"part {part}")
            results.append(result)
        except (_UnevaluableError, StatisticError, KeyError) as error:
            note = _reason(error)
            reason = view.not_valid_reason()
            if not isinstance(error, KeyError) and reason is not None:
                note = reason
            results.append(CriterionResult(criterion.name, "error", limit, note=note))
    range_lines = tuple(line for line in (range_line(item, recording) for item in stepper_drives) if line is not None)
    status = _case_status(results)
    crossings = _crossings(recording)
    invalid = _not_valid_crossings(recording, not_valid)
    case_error = report.error
    if (len(crossings) > 0 or report.reason == "integrity_halt") and status == "pass":
        status = "fail"
    if len(invalid) > 0 and status != "fail":
        status = "error"
        case_error = "; ".join(dict.fromkeys(reason for _, reason in invalid))
    if report.errored:
        status = "error"
        case_error = report.error
    return CaseScore(
        case_id=case.id,
        status=status,
        criteria=tuple(results),
        design=case.design,
        seed=case.seed,
        controller_mode=case.controller_mode,
        ran=True,
        end_reason=report.reason,
        end_time=report.end_time,
        error=case_error,
        sweep=sweep,
        run=run,
        approximations=report.approximations + _layer_approximations(recording),
        crossings=crossings + tuple(line for line, _ in invalid),
        notes=_told_once(report) + tuple(remarks) + _before_lines(case, steppers, report) + range_lines,
    )


# How the note opens that the own-weight look of the running member and that of the table after it both make (INT-005,
# ruling 79), up to its numbers.
HOGGING = re.compile(r"strength of '.*?': may read low under a carried couple ")


def _told_once(report: RunReport) -> tuple[str, ...]:
    """The run's notes but for what the report says elsewhere: one that is an approximation line's detail, as the
    evaluation start's is, and the first of a member's two own-weight notes; the second is the table's, at the design
    load that the safety factor is judged at. The archive holds them all."""
    details = set(report.approximations)
    last: dict[str, int] = {}
    for index, note in enumerate(report.notes):
        found = HOGGING.match(note)
        if found is not None:
            last[found.group()] = index
    lines: list[str] = []
    for index, note in enumerate(report.notes):
        found = HOGGING.match(note)
        if note in details or (found is not None and last[found.group()] != index):
            continue
        lines.append(note)
    return tuple(lines)


def _before_lines(case: Case, steppers: _StepperView, report: RunReport) -> tuple[str, ...]:
    if report.errored:
        return ()
    motors: list[str] = []
    for criterion in case.criteria:
        if not isinstance(criterion, ValueCriterion):
            continue
        kind, _, motor = criterion.quantity.partition(":")
        if kind in STEPPER_KINDS and motor not in motors:
            motors.append(motor)
    lines: list[str] = []
    for motor in motors:
        line = steppers.before_line(motor)
        if line is not None:
            lines.append(line)
    return tuple(lines)


# ===== Structural and swing views ===========================================
STRUCTURAL_KINDS = ("safety_factor", "deflection")
RATED_LOAD_KIND = "rated_load"
SWING_KIND = "swing"
_AXES = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}


class _ReferencePoses(Protocol):
    """The recording's body order and reference-configuration world poses (the record reader's `Kinematics`)."""

    @property
    def bodies(self) -> Sequence[str]: ...

    @property
    def reference(self) -> Sequence[tuple[Sequence[float], Sequence[float]]]: ...


@runtime_checkable
class _Placed(Protocol):
    """A record view that also gives each body's reference pose, so `pose:` displacements become world origins."""

    @property
    def kinematics(self) -> _ReferencePoses: ...

    def series(self, reference: str) -> Series: ...


class _SwingView:
    """The record view plus `swing:<a>.<b>` (SCO-030): at each sample the angle (rad) between the line from body a's
    origin to body b's and the gravity direction g, acos(d . g / (|d| |g|)), unsigned in [0, pi]; and
    `swing:<a>.<b>.<axis>` (axis x, y or z), the signed angle of that line in the vertical plane through g and the
    world axis, atan2(d . e, d . g_hat) with e the axis made orthogonal to g, positive toward the axis: a planar swing's
    angle, so its period and settle statistics read the swing itself. A body's origin is its reference-configuration
    origin plus its recorded `pose:` displacement (TST-038); a view without reference poses is unevaluable.
    No gravity, a zero gravity, an axis along gravity or coincident origins is unevaluable (invariant 7)."""

    def __init__(self, recording: RecordView, gravity: Sequence[float] | None) -> None:
        self._recording = recording
        self._gravity = gravity

    @property
    def validity(self) -> Sequence[CarriedValidity]:
        return self._recording.validity

    def times(self) -> Sequence[float]:
        return self._recording.times()

    def controller_states(self) -> Sequence[str]:
        return self._recording.controller_states()

    def events(self) -> Sequence[RecordedEvent]:
        return self._recording.events()

    def series(self, reference: str) -> Series:
        kind, _, rest = reference.partition(":")
        if kind != SWING_KIND:
            return self._recording.series(reference)
        parts = rest.split(".")
        down = self._down(reference)
        start = self._position(parts[0])
        end = self._position(parts[1])
        values: list[float] = []
        across: tuple[float, float, float] | None = None
        if len(parts) == 3:
            across = self._across(reference, parts[2], down)
        for index, time in enumerate(self._recording.times()):
            line = [end[axis][index] - start[axis][index] for axis in range(3)]
            length = math.sqrt(sum(value * value for value in line))
            if length == 0.0:
                raise _UnevaluableError(f"{reference}: the two bodies' origins coincide at {time:.12g} s")
            along = sum(line[axis] * down[axis] for axis in range(3))
            if across is None:
                values.append(math.acos(max(-1.0, min(1.0, along / length))))
            else:
                values.append(math.atan2(sum(line[axis] * across[axis] for axis in range(3)), along))
        return Series(tuple(self._recording.times()), tuple(values), "rad")

    def _down(self, reference: str) -> tuple[float, float, float]:
        if self._gravity is None:
            raise _UnevaluableError(f"{reference}: no gravity input: scoring was given no design gravity")
        x, y, z = (float(value) for value in self._gravity)
        norm = math.sqrt(x * x + y * y + z * z)
        if norm == 0.0:
            raise _UnevaluableError(f"{reference}: gravity is zero, no down direction")
        return (x / norm, y / norm, z / norm)

    def _position(self, body: str) -> tuple[list[float], list[float], list[float]]:
        """Body origin in world: the reference-configuration origin plus the `pose:` displacement (TST-038)."""
        if not isinstance(self._recording, _Placed):
            raise _UnevaluableError(f"swing: the recording carries no reference pose for body {body!r}")
        kinematics = self._recording.kinematics
        if body not in kinematics.bodies:
            raise KeyError(f"no body {body!r} in the recording")
        origin = kinematics.reference[kinematics.bodies.index(body)][0]
        displacement = [self._recording.series(f"pose:{body}.{axis}").values for axis in ("x", "y", "z")]
        return (
            [origin[0] + value for value in displacement[0]],
            [origin[1] + value for value in displacement[1]],
            [origin[2] + value for value in displacement[2]],
        )

    @staticmethod
    def _across(reference: str, axis: str, down: tuple[float, float, float]) -> tuple[float, float, float]:
        unit = _AXES[axis]
        dot = sum(unit[k] * down[k] for k in range(3))
        rest = [unit[k] - dot * down[k] for k in range(3)]
        norm = math.sqrt(sum(value * value for value in rest))
        if norm < 1e-12:
            raise _UnevaluableError(f"{reference}: axis {axis} is along gravity, no swing plane")
        return (rest[0] / norm, rest[1] / norm, rest[2] / norm)


@runtime_checkable
class _DeflectionHistory(Protocol):
    """Integrity results that also carry each member's deflection per recorded sample (the integrity report)."""

    def deflection_series(self, member: str) -> tuple[Sequence[float], Sequence[float]] | None: ...


@runtime_checkable
class _RatedLoads(Protocol):
    """Integrity results that also carry the rating check's rows (the integrity report)."""

    def rated_load(self, tool: str) -> tuple[float, float] | None: ...

    def unrated(self, tool: str) -> str: ...


class _StructuralView:
    """The run's record view plus the integrity results it carries (SCO-014): `safety_factor:<member>` (the minimum
    over the run, dimensionless) read from the per-member table as one sample at the time integrity reports for it;
    `deflection:<member>` (m) the member's deflection at every recorded sample when the results carry it (SCO-027: its
    maximum is the table's peak, its mean over a final window the settled value), else the table's peak as one sample;
    never recomputed from the recording. A table value integrity did not evaluate (NaN) is unevaluable, never a number
    (invariant 7). A member the engine flagged (`not_valid`, rulings 69, 72): its safety factor (the minimum over the
    run, which holds the not-valid interval) and a deflection without its history are unevaluable with the not-valid
    reason; its deflection history is NaN after the flag time, so a window reaching into it is unevaluable with that
    reason (`read_not_valid`) and a window before it is scored. `rated_load:<tool>` (kg) is the value of the rating
    check's row of that end effector (INT-039) as one sample at the row's time; without a row it is unevaluable with
    the check's reason. Other refs go to the recording."""

    def __init__(
        self,
        recording: RecordView,
        integrity: IntegrityResults | None,
        not_valid: dict[str, CarriedValidity] | None = None,
    ) -> None:
        self._recording = recording
        self._integrity = integrity
        self._not_valid = dict(not_valid or {})
        self.read_not_valid: str | None = None

    @property
    def validity(self) -> Sequence[CarriedValidity]:
        return self._recording.validity

    def not_valid_reason(self) -> str | None:
        """The not-valid reason of the flagged history the last criterion read, if any."""
        return self.read_not_valid

    def times(self) -> Sequence[float]:
        return self._recording.times()

    def controller_states(self) -> Sequence[str]:
        return self._recording.controller_states()

    def events(self) -> Sequence[RecordedEvent]:
        return self._recording.events()

    def series(self, reference: str) -> Series:
        kind, _, member = reference.partition(":")
        if kind not in STRUCTURAL_KINDS and kind != RATED_LOAD_KIND:
            return self._recording.series(reference)
        if self._integrity is None:
            raise _UnevaluableError(f"{reference}: the run has no integrity results")
        if kind == RATED_LOAD_KIND:
            return _rated_load(reference, member, self._integrity)
        try:
            entry = self._integrity.member(member)
        except KeyError as error:
            raise _UnevaluableError(f"{reference}: integrity reports no member {member!r}") from error
        if kind == "safety_factor":
            value = entry.safety_factor
            time = entry.safety_factor_time
            unit = ""
        else:
            value = entry.deflection
            time = entry.deflection_time
            unit = "m"
        record = self._not_valid.get(member)
        if record is not None and kind == "safety_factor":
            raise _UnevaluableError(f"{reference}: {record.reason()}")
        if math.isnan(value) and record is None:
            flags = ", ".join(entry.flags)
            raise _UnevaluableError(f"{reference}: not evaluated by integrity (flags: {flags})")
        if kind == "deflection" and isinstance(self._integrity, _DeflectionHistory):
            history = self._integrity.deflection_series(member)
            if history is not None:
                values = tuple(history[1])
                if record is not None:
                    self.read_not_valid = f"{reference}: {record.reason()}"
                    values = tuple(_not_valid_after(record, history[0], values))
                return Series(tuple(history[0]), values, "m")
        if record is not None:
            raise _UnevaluableError(f"{reference}: {record.reason()}")
        return Series((time,), (value,), unit)


def _rated_load(reference: str, tool: str, integrity: object) -> Series:
    if not isinstance(integrity, _RatedLoads):
        raise _UnevaluableError(f"{reference}: the run's integrity results hold no rated loads")
    found = integrity.rated_load(tool)
    if found is None:
        raise _UnevaluableError(f"{reference}: {integrity.unrated(tool)}")
    value, time = found
    return Series((time,), (value,), "kg")


# ===== Steppers =============================================================
STEPPER_KINDS = ("missed_steps", "torque_margin")
LOAD_TORQUE = "physics/transmissions/shaft_load_torque"
# The range the stepper model reproduces a published curve in (LIB-022's row and its last-speed row in
# docs/spec/lib.md, which test_scoring_stepper_range.py compares with these).
COARSEST_MICROSTEPS = 16
LAST_SPEED_SHARE = 0.99


@dataclass(frozen=True)
class StepperDrive:
    """One stepper motor instance as scoring reads it (SCO-031, SCO-032): its part and the part's catalog data, SI
    (`step_angle` rad, `holding_torque` N m, `torque_speed` (rad/s, N m) points from speed 0), the shaft joint its
    rotor turns (`joint:<shaft_joint>.position`), the step and direction driver that drives it by its coils (None
    when none does) and that driver's `microsteps` per full step, and the transmission on its shaft whose recorded
    shaft load torque (PHY-033) it carries (None when none does). The runner builds them from the run's build."""

    motor: str
    part: str
    shaft_joint: str
    step_angle: float
    holding_torque: float
    torque_speed: tuple[tuple[float, float], ...]
    driver: str | None = None
    microsteps: int = 1
    transmission: str | None = None


def available_torque(curve: Sequence[tuple[float, float]], speed: float) -> float:
    """The part's torque-speed curve at the shaft speed's magnitude (rad/s): linear between its points, the last
    point's torque at its speed and 0 above it, as the stepper model reads it (SIG-033)."""
    magnitude = abs(speed)
    if len(curve) == 0:
        raise _UnevaluableError("the part has no torque-speed curve")
    last_speed, last_torque = curve[-1]
    if magnitude > last_speed:
        return 0.0
    for (low_speed, low_torque), (high_speed, high_torque) in pairwise(curve):
        if magnitude <= high_speed:
            weight = (magnitude - low_speed) / (high_speed - low_speed)
            return low_torque + weight * (high_torque - low_torque)
    return last_torque


@runtime_checkable
class _Columns(Protocol):
    """A record view that also gives the raw recording, whose index-column series carry column names (REC-018)."""

    @property
    def recording(self) -> Any: ...


class _StepperView:
    """The record view plus two stepper quantities per motor (SCO-031, SCO-032), from the run's `StepperDrive`s:
    `missed_steps:<motor>` (full steps) at every sample, the commanded angle (the signed sum of the driver's step pin
    microsteps, sense from its dir pin, times step_angle / microsteps) less the rotor's travel, over the step angle,
    less the drive's own lead (2 / pi) asin(tau / T_hold), tau the drive torque read back (`signal:<motor>.torque`),
    clipped to the holding torque, each relative to its value at the first sample (a motor holding a load at t = 0
    reads 0 there); `torque_margin:<motor>` (N m) at every sample, the part's
    curve at the shaft joint's recorded speed less abs(the transmission's recorded shaft load torque). A motor the run
    does not describe, without a step and direction driver, without a rotor series or without a load torque column is
    unevaluable, naming the motor (invariant 7). Other refs go to the recording.

    Both judge a span (rulings 91, 93): from the last rest sample at or before `start` (the case's evaluation start),
    missed steps counted from their value there and unevaluable unless the final sample rests. `before_line` reports
    what came before the span."""

    def __init__(
        self, recording: RecordView, steppers: Sequence[StepperDrive], raw: RecordView, start: float = 0.0
    ) -> None:
        self._recording = recording
        self._raw = raw
        self._steppers = {item.motor: item for item in steppers}
        self._start = start

    @property
    def validity(self) -> Sequence[CarriedValidity]:
        return self._recording.validity

    def times(self) -> Sequence[float]:
        return self._recording.times()

    def controller_states(self) -> Sequence[str]:
        return self._recording.controller_states()

    def events(self) -> Sequence[RecordedEvent]:
        return self._recording.events()

    def part(self, reference: str) -> str | None:
        """The part of the motor a stepper quantity reads, for the report line; None for other refs."""
        kind, _, motor = reference.partition(":")
        if kind not in STEPPER_KINDS or motor not in self._steppers:
            return None
        return self._steppers[motor].part

    def series(self, reference: str) -> Series:
        kind, _, motor = reference.partition(":")
        if kind not in STEPPER_KINDS:
            return self._recording.series(reference)
        if motor not in self._steppers:
            raise _UnevaluableError(f"{reference}: {motor!r} is not a stepper motor of the run")
        whole = self._whole(kind, motor, reference)
        rest = self._rest(motor, reference)
        first = self._span_start(whole.times, rest, reference)
        values = whole.values[first:]
        if kind == "missed_steps":
            if not rest[-1]:
                raise _UnevaluableError(
                    f"{reference}: motor {motor!r} is not at rest at the final sample {whole.times[-1]:.6g} s"
                )
            base = whole.values[first]
            values = tuple(item - base for item in values)
        return Series(tuple(whole.times[first:]), tuple(values), whole.unit)

    def before_line(self, motor: str) -> Approximation | None:
        """Steps lost and the least torque margin before the span's first rest sample, per motor (rulings 91, 93):
        None when the start is 0, the motor is not described, nothing precedes the rest sample, or a quantity is
        unevaluable (its criterion reports why)."""
        if self._start <= 0.0 or motor not in self._steppers:
            return None
        reference = f"missed_steps:{motor}"
        try:
            missed = self._whole("missed_steps", motor, reference)
            margin = self._whole("torque_margin", motor, f"torque_margin:{motor}")
            first = self._span_start(missed.times, self._rest(motor, reference), reference)
        except _UnevaluableError:
            return None
        if first == 0:
            return None
        lost = missed.values[first]
        least = min(range(first), key=lambda index: margin.values[index])
        line = (
            f"motor '{motor}' (part {self._steppers[motor].part}): before the rest at {missed.times[first]:.6g} s "
            f"(evaluation start {self._start:.6g} s), missed steps {lost:.6g}"
        )
        for time, count in zip(missed.times[:first], missed.values[:first], strict=True):
            if abs(count) >= 0.5:
                line = f"{line} (first beyond half a step at {time:.6g} s)"
                break
        detail = (
            f"{line}, least torque margin {margin.values[least]:.6g} N m at {margin.times[least]:.6g} s; the sizing "
            "criteria judge from that rest (SCO-031, SCO-032, rulings 91, 93)"
        )
        rest, spare = f"{missed.times[first]:.6g}", number_text(margin.values[least])
        # Below half a step the count is of no whole step lost (SCO-031).
        before = f"no step was lost and the least margin was {spare} N m: nothing to do."
        if abs(lost) >= 0.5:
            before = (
                f"they came to {number_text(lost)} and {spare} N m: if your firmware counts steps, the machine is off "
                "by as many."
            )
        text = (
            f"`missed_steps` and `torque_margin` are judged from {rest} s on, when it stood still. Before that {before}"
        )
        return Approximation(detail, Plain(text, "Motor", ((motor, ""),)))

    def _whole(self, kind: str, motor: str, reference: str) -> Series:
        stepper = self._steppers[motor]
        if kind == "missed_steps":
            rotor = self._read(reference, f"joint:{stepper.shaft_joint}.position", "rotor position")
            return self._missed(reference, stepper, rotor)
        return self._margin(reference, stepper)

    def _rest(self, motor: str, reference: str) -> list[bool]:
        """Rest at each sample (ruling 93): the step pin idle over the tick ending there (no microstep applied) and
        the shaft speed below a tenth of a microstep per sample interval; a lone sample, with no interval, rests at
        speed 0."""
        stepper = self._steppers[motor]
        if stepper.driver is None:
            raise _UnevaluableError(f"{reference}: motor {motor!r} has no step and direction driver")
        steps = self._read(reference, f"signal:{stepper.driver}.step", "step pin").values
        speed = self._read(reference, f"joint:{stepper.shaft_joint}.velocity", "shaft speed")
        microstep = stepper.step_angle / stepper.microsteps
        times = speed.times
        flags: list[bool] = []
        for index, (count, omega) in enumerate(zip(steps, speed.values, strict=True)):
            interval = 0.0
            if index > 0:
                interval = times[index] - times[index - 1]
            elif len(times) > 1:
                interval = times[1] - times[0]
            slow = interval > 0.0 and abs(omega) * interval < 0.1 * microstep
            if len(times) == 1:
                slow = omega == 0.0
            flags.append(count == 0.0 and slow)
        return flags

    def _span_start(self, times: Sequence[float], rest: Sequence[bool], reference: str) -> int:
        """The last rest sample at or before the evaluation start (ruling 93); with no sample at or before the start
        (a start of 0 s, the first sample at one step) the first sample when it rests (ruling 97)."""
        if len(times) == 0:
            raise _UnevaluableError(f"{reference}: the record holds no samples")
        found = -1
        for index, (time, still) in enumerate(zip(times, rest, strict=True)):
            if time > self._start:
                break
            if still:
                found = index
        if found < 0 and times[0] > self._start and rest[0]:
            found = 0
        if found < 0:
            raise _UnevaluableError(
                f"{reference}: no rest sample at or before the evaluation start {self._start:.6g} s"
            )
        return found

    def _read(self, reference: str, source: str, what: str) -> Series:
        try:
            return self._recording.series(source)
        except KeyError as error:
            motor = reference.partition(":")[2]
            raise _UnevaluableError(f"{reference}: motor {motor!r} has no recorded {what} ({source})") from error

    def _missed(self, reference: str, stepper: StepperDrive, rotor: Series) -> Series:
        if stepper.driver is None:
            raise _UnevaluableError(f"{reference}: motor {stepper.motor!r} has no step and direction driver")
        steps = self._read(reference, f"signal:{stepper.driver}.step", "step pin").values
        senses = self._read(reference, f"signal:{stepper.driver}.dir", "dir pin").values
        torque = self._read(reference, f"signal:{stepper.motor}.torque", "drive torque").values
        microstep = stepper.step_angle / stepper.microsteps
        if len(rotor.values) == 0:
            return Series((), (), "")
        commanded = 0.0
        start = rotor.values[0]
        values: list[float] = []
        for count, sense, angle, drive in zip(steps, senses, rotor.values, torque, strict=True):
            if sense > 0.5:
                commanded += count * microstep
            else:
                commanded -= count * microstep
            ratio = max(-1.0, min(1.0, drive / stepper.holding_torque))
            lead = 2.0 / math.pi * math.asin(ratio)
            values.append((commanded - (angle - start)) / stepper.step_angle - lead)
        first = values[0]
        return Series(tuple(rotor.times), tuple(value - first for value in values), "")

    def _margin(self, reference: str, stepper: StepperDrive) -> Series:
        speed = self._read(reference, f"joint:{stepper.shaft_joint}.velocity", "shaft speed")
        load = self._load(reference, stepper)
        values = [
            available_torque(stepper.torque_speed, omega) - abs(tau)
            for omega, tau in zip(speed.values, load, strict=True)
        ]
        return Series(tuple(speed.times), tuple(values), "N m")

    def _load(self, reference: str, stepper: StepperDrive) -> list[float]:
        missing = f"{reference}: motor {stepper.motor!r} has no recorded shaft load torque"
        if stepper.transmission is None or not isinstance(self._raw, _Columns):
            raise _UnevaluableError(missing)
        stored = self._raw.recording.series.get(LOAD_TORQUE)
        if stored is None or stepper.transmission not in stored.names:
            raise _UnevaluableError(f"{missing} (transmission {stepper.transmission!r})")
        column = stored.names.index(stepper.transmission)
        return [float(row[column]) for row in stored.values]


def range_line(stepper: StepperDrive, recording: RecordView) -> str | None:
    """The report line of a motor that left the range in which the stepper model reproduces its part's published curve
    (SCO-033, LIB-022): driven coarser than 16 microsteps, or its shaft's peak recorded speed at or above 99 % of the
    curve's last speed. None within the range. A motor without a step and direction driver has no microsteps to
    judge, and a run that broke off before its first sample no speed; one whose shaft speed the run did not record,
    or recorded no finite value of, gets a line saying so."""
    left: list[str] = []
    unread = False
    if stepper.driver is not None and stepper.microsteps < COARSEST_MICROSTEPS:
        left.append(
            f"it is driven at {stepper.microsteps} microsteps, coarser than {COARSEST_MICROSTEPS}, where its torque at "
            "low speed reads up to a fifth too low, and at full step it cannot run at all"
        )
    if len(stepper.torque_speed) > 0 and len(recording.times()) > 0:
        last = stepper.torque_speed[-1][0]
        limit = LAST_SPEED_SHARE * last
        try:
            speed = recording.series(f"joint:{stepper.shaft_joint}.velocity")
        except KeyError:
            unread = True
        else:
            sizes = [(abs(value), time) for time, value in zip(speed.times, speed.values, strict=True)]
            finite = [item for item in sizes if math.isfinite(item[0])]
            if len(finite) == 0:
                unread = True
            else:
                top, when = max(finite, key=lambda item: item[0])
                if top >= limit:
                    left.append(
                        f"its shaft reached {top:.6g} rad/s at {when:.6g} s, at or above {limit:.6g} rad/s, "
                        f"{LAST_SPEED_SHARE * 100.0:g} % of its torque-speed curve's last speed, {last:.6g} rad/s, "
                        "above which the model gives the motor no torque: one that is driven is lost there at any load"
                    )
    label = f"motor '{stepper.motor}' (part {stepper.part})"
    missing = "the run recorded no shaft speed of it to check against its torque-speed curve's last speed"
    if len(left) == 0:
        if unread:
            return f"{label}: {missing} (SCO-033)"
        return None
    if unread:
        left.append(missing)
    return (
        f"{label} left the range its model holds in (SCO-033, LIB-022): {'; '.join(left)}. Steps it lost and torque it "
        "lacked in this run may not be so on the machine"
    )


# ===== Not valid, crossings and approximations ==============================
def _not_valid_after(record: CarriedValidity, times: Sequence[float], values: Sequence[float]) -> list[float]:
    """The history with every sample inside the not-valid interval NaN (SCO-029)."""
    out: list[float] = []
    for time, value in zip(times, values, strict=True):
        if record.covers(float(time)):
            out.append(math.nan)
        else:
            out.append(value)
    return out


def _crossings(recording: RecordView) -> tuple[str, ...]:
    """Each recorded tier 1 integrity crossing (an `integrity` event whose detail says tier 1; INT-024, ruling 26)
    as one report line, in record order; an unreadable detail is a line too (it may be tier 1)."""
    lines: list[str] = []
    for event in recording.events():
        if event.kind != INTEGRITY_KIND:
            continue
        try:
            crossing = IntegrityCrossing.parse(event.detail)
            if crossing.tier != 1:
                continue
            lines.append(
                f"{crossing.member} {crossing.quantity} {crossing.value:.12g} crossed limit {crossing.limit:.12g} "
                f"at {event.time:.12g} s (tier {crossing.tier})"
            )
        except StructuralError as error:
            lines.append(f"unreadable crossing at {event.time:.12g} s: {error}")
    return tuple(lines)


def _not_valid_crossings(recording: RecordView, not_valid: dict[str, CarriedValidity]) -> tuple[tuple[str, str], ...]:
    """Each tier 1 crossing recorded as not valid (kind `integrity_not_valid`, rulings 69, 72) as (report line,
    reason): never counted, but a case whose only crossings they are is unevaluable."""
    out: list[tuple[str, str]] = []
    for event in recording.events():
        if event.kind != NOT_VALID_KIND:
            continue
        try:
            crossing = IntegrityCrossing.parse(event.detail)
        except StructuralError as error:
            out.append((f"unreadable not-valid crossing at {event.time:.12g} s: {error}", str(error)))
            continue
        reason = f"one-way carried-load result not valid for {crossing.member}"
        if crossing.member in not_valid:
            reason = not_valid[crossing.member].reason()
        line = (
            f"{crossing.member} {crossing.quantity} {crossing.value:.12g} crossed limit {crossing.limit:.12g} at "
            f"{event.time:.12g} s (tier {crossing.tier}): not valid, {reason}"
        )
        out.append((line, reason))
    return tuple(out)


def _layer_approximations(recording: RecordView) -> tuple[str, ...]:
    """Recorded `approximation` events (the signal layer's component notes, such as a load cell saturating; ruling
    20) as `<source>: <detail>` lines, each once, in record order, with the plain text of its kind (SCO-013)."""
    lines: list[str] = []
    for event in recording.events():
        if event.kind == "approximation":
            line = f"{event.source}: {event.detail}"
            if line not in lines:
                lines.append(line)
    return with_known(lines)


# ===== Case scoring =========================================================
def not_run(
    case: Case | None, case_id: str, design: DesignRef, seed: int, error: str, sweep: tuple[str, str] | None = None
) -> CaseScore:
    """A case the runner stopped before t = 0 (invalid, unresolved, precondition mismatch): errored, never passed."""
    criteria: tuple[CriterionResult, ...] = ()
    mode: str | None = None
    if case is not None:
        criteria = tuple(CriterionResult(item.name, "error", item.limit_text(), note=error) for item in case.criteria)
        mode = case.controller_mode
    return CaseScore(case_id, "error", criteria, design, seed, mode, ran=False, error=error, sweep=sweep)


def run_failed(case: Case, error: str, sweep: tuple[str, str] | None = None) -> CaseScore:
    """A run the driver could not carry out once asked (a typed driver error from `run`, invariant 7): errored with
    end reason run_error and the message; no recording, so nothing is scored and no end time is stated."""
    score = not_run(case, case.id, case.design, case.seed, f"run error: {error}", sweep)
    return replace(score, end_reason="run_error")


def _limit_text(criterion: Any, limits: dict[str, str] | None) -> str:
    if limits is not None and criterion.name in limits:
        return limits[criterion.name]
    text: str = criterion.limit_text()
    return text


def _reason(error: Exception) -> str:
    if isinstance(error, KeyError):
        return f"not recorded: {error.args[0]}"
    return str(error)


def _case_status(results: Sequence[CriterionResult]) -> CaseStatus:
    """Passed only when every criterion passes (SCO-005)."""
    statuses = [result.status for result in results]
    if "error" in statuses:
        return "error"
    if "fail" in statuses:
        return "fail"
    return "pass"


# ===== Criterion evaluation =================================================
def _evaluate(criterion: Any, recording: RecordView, limit: str) -> CriterionResult:
    if isinstance(criterion, ValueCriterion):
        return _value(criterion, recording, limit)
    if isinstance(criterion, EventCriterion):
        return _event(criterion, recording, limit)
    if isinstance(criterion, IntervalCriterion):
        return _interval(criterion, recording, limit)
    if isinstance(criterion, SettleCriterion):
        return _settle(criterion, recording, limit)
    if isinstance(criterion, NoMotionCriterion):
        return _no_motion(criterion, recording, limit)
    if isinstance(criterion, HoldBandCriterion):
        return _hold_band(criterion, recording, limit)
    if isinstance(criterion, NoOverlapCriterion):
        return _no_overlap(criterion, recording, limit)
    raise _UnevaluableError(f"unknown criterion {criterion!r}")


def _number(value: Any, what: str) -> float:
    if isinstance(value, OpenValue):
        raise _UnevaluableError(f"{what} {value} is unresolved")
    if isinstance(value, Quantity):
        return value.value
    if isinstance(value, float):
        return value
    raise _UnevaluableError(f"{what} {value!r} is not a number")


def _bounds(window: Window | None) -> tuple[float | None, float | None]:
    if window is None:
        return None, None
    start: float | None = None
    end: float | None = None
    if window.start is not None:
        start = _number(window.start, "window start")
    if window.end is not None:
        end = _number(window.end, "window end")
    return start, end


def _windowed(series: Series, window: Window | None) -> tuple[list[float], list[float]]:
    start, end = _bounds(window)
    indices = window_indices(series.times, start, end)
    if len(indices) == 0:
        raise _UnevaluableError("no samples in the window")
    times = [series.times[index] for index in indices]
    values = [series.values[index] for index in indices]
    for time, value in zip(times, values, strict=True):
        if math.isnan(value):
            raise _UnevaluableError(f"not evaluated: the sample at {time:.12g} s is not a number")
    return times, values


def _series(reference: str, recording: RecordView) -> Series:
    kind, _, rest = reference.partition(":")
    if kind == "count":
        source, _, name = rest.partition(".")
        times = list(recording.times())
        occurrences = _occurrences(f"{source}:{name}", recording)
        values: list[float] = []
        seen = 0
        for time in times:
            while seen < len(occurrences) and occurrences[seen] <= time:
                seen += 1
            values.append(float(seen))
        return Series(tuple(times), tuple(values), "")
    if kind == "fault":
        return _fault_series(rest, recording)
    if kind == "rail":
        name, _, field = rest.partition(".")
        if field == "":
            field = "on"
        return recording.series(f"signal:{name}.{field}")
    return recording.series(reference)


def _fault_changes(recording: RecordView) -> list[tuple[float, str]]:
    """The controller's reported fault each time it changed (ruling 30): `controller_fault` events, time order."""
    changes = [(item.time, item.detail) for item in recording.events() if item.kind == FAULT_KIND]
    return sorted(changes, key=lambda change: change[0])


def _fault_series(name: str, recording: RecordView) -> Series:
    """`fault:<name>` as a quantity: 1 at each sample while the controller's reported fault is `name`, else 0; the
    reported fault at a sample is the last change at or before it (none recorded before the first change)."""
    changes = _fault_changes(recording)
    times = list(recording.times())
    values: list[float] = []
    seen = 0
    current = ""
    for time in times:
        while seen < len(changes) and changes[seen][0] <= time:
            current = changes[seen][1]
            seen += 1
        if current == name:
            values.append(1.0)
        else:
            values.append(0.0)
    return Series(tuple(times), tuple(values), "")


def _occurrences(event: str, recording: RecordView) -> list[float]:
    """Times of `message:<name>` (an operator message event), `event:<name>` (a recorded event of kind `name`, such
    as a firmware log event), `fault:<name>` (each change of the controller's reported fault to `name`, ruling 30)
    or `state:<name>` (each entry into the state)."""
    kind, _, name = event.partition(":")
    if kind == "message":
        return sorted(item.time for item in recording.events() if item.kind == MESSAGE_KIND and item.detail == name)
    if kind == "event":
        return sorted(item.time for item in recording.events() if item.kind == name)
    if kind == "fault":
        return [time for time, detail in _fault_changes(recording) if detail == name]
    times = recording.times()
    states = recording.controller_states()
    entries: list[float] = []
    for index, state in enumerate(states):
        if state == name and (index == 0 or states[index - 1] != name):
            entries.append(times[index])
    return entries


def _value(criterion: ValueCriterion, recording: RecordView, limit: str) -> CriterionResult:
    series = _series(criterion.quantity, recording)
    times, values = _windowed(series, criterion.window)
    measured, worst = statistic(criterion.statistic, times, values)
    unit = series.unit
    if criterion.statistic in ("period", "period_about_mean"):
        unit = "s"
    if criterion.statistic == "frequency_about_mean":
        unit = "Hz"
    if criterion.comparison == "within":
        target = _number(criterion.target, "target")
        if criterion.relative_limit is not None:
            tolerance = _number(criterion.relative_limit, "relative_limit") * abs(target)
        else:
            tolerance = _number(criterion.limit, "limit")
        passed = within(measured, target, tolerance)
    else:
        bound = _number(criterion.limit, "limit")
        if criterion.quantity.startswith(f"{RATED_LOAD_KIND}:"):
            bound = _rated_bound(criterion.comparison, bound)
        passed = compare(measured, criterion.comparison, bound)
    return CriterionResult(criterion.name, _status(passed), limit, measured, unit, worst)


def _rated_bound(comparison: str, limit: float) -> float:
    """The limit of a rated load with the rounding the rating check allows its own flag (INT-039), so that a load of
    exactly the limit is at most and at least the limit whatever holds the payload; a strict comparison stays strict."""
    if comparison == "at_most":
        return limit * (1.0 + ROUND_OFF)
    if comparison == "at_least":
        return limit * (1.0 - ROUND_OFF)
    return limit


def _status(passed: bool) -> CriterionStatus:
    if passed:
        return "pass"
    return "fail"


def _in_window(times: Sequence[float], window: Window | None) -> list[float]:
    start, end = _bounds(window)
    return [times[index] for index in window_indices(times, start, end)]


def _event(criterion: EventCriterion, recording: RecordView, limit: str) -> CriterionResult:
    found = _in_window(_occurrences(criterion.event, recording), criterion.window)
    worst: float | None = None
    if len(found) > 0:
        worst = found[0]
    passed = len(found) == 0
    if criterion.expect == "present":
        passed = len(found) > 0
    return CriterionResult(criterion.name, _status(passed), limit, float(len(found)), "", worst)


def _interval(criterion: IntervalCriterion, recording: RecordView, limit: str) -> CriterionResult:
    starts = _occurrences(criterion.start_event, recording)
    if len(starts) == 0:
        raise _UnevaluableError(f"start event {criterion.start_event} never recorded")
    every_end = _occurrences(criterion.end_event, recording)
    if len(every_end) == 0:
        raise _UnevaluableError(f"end event {criterion.end_event} never recorded")
    ends = [time for time in every_end if time >= starts[0]]
    if len(ends) == 0:
        raise _UnevaluableError(
            f"end event {criterion.end_event} recorded only before the first start event {criterion.start_event} "
            f"at {starts[0]:.12g} s"
        )
    measured = ends[0] - starts[0]
    passed = compare(measured, criterion.comparison, _number(criterion.limit, "limit"))
    return CriterionResult(criterion.name, _status(passed), limit, measured, "s", ends[0])


def _no_overlap(criterion: NoOverlapCriterion, recording: RecordView, limit: str) -> CriterionResult:
    """Start and end events whose detail is the actuator, in time order (record order within one time): a start while
    another is open is an overlap; with `closed`, each start still open when the run ends is one too. Measured is the
    count of violations, worst time the first of them. No start at all, or an end with no open start, is
    unevaluable: the pairing the criterion rests on is not there."""
    start = criterion.start_event.partition(":")[2]
    end = criterion.end_event.partition(":")[2]
    ordered = sorted(
        (item.time, index, item.kind)
        for index, item in enumerate(recording.events())
        if item.detail == criterion.actuator and item.kind in (start, end)
    )
    if not any(kind == start for _, _, kind in ordered):
        raise _UnevaluableError(f"start event {criterion.start_event} never recorded on {criterion.actuator}")
    open_starts = 0
    violations = 0
    worst: float | None = None
    for time, _, kind in ordered:
        if kind == start:
            if open_starts > 0:
                violations += 1
                if worst is None:
                    worst = time
            open_starts += 1
        else:
            if open_starts == 0:
                raise _UnevaluableError(
                    f"end event {criterion.end_event} on {criterion.actuator} at {time:.12g} s has no open start "
                    f"event {criterion.start_event}"
                )
            open_starts -= 1
    if criterion.closed and open_starts > 0:
        violations += open_starts
        if worst is None:
            times = recording.times()
            if len(times) > 0:
                worst = times[-1]
    return CriterionResult(criterion.name, _status(violations == 0), limit, float(violations), "", worst)


def _settle(criterion: SettleCriterion, recording: RecordView, limit: str) -> CriterionResult:
    """Settle time: from the window's first sample to the first sample after which every sample stays within
    `band` of the target (the window's final value when the case gives none)."""
    times, values = _windowed(_series(criterion.quantity, recording), criterion.window)
    target = values[-1]
    if criterion.target is not None:
        target = _number(criterion.target, "target")
    band = _number(criterion.band, "band")
    last_out = -1
    for index, value in enumerate(values):
        if not within(value, target, band):
            last_out = index
    if last_out == len(values) - 1:
        measured = times[-1] - times[0]
        return CriterionResult(criterion.name, "fail", limit, measured, "s", times[-1], "did not settle in the window")
    worst = times[0]
    if last_out >= 0:
        worst = times[last_out]
    measured = times[last_out + 1] - times[0]
    passed = compare(measured, criterion.comparison, _number(criterion.limit, "limit"))
    return CriterionResult(criterion.name, _status(passed), limit, measured, "s", worst)


def _no_motion(criterion: NoMotionCriterion, recording: RecordView, limit: str) -> CriterionResult:
    """Motion: the largest excursion of any listed actuator's position from its first sample in the window."""
    threshold = _number(criterion.threshold, "threshold")
    measured = 0.0
    worst: float | None = None
    unit = ""
    for actuator in criterion.actuators:
        series = recording.series(f"actuator:{actuator}.position")
        times, values = _windowed(series, criterion.window)
        for time, value in zip(times, values, strict=True):
            excursion = abs(value - values[0])
            if worst is None or excursion > measured:
                measured = excursion
                worst = time
                unit = series.unit
    return CriterionResult(criterion.name, _status(measured <= threshold), limit, measured, unit, worst)


def _hold_band(criterion: HoldBandCriterion, recording: RecordView, limit: str) -> CriterionResult:
    """The largest excursion of any listed joint's position from its first sample in the window, against the band."""
    band = _number(criterion.band, "band")
    measured = 0.0
    worst: float | None = None
    unit = ""
    for joint in criterion.joints:
        series = recording.series(f"joint:{joint}.position")
        times, values = _windowed(series, criterion.window)
        for time, value in zip(times, values, strict=True):
            excursion = abs(value - values[0])
            if worst is None or excursion > measured:
                measured = excursion
                worst = time
                unit = series.unit
    return CriterionResult(criterion.name, _status(measured <= band), limit, measured, unit, worst)


# ===== Suite, baseline and report =======================================


def suite_baseline(suite: SuiteScore) -> Baseline:
    """The suite's scoring summary in the baseline format (SCO-011), from its nominal runs (sweep runs are reported
    side by side, not baselined)."""
    entries: list[Entry] = []
    for case in suite.cases:
        if case.sweep is not None or case.variation is not None:
            continue
        for result in case.criteria:
            entries.append(_entry(case, result))
    if len(entries) == 0:
        raise ScoringError(f"suite {suite.name!r} has no criteria to baseline")
    ordered = sorted(entries, key=entry_key)
    return Baseline.model_validate({"design": suite.design.model_dump(), "suite": suite.name, "entries": ordered})


def _entry(case: CaseScore, result: CriterionResult) -> Entry:
    data: dict[str, Any] = {"case": case.case_id, "criterion": result.name, "limit": result.limit}
    if not case.ran:
        data["status"] = "not_run"
        return Entry.model_validate(data)
    if case.run is None:
        raise ScoringError(f"{case.case_id}: a baseline needs the run's archive identity")
    data["run"] = case.run
    data["status"] = result.status
    if result.status == "error" or result.measured_text() is None:
        data["status"] = "error"
        return Entry.model_validate(data)
    data["measured"] = result.measured_text()
    if result.worst_time is not None:
        data["worst_time"] = f"{result.worst_time:.12g} s"
    return Entry.model_validate(data)


def regression_diff(
    suite: SuiteScore, baseline: Baseline, held: Mapping[str, FileDigests] | None = None
) -> BaselineDiff:
    """The suite's results against its regression baseline (SCO-009, SCO-010): newly passing, newly failing,
    unchanged, missing, added, per case and criterion; `held` as `diff_baselines` takes it."""
    return diff_baselines(baseline, suite_baseline(suite), held)


_DIFF_SECTIONS = ("newly passing", "newly failing", "unchanged", "missing", "added")


def diff_sections(diff: BaselineDiff) -> tuple[tuple[str, tuple[Change, ...]], ...]:
    """The diff's groups in report order: what changed first (SCO-010)."""
    groups = (diff.newly_passing, diff.newly_failing, diff.unchanged, diff.missing, diff.added)
    return tuple(zip(_DIFF_SECTIONS, groups, strict=True))


def values_text(values: str | None) -> str:
    """What follows a line of the diff, in the terminal and in Markdown, for a value that moved (SCO-010)."""
    if values is None:
        return ""
    return f": {values}"


def _status_word(status: str | None) -> str:
    if status is None:
        return "absent"
    return status


def report_markdown(suite: SuiteScore, diff: BaselineDiff | None) -> str:
    """The pass/fail report as a self-contained Markdown document (SCO-012): verdict, design and version, per run its
    identity with the archive's git blob hashes, a table of criteria, the approximation lines and the end reason,
    then the regression diff. Deterministic text (SCO-016)."""
    counts = {"pass": 0, "fail": 0, "error": 0}
    for case in suite.cases:
        counts[case.status] += 1
    lines = [
        f"# Suite {suite.name}: {suite.status.upper()}",
        "",
        f"- Design: {suite.design.name} {suite.design.version}",
        f"- Runs: {len(suite.cases)}: {counts['pass']} passed, {counts['fail']} failed, {counts['error']} errored",
    ]
    for case in suite.cases:
        lines.append("")
        lines.extend(_case_markdown(case))
    lines.append("")
    lines.append("## Regression diff")
    lines.append("")
    if diff is None:
        lines.append("No baseline diff for this run.")
    else:
        for title, changes in diff_sections(diff):
            lines.append(f"### {title.capitalize()} ({len(changes)})")
            lines.append("")
            if len(changes) == 0:
                lines.append("None.")
            for change in changes:
                lines.append(
                    f"- {change.case} / {change.criterion}: {_status_word(change.old)} -> {_status_word(change.new)}"
                    f"{values_text(change.values)}"
                )
                if change.files is not None:
                    lines.append(f"  - {change.case}: {change.files}")
            lines.append("")
        lines.pop()
    return "\n".join(lines) + "\n"


NOT_JUDGED = "not judged: the run ended in the error above"


def _not_judged(case: CaseScore, result: CriterionResult) -> bool:
    """Whether the criterion's cause is the run's error, which the case's error line gives (SCO-008)."""
    return case.error is not None and result.note == f"{RUN_ERROR}{case.error}"


def _cell_text(text: str) -> str:
    return text.replace("|", "\\|").replace("\n", " ")


ALWAYS_SO = "so in every run of a machine with these parts:"
IN_FULL = (
    "these lines in full, with formulas: the archive's attribute `meta_approximations`, the notes it holds: "
    "`meta_notes`; those of a sensor or amplifier, and what happened when, a fault or a stall: `mechsim replay` "
    "(designs/GUIDE.md)"
)


def _approximation_text(case: CaseScore, prefix: str, head: str, nested: str) -> list[str]:
    """The run's approximation lines in their plain texts (SCO-013), what is so in every run last under one heading,
    then where the details are; a line that has its detail alone as that."""
    printed = report_lines(case.approximations)
    lines = [f"{prefix}{line.text}" for line in printed if not line.always]
    always = [f"{nested}{line.text}" for line in printed if line.always]
    if len(always) > 0:
        lines.extend([f"{head}{ALWAYS_SO}", *always])
    if any(line.plain for line in printed):
        lines.append(f"{head}{IN_FULL}")
    return lines


def _case_markdown(case: CaseScore) -> list[str]:
    mode = "none"
    if case.controller_mode is not None:
        mode = case.controller_mode
    title = _title(f"## Case {case.case_id}", case)
    lines = [
        f"{title}: {case.status.upper()}",
        "",
        f"- Seed {case.seed}, design {case.design.name} {case.design.version}, controller mode {mode}",
    ]
    if case.run is not None:
        files = ""
        if case.run.design_files_hash is not None:
            files = f"design's files `{case.run.design_files_hash}`, "
        lines.append(
            f"- Run {case.run.run_id}: design blob `{case.run.design_hash}`, {files}case blob `{case.run.case_hash}`, "
            f"archive sha256 `{case.run.archive_sha256}`"
        )
    else:
        lines.append("- Run: no archive")
    if case.ran and case.end_time is not None:
        lines.append(f"- Ended: {case.end_reason} at {case.end_time:.12g} s")
    elif case.end_reason == "run_error":
        lines.append("- Ended: run_error, no recording")
    else:
        lines.append("- Not run")
    if case.error is not None:
        lines.append(f"- Error: {_cell_text(case.error)}")
    for line in case.notes:
        lines.append(f"- Note: {_cell_text(note_text(line))}")
    lines.extend(_approximation_text(case, "- Approximation: ", "- ", "  - "))
    for line in case.crossings:
        lines.append(f"- Integrity crossing: {line}")
    if len(case.criteria) == 0:
        return lines
    lines.extend(["", "| Criterion | Status | Measured | Limit | Worst at | Note |", "|---|---|---|---|---|---|"])
    for result in case.criteria:
        measured = result.printed_text()
        if measured is None:
            measured = "n/a"
        worst = ""
        if result.worst_time is not None:
            worst = f"{result.worst_time:.12g} s"
        note = ""
        if not case.ran:
            note = "not run"
        elif _not_judged(case, result):
            note = NOT_JUDGED
        elif result.note is not None:
            note = result.note
        cells = [result.name, result.status, measured, result.limit, worst, note]
        lines.append("| " + " | ".join(_cell_text(cell) for cell in cells) + " |")
    return lines


def report_text(suite: SuiteScore) -> str:
    """The plain-text pass/fail report: suite verdict, then per run the identity and every criterion (SCO-008,
    SCO-013); sweep runs of a case side by side per sweep value (SCO-018). Deterministic (SCO-016)."""
    counts = {"pass": 0, "fail": 0, "error": 0}
    for case in suite.cases:
        counts[case.status] += 1
    lines = [
        f"Suite {suite.name} ({suite.design.name} {suite.design.version}): {suite.status.upper()}",
        f"{len(suite.cases)} runs: {counts['pass']} passed, {counts['fail']} failed, {counts['error']} errored",
    ]
    for case in suite.cases:
        lines.append("")
        lines.extend(_case_lines(case))
    lines.extend(_sweep_tables(suite.cases))
    lines.extend(_variation_tables(suite.cases))
    return "\n".join(lines) + "\n"


def _case_lines(case: CaseScore) -> list[str]:
    mode = "none"
    if case.controller_mode is not None:
        mode = case.controller_mode
    title = _title(f"Case {case.case_id}", case)
    lines = [
        f"{title}: {case.status.upper()}",
        f"  seed {case.seed}, design {case.design.name} {case.design.version}, controller mode {mode}",
    ]
    if case.ran and case.end_time is not None:
        lines.append(f"  ended: {case.end_reason} at {case.end_time:.12g} s")
    elif case.end_reason == "run_error":
        lines.append("  ended: run_error, no recording")
    else:
        lines.append("  not run")
    if case.error is not None:
        first = "  error: "
        lines.append(first + case.error.replace("\n", "\n" + " " * len(first)))
    for line in case.notes:
        lines.append(f"  note: {note_text(line)}")
    lines.extend(_approximation_text(case, "  approximation: ", "  ", "    "))
    for line in case.crossings:
        lines.append(f"  integrity crossing: {line}")
    for result in case.criteria:
        if not case.ran:
            lines.append(f"  {result.status:<5} {result.name}: not run")
            continue
        if _not_judged(case, result):
            lines.append(f"  {result.status:<5} {result.name}: {NOT_JUDGED}")
            continue
        measured = result.printed_text()
        if measured is None:
            measured = "n/a"
        line = f"  {result.status:<5} {result.name}: measured {measured}; limit {result.limit}"
        if result.worst_time is not None:
            line = f"{line}; worst at {result.worst_time:.12g} s"
        if result.note is not None:
            line = f"{line} ({result.note})"
        lines.append(line)
    return lines


def _sweep_tables(cases: Sequence[CaseScore]) -> list[str]:
    groups: dict[tuple[str, str], list[CaseScore]] = {}
    for case in cases:
        if case.sweep is not None:
            groups.setdefault((case.case_id, case.sweep[0]), []).append(case)
    lines: list[str] = []
    for (case_id, parameter), runs in groups.items():
        lines.append("")
        lines.append(f"Sweep {case_id} over {parameter}")
        lines.append("| criterion | " + " | ".join(run.sweep[1] for run in runs if run.sweep is not None) + " |")
        lines.append("|---" * (len(runs) + 1) + "|")
        names = [result.name for result in runs[0].criteria]
        for name in names:
            cells: list[str] = []
            for run in runs:
                cells.append(_cell(run, name))
            lines.append(f"| {name} | " + " | ".join(cells) + " |")
    return lines


def _cell(run: CaseScore, name: str) -> str:
    for result in run.criteria:
        if result.name == name:
            measured = result.printed_text()
            if measured is None:
                return result.status
            return f"{measured} ({result.status})"
    return "n/a"


def _title(title: str, case: CaseScore) -> str:
    if case.sweep is not None:
        return f"{title} [{case.sweep[0]} = {case.sweep[1]}]"
    if case.variation is not None:
        drawn = ", ".join(f"{parameter} = {value}" for parameter, value in case.variation)
        return f"{title} [variation seed {case.seed}: {drawn}]"
    return title


def _variation_tables(cases: Sequence[CaseScore]) -> list[str]:
    """Seeded variation runs of a case side by side, one column per variation seed (SCO-019)."""
    groups: dict[str, list[CaseScore]] = {}
    for case in cases:
        if case.variation is not None:
            groups.setdefault(case.case_id, []).append(case)
    lines: list[str] = []
    for case_id, runs in groups.items():
        lines.append("")
        lines.append(f"Variations of {case_id}")
        lines.append("| criterion | " + " | ".join(f"seed {run.seed}" for run in runs) + " |")
        lines.append("|---" * (len(runs) + 1) + "|")
        parameters: list[str] = []
        for run in runs:
            for parameter, _ in run.variation or ():
                if parameter not in parameters:
                    parameters.append(parameter)
        for parameter in parameters:
            cells = [dict(run.variation or ()).get(parameter, "n/a") for run in runs]
            lines.append(f"| {parameter} | " + " | ".join(cells) + " |")
        for name in [result.name for result in runs[0].criteria]:
            lines.append(f"| {name} | " + " | ".join(_cell(run, name) for run in runs) + " |")
    return lines
