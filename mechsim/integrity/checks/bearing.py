"""Bearing life (INT-013): each declared bearing's ISO 281 basic rating life from its joint's recorded reaction and
coordinate, and its ISO 76 static safety factor.

Load sharing, the rule of `docs/spec/int.md` ("Bearing life"): the joint's free components are removed at the joint
origin first (a prismatic joint's force along its axis is travel; a revolute joint's moment about its axis is the
drive's), then the rest of the reaction is moved to the bearings' centroid (M_c = M - c x F) and shared. The bearings
on one joint are points on a rigid plate held by equal springs, each spring resisting only normal to the joint's free
direction (P the projection normal to a prismatic axis, I on a revolute joint). With G_i = [I, -[p_i]x] for the
bearing at p_i about the centroid, the plate's displacement x = (delta, theta) solves A x = w, A = sum G_i^T P G_i,
w = (F, M_c), and bearing i carries f_i = P G_i x. A is singular for one bearing (no moment stiffness) or bearings on
one line (none about the line): the pseudo-inverse shares what the springs can carry and the rest (the moment the
bearings would carry as points cannot) is reported in a note, never added to a bearing's load. No preload, no bearing
compliance difference, no clearance.

Equivalent load (ISO 281): a part with a factor table (radial ball bearing) takes e, X, Y at f0 Fa / C0r, linear
between the table's rows and held at its end rows outside them, and P = Fr at Fa / Fr <= e, else X Fr + Y Fa; a part
without one P = Fr + Y Fa with its scalar Y, and with Y = 0 a bearing carrying an axial share is flagged
`axial_load_not_counted` (the life is not conservative).
"""

from __future__ import annotations

import math

import numpy as np
from pydantic import Field

from mechsim.integrity.plugin import (
    BearingPart,
    BearingSet,
    CheckResult,
    CheckRow,
    FloatArray,
    IntegrityCheck,
    IntegrityError,
    RunInputs,
    Spread,
)
from mechsim.schema_base import StrictModel

LIFE_FLAG = "bearing_life_below_minimum"
STATIC_FLAG = "bearing_static_safety_below_minimum"
NOT_EVALUATED = "bearing_life_not_evaluated"
STATIC_NOT_EVALUATED = "bearing_static_load_not_evaluated"
AXIAL_FLAG = "axial_load_not_counted"
MILLION = 1.0e6
# Coolen Bearings' guideline table of the static safety factor s0 (the SKF-style table the ISO 76 s0 = C0 / P0 is
# judged by): continuous motion, high certainty of the load level (gravity loading, no vibration), some permanent
# deformation acceptable: 1 for ball bearings, 1.5 for roller bearings (docs/spec/int.md, "Bearing life").
DEFAULT_STATIC_SAFETY_BALL = 1.0
DEFAULT_STATIC_SAFETY_ROLLER = 1.5
RESIDUAL_TOLERANCE = 1.0e-9


class BearingParameters(StrictModel):
    minimum_static_safety: float | None = Field(
        default=None,
        gt=0.0,
        description=(
            "Least static safety factor s0 = C0 / max P (ISO 76); absent: 1 for ball parts, 1.5 for roller parts "
            "(normal operation)."
        ),
    )
    minimum_repetitions: float | None = Field(
        default=None, gt=0.0, description="Least life in repetitions of the test case; absent: not judged."
    )


def _cross_matrix(vector: FloatArray) -> FloatArray:
    x, y, z = (float(value) for value in vector)
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64)


def shares(bearings: BearingSet) -> tuple[tuple[FloatArray, ...], FloatArray]:
    """Each bearing's force (rows, 3) in the child frame by the rigid-plate rule, and the unshared part of the load
    (rows, 6): (force, moment about the centroid) the springs cannot carry."""
    axis = np.asarray(bearings.axis, dtype=np.float64)
    positions = np.asarray(bearings.positions, dtype=np.float64)
    centroid = positions.mean(axis=0)
    relative = positions - centroid
    force = np.asarray(bearings.force, dtype=np.float64)
    moment = np.asarray(bearings.moment, dtype=np.float64)
    projection = np.eye(3)
    if bearings.joint_type == "prismatic":
        projection = np.eye(3) - np.outer(axis, axis)
        force = force @ projection
    else:
        moment = moment - np.outer(moment @ axis, axis)
    moment = moment - np.cross(centroid, force)
    maps = [projection @ np.hstack((np.eye(3), -_cross_matrix(point))) for point in relative]
    stiffness = np.zeros((6, 6))
    for point, carried in zip(relative, maps, strict=True):
        stiffness += np.hstack((np.eye(3), -_cross_matrix(point))).T @ carried
    load = np.hstack((force, moment))
    inverse = np.linalg.pinv(stiffness, rcond=1.0e-12, hermitian=True)
    displacement = load @ inverse.T
    residual: FloatArray = load - displacement @ stiffness.T
    forces = tuple(np.asarray(displacement @ carried.T, dtype=np.float64) for carried in maps)
    return forces, residual


def axial_loads(force: FloatArray, axis: FloatArray) -> FloatArray:
    """abs(axial share) Fa per sample along the bearing's rotation axis."""
    axial: FloatArray = np.abs(force @ axis)
    return axial


def equivalent_loads(force: FloatArray, axis: FloatArray, part: BearingPart) -> FloatArray:
    """ISO 281 dynamic equivalent load per sample: from the part's factor table (P = Fr at Fa / Fr <= e, else
    X Fr + Y Fa, e, X, Y at f0 Fa / C0r), else Fr + Y Fa with the part's scalar Y (X = 1)."""
    signed = force @ axis
    radial = np.linalg.norm(force - np.outer(signed, axis), axis=1)
    axial = np.abs(signed)
    if len(part.load_factors) == 0:
        plain: FloatArray = radial + part.axial_factor * axial
        return plain
    table = np.asarray(part.load_factors, dtype=np.float64)
    ratio = part.static_factor * axial / part.static_rating
    limit = np.interp(ratio, table[:, 0], table[:, 1])
    x = np.interp(ratio, table[:, 0], table[:, 2])
    y = np.interp(ratio, table[:, 0], table[:, 3])
    loads: FloatArray = np.where(axial <= limit * radial, radial, x * radial + y * axial)
    return loads


def static_loads(force: FloatArray, axis: FloatArray, part: BearingPart) -> FloatArray:
    """ISO 76 static equivalent load per sample: P0 = max(Fr, X0 Fr + Y0 Fa) with the part's static factors, else
    Fr + Y Fa with its scalar Y."""
    signed = force @ axis
    radial = np.linalg.norm(force - np.outer(signed, axis), axis=1)
    axial = np.abs(signed)
    if part.static_radial_factor > 0.0 or part.static_axial_factor > 0.0:
        combined: FloatArray = np.maximum(radial, part.static_radial_factor * radial + part.static_axial_factor * axial)
        return combined
    plain: FloatArray = radial + part.axial_factor * axial
    return plain


def motion(bearings: BearingSet, index: int) -> FloatArray:
    """Revolutions (or, for a guide rated in distance, metres of travel) in each sample: 0 at the first."""
    part = bearings.parts[index]
    coordinate = np.asarray(bearings.coordinate, dtype=np.float64)
    if not np.all(np.isfinite(coordinate)):
        raise IntegrityError(f"bearing {bearings.names[index]!r}: non-finite coordinate of joint {bearings.joint!r}")
    step = np.zeros(coordinate.shape[0])
    if coordinate.shape[0] > 1:
        step[1:] = np.abs(np.diff(coordinate))
    if bearings.joint_type == "revolute":
        if part.rating_distance > 0.0:
            raise IntegrityError(
                f"bearing {bearings.names[index]!r} on revolute joint {bearings.joint!r}: part {part.name!r} is rated "
                "in distance, not revolutions (INT-013)"
            )
        result: FloatArray = step / (2.0 * math.pi) * bearings.turns[index]
        return result
    if part.rating_distance > 0.0:
        return step
    if part.rolling_diameter is None:
        raise IntegrityError(
            f"bearing {bearings.names[index]!r} on prismatic joint {bearings.joint!r}: part {part.name!r} gives no "
            "rolling diameter (INT-013)"
        )
    rolled: FloatArray = step / (math.pi * part.rolling_diameter)
    return rolled


def equivalent_load(loads: FloatArray, steps: FloatArray, exponent: float) -> float | None:
    """ISO 281 variable load: (sum P_k^p dN_k / sum dN_k)^(1/p); None when the bearing never moves."""
    total = float(np.sum(steps))
    if total <= 0.0:
        return None
    return float((float(np.sum(loads**exponent * steps)) / total) ** (1.0 / exponent))


def rating_life(part: BearingPart, load: float) -> float:
    """L10 = (C / P)^p million revolutions, or times the rated distance (m) for a guide rated in distance."""
    unit = MILLION
    if part.rating_distance > 0.0:
        unit = part.rating_distance
    if load <= 0.0:
        return math.inf
    return float((part.dynamic_rating / load) ** part.exponent() * unit)


def residual_note(bearings: BearingSet, residual: FloatArray) -> str | None:
    if residual.shape[0] == 0:
        return None
    size = float(np.max(np.linalg.norm(residual, axis=1)))
    scale = float(np.max(np.linalg.norm(np.hstack((bearings.force, bearings.moment)), axis=1)))
    if size <= RESIDUAL_TOLERANCE * max(scale, 1.0):
        return None
    moment = float(np.max(np.linalg.norm(residual[:, 3:], axis=1)))
    return (
        f"bearings on joint {bearings.joint!r}: up to {moment!r} N m of the reaction moment is not shared as bearing "
        "load (one bearing, or bearings on one line, carry no moment as points; INT-013)"
    )


class Bearing(IntegrityCheck):
    name = "bearing"
    parameters = BearingParameters

    def evaluate(self, inputs: RunInputs, parameters: StrictModel, tier: int) -> CheckResult:
        self.check_tier(tier)
        assert isinstance(parameters, BearingParameters)
        rows: list[CheckRow] = []
        notes: list[str] = []
        times = inputs.times
        for bearings in inputs.bearings:
            forces, residual = shares(bearings)
            note = residual_note(bearings, residual)
            if note is not None:
                notes.append(note)
            for index, name in enumerate(bearings.names):
                part = bearings.parts[index]
                axis = np.asarray(bearings.axes[index], dtype=np.float64)
                share = forces[index] * inputs.load_factor
                if not np.all(np.isfinite(share)):
                    raise IntegrityError(f"bearing {name!r} on joint {bearings.joint!r}: non-finite load (INT-013)")
                loads = equivalent_loads(share, axis, part)
                counted = len(part.load_factors) > 0 or part.axial_factor > 0.0
                axial = self._uncounted_axial(name, part, share, axis, notes, counted, "life")
                steps = motion(bearings, index)
                rows.append(self._life(name, part, loads, steps, times, parameters, notes, axial))
                counted = part.static_axial_factor > 0.0 or part.axial_factor > 0.0
                axial = self._uncounted_axial(name, part, share, axis, notes, counted, "static safety")
                static = static_loads(share, axis, part)
                rows.append(self._static(name, part, static, times, parameters, notes, axial))
        return CheckResult(self.name, tier, tuple(rows), notes=tuple(notes))

    @staticmethod
    def _uncounted_axial(
        name: str, part: BearingPart, share: FloatArray, axis: FloatArray, notes: list[str], counted: bool, what: str
    ) -> tuple[tuple[str, float], ...]:
        """The peak axial share as detail when the part counts none of it on this side (dynamic: no table and Y 0;
        static: no Y0 and Y 0), with its note."""
        if counted or share.shape[0] == 0:
            return ()
        peak = float(np.max(axial_loads(share, axis)))
        scale = float(np.max(np.linalg.norm(share, axis=1)))
        if peak <= RESIDUAL_TOLERANCE * scale:
            return ()
        notes.append(
            f"bearing {name!r}: up to {peak!r} N of axial load is not counted in the {what} (part {part.name!r}): "
            f"the {what} is not conservative (INT-013)"
        )
        return (("peak_axial_load", peak),)

    @staticmethod
    def _life(
        name: str,
        part: BearingPart,
        loads: FloatArray,
        steps: FloatArray,
        times: FloatArray,
        parameters: BearingParameters,
        notes: list[str],
        axial: tuple[tuple[str, float], ...],
    ) -> CheckRow:
        exponent = part.exponent()
        load = equivalent_load(loads, steps, exponent)
        travel = float(np.sum(steps))
        detail_base: tuple[tuple[str, float], ...] = (
            ("dynamic_load_rating", part.dynamic_rating),
            ("exponent", exponent),
            ("rating_distance", part.rating_distance),
            ("run_motion", travel),
            *axial,
        )
        marks: tuple[str, ...] = ()
        if len(axial) > 0:
            marks = (AXIAL_FLAG,)
        limit: float | None = None
        if load is None:
            notes.append(f"bearing {name!r}: life not evaluated, the bearing does not move in the run (INT-013)")
            return CheckRow(name, "bearing_life", math.nan, 0.0, 1, limit, None, (NOT_EVALUATED, *marks), detail_base)
        life = rating_life(part, load)
        repetitions = life / travel
        if parameters.minimum_repetitions is not None:
            limit = parameters.minimum_repetitions * travel
        flags: tuple[str, ...] = marks
        if parameters.minimum_repetitions is not None and repetitions < parameters.minimum_repetitions:
            flags = (LIFE_FLAG, *marks)
        start = 0.0
        if times.size > 0:
            start = float(times[0])
        detail = (*detail_base, ("equivalent_load", load), ("repetitions", repetitions))
        return CheckRow(
            name, "bearing_life", life, start, 1, limit, Spread(repetitions, repetitions, repetitions), flags, detail
        )

    @staticmethod
    def _static(
        name: str,
        part: BearingPart,
        loads: FloatArray,
        times: FloatArray,
        parameters: BearingParameters,
        notes: list[str],
        axial: tuple[tuple[str, float], ...],
    ) -> CheckRow:
        minimum = DEFAULT_STATIC_SAFETY_BALL
        if part.roller:
            minimum = DEFAULT_STATIC_SAFETY_ROLLER
        if parameters.minimum_static_safety is not None:
            minimum = parameters.minimum_static_safety
        detail = (
            ("static_load_rating", part.static_rating),
            ("minimum_static_safety", minimum),
            *axial,
        )
        marks: tuple[str, ...] = ()
        if len(axial) > 0:
            marks = (AXIAL_FLAG,)
        if loads.size == 0:
            notes.append(f"bearing {name!r}: static load not evaluated, the run has no samples (INT-013)")
            return CheckRow(
                name, "bearing_static_load", math.nan, 0.0, 1, part.static_rating, None, (STATIC_NOT_EVALUATED,), detail
            )
        index = int(np.argmax(loads))
        value = float(loads[index])
        ratio = math.inf
        if value > 0.0:
            ratio = part.static_rating / value
        flags: tuple[str, ...] = marks
        if ratio < minimum:
            flags = (STATIC_FLAG, *marks)
        return CheckRow(
            name,
            "bearing_static_load",
            value,
            float(times[index]),
            1,
            part.static_rating,
            Spread(ratio, ratio, ratio),
            flags,
            detail,
        )


CHECK = Bearing
