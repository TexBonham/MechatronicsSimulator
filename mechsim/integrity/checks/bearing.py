"""Bearing life (INT-013): each declared bearing's ISO 281 basic rating life from its joint's recorded reaction and
coordinate, and its ISO 76 static safety factor.

Load sharing, the rule of `docs/spec/int.md` ("Bearing life"): the bearings on one joint are points on a rigid plate
held by equal springs, each spring resisting only normal to the joint's free direction (a prismatic joint's axis
carries no bearing load: travel; a revolute joint's springs resist in every direction and the moment about its axis
is the drive's). With G_i = [I, -[p_i]x] for the bearing at p_i about the bearings' centroid and P the projection
normal to a prismatic axis (I on a revolute joint), the plate's displacement x = (delta, theta) solves
A x = w, A = sum G_i^T P G_i, w = (F, M about the centroid) less the free components, and bearing i carries
f_i = P G_i x. A is singular for one bearing (no moment stiffness) or bearings on one line (none about the line): the
pseudo-inverse shares what the springs can carry and the rest (the moment the bearings would carry as points cannot)
is reported in a note, never added to a bearing's load. No preload, no bearing compliance difference, no clearance.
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
MILLION = 1.0e6
# Coolen Bearings' guideline table of the static safety factor s0 for ball bearings (the SKF-style table the ISO 76
# s0 = C0 / P0 is judged by): continuous motion, high certainty of the load level (gravity loading, no vibration),
# some permanent deformation acceptable: 1 (docs/spec/int.md, "Bearing life").
DEFAULT_STATIC_SAFETY = 1.0
RESIDUAL_TOLERANCE = 1.0e-9


class BearingParameters(StrictModel):
    minimum_static_safety: float = Field(
        default=DEFAULT_STATIC_SAFETY,
        gt=0.0,
        description="Least static safety factor s0 = C0 / max P (ISO 76; default 1, ball bearings, normal operation).",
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
    moment = np.asarray(bearings.moment, dtype=np.float64) - np.cross(centroid, force)
    projection = np.eye(3)
    if bearings.joint_type == "prismatic":
        projection = np.eye(3) - np.outer(axis, axis)
        force = force @ projection
    else:
        moment = moment - np.outer(moment @ axis, axis)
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


def equivalent_loads(force: FloatArray, axis: FloatArray, part: BearingPart) -> FloatArray:
    """P = |radial share| + Y |axial share| (X = 1), per sample, along the bearing's rotation axis."""
    axial = force @ axis
    radial = force - np.outer(axial, axis)
    loads: FloatArray = np.linalg.norm(radial, axis=1) + part.axial_factor * np.abs(axial)
    return loads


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
                loads = equivalent_loads(forces[index], axis, part) * inputs.load_factor
                if not np.all(np.isfinite(loads)):
                    raise IntegrityError(f"bearing {name!r} on joint {bearings.joint!r}: non-finite load (INT-013)")
                steps = motion(bearings, index)
                rows.append(self._life(name, part, loads, steps, times, parameters, notes))
                rows.append(self._static(name, part, loads, times, parameters))
        return CheckResult(self.name, tier, tuple(rows), notes=tuple(notes))

    @staticmethod
    def _life(
        name: str,
        part: BearingPart,
        loads: FloatArray,
        steps: FloatArray,
        times: FloatArray,
        parameters: BearingParameters,
        notes: list[str],
    ) -> CheckRow:
        exponent = part.exponent()
        load = equivalent_load(loads, steps, exponent)
        travel = float(np.sum(steps))
        detail_base: tuple[tuple[str, float], ...] = (
            ("dynamic_load_rating", part.dynamic_rating),
            ("exponent", exponent),
            ("rating_distance", part.rating_distance),
            ("run_motion", travel),
        )
        limit: float | None = None
        if load is None:
            notes.append(f"bearing {name!r}: life not evaluated, the bearing does not move in the run (INT-013)")
            return CheckRow(name, "bearing_life", math.nan, 0.0, 1, limit, None, (NOT_EVALUATED,), detail_base)
        life = rating_life(part, load)
        repetitions = life / travel
        if parameters.minimum_repetitions is not None:
            limit = parameters.minimum_repetitions * travel
        flags: tuple[str, ...] = ()
        if parameters.minimum_repetitions is not None and repetitions < parameters.minimum_repetitions:
            flags = (LIFE_FLAG,)
        start = 0.0
        if times.size > 0:
            start = float(times[0])
        detail = (*detail_base, ("equivalent_load", load), ("repetitions", repetitions))
        return CheckRow(
            name, "bearing_life", life, start, 1, limit, Spread(repetitions, repetitions, repetitions), flags, detail
        )

    @staticmethod
    def _static(
        name: str, part: BearingPart, loads: FloatArray, times: FloatArray, parameters: BearingParameters
    ) -> CheckRow:
        detail = (
            ("static_load_rating", part.static_rating),
            ("minimum_static_safety", parameters.minimum_static_safety),
        )
        if loads.size == 0:
            return CheckRow(name, "bearing_static_load", math.nan, 0.0, 1, part.static_rating, None, (), detail)
        index = int(np.argmax(loads))
        value = float(loads[index])
        ratio = math.inf
        if value > 0.0:
            ratio = part.static_rating / value
        flags: tuple[str, ...] = ()
        if ratio < parameters.minimum_static_safety:
            flags = (STATIC_FLAG,)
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
