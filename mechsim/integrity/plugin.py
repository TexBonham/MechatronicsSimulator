"""Integrity check plugin interface and the run inputs every check reads (INT-001, INT-003, ADR 0009).

A check is one class: `name`, the fidelity `tiers` it offers (INT-003: like component plugins; a higher tier adds rows
and never changes a lower tier's rows), its `parameters` model (its entry in `schemas/integrity.json`) and
`evaluate(inputs, parameters, tier) -> CheckResult`. "Tier" here is the fidelity tier of ADR 0009, not ADR 0010's
evaluation tier: every check in this package runs after the run, over the recording (round 5 ruling 5).

Member end-loads are in the member frame (round 5 ruling 24): x from the start to the end node, y and z the section's
principal axes. Each end's wrench is the load applied to the member at that end by what it attaches to, so the
internal axial force is -F_start.x at the start and +F_end.x at the end (tension positive).
"""

from __future__ import annotations

import copy
import math
from abc import ABC, abstractmethod
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Annotated, Any, ClassVar, Literal, Protocol

import numpy as np
from numpy.typing import NDArray
from pydantic import BeforeValidator, WithJsonSchema

from mechsim.schema_base import StrictModel
from mechsim.units import UnitError, parse_quantity

FloatArray = NDArray[np.float64]
BoolArray = NDArray[np.bool_]

QUANTITY_PATTERN = r"^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?(\s+\S.*)?$"


class IntegrityError(ValueError):
    """Integrity input that cannot be evaluated: missing material, unsupported member, bad configuration."""


def magnitude(vector: Sequence[float]) -> float:
    """abs(v) of a 3-vector. Not numpy's `linalg.norm`: a whole vector's norm is an OpenBLAS dot, whose kernel follows
    the CPU (INV-023); the norm along an axis of an array of rows is elementwise."""
    x, y, z = (float(value) for value in vector)
    return math.sqrt(x * x + y * y + z * z)


def _parser(dimension: str) -> Callable[[Any], float]:
    def _parse(value: Any) -> float:
        try:
            return parse_quantity(value, dimension)
        except UnitError as error:
            raise ValueError(str(error)) from error

    return _parse


_QUANTITY_SCHEMA = WithJsonSchema({"type": "string", "pattern": QUANTITY_PATTERN})
# Configuration quantities: a unit string in the file, the SI magnitude in the model (L5).
ForceQuantity = Annotated[float, BeforeValidator(_parser("[mass] * [length] / [time] ** 2")), _QUANTITY_SCHEMA]
TimeQuantity = Annotated[float, BeforeValidator(_parser("[time]")), _QUANTITY_SCHEMA]


class NoParameters(StrictModel):
    """A check without parameters."""


# ===== Material view ====================================================


class SpreadLike(Protocol):
    @property
    def min(self) -> float: ...

    @property
    def typ(self) -> float: ...

    @property
    def max(self) -> float: ...


StrengthKind = Literal["yield", "ultimate", "shear"]


class MaterialView(Protocol):
    """What a check reads from one material: `materials.database.IntegrityMaterialView` (MAT-021)."""

    def strength_spread(
        self,
        kind: StrengthKind,
        temperature: float,
        direction_body: Sequence[float] | None = None,
        process: Any = None,
    ) -> SpreadLike: ...

    def sn_curve(self) -> tuple[tuple[float, float], ...]: ...


@dataclass(frozen=True)
class Spread:
    min: float
    typ: float
    max: float

    @classmethod
    def of(cls, spread: SpreadLike) -> Spread:
        return cls(float(spread.min), float(spread.typ), float(spread.max))

    def over(self, denominator: float) -> Spread:
        """Each spread value divided by `denominator`: a safety factor from strengths and one stress."""
        if denominator <= 0.0:
            return Spread(math.inf, math.inf, math.inf)
        return Spread(self.min / denominator, self.typ / denominator, self.max / denominator)


# ===== Run inputs =======================================================


@dataclass(frozen=True)
class SectionProperties:
    """A member section about both principal axes (round 5 ruling 25): bending about y uses I_y and the fibre c_z,
    about z uses I_z and c_y. E in Pa, rho in kg/m^3, lengths in m."""

    area: float
    elastic_modulus: float
    density: float
    length: float
    i_y: float
    i_z: float
    c_y: float
    c_z: float
    single_axis: bool = False

    def i_min(self) -> float:
        return min(self.i_y, self.i_z)


@dataclass(frozen=True)
class Wrenches:
    """Per-sample end loads of one member, member frame: arrays of shape (rows, 3)."""

    start_force: FloatArray
    start_moment: FloatArray
    end_force: FloatArray
    end_moment: FloatArray

    def scaled(self, factor: float) -> Wrenches:
        return Wrenches(
            self.start_force * factor, self.start_moment * factor, self.end_force * factor, self.end_moment * factor
        )


SupportCondition = Literal["clamped", "pinned", "roller"]


@dataclass(frozen=True)
class NodeChain:
    """Where a lumped member's chain sits among the recorded body poses (`physics/bodies/*`, the native adapter's
    `PhysicsOutputs.bodies`: the neutral bodies, then each lumped member's node bodies root to tip, a pinned root's
    pin segment as node 0), and its root frame: the parent body's index (None: the world) with the member's placement
    in it. `segment_length` l = L / N: the last node's far end lies l / 2 along its x (INT-006, ruling 28);
    `stiffness` the node springs' k = E I / l of the simulated section (the node moments, INT-005); `carries` whether
    the member carries a joint (the neutral member's `carries`, ENG-052): its strength reads the moments at its loads
    (rulings 71, 75); `carried` each carried joint's (child body, joint) in the published bodies and
    `PhysicsOutputs.joints`, for tier 1's limits table (ruling 75)."""

    first_body: int
    count: int
    root: Literal["clamped", "pinned"]
    parent_body: int | None
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    segment_length: float
    stiffness: float = 0.0
    carries: bool = False
    carried: tuple[tuple[int, int], ...] = ()

    def to_limits(self) -> dict[str, Any]:
        return {
            "carried": [{"body": body, "joint": joint} for body, joint in self.carried],
            "carries": self.carries,
            "count": self.count,
            "first_body": self.first_body,
            "orientation": list(self.orientation),
            "parent_body": self.parent_body,
            "position": list(self.position),
            "root": self.root,
        }


@dataclass(frozen=True)
class BodyPoses:
    """Recorded body poses per sample: positions (rows, bodies, 3) and orientations (rows, bodies, 4), w first."""

    positions: FloatArray
    orientations: FloatArray


@dataclass(frozen=True)
class CarriedLoad:
    """A joint the member carries (ENG-052, ruling 63) as the run recorded it: the child body's index in the recorded
    body poses and the load on the member, the negative of the recorded joint reaction (parent on child,
    world-aligned, the moment about the child origin), (rows, 3) each. The engine's own carried output (s, F . y,
    M_p . z per joint) is not recorded; `beam.carried_at` rebuilds it from these and the poses (rulings 72, 75)."""

    joint: str
    body: int
    force: FloatArray
    moment: FloatArray


@dataclass(frozen=True)
class MemberInputs:
    """One structural member (BLD-008) with its recorded end-loads; `loads` None when the member is built rigid and the
    run recorded none (rulings 29, 34, 60: every check reading them reports the member not evaluated). `axis_body` is
    the member axis in its body frame (the direction for direction-dependent strengths); `natural_frequency` the
    calibrated first frequency (Hz) when the design records one (BLD-019); `spring_offsets` (rows, N) rad the permanent
    rest offset of each node spring in effect at each sample (the tier 2 yield, INT-028; None: none requested);
    `spring_stiffness` (rows, N) N m/rad each node spring's stiffness in effect at each sample, NaN where the built
    k holds (the tier 2 buckling collapse, INT-029; None: none requested)."""

    name: str
    material: str
    section: SectionProperties
    supports: tuple[tuple[float, SupportCondition], ...]
    loads: Wrenches | None
    axis_body: tuple[float, float, float] = (1.0, 0.0, 0.0)
    natural_frequency: float | None = None
    mounts: tuple[str, ...] = ()
    nodes: NodeChain | None = None
    spring_offsets: FloatArray | None = None
    carried: tuple[CarriedLoad, ...] = ()
    spring_stiffness: FloatArray | None = None


@dataclass(frozen=True)
class RopeLoads:
    """A rope (ADR 0016) with its recorded largest segment tension per sample (N) and its breaking tension (None:
    never snaps, ruling 19)."""

    name: str
    tension: FloatArray
    breaking_tension: float | None = None


@dataclass(frozen=True)
class JointLoads:
    """A mount or fastener set (BLD-031) with its joint's recorded reaction, world-aligned, arrays (rows, 3).
    `member` is the structural member a mount holds."""

    name: str
    kind: Literal["mount", "fastener"]
    joint: str
    force: FloatArray
    moment: FloatArray
    member: str | None = None


@dataclass(frozen=True)
class BearingPart:
    """A catalog bearing part's ratings (LIB-038), SI: C and C0 (N), the axial factor Y, roller (life exponent 10/3)
    or ball (3), `rating_distance` 0 for a bearing rated per million revolutions else the travel (m) a linear guide's
    C is rated for, and the rolling diameter (m) a wheel or roller rolls on a rail with (None: not given). A radial
    ball bearing's factor table: `static_factor` f0 and `load_factors` rows (f0 Fa / C0r, e, X, Y), empty without; its
    ISO 76 static factors X0, Y0 (0: not given)."""

    name: str
    dynamic_rating: float
    static_rating: float
    axial_factor: float = 0.0
    roller: bool = False
    rating_distance: float = 0.0
    rolling_diameter: float | None = None
    static_factor: float = 0.0
    load_factors: tuple[tuple[float, float, float, float], ...] = ()
    static_radial_factor: float = 0.0
    static_axial_factor: float = 0.0

    @classmethod
    def from_values(
        cls,
        name: str,
        values: Mapping[str, float | bool],
        load_factors: tuple[tuple[float, float, float, float], ...] = (),
    ) -> BearingPart:
        """From a resolved catalog part's values and its factor table rows (f0 Fa / C0r, e, X, Y); a missing or
        non-positive C or C0 is an `IntegrityError`, and so is a table without a positive f0."""
        ratings: list[float] = []
        for key in ("dynamic_load_rating", "static_load_rating"):
            value = values.get(key)
            if not isinstance(value, float) or not math.isfinite(value) or value <= 0.0:
                raise IntegrityError(f"bearing part {name!r}: no {key} (INT-013, LIB-038)")
            ratings.append(value)
        axial = values.get("axial_factor", 0.0)
        distance = values.get("rating_distance", 0.0)
        diameter = values.get("rolling_diameter")
        rolling: float | None = None
        if isinstance(diameter, float):
            rolling = diameter
        factor = float(values.get("static_factor", 0.0))
        if len(load_factors) > 0 and not factor > 0.0:
            raise IntegrityError(f"bearing part {name!r}: a factor table needs a positive static_factor (INT-013)")
        return cls(
            name,
            ratings[0],
            ratings[1],
            float(axial),
            values.get("roller", False) is True,
            float(distance),
            rolling,
            factor,
            tuple(load_factors),
            float(values.get("static_radial_factor", 0.0)),
            float(values.get("static_axial_factor", 0.0)),
        )

    def exponent(self) -> float:
        """ISO 281 life exponent p: 3 for ball bearings, 10 / 3 for roller bearings."""
        if self.roller:
            return 10.0 / 3.0
        return 3.0


@dataclass(frozen=True)
class BearingSet:
    """The bearings a design declares on one revolute or prismatic joint (DES-054, INT-013) with that joint's
    recorded reaction (parent on child) turned into the child body's frame, the moment about the child origin, (rows,
    3) each, and its recorded coordinate (rows,) (m or rad). `axis` is the joint axis in the child frame; per bearing
    its part, position (n, 3) and rotation axis (n, 3) in the child frame and turns per joint turn."""

    joint: str
    joint_type: Literal["revolute", "prismatic"]
    axis: tuple[float, float, float]
    names: tuple[str, ...]
    parts: tuple[BearingPart, ...]
    positions: FloatArray
    axes: FloatArray
    turns: tuple[float, ...]
    force: FloatArray
    moment: FloatArray
    coordinate: FloatArray


# The weld that holds a payload the run can release: its frequency (ENG-035's default, `translate.WELD_FREQUENCY`) and
# how many times over, as a power of e, its start has died when its force counts as the payload's (INT-039).
WELD_FREQUENCY = 1000.0
WELD_DECAYS = 25.0


def weld_settle(step: float) -> float:
    """The time (s) after a hold begins in which a weld's force is its own start's and not the payload's, 25 h /
    ln(1 + w h) at step h (INT-039): backward Euler lets the critically damped weld die by 1 / (1 + w h) a step, slower
    than e^(-w h). It grows with h, from 25 / w, so a step longer than the engine's leaves out more, never less."""
    return WELD_DECAYS * step / math.log1p(2.0 * math.pi * WELD_FREQUENCY * step)


@dataclass(frozen=True)
class PayloadLoad:
    """What the case payload's attachment to one body carries (INT-039): `force` (rows, 3) N, world-aligned, 0 while
    nothing holds the payload there; `held` whether something does at each sample; `settling` whether a weld that does
    is within `settle` (s, `weld_settle` at the run's step) of the start of its hold; `snatch` whether the run reported
    that the first snatch peak of the rope the payload hangs on is not resolved."""

    force: FloatArray
    held: BoolArray
    settling: BoolArray
    snatch: bool = False
    settle: float = 0.0

    @property
    def counted(self) -> BoolArray:
        result: BoolArray = self.held & ~self.settling
        return result

    def cut(self, rows: slice) -> PayloadLoad:
        return PayloadLoad(self.force[rows], self.held[rows], self.settling[rows], self.snatch, self.settle)


@dataclass(frozen=True)
class ToolLoad:
    """An end effector instance (LIB-031) and what the case payload puts on it (INT-039). `body` is the design body its
    mount is bound to (None: no mount is bound to one), `capacity` its rated mass (kg; None: the design holds the value
    open), `placeholder` whether that is the catalog part's placeholder. `payload` is None when the body carries no
    payload in the run."""

    name: str
    part: str
    body: str | None
    capacity: float | None
    placeholder: bool = False
    payload: PayloadLoad | None = None


Excitation = Callable[[str], tuple[FloatArray, FloatArray]]


def _no_series(reference: str) -> tuple[FloatArray, FloatArray]:
    raise KeyError(reference)


def late_evaluation(start: float, end: float) -> str | None:
    """Why no check can judge a run that is over by `end` (s) from `start` on, or None (TST-044)."""
    if start <= end:
        return None
    return (
        f"integrity.evaluate_from: {start:.12g} s is later than the run lasts, which is over by {end:.12g} s: give an "
        "earlier time or a longer run"
    )


@dataclass(frozen=True)
class RunInputs:
    """Everything a check reads from one run. `load_factor` is the design-load rule's factor from the design file
    (INT-019; 1 when the design states none); `temperature` the run's ambient temperature (K); `series` reads a
    recorded scalar series by case quantity reference (times, values); `gravity` abs(g) of the design's environment
    (m/s^2; 0 when not given), for the own-weight line of ruling 79 and the rated load of a tool (INT-039);
    `tools` the design's end effectors, `payload_carriers` the bodies the case payload is attached to in the run."""

    times: FloatArray
    members: tuple[MemberInputs, ...]
    materials: Mapping[str, MaterialView]
    temperature: float
    load_factor: float = 1.0
    minimum_safety_factor: float | None = None
    deflection_limit: float | None = None
    joints: tuple[JointLoads, ...] = ()
    series: Excitation = _no_series
    ropes: tuple[RopeLoads, ...] = ()
    design_tension: float | None = None
    bodies: BodyPoses | None = None
    gravity: float = 0.0
    bearings: tuple[BearingSet, ...] = ()
    tools: tuple[ToolLoad, ...] = ()
    payload_carriers: tuple[str, ...] = ()

    def windowed(self, start: float) -> RunInputs:
        """These inputs from the first sample at or after `start` (s) on (TST-044): every per-sample array and the
        series reader cut there, so every check's peaks and safety factors count from it. 0 or before the first
        sample: unchanged; past the last sample: an `IntegrityError`."""
        if self.times.size == 0 or start <= float(self.times[0]):
            return self
        refusal = late_evaluation(start, float(self.times[-1]))
        if refusal is not None:
            raise IntegrityError(refusal)
        first = int(np.searchsorted(self.times, start, side="left"))
        return self._rows(slice(first, None), lambda times: times >= start)

    def until(self, end: float) -> RunInputs:
        """These inputs up to the last sample at or before `end` (s): the samples a flagged member's results keep
        (rulings 69, 72). May be empty."""
        last = int(np.searchsorted(self.times, end, side="right"))
        return self._rows(slice(0, last), lambda times: times <= end)

    def _rows(self, rows: slice, keep: Callable[[FloatArray], Any]) -> RunInputs:
        def cut(array: FloatArray) -> FloatArray:
            result: FloatArray = array[rows]
            return result

        members = []
        for member in self.members:
            loads = member.loads
            if loads is not None:
                loads = Wrenches(
                    cut(loads.start_force), cut(loads.start_moment), cut(loads.end_force), cut(loads.end_moment)
                )
            offsets = member.spring_offsets
            if offsets is not None:
                offsets = cut(offsets)
            stiffness = member.spring_stiffness
            if stiffness is not None:
                stiffness = cut(stiffness)
            carried = tuple(replace(item, force=cut(item.force), moment=cut(item.moment)) for item in member.carried)
            members.append(
                replace(member, loads=loads, spring_offsets=offsets, carried=carried, spring_stiffness=stiffness)
            )
        joints = tuple(replace(joint, force=cut(joint.force), moment=cut(joint.moment)) for joint in self.joints)
        ropes = tuple(replace(rope, tension=cut(rope.tension)) for rope in self.ropes)
        bodies = self.bodies
        if bodies is not None:
            bodies = BodyPoses(cut(bodies.positions), cut(bodies.orientations))
        bearings = tuple(
            replace(item, force=cut(item.force), moment=cut(item.moment), coordinate=cut(item.coordinate))
            for item in self.bearings
        )
        tools: list[ToolLoad] = []
        for tool in self.tools:
            payload = tool.payload
            if payload is not None:
                payload = payload.cut(rows)
            tools.append(replace(tool, payload=payload))
        reader = self.series

        def series(reference: str) -> tuple[FloatArray, FloatArray]:
            times, values = reader(reference)
            kept = keep(np.asarray(times, dtype=np.float64))
            return np.asarray(times)[kept], np.asarray(values)[kept]

        return replace(
            self,
            times=cut(self.times),
            members=tuple(members),
            joints=joints,
            ropes=ropes,
            bodies=bodies,
            series=series,
            bearings=bearings,
            tools=tuple(tools),
        )

    def material(self, name: str) -> MaterialView:
        if name not in self.materials:
            raise IntegrityError(f"material {name!r}: not in the run's material set")
        return self.materials[name]

    def member(self, name: str) -> MemberInputs:
        for member in self.members:
            if member.name == name:
                return member
        raise IntegrityError(f"no structural member {name!r}")


# ===== Results ==========================================================

LOADS_NOT_EVALUATED = "end_loads_not_evaluated"


def rigid_note(member: str, checks: Sequence[str]) -> str:
    """The one line naming why a rigid member's end-load checks were not evaluated (rulings 29, 34, 60)."""
    return (
        f"member {member!r}: {', '.join(checks)} not evaluated, the member is built rigid and the run recorded no "
        "end-loads or node poses (rulings 29, 34)"
    )


@dataclass(frozen=True)
class CheckRow:
    """One result: the subject (member, mount, fastener), the quantity, its governing value (SI) and when it
    occurred, the limit it is judged against, the safety factor or margin with its material spread (None when the
    row carries no margin), the fidelity tier that produced it, flags, `detail` numbers and `labels` texts (INT-039;
    in the JSON only when a row has some)."""

    subject: str
    quantity: str
    value: float
    time: float
    tier: int
    limit: float | None = None
    margin: Spread | None = None
    flags: tuple[str, ...] = ()
    detail: tuple[tuple[str, float], ...] = ()
    labels: tuple[tuple[str, str], ...] = ()

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "detail": dict(self.detail),
            "flags": list(self.flags),
            "limit": self.limit,
            "quantity": self.quantity,
            "subject": self.subject,
            "tier": self.tier,
            "time": self.time,
            "value": self.value,
        }
        if len(self.labels) > 0:
            out["labels"] = dict(self.labels)
        if self.margin is None:
            out["margin"] = None
        else:
            out["margin"] = {"max": self.margin.max, "min": self.margin.min, "typ": self.margin.typ}
        return out


@dataclass(frozen=True)
class CheckResult:
    """A check's rows at the evaluated tier; `cycle_counts` (subject, cycles) for the wear seam (INT-037); `series`
    (subject, value per recorded sample) for a check whose row is the peak of a history scoring may read whole
    (deflection, SCO-027); `remarks`, lines of the printed report alone, for what is as it should be: a note is stored
    with the run, a remark never (INT-039)."""

    check: str
    tier: int
    rows: tuple[CheckRow, ...]
    cycle_counts: tuple[tuple[str, float], ...] = ()
    notes: tuple[str, ...] = ()
    series: tuple[tuple[str, tuple[float, ...]], ...] = ()
    remarks: tuple[str, ...] = ()

    def rows_of_tier(self, tier: int) -> tuple[CheckRow, ...]:
        return tuple(row for row in self.rows if row.tier <= tier)


def not_evaluated(subject: str, quantity: str, tier: int, limit: float | None = None) -> CheckRow:
    """A rigid member's row of a check that reads end-loads: NaN, never zero, flagged (invariant 7)."""
    return CheckRow(subject, quantity, math.nan, 0.0, tier, limit, None, (LOADS_NOT_EVALUATED,))


Severity = Literal["fail", "warn"]


class IntegrityCheck(ABC):
    """An integrity check plugin (INT-001). A check with `takes_severity` has a `severity` in its configuration entry
    (INT-039) and evaluates at the one `at` gives it. `RunInputs.tools` and `payload_carriers` are read from the run
    only when a listed check has `reads_tools`."""

    name: ClassVar[str]
    tiers: ClassVar[tuple[int, ...]] = (1,)
    parameters: ClassVar[type[StrictModel]] = NoParameters
    takes_severity: ClassVar[bool] = False
    reads_tools: ClassVar[bool] = False
    severity: Severity = "fail"

    def at(self, severity: Severity) -> IntegrityCheck:
        found = copy.copy(self)
        found.severity = severity
        return found

    @abstractmethod
    def evaluate(self, inputs: RunInputs, parameters: StrictModel, tier: int) -> CheckResult: ...

    def check_tier(self, tier: int) -> None:
        if tier not in self.tiers:
            raise IntegrityError(f"check {self.name!r}: tier {tier} not offered (tiers {list(self.tiers)})")


__all__ = [
    "BearingPart",
    "BearingSet",
    "CheckResult",
    "CheckRow",
    "ForceQuantity",
    "IntegrityCheck",
    "IntegrityError",
    "JointLoads",
    "MaterialView",
    "MemberInputs",
    "NoParameters",
    "PayloadLoad",
    "RopeLoads",
    "RunInputs",
    "SectionProperties",
    "Severity",
    "Spread",
    "TimeQuantity",
    "ToolLoad",
    "Wrenches",
]
