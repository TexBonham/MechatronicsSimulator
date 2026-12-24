"""Run inputs from a finished run: the build's member list and fastenings, the design's structural data, and the
recorded member end-loads and joint reactions (REC-004)."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from mechsim.design.schema import open_name
from mechsim.integrity.plugin import (
    BearingPart,
    BearingSet,
    BodyPoses,
    BoolArray,
    CarriedLoad,
    FloatArray,
    IntegrityError,
    JointLoads,
    MaterialView,
    MemberInputs,
    NodeChain,
    PayloadLoad,
    RopeLoads,
    RunInputs,
    SectionProperties,
    ToolLoad,
    Wrenches,
    magnitude,
    weld_settle,
)
from mechsim.library.registry import Registry, RegistryError, default_registry
from mechsim.testing.driver import RecordView

MEMBER_SERIES = (
    "physics/members/start_force",
    "physics/members/start_moment",
    "physics/members/end_force",
    "physics/members/end_moment",
)
REACTION_FORCE = "physics/joints/reaction_force"
REACTION_MOMENT = "physics/joints/reaction_moment"
ROPE_MAX_TENSION = "physics/ropes/max_tension"
BODY_POSITION = "physics/bodies/position"
BODY_ORIENTATION = "physics/bodies/orientation"
JOINT_POSITIONS = "physics/joint_positions"
PAYLOAD_FORCE = "physics/payloads/force"
PAYLOAD_CARRIER = "physics/payloads/carrier"
PHYSICS_STEPS = "physics/steps"


# ===== Section and series readers ===========================================
def section_properties(section: Any) -> SectionProperties:
    """Both bending axes (ruling 25): I_z is the section's `second_moment_of_area`, I_y `second_moment_y`, c_y
    `fibre_y`, c_z `fibre_z`. A section missing any y-axis field is evaluated single-axis (ruling 25 fallback):
    I_y = I_z, c_y = c_z = the stated fibre or that of the solid rectangle with this A and I, sqrt(3 I / A); flagged."""
    area = float(section.area)
    i_z = float(section.second_moment_of_area)
    i_y = getattr(section, "second_moment_y", None)
    c_y = getattr(section, "fibre_y", None)
    c_z = getattr(section, "fibre_z", None)
    single = i_y is None or c_y is None or c_z is None
    fallback = math.sqrt(3.0 * i_z / area)
    if c_y is None:
        c_y = c_z
    if c_y is None:
        c_y = fallback
    if c_z is None:
        c_z = c_y
    if i_y is None:
        i_y = i_z
    return SectionProperties(
        area=area,
        elastic_modulus=float(section.elastic_modulus),
        density=float(section.density),
        length=float(section.length),
        i_y=float(i_y),
        i_z=i_z,
        c_y=float(c_y),
        c_z=float(c_z),
        single_axis=single,
    )


def _column(series: Mapping[str, Any], path: str, name: str, rows: int) -> FloatArray:
    if path not in series:
        raise IntegrityError(f"the recording has no {path}")
    stored = series[path]
    names = tuple(stored.names)
    if name not in names:
        raise IntegrityError(f"member {name!r}: no recorded end-loads in {path} (columns {list(names)})")
    values = np.asarray(stored.values, dtype=np.float64)
    column: FloatArray = values[:, names.index(name), :].reshape(rows, 3)
    return column


def _member_loads(series: Mapping[str, Any], name: str, rows: int, rigid: bool) -> Wrenches | None:
    """A rigid member (the build has a physics model and no lumped record for it, BLD-033) with no recorded end-loads
    gives None: not evaluated (rulings 29, 34). Some of its end-load series recorded and others not is a partial
    recording, an error (INT-005). A flexible member, or a build without a physics model, needs them all."""
    if rigid:
        recorded = [path for path in MEMBER_SERIES if path in series and name in tuple(series[path].names)]
        if len(recorded) == 0:
            return None
        if len(recorded) < len(MEMBER_SERIES):
            missing = [path for path in MEMBER_SERIES if path not in recorded]
            raise IntegrityError(f"member {name!r}: partial end-load recording, has {recorded}, lacks {missing}")
    return Wrenches(*(_column(series, path, name, rows) for path in MEMBER_SERIES))


def _series_reader(recording: RecordView) -> Any:
    def read(reference: str) -> tuple[FloatArray, FloatArray]:
        found = recording.series(reference)
        return np.asarray(found.times, dtype=np.float64), np.asarray(found.values, dtype=np.float64)

    return read


# ===== Member axes and node chains ==========================================
def member_axes(build: Any) -> dict[str, tuple[float, float, float]]:
    """Member x axis (start to end) in its parent body's frame, from the lumped member's placement, the rotation the
    recorder's member frame uses (ruling 24); keyed by structural member name. A member without a lumped record
    (a rigid build) is absent and keeps the body x axis."""
    physics = getattr(build, "physics", None)
    out: dict[str, tuple[float, float, float]] = {}
    if physics is None:
        return out
    for lumped in getattr(physics, "lumped_members", ()):
        w, x, y, z = (float(value) for value in lumped.orientation)
        axis = (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 2.0 * (x * z - w * y))
        name = lumped.structural_member
        if name is None:
            name = lumped.name
        out[str(name)] = axis
    return out


WORLD = "world"


def node_chains(model: Any, names: tuple[str, ...] = ()) -> dict[str, NodeChain]:
    """Each lumped member's node chain in the native adapter's published bodies, keyed by structural member name: the
    neutral bodies first, then per lumped member in neutral order N node bodies (N + 1 with a pinned root's pin
    segment), named `<member>.node<k>` (`mechsim.physics.native.member_node_names`). With the published body `names`
    (the recorder's, or the prepared native model's) the chain and its parent are found by name, so bodies a case adds
    at run time (a payload and its shackle) shift nothing; without them by the build's layout. A parent that is neither
    the world nor a body, or that names another member's node, is an `IntegrityError` (INT-006), never the world. A
    model without lumped members (for example one built with the rigid build option, BLD-033, which no run selects
    since ADR 0004) gives none."""
    out: dict[str, NodeChain] = {}
    if model is None:
        return out
    bodies = tuple(getattr(model, "bodies", ()))
    lumped_members = tuple(getattr(model, "lumped_members", ()))
    node_owners = {str(lumped.name) for lumped in lumped_members}
    index = {str(body.name): position for position, body in enumerate(bodies)}
    if len(names) > 0 and len(lumped_members) > 0:
        index = {name: position for position, name in enumerate(names) if not _is_node(name, node_owners)}
        missing = [str(body.name) for body in bodies if str(body.name) not in index]
        if len(missing) > 0:
            raise IntegrityError(
                f"the published bodies ({len(names)}) name no {missing}, bodies of the model (INT-006)"
            )
    first = len(bodies)
    for lumped in lumped_members:
        count = int(lumped.segments)
        if lumped.root == "pinned":
            count += 1
        name = str(lumped.name)
        if lumped.structural_member is not None:
            name = str(lumped.structural_member)
        parent = _parent_body(str(lumped.name), str(lumped.parent), index, node_owners)
        start = first
        if len(names) > 0:
            start = _named_chain(str(lumped.name), count, names)
        x, y, z = (float(value) for value in lumped.position)
        w, i, j, k = (float(value) for value in lumped.orientation)
        out[name] = NodeChain(
            first_body=start,
            count=count,
            root=lumped.root,
            parent_body=parent,
            position=(x, y, z),
            orientation=(w, i, j, k),
            segment_length=float(lumped.section.length) / int(lumped.segments),
            stiffness=float(lumped.section.elastic_modulus)
            * float(lumped.section.second_moment_of_area)
            * int(lumped.segments)
            / float(lumped.section.length),
            carries=len(tuple(getattr(lumped, "carries", ()))) > 0,
            carried=_carried_places(lumped, bodies, index),
        )
        first += count
    return out


def _carried_places(lumped: Any, bodies: tuple[Any, ...], index: Mapping[str, int]) -> tuple[tuple[int, int], ...]:
    """Each carried child body's place among the published bodies and its joint's among the jointed bodies (the order
    of `PhysicsOutputs.joints` and the recorded reactions)."""
    names = tuple(getattr(lumped, "carries", ()))
    if len(names) == 0:
        return ()
    order = [str(body.joint.name) for body in bodies if getattr(body, "joint", None) is not None]
    out: list[tuple[int, int]] = []
    for name in names:
        child = next((body for body in bodies if str(body.name) == str(name)), None)
        if child is None or getattr(child, "joint", None) is None or str(child.name) not in index:
            raise IntegrityError(f"member {str(lumped.name)!r}: carried body {str(name)!r} has no joint (ruling 75)")
        out.append((index[str(child.name)], order.index(str(child.joint.name))))
    return tuple(out)


# ===== Spring offsets =======================================================
SPRING_OFFSET_EVENT = "spring_offset spring "
SPRING_STIFFNESS_EVENT = "spring_stiffness spring "
SPRINGS_PER_JOINT = {"revolute": 1, "prismatic": 1, "planar": 3, "fixed": 0, "spherical": 0, "free": 0}


def spring_offsets(
    model: Any, events: tuple[tuple[int, Any], ...], rows: int, first_springs: Sequence[int] | None = None
) -> dict[str, FloatArray]:
    """Each lumped member's node spring offsets (rows, N) rad in effect at each row (INT-028, ruling 35), keyed by
    structural member name, from the recorded `model_change` events `spring_offset spring <i> value <v>` (the adapter's
    listing; the offset is absolute, rest = built + offset, applied before the step whose row lists it, so in effect
    from that row on). Spring order is the native adapter's: every revolute and prismatic DOF (one each) and planar
    joint (three) of the model's bodies in order, then each member's N node springs root to tip
    (`core/physics/native/CLAUDE.md`), read from the prepared native document (`first_springs`, each member's first
    spring, which the driver takes from the document: bodies a case adds at run time shift it, ruling 72); without it
    from the model's bodies, where a joint type the order does not name is an `IntegrityError`. Only members with an
    offset appear. A spring index outside the members' springs is an `IntegrityError`."""
    return _spring_series(model, events, rows, first_springs, SPRING_OFFSET_EVENT, 0.0)


def spring_stiffness(
    model: Any, events: tuple[tuple[int, Any], ...], rows: int, first_springs: Sequence[int] | None = None
) -> dict[str, FloatArray]:
    """Each lumped member's node spring stiffness (rows, N) N m/rad in effect at each row, NaN where the built k
    holds, from the recorded `model_change` events `spring_stiffness spring <i> value <v>` (the tier 2 buckling
    collapse, INT-029; absolute, in effect from the row that lists it on), keyed and ordered as `spring_offsets`."""
    return _spring_series(model, events, rows, first_springs, SPRING_STIFFNESS_EVENT, math.nan)


def _spring_series(
    model: Any,
    events: tuple[tuple[int, Any], ...],
    rows: int,
    first_springs: Sequence[int] | None,
    prefix: str,
    fill: float,
) -> dict[str, FloatArray]:
    out: dict[str, FloatArray] = {}
    if model is None:
        return out
    changes = [
        (int(row), str(event.detail))
        for row, event in events
        if str(event.kind) == "model_change" and str(event.detail).startswith(prefix)
    ]
    if len(changes) == 0:
        return out
    first = 0
    for body in getattr(model, "bodies", ()):
        joint = getattr(body, "joint", None)
        if joint is not None and first_springs is None:
            kind = str(joint.type)
            if kind not in SPRINGS_PER_JOINT:
                raise IntegrityError(f"body {body.name!r}: joint type {kind!r} has no place in the spring order")
            first += SPRINGS_PER_JOINT[kind]
    lumped_members = tuple(getattr(model, "lumped_members", ()))
    if first_springs is not None and len(first_springs) != len(lumped_members):
        raise IntegrityError(
            f"the native document lists {len(first_springs)} members, the physics model {len(lumped_members)}"
        )
    blocks: list[tuple[str, int, int]] = []
    for position, lumped in enumerate(lumped_members):
        name = str(lumped.name)
        if lumped.structural_member is not None:
            name = str(lumped.structural_member)
        if first_springs is not None:
            first = int(first_springs[position])
        blocks.append((name, first, int(lumped.segments)))
        first += int(lumped.segments)
    for row, detail in changes:
        index_text, _, value_text = detail[len(prefix) :].partition(" value ")
        index = int(index_text)
        owner = None
        for name, start, count in blocks:
            if start <= index < start + count:
                owner = (name, index - start, count)
        if owner is None:
            raise IntegrityError(f"model change {detail!r}: spring {index} is no member node spring (INT-028)")
        name, node, count = owner
        if name not in out:
            out[name] = np.full((rows, count), fill, dtype=np.float64)
        out[name][row:, node] = float(value_text)
    return out


# ===== Body count and poses =================================================
def recorded_body_count(model: Any) -> int:
    """Neutral bodies plus every lumped member's node bodies: what a native run publishes per sample."""
    total = len(tuple(getattr(model, "bodies", ())))
    for lumped in getattr(model, "lumped_members", ()):
        total += int(lumped.segments)
        if lumped.root == "pinned":
            total += 1
    return total


def _is_node(name: str, node_owners: set[str]) -> bool:
    owner, separator, node = name.rpartition(".")
    return separator != "" and owner in node_owners and node.startswith("node")


def _parent_body(member: str, parent: str, index: Mapping[str, int], node_owners: set[str]) -> int | None:
    if parent == WORLD:
        return None
    if parent in index:
        return index[parent]
    if _is_node(parent, node_owners):
        raise IntegrityError(f"member {member!r}: parent {parent!r} is another member's node (INT-006)")
    raise IntegrityError(f"member {member!r}: unknown parent {parent!r}, neither the world nor a body (INT-006)")


def _named_chain(member: str, count: int, names: tuple[str, ...]) -> int:
    expected = [f"{member}.node{k}" for k in range(count)]
    if expected[0] not in names:
        raise IntegrityError(f"member {member!r}: the recording names no body {expected[0]!r} (INT-006)")
    start = names.index(expected[0])
    found = list(names[start : start + count])
    if found != expected:
        raise IntegrityError(f"member {member!r}: recorded node bodies {found} are not {expected} (INT-006)")
    return start


def _body_poses(series: Mapping[str, Any], rows: int, expected: int | None) -> BodyPoses | None:
    if BODY_POSITION not in series or BODY_ORIENTATION not in series:
        return None
    positions = np.asarray(series[BODY_POSITION].values, dtype=np.float64).reshape(rows, -1, 3)
    orientations = np.asarray(series[BODY_ORIENTATION].values, dtype=np.float64).reshape(rows, -1, 4)
    if positions.shape[1] == 0:
        return None
    if expected is not None and positions.shape[1] != expected:
        raise IntegrityError(
            f"the recording has {positions.shape[1]} body poses per sample, the model {expected} "
            "(neutral bodies plus member nodes, INT-006)"
        )
    return BodyPoses(positions, orientations)


def body_names(series: Mapping[str, Any]) -> tuple[str, ...]:
    """The recorder's body `names` for the pose series (empty when the recording does not carry them)."""
    if BODY_POSITION not in series:
        return ()
    return tuple(str(name) for name in getattr(series[BODY_POSITION], "names", ()))


# ===== Run inputs ===========================================================
def run_inputs(
    build: Any,
    recording: RecordView,
    materials: Mapping[str, MaterialView],
    design_load_carried: bool = False,
    registry: Registry | None = None,
    tools: bool = True,
) -> RunInputs:
    """`build` is the builder's `BuildResult`; `recording` the run's `RecordView` (a `RecordingView` carries the raw
    recording the end-loads come from). The load factor is the design's rule 1 + allowance (INT-019), or 1 when the
    case states that the run carries the design load (`design_load_carried`, TST-043, ruling 52). `registry` is the
    run's catalog, default the shipped one. `tools` False leaves the end effectors and the case payload unread, for a
    run whose configuration lists no check that reads them (INT-039)."""
    times = np.asarray(recording.times(), dtype=np.float64)
    rows = times.shape[0]
    raw = getattr(recording, "recording", None)
    members_list = tuple(getattr(build, "members", ()))
    series: Mapping[str, Any] = {}
    if raw is not None:
        series = raw.series
    elif members_list:
        raise IntegrityError("the recording carries no member end-loads (not a recorder recording)")
    calibrated: dict[str, float] = {}
    for record in getattr(build, "lumped", ()):
        if getattr(record, "calibrated", False) and record.calibration_frequency is not None:
            calibrated[str(record.member)] = float(record.calibration_frequency)
    placements = member_axes(build)
    model = getattr(build, "physics", None)
    names = body_names(series)
    chains = node_chains(model, names)
    events: tuple[tuple[int, Any], ...] = ()
    if raw is not None:
        events = tuple(getattr(raw, "events", ()))
    offsets = spring_offsets(model, events, rows, getattr(recording, "first_springs", None))
    stiffnesses = spring_stiffness(model, events, rows, getattr(recording, "first_springs", None))
    carried = carried_loads(model, series, rows, names)
    members: list[MemberInputs] = []
    holder: dict[str, str] = {}
    for member in members_list:
        name = str(member.name)
        loads = _member_loads(series, name, rows, model is not None and name not in placements)
        supports = tuple((float(support.at), support.condition) for support in member.supports)
        mounts = tuple(str(mount) for mount in getattr(member, "mounts", ()))
        for mount in mounts:
            holder[mount] = name
        members.append(
            MemberInputs(
                name=name,
                material=str(member.material),
                section=section_properties(member.section),
                supports=supports,
                loads=loads,
                natural_frequency=calibrated.get(name),
                axis_body=placements.get(name, (1.0, 0.0, 0.0)),
                mounts=mounts,
                nodes=chains.get(name),
                spring_offsets=offsets.get(name),
                spring_stiffness=stiffnesses.get(name),
                carried=carried.get(name, ()),
            )
        )
    joints = _joints(build, series, holder, rows)
    payload: dict[str, PayloadLoad] = {}
    effectors: tuple[ToolLoad, ...] = ()
    if tools:
        payload = payload_loads(build, recording, series, times)
        effectors = tool_loads(build, payload, registry)
    design = build.design
    load_factor = 1.0
    minimum: float | None = None
    limit: float | None = None
    design_tension: float | None = None
    structural = design.structural
    if structural is not None:
        rule = 1.0 + float(structural.design_load.allowance)
        if not design_load_carried:
            load_factor = rule
        gravity = magnitude(design.environment.gravity)
        design_tension = float(structural.design_load.rated_load) * rule * gravity
        if structural.minimum_safety_factor is not None:
            minimum = float(structural.minimum_safety_factor)
        limit = float(structural.accuracy_target)
    return RunInputs(
        times=times,
        members=tuple(members),
        materials=materials,
        temperature=float(design.environment.ambient_temperature),
        load_factor=load_factor,
        minimum_safety_factor=minimum,
        deflection_limit=limit,
        joints=joints,
        series=_series_reader(recording),
        ropes=_ropes(build, series, rows),
        design_tension=design_tension,
        bodies=_bodies(series, rows, model, chains, names),
        gravity=magnitude(design.environment.gravity),
        bearings=bearing_sets(build, series, rows, names, registry),
        tools=effectors,
        payload_carriers=tuple(payload),
    )


def _bodies(
    series: Mapping[str, Any], rows: int, model: Any, chains: Mapping[str, NodeChain], names: tuple[str, ...]
) -> BodyPoses | None:
    """The recorded body poses; with node chains (a native build of flexible members) they are required and their
    count must equal the recorder's body names when it names them (bodies a case adds at run time included), else the
    model's neutral bodies plus member nodes."""
    if len(chains) == 0:
        return _body_poses(series, rows, None)
    expected = recorded_body_count(model)
    if len(names) > 0:
        expected = len(names)
    poses = _body_poses(series, rows, expected)
    if poses is None:
        raise IntegrityError(
            f"the run recorded no body poses ({BODY_POSITION}) but members {sorted(chains)} are built flexible with "
            "node bodies (INT-006)"
        )
    return poses


# ===== Carried loads, ropes and joints ======================================
def carried_loads(
    model: Any, series: Mapping[str, Any], rows: int, names: tuple[str, ...] = ()
) -> dict[str, tuple[CarriedLoad, ...]]:
    """Per carrying member (structural name) each carried joint's load on the member from the recorded joint
    reactions (`CarriedLoad`, ruling 72): the reaction's place is the joint's among the model's jointed bodies (bodies
    a run adds come after them), the child body's place in the recorded poses by the recorder's names when given
    (`carries` names the carried child bodies). A carried body without a joint reaction is an `IntegrityError` (its
    couple could not be bounded)."""
    out: dict[str, tuple[CarriedLoad, ...]] = {}
    if model is None:
        return out
    lumped_members = [lumped for lumped in getattr(model, "lumped_members", ()) if len(getattr(lumped, "carries", ()))]
    if len(lumped_members) == 0:
        return out
    bodies = tuple(model.bodies)
    order = [str(body.joint.name) for body in bodies if body.joint is not None]
    if REACTION_FORCE not in series or REACTION_MOMENT not in series:
        raise IntegrityError("the recording has no joint reactions for the carried joints (ruling 72)")
    forces = np.asarray(series[REACTION_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)
    moments = np.asarray(series[REACTION_MOMENT].values, dtype=np.float64).reshape(rows, -1, 3)
    for lumped in lumped_members:
        name = str(lumped.structural_member or lumped.name)
        found: list[CarriedLoad] = []
        for carried_body in lumped.carries:
            child = next((body for body in bodies if str(body.name) == str(carried_body)), None)
            if child is None or child.joint is None:
                raise IntegrityError(f"member {name!r}: carried body {str(carried_body)!r} has no recorded reaction")
            index = order.index(str(child.joint.name))
            place = [str(body.name) for body in bodies].index(str(child.name))
            if len(names) > 0:
                place = names.index(str(child.name))
            found.append(CarriedLoad(str(child.joint.name), place, -forces[:, index, :], -moments[:, index, :]))
        out[name] = tuple(found)
    return out


def _ropes(build: Any, series: Mapping[str, Any], rows: int) -> tuple[RopeLoads, ...]:
    physics = getattr(build, "physics", None)
    if physics is None:
        return ()
    ropes = tuple(getattr(physics, "ropes", ()))
    if not ropes:
        return ()
    if ROPE_MAX_TENSION not in series:
        raise IntegrityError(f"the recording has no {ROPE_MAX_TENSION}")
    stored = series[ROPE_MAX_TENSION]
    names = tuple(stored.names)
    values = np.asarray(stored.values, dtype=np.float64).reshape(rows, -1)
    out: list[RopeLoads] = []
    for rope in ropes:
        if rope.name not in names:
            raise IntegrityError(f"rope {rope.name!r}: no recorded tension in {ROPE_MAX_TENSION}")
        breaking = rope.breaking_tension
        if breaking is not None:
            breaking = float(breaking)
        out.append(RopeLoads(str(rope.name), values[:, names.index(rope.name)].copy(), breaking))
    return tuple(out)


def _joints(build: Any, series: Mapping[str, Any], holder: Mapping[str, str], rows: int) -> tuple[JointLoads, ...]:
    physics = getattr(build, "physics", None)
    if physics is None:
        return ()
    fastenings = tuple(getattr(physics, "fastenings", ()))
    if not fastenings:
        return ()
    order = [body.joint.name for body in physics.bodies if body.joint is not None]
    if REACTION_FORCE not in series or REACTION_MOMENT not in series:
        raise IntegrityError("the recording has no joint reactions for the fastenings")
    forces = np.asarray(series[REACTION_FORCE].values, dtype=np.float64)
    moments = np.asarray(series[REACTION_MOMENT].values, dtype=np.float64)
    out: list[JointLoads] = []
    for fastening in fastenings:
        if fastening.joint not in order:
            raise IntegrityError(f"fastening {fastening.name!r}: joint {fastening.joint!r} has no recorded reaction")
        index = order.index(fastening.joint)
        out.append(
            JointLoads(
                name=str(fastening.name),
                kind=fastening.kind,
                joint=str(fastening.joint),
                force=forces[:, index, :].reshape(rows, 3),
                moment=moments[:, index, :].reshape(rows, 3),
                member=holder.get(str(fastening.joint)),
            )
        )
    return tuple(out)


# ===== Tools and the case payload ===========================================
def payload_loads(
    build: Any, recording: RecordView, series: Mapping[str, Any], times: FloatArray
) -> dict[str, PayloadLoad]:
    """Per design body carrying the case payload, what its attachment to it carries (INT-039).

    The run's own bodies are those its kinematics name and the build's model does not (BLD-036): the payload and, on a
    rope, the shackle at the rope's top. One held by a fixed joint gives that joint's recorded reaction: a payload
    fixed to its carrier, or the shackle, whose joint carries the end fitting, the rope and the payload. A welded one
    (a payload the run releases) gives the weld's recorded force while the body is its carrier, 0 once released. Two on
    one body add as vectors, and are settling while one of them is. A payload that neither holds is an error."""
    out: dict[str, PayloadLoad] = {}
    model = getattr(build, "physics", None)
    kinematics = getattr(recording, "kinematics", None)
    if model is None or kinematics is None:
        return out
    known = {str(body.name) for body in model.bodies}
    added = [name for name in kinematics.bodies if name not in known]
    if len(added) == 0:
        return out
    rows = len(times)

    def add(carrier: str, load: PayloadLoad) -> None:
        if carrier in out:
            other = out[carrier]
            load = PayloadLoad(
                other.force + load.force,
                other.held | load.held,
                other.settling | load.settling,
                other.snatch or load.snatch,
                max(other.settle, load.settle),
            )
        out[carrier] = load

    free: list[str] = []
    for index, joint in enumerate(kinematics.joints):
        name = str(kinematics.bodies[joint.child])
        if name not in added:
            continue
        if joint.kind != "fixed" or joint.parent is None:
            free.append(name)
            continue
        if REACTION_FORCE not in series:
            raise IntegrityError("the recording has no joint reactions for the case payload (INT-039)")
        reactions = np.asarray(series[REACTION_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)
        if reactions.shape[1] != len(kinematics.joints):
            raise IntegrityError(
                f"the recording has {reactions.shape[1]} joint reactions per sample, its model "
                f"{len(kinematics.joints)} joints: the case payload's load cannot be read (INT-039)"
            )
        always = np.ones(rows, dtype=np.bool_)
        snatch = _snatch_unresolved(build, recording, name)
        add(
            str(kinematics.bodies[joint.parent]),
            PayloadLoad(reactions[:, index, :], always, np.zeros(rows, dtype=np.bool_), snatch),
        )
    welds = [name for name in free if f"{name}_shackle" not in added]
    if len(welds) == 0:
        return out
    welded: tuple[str, ...] = ()
    if PAYLOAD_FORCE in series and PAYLOAD_CARRIER in series:
        welded = tuple(str(name) for name in series[PAYLOAD_FORCE].names)
    for name in welds:
        if name not in welded:
            raise IntegrityError(
                f"the recording has no weld force and carrier for the case payload {name!r}: its load cannot be read "
                "(INT-039)"
            )
        column = welded.index(name)
        force = np.asarray(series[PAYLOAD_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)[:, column, :]
        carriers = np.asarray(series[PAYLOAD_CARRIER].values).reshape(rows, -1)[:, column]
        for carrier in sorted({int(value) for value in carriers}):
            if carrier >= 0:
                held = carriers == carrier
                kept = np.where(held[:, np.newaxis], force, 0.0)
                settle = weld_settle(_physics_step(series, times))
                settling = _settling(held, times, settle)
                add(str(kinematics.bodies[carrier]), PayloadLoad(kept, held, settling, settle=settle))
    return out


def _physics_step(series: Mapping[str, Any], times: FloatArray) -> float:
    """The run's physics step (s), the recorded time over the steps made in it. The engine's own is this or a whole
    fraction of it (`physics.substeps`), which no series holds."""
    if PHYSICS_STEPS not in series:
        raise IntegrityError("the recording has no physics steps: the case payload's load cannot be read (INT-039)")
    steps = int(np.asarray(series[PHYSICS_STEPS].values).reshape(len(times))[-1])
    if steps <= 0:
        raise IntegrityError(
            f"the recording has {steps} physics steps at {float(times[-1])} s: the case payload's load cannot be read "
            "(INT-039)"
        )
    return float(times[-1]) / steps


def _settling(held: BoolArray, times: FloatArray, settle: float) -> BoolArray:
    """The samples within `settle` of the start of a weld's hold. A hold starts at the sample before its first
    one, where the step that first carried the payload began; the first at the run's start, t = 0."""
    out = np.zeros(len(held), dtype=np.bool_)
    start = 0.0
    for row, holds in enumerate(held):
        if row > 0 and holds and not held[row - 1]:
            start = float(times[row - 1])
        out[row] = holds and float(times[row]) - start < settle
    return out


def _snatch_unresolved(build: Any, recording: RecordView, shackle: str) -> bool:
    """Whether the run's report says that the first snatch peak of the rope hanging from `shackle` reads low (the
    native adapter's line, ADR 0016, ruling 22)."""
    names = [str(rope.name) for rope in getattr(build, "payload_ropes", ()) if f"{rope.to_body}_shackle" == shackle]
    lines = tuple(str(line) for line in getattr(recording, "approximations", ()))
    return any(line.startswith(f"rope '{name}': snatch omega_s h = ") for name in names for line in lines)


def tool_loads(
    build: Any, payload: Mapping[str, PayloadLoad], registry: Registry | None = None
) -> tuple[ToolLoad, ...]:
    """The design's end effectors (category `end_effector`, LIB-031), each on the body its `attach` mount is bound to
    (else the first mount bound to a body), with its capacity after the design's overrides and that body's payload
    load."""
    out: list[ToolLoad] = []
    if registry is None:
        registry = default_registry()
    for item in getattr(build.design, "components", ()):
        kind = str(item.type)
        if not registry.has_type(kind) or registry.component_type(kind).category != "end_effector":
            continue
        bound = {str(binding.mount): str(binding.body) for binding in item.mechanical if binding.body is not None}
        body = bound.get("attach", next(iter(bound.values()), None))
        given = {name: value for name, value in item.overrides.items() if open_name(value) is None}
        try:
            part = registry.resolve_part(str(item.part), given)
        except RegistryError as error:
            raise IntegrityError(f"end effector {item.name!r}: {error}") from error
        capacity: float | None = None
        if "capacity" in given or "capacity" not in item.overrides:
            value = part.values.get("capacity")
            if not isinstance(value, float) or not math.isfinite(value) or value <= 0.0:
                raise IntegrityError(f"end effector {item.name!r}: part {part.name!r} gives no capacity (INT-039)")
            capacity = value
        placeholder = "capacity" in part.placeholders and "capacity" not in item.overrides
        load: PayloadLoad | None = None
        if body is not None:
            load = payload.get(body)
        out.append(ToolLoad(str(item.name), str(item.part), body, capacity, placeholder, load))
    return tuple(out)


# ===== Bearings =============================================================
def _conjugate_rotate(orientation: FloatArray, vectors: FloatArray) -> FloatArray:
    """World vectors (rows, 3) in the frame of the unit quaternions (rows, 4), w first: R^T v."""
    w = orientation[:, :1]
    u = -orientation[:, 1:]
    t = 2.0 * np.cross(u, vectors)
    result: FloatArray = vectors + w * t + np.cross(u, t)
    return result


def bearing_sets(
    build: Any, series: Mapping[str, Any], rows: int, names: tuple[str, ...] = (), registry: Registry | None = None
) -> tuple[BearingSet, ...]:
    """The bearings each design joint declares (DES-054, INT-013) with the joint's recorded reaction (parent on child,
    world-aligned, moment about the child origin) turned into the child body's frame by its recorded orientation, and
    the joint's recorded coordinate (`physics/joint_positions`). A declared joint with no recorded reaction,
    orientation or coordinate, and a part that is not a bearing part, are `IntegrityError`s. None without a physics
    model (a draft build)."""
    model = getattr(build, "physics", None)
    design = getattr(build, "design", None)
    if model is None or design is None:
        return ()
    declared = [joint for joint in getattr(design, "joints", ()) if len(getattr(joint, "bearings", ())) > 0]
    if len(declared) == 0:
        return ()
    if registry is None:
        registry = default_registry()
    bodies = tuple(model.bodies)
    order = [str(body.joint.name) for body in bodies if body.joint is not None]
    out: list[BearingSet] = []
    for joint in declared:
        label = f"bearings {[str(item.name) for item in joint.bearings]} on joint {joint.name!r}"
        if str(joint.name) not in order or REACTION_FORCE not in series or REACTION_MOMENT not in series:
            raise IntegrityError(f"{label}: the joint has no recorded reaction (INT-013)")
        index = order.index(str(joint.name))
        forces = np.asarray(series[REACTION_FORCE].values, dtype=np.float64).reshape(rows, -1, 3)[:, index, :]
        moments = np.asarray(series[REACTION_MOMENT].values, dtype=np.float64).reshape(rows, -1, 3)[:, index, :]
        child = str(joint.child)
        place = [str(body.name) for body in bodies].index(child)
        if len(names) > 0:
            if child not in names:
                raise IntegrityError(f"{label}: the recording has no pose of body {child!r}")
            place = names.index(child)
        if BODY_ORIENTATION not in series:
            raise IntegrityError(f"{label}: the recording has no {BODY_ORIENTATION}")
        orientation = np.asarray(series[BODY_ORIENTATION].values, dtype=np.float64).reshape(rows, -1, 4)[:, place, :]
        if JOINT_POSITIONS not in series or str(joint.name) not in tuple(series[JOINT_POSITIONS].names):
            raise IntegrityError(f"{label}: the recording has no coordinate of the joint in {JOINT_POSITIONS}")
        columns = tuple(series[JOINT_POSITIONS].names)
        coordinate = np.asarray(series[JOINT_POSITIONS].values, dtype=np.float64).reshape(rows, -1)
        axis = tuple(float(value) for value in joint.axis)
        parts: list[BearingPart] = []
        for item in joint.bearings:
            try:
                found = registry.part(str(item.part))
            except RegistryError as error:
                raise IntegrityError(f"bearing {item.name!r}: {error}") from error
            table = tuple((row.ratio, row.e, row.x, row.y) for row in found.load_factor_table or ())
            parts.append(BearingPart.from_values(str(item.part), found.values, table))
        axes: list[tuple[float, ...]] = []
        turns: list[float] = []
        for item, part in zip(joint.bearings, parts, strict=True):
            chosen = axis
            if item.axis is not None:
                chosen = tuple(float(value) for value in item.axis)
            elif joint.type == "prismatic" and part.rating_distance == 0.0:
                raise IntegrityError(
                    f"bearing {item.name!r} on prismatic joint {joint.name!r}: a rolling bearing must declare its "
                    "axis (DES-054, INT-013)"
                )
            axes.append(chosen)
            ratio = 1.0
            if item.turns_per_joint_turn is not None:
                ratio = float(item.turns_per_joint_turn)
            turns.append(ratio)
        out.append(
            BearingSet(
                joint=str(joint.name),
                joint_type=joint.type,
                axis=(axis[0], axis[1], axis[2]),
                names=tuple(str(item.name) for item in joint.bearings),
                parts=tuple(parts),
                positions=np.asarray([[float(value) for value in item.position] for item in joint.bearings]),
                axes=np.asarray(axes, dtype=np.float64),
                turns=tuple(turns),
                force=_conjugate_rotate(orientation, forces),
                moment=_conjugate_rotate(orientation, moments),
                coordinate=coordinate[:, columns.index(str(joint.name))].copy(),
            )
        )
    return tuple(out)
