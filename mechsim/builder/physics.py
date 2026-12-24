"""Design to engine-neutral physics model (BLD-001 to BLD-005, BLD-010 to BLD-014, BLD-020 to BLD-022, BLD-024).

The neutral model validates unit strings, so the builder writes every quantity as `repr(value) unit` in SI units,
which parses back to the same float, and validates the whole model once.
"""

from __future__ import annotations

import hashlib
import math
from collections.abc import Collection, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, get_args

from pydantic import ValidationError

from mechsim.builder import drag, mass, structure
from mechsim.builder.result import LumpedRecord
from mechsim.builder.structure import CalibrationScales
from mechsim.design.cad import MassPropertiesSI, StepImporter, cross_check_mass
from mechsim.design.schema import (
    WORLD,
    AngularDof,
    Body,
    Calibration,
    ComponentInstance,
    Design,
    FlexibleMember,
    Joint,
    LinearDof,
    LoopClosure,
    MassProperties,
    OpenValue,
    PrimitiveGeometry,
    StepGeometry,
    iter_open_values,
    open_name,
    section_part_values,
)
from mechsim.design.step import HULL_COUNT_LIMIT, StepError
from mechsim.design.step.obj import read_hull
from mechsim.library.registry import Registry, RegistryError
from mechsim.library.schema import ComponentType, TransmissionForm
from mechsim.materials.schema import Material
from mechsim.physics.driven import driven_inertia, driven_mass
from mechsim.physics.neutral import BACKLASH_JOINT_TYPES, LumpedMember, PhysicsModel, Rope, StructuralMember
from mechsim.schema_base import format_errors

FLOOR_MATERIAL = "floor"
LUMPED_SUFFIX = "_beam"
LUMPED_ROOTS = ("clamped", "pinned")


def clamped_calibration(
    segments: int,
    length: float,
    flexural_rigidity: float,
    mass_per_length: float,
    load: float,
    deflection: float,
    frequency_hz: float,
) -> CalibrationScales:
    """BLD-019 on a clamped-clamped member (ruling 32, N >= 16): E I scaled so the chain's midspan deflection under
    `load` equals `deflection`, then the mass so its first mode equals `frequency_hz` (as `structure.calibrate`)."""
    stiffness_scale = (
        structure.member_deflection("clamped", "clamped", segments, length, flexural_rigidity, load, 0.5 * length)
        / deflection
    )
    omega = structure.loaded_first_frequency(
        "clamped", "clamped", segments, length, flexural_rigidity * stiffness_scale, mass_per_length
    )
    return CalibrationScales(stiffness_scale, (omega / (2.0 * math.pi * frequency_hz)) ** 2)


LUMPED_ENDS = ("free", "roller", "clamped")


@dataclass
class Collector:
    failures: list[str] = field(default_factory=list)
    pending: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)


def _q(value: float, unit: str) -> str:
    return f"{value!r} {unit}"


def _v(values: Sequence[float], unit: str) -> list[str]:
    return [_q(value, unit) for value in values]


def _f(value: float | OpenValue) -> float:
    if isinstance(value, float):
        return value
    raise TypeError(f"open value {value} reached the physics build")


def _floats(values: Sequence[float | OpenValue]) -> tuple[float, float, float]:
    return (_f(values[0]), _f(values[1]), _f(values[2]))


@dataclass(frozen=True)
class PhysicsOutput:
    model: PhysicsModel | None
    members: tuple[StructuralMember, ...]
    lumped: tuple[LumpedRecord, ...]


# ===== Checks ===========================================================


PHYSICS_CATEGORIES = ("actuator", "transmission")


def _scan_pending(design: Design, registry: Registry, rigid_members: bool, collector: Collector) -> None:
    """Open values the physics model needs. Only actuator and transmission mounts reach the model; a rigid build
    does not need a flexible member's calibration."""
    sections: list[tuple[str, Any]] = [
        ("environment.gravity", design.environment.gravity),
        ("environment.contact", design.environment.contact),
        ("environment.air_density", design.environment.air_density),
        ("environment.wind", design.environment.wind),
    ]
    for index, rope in enumerate(design.ropes):
        sections.append((f"ropes[{index}].from.point", rope.from_end.point))
        sections.append((f"ropes[{index}].to.point", rope.to_end.point))
        sections.append((f"ropes[{index}].rest_length", rope.rest_length))
        sections.append((f"ropes[{index}].drag", rope.drag))
    for index, body in enumerate(design.bodies):
        sections.append((f"bodies[{index}]", body))
    for index, joint in enumerate(design.joints):
        sections.append((f"joints[{index}]", joint))
    for index, closure in enumerate(design.closures):
        sections.append((f"closures[{index}]", closure))
    for index, component in enumerate(design.components):
        if not registry.has_type(component.type):
            continue
        category = registry.component_type(component.type).category
        if category in PHYSICS_CATEGORIES:
            sections.append((f"components[{index}].mechanical", component.mechanical))
        if category == "transmission":
            for key, value in component.overrides.items():
                if open_name(value) is not None:
                    collector.pending.append(f"components[{index}].overrides.{key}")
    skipped: list[str] = []
    if rigid_members:
        skipped = [f"bodies[{index}].flexible.calibration" for index in range(len(design.bodies))]
    for path, value in sections:
        for found, _open in iter_open_values(value, path):
            if not any(found.startswith(prefix) for prefix in skipped):
                collector.pending.append(found)


def _order(design: Design, collector: Collector) -> list[tuple[Body, Joint]]:
    """Bodies parent before child, depth first from the world in joint order; unreached bodies are unconstrained."""
    bodies = {body.name: body for body in design.bodies}
    children: dict[str, list[Joint]] = {}
    for joint in design.joints:
        children.setdefault(joint.parent, []).append(joint)
        if joint.child not in bodies:
            collector.failures.append(f"joint '{joint.name}': unknown child body '{joint.child}'")
        if joint.parent != WORLD and joint.parent not in bodies:
            collector.failures.append(f"joint '{joint.name}': unknown parent body '{joint.parent}'")
    ordered: list[tuple[Body, Joint]] = []
    reached: set[str] = set()
    stack = list(reversed(children.get(WORLD, [])))
    while len(stack) > 0:
        joint = stack.pop()
        if joint.child in reached or joint.child not in bodies:
            continue
        reached.add(joint.child)
        ordered.append((bodies[joint.child], joint))
        stack.extend(reversed(children.get(joint.child, [])))
    for body in design.bodies:
        if body.name not in reached:
            collector.failures.append(
                f"unconstrained body '{body.name}': no chain of joints connects it to the world (BLD-021)"
            )
    return ordered


def _check_bodies(design: Design, materials: dict[str, Material], collector: Collector) -> None:
    for body in design.bodies:
        if isinstance(body.material, str) and body.material not in materials:
            collector.failures.append(
                f"body '{body.name}' has no material: '{body.material}' is not in the materials database (BLD-020)"
            )


def _check_backlash(design: Design, collector: Collector) -> None:
    """Where a joint backlash cannot act (ENG-015, BLD-046): a joint no drive and no transmission moves, and a joint a
    brake holds. A brake grips the part behind the free play where that part stands, anywhere within b / 2 of the body;
    its drive is published about the body's coordinate (SIG-020), so each engagement and each stick after a slip would
    centre the play on the body again and a load would walk it down by b / 2 each time."""
    holding: dict[str, list[str]] = {}
    for component in design.components:
        if component.acts_on is not None and isinstance(component.acts_on.joint, str):
            holding.setdefault(component.acts_on.joint, []).append(f"{component.type} '{component.name}'")
    for joint in design.joints:
        dofs: list[LinearDof | AngularDof] = [*joint.linear, *joint.angular]
        for index, dof in enumerate(dofs):
            if not isinstance(dof.backlash, float) or dof.backlash == 0.0:
                continue
            if joint.type not in BACKLASH_JOINT_TYPES:
                collector.failures.append(
                    f"joint '{joint.name}' DOF {index}: backlash {dof.backlash!r} on a {joint.type} joint: no drive "
                    "and no transmission moves it, so there is no free play to state (ENG-015, BLD-046)"
                )
            for name in holding.get(joint.name, []):
                collector.failures.append(
                    f"joint '{joint.name}' DOF {index}: backlash {dof.backlash!r} on a joint {name} holds: a brake "
                    "grips the part behind the free play where it stands, a state the model does not carry; brake a "
                    "joint without backlash (ENG-015, BLD-046)"
                )


def _check_supports(design: Design, collector: Collector) -> None:
    """Skipped in a rigid build (BLD-033), where no lumped beam is made."""
    for body in design.bodies:
        if body.flexible is not None:
            root, end = body.flexible.supports
            clamped_end_on_pin = end == "clamped" and root != "clamped"
            if root not in LUMPED_ROOTS or end not in LUMPED_ENDS or clamped_end_on_pin:
                collector.failures.append(
                    f"flexible body '{body.name}': supports ({root}, {end}) have no lumped beam; the neutral model "
                    f"takes a root in {LUMPED_ROOTS} and an end in {LUMPED_ENDS}, a clamped end with a clamped root"
                )


# Rounding of a placement's rotation (a w-first quaternion of 1 / sqrt 2 entries is not exact) moves a travel end by
# about 1e-16 m; a span end is reached when within this.
TRAVEL_TOLERANCE = 1e-9


def _check_carried_travel(design: Design, registry: Registry, collector: Collector) -> None:
    """A carried joint's origin projects onto the member's span [0, L] over its whole travel (ENG-052, BLD-037).

    The member frame is the flexible body's frame (the lumped chain's root, x along the member). A fixed, revolute
    or spherical joint's origin is its placement; a prismatic joint's moves along its axis between its limits (an
    open side is unbounded travel); planar and free joints have no bounded travel. Skipped while a value is open."""
    joints = {joint.name: joint for joint in design.joints}
    for body in design.bodies:
        flexible = body.flexible
        if flexible is None or len(flexible.carries) == 0:
            continue
        section = flexible.section
        if section is None:
            values = section_part_values(body, registry)
            if values is None:
                continue
            length = values["length"]
        elif isinstance(section.length, OpenValue):
            continue
        else:
            length = _f(section.length)
        for name in flexible.carries:
            joint = joints.get(name)
            if joint is None or isinstance(joint.placement, OpenValue) or isinstance(joint.axis, OpenValue):
                continue
            label = f"flexible body '{body.name}': carried joint '{name}'"
            origin = _floats(joint.placement.position)
            ends = [origin[0]]
            if joint.type in ("planar", "free"):
                collector.failures.append(f"{label}: a {joint.type} joint has no bounded travel along the member")
                continue
            if joint.type == "prismatic" and joint.axis is not None:
                direction = mass.apply(mass.rotation(joint.placement.orientation), [float(v) for v in joint.axis])
                along = direction[0]
                limits = joint.linear[0].limits
                if limits is None or isinstance(limits.lower, OpenValue) or isinstance(limits.upper, OpenValue):
                    if abs(along) > 0.0:
                        collector.failures.append(
                            f"{label}: travel along the member is unbounded (no limits); the span is [0, {length}] m"
                        )
                    continue
                ends = [origin[0] + along * _f(limits.lower), origin[0] + along * _f(limits.upper)]
            low = min(ends)
            high = max(ends)
            if low < -TRAVEL_TOLERANCE or high > length + TRAVEL_TOLERANCE:
                collector.failures.append(
                    f"{label}: origin travels over x in [{low:.6g}, {high:.6g}] m, outside the member's span "
                    f"[0, {length:.6g}] m by {max(-low, high - length):.6g} m (ENG-052)"
                )


PLANE_TOLERANCE = 1e-9


def _check_bending_plane(design: Design, ordered: list[tuple[Body, Joint]], collector: Collector) -> None:
    """A note per horizontal flexible member (frame x normal to gravity at the reference configuration) whose bending
    plane, the frame's x-y plane, gravity misses entirely (gravity along the frame z): the lumped chain bends about
    its frame z only, so such a member cannot sag (BLD-038, ruling 65). Tolerance on unit vectors: PLANE_TOLERANCE."""
    gravity = _floats(design.environment.gravity)
    magnitude = math.sqrt(sum(value * value for value in gravity))
    if magnitude == 0.0:
        return
    down = tuple(value / magnitude for value in gravity)
    poses: dict[str, tuple[mass.Vector, mass.Quaternion]] = {WORLD: (mass.ORIGIN, mass.IDENTITY)}
    for body, joint in ordered:
        placement = joint.placement
        if isinstance(placement, OpenValue):
            raise TypeError("open placement reached the bending-plane check")
        poses[body.name] = mass.compose(poses[joint.parent], _floats(placement.position), placement.orientation)
        if body.flexible is None:
            continue
        frame = mass.rotation(poses[body.name][1])
        along = sum(frame[row][0] * down[row] for row in range(3))
        in_plane = sum(frame[row][1] * down[row] for row in range(3))
        if abs(along) > PLANE_TOLERANCE or abs(in_plane) > PLANE_TOLERANCE:
            continue
        collector.notes.append(
            f"flexible body '{body.name}': horizontal, with gravity entirely outside its bending plane (along its "
            "frame z at the reference configuration); the lumped member bends about its frame z only, so it cannot "
            "sag under its weight or vertical loads: state the frame with y vertical for vertical bending (BLD-038, "
            "ruling 65)"
        )


def _check_bindings(design: Design, registry: Registry, collector: Collector) -> None:
    """Every cross-domain binding resolves to an existing joint or body mount face (BLD-028)."""
    bodies = {body.name for body in design.bodies}
    joints = {joint.name for joint in design.joints}
    for component in design.components:
        if not registry.has_type(component.type):
            continue
        mounts = {mount.name: mount.kind for mount in registry.component_type(component.type).mechanical.mounts}
        for binding in component.mechanical:
            label = f"component '{component.name}' mount '{binding.mount}'"
            if binding.mount not in mounts:
                collector.failures.append(f"{label}: type '{component.type}' has no such mount (BLD-028)")
                continue
            if isinstance(binding.body, str) and binding.body not in bodies:
                collector.failures.append(f"{label}: unresolved binding to unknown body '{binding.body}' (BLD-028)")
            if isinstance(binding.joint, str) and binding.joint not in joints:
                collector.failures.append(f"{label}: unresolved binding to unknown joint '{binding.joint}' (BLD-028)")
            if mounts[binding.mount] == "shaft" and binding.joint is None:
                collector.failures.append(f"{label}: a shaft mount must bind a joint (BLD-028)")


# ===== Bodies and joints ================================================


def _primitive_shapes(geometry: PrimitiveGeometry, material: str) -> list[dict[str, Any]]:
    shapes: list[dict[str, Any]] = []
    for shape in geometry.shapes:
        entry: dict[str, Any] = {
            "shape": shape.shape,
            "position": _v(_floats(shape.position), "m"),
            "orientation": list(shape.orientation),
            "material": material,
        }
        if shape.shape == "box":
            entry["size"] = _v(_floats(shape.size), "m")
        else:
            entry["radius"] = _q(_f(shape.radius), "m")
        if shape.shape in ("cylinder", "capsule"):
            entry["length"] = _q(_f(shape.length), "m")
        shapes.append(entry)
    return shapes


def primitive_mass(geometry: PrimitiveGeometry, density: float) -> mass.MassProperties:
    """Mass, center of mass and inertia of the union of a body's primitives at `density` (BLD-010)."""
    parts: list[mass.MassProperties] = []
    for shape in geometry.shapes:
        if shape.shape == "box":
            local = mass.box(density, _floats(shape.size))
        elif shape.shape == "sphere":
            local = mass.sphere(density, _f(shape.radius))
        elif shape.shape == "cylinder":
            local = mass.cylinder(density, _f(shape.radius), _f(shape.length))
        else:
            local = mass.capsule(density, _f(shape.radius), _f(shape.length))
        parts.append(mass.place(local, _floats(shape.position), shape.orientation))
    return mass.combine(parts)


def _declared(properties: MassProperties) -> mass.MassProperties:
    inertia = properties.inertia
    ixy, ixz, iyz = _f(inertia.ixy), _f(inertia.ixz), _f(inertia.iyz)
    return mass.MassProperties(
        _f(properties.mass),
        _floats(properties.com),
        ((_f(inertia.ixx), ixy, ixz), (ixy, _f(inertia.iyy), iyz), (ixz, iyz, _f(inertia.izz))),
    )


def _inertia_entry(properties: mass.MassProperties) -> dict[str, str]:
    tensor = properties.inertia
    unit = "kg*m**2"
    return {
        "ixx": _q(tensor[0][0], unit),
        "iyy": _q(tensor[1][1], unit),
        "izz": _q(tensor[2][2], unit),
        "ixy": _q(tensor[0][1], unit),
        "ixz": _q(tensor[0][2], unit),
        "iyz": _q(tensor[1][2], unit),
    }


def _step_body(
    body: Body,
    geometry: StepGeometry,
    declared: mass.MassProperties,
    density: float,
    importer: StepImporter | None,
    base: Path | None,
    collector: Collector,
) -> list[dict[str, Any]]:
    """An imported body's collision shapes (BLD-044, round 8 ruling 9): its hull files, read without the extra, as
    neutral convex hulls, each checked against its SHA-256 before it is read and required to state metres; the DES-020
    flag refused (BLD-012). With an importer and a base (Python API) the STEP file is
    imported again for the mass cross-check at the import's body size; the listed hull files still win. The entry's
    SHA-256 of the STEP file is checked (ruling 11); files are named relative to the design folder."""
    if geometry.needs_mesh_contact:
        collector.failures.append(
            f"body '{body.name}': flagged at import as needing mesh contact (DES-020), outside the v1 contact scope "
            "(BLD-012)"
        )
        return []
    if len(geometry.hulls) > HULL_COUNT_LIMIT:
        collector.failures.append(
            f"body '{body.name}': lists {len(geometry.hulls)} hull files, over DES-020's limit of {HULL_COUNT_LIMIT}: "
            "its collision geometry needs mesh contact, outside the v1 contact scope (BLD-012)"
        )
        return []
    hulls: list[dict[str, Any]] = []
    if base is not None and geometry.sha256 is not None:
        step = base / geometry.file
        if not step.is_file():
            collector.failures.append(
                f"body '{body.name}': STEP file {geometry.file!r} is missing, so its hull files cannot be checked "
                "against it (BLD-044)"
            )
        else:
            digest = hashlib.sha256(step.read_bytes()).hexdigest()
            if digest != geometry.sha256:
                collector.failures.append(
                    f"body '{body.name}': STEP file {geometry.file!r} has SHA-256 {digest}, the entry records "
                    f"{geometry.sha256}: its hull files are stale, import the file again (BLD-044, ruling 11)"
                )
    if len(geometry.hulls) > 0:
        if base is None:
            collector.failures.append(
                f"body '{body.name}': hull files listed with no design folder to resolve them against (load the "
                "design from its file or pass base) (BLD-044)"
            )
            return []
        if geometry.sha256 is None:
            collector.notes.append(
                f"body '{body.name}': no SHA-256 of {geometry.file!r} recorded (an entry from before ruling 11): its "
                "hull files are not checked against the STEP file (BLD-044)"
            )
        for entry in geometry.hulls:
            try:
                hull = read_hull(base / entry.file, entry.file, entry.sha256)
            except StepError as error:
                collector.failures.append(f"body '{body.name}': hull file {error} (BLD-044)")
                continue
            vertices = [_v(vertex, "m") for vertex in hull.vertices]
            hulls.append({"shape": "convex_hull", "vertices": vertices, "material": body.material})
    if importer is None or base is None:
        if len(geometry.hulls) == 0:
            collector.notes.append(
                f"body '{body.name}': STEP geometry with no hull files and no importer: no collision shapes; declared "
                "mass properties used without a cross-check"
            )
        else:
            collector.notes.append(
                f"body '{body.name}': collision geometry from {len(geometry.hulls)} hull files (CoACD seed "
                f"{geometry.seed!r}, threshold {geometry.threshold!r}); declared mass properties used, checked at "
                "import (DES-022)"
            )
        return hulls
    try:
        result = importer.import_body(base / geometry.file, body.name, density)
    except StepError as error:
        collector.failures.append(f"body '{body.name}': STEP file {geometry.file!r}: {error} (BLD-044)")
        return hulls
    if result.needs_mesh_contact:
        collector.failures.append(f"body '{body.name}': needs mesh contact, outside the v1 contact scope (BLD-012)")
    if not math.isfinite(result.body_size) or result.body_size <= 0.0:
        collector.failures.append(
            f"body '{body.name}': the importer gave no body size {result.body_size!r} m for the mass cross-check"
        )
        return hulls
    tensor = declared.inertia
    report = cross_check_mass(
        body.name,
        MassPropertiesSI(
            mass=declared.mass,
            center_of_mass=declared.com,
            inertia=(tensor[0][0], tensor[1][1], tensor[2][2], tensor[0][1], tensor[0][2], tensor[1][2]),
        ),
        result.mass_properties,
        _f(geometry.mass_check_tolerance),
        result.body_size,
    )
    for mismatch in report.mismatches:
        collector.failures.append(
            f"body '{body.name}': declared {mismatch.quantity} differs from the STEP geometry by {mismatch.error!r}, "
            f"over the tolerance {mismatch.tolerance!r}"
        )
    if len(geometry.hulls) > 0:
        return hulls
    return [
        {"shape": "convex_hull", "vertices": [_v(vertex, "m") for vertex in hull.vertices], "material": body.material}
        for hull in result.hulls
    ]


def _dof(dof: Any, unit_length: str, unit_force: str, unit_damping: str) -> dict[str, Any]:
    entry: dict[str, Any] = {
        "friction": _q(_f(dof.friction), unit_force),
        "damping": _q(_f(dof.damping), unit_damping),
        "backlash": _q(_f(dof.backlash), unit_length),
    }
    if dof.limits is not None:
        entry["lower"] = _q(_f(dof.limits.lower), unit_length)
        entry["upper"] = _q(_f(dof.limits.upper), unit_length)
    return entry


def _joint(joint: Joint) -> dict[str, Any]:
    placement = joint.placement
    if isinstance(placement, OpenValue):
        raise TypeError("open placement reached the physics build")
    entry: dict[str, Any] = {
        "name": joint.name,
        "type": joint.type,
        "position": _v(_floats(placement.position), "m"),
        "orientation": list(placement.orientation),
        "linear": [_dof(dof, "m", "N", "N*s/m") for dof in joint.linear],
        "angular": [_dof(dof, "rad", "N*m", "N*m*s/rad") for dof in joint.angular],
    }
    if isinstance(joint.axis, list):
        entry["axis"] = list(joint.axis)
    return entry


# ===== Loop closures ====================================================


def _closures(design: Design, ordered: list[tuple[Body, Joint]]) -> list[dict[str, Any]]:
    """The neutral constraint of each loop closure (BLD-004, ENG-012), body_a the parent: the design's point and axis
    as given in the parent's frame, and the same point and axis taken to the child's frame at the reference
    configuration (every joint at zero), where the loop is closed by construction."""
    if len(design.closures) == 0:
        return []
    poses: dict[str, tuple[mass.Vector, mass.Quaternion]] = {WORLD: (mass.ORIGIN, mass.IDENTITY)}
    for body, joint in ordered:
        placement = joint.placement
        if isinstance(placement, OpenValue):
            raise TypeError("open placement reached the loop closures")
        poses[body.name] = mass.compose(poses[joint.parent], _floats(placement.position), placement.orientation)
    out: list[dict[str, Any]] = []
    for closure in design.closures:
        parent = poses[closure.parent]
        child = poses[closure.child]
        to_child = _transposed(mass.rotation(child[1]))
        anchor = _floats(closure.position)
        point = mass.apply(mass.rotation(parent[1]), anchor)
        apart = [parent[0][k] + point[k] - child[0][k] for k in range(3)]
        entry: dict[str, Any] = {
            "type": closure.type,
            "name": closure.name,
            "body_a": closure.parent,
            "body_b": closure.child,
            "anchor_a": _v(anchor, "m"),
            "anchor_b": _v(mass.apply(to_child, apart), "m"),
        }
        if isinstance(closure.axis, list):
            axis = [float(value) for value in closure.axis]
            entry["axis_a"] = axis
            entry["axis_b"] = list(mass.apply(to_child, mass.apply(mass.rotation(parent[1]), axis)))
        out.append(entry)
    return out


def _transposed(matrix: mass.Matrix) -> mass.Matrix:
    return (
        (matrix[0][0], matrix[1][0], matrix[2][0]),
        (matrix[0][1], matrix[1][1], matrix[2][1]),
        (matrix[0][2], matrix[1][2], matrix[2][2]),
    )


# ===== Overlap ==========================================================


def _shape_boxes(entry: dict[str, Any], pose: tuple[mass.Vector, mass.Quaternion]) -> tuple[mass.Vector, mass.Vector]:
    def number(text: str) -> float:
        return float(text.split()[0])

    position = [number(text) for text in entry.get("position", ["0 m", "0 m", "0 m"])]
    orientation = entry.get("orientation", [1.0, 0.0, 0.0, 0.0])
    shape_pose = mass.compose(pose, position, orientation)
    if entry["shape"] == "convex_hull":
        matrix = mass.rotation(shape_pose[1])
        points = [mass.apply(matrix, [number(text) for text in vertex]) for vertex in entry["vertices"]]
        low = tuple(shape_pose[0][axis] + min(point[axis] for point in points) for axis in range(3))
        high = tuple(shape_pose[0][axis] + max(point[axis] for point in points) for axis in range(3))
        return ((low[0], low[1], low[2]), (high[0], high[1], high[2]))
    size = [number(text) for text in entry.get("size", ["0 m", "0 m", "0 m"])]
    radius = number(entry.get("radius", "0 m"))
    length = number(entry.get("length", "0 m"))
    return mass.world_box(shape_pose, mass.half_extents(entry["shape"], size, radius, length))


def _check_overlap(
    ordered: list[tuple[Body, Joint]],
    shapes: dict[str, list[dict[str, Any]]],
    exclusions: set[tuple[str, str]],
    closures: Sequence[LoopClosure],
    collector: Collector,
) -> None:
    """Bodies not joined to each other and not excluded may not overlap at the reference configuration (BLD-022); a
    loop closure joins its two bodies as a joint does (BLD-004).

    Test geometry: world axis-aligned bounds of each primitive or hull, all joint coordinates zero; touching passes.
    """
    poses: dict[str, tuple[mass.Vector, mass.Quaternion]] = {WORLD: (mass.ORIGIN, mass.IDENTITY)}
    joined = {(min(closure.parent, closure.child), max(closure.parent, closure.child)) for closure in closures}
    boxes: list[tuple[str, tuple[mass.Vector, mass.Vector]]] = []
    for body, joint in ordered:
        placement = joint.placement
        if isinstance(placement, OpenValue):
            raise TypeError("open placement reached the overlap test")
        poses[body.name] = mass.compose(poses[joint.parent], _floats(placement.position), placement.orientation)
        joined.add((min(joint.parent, body.name), max(joint.parent, body.name)))
        for entry in shapes[body.name]:
            boxes.append((body.name, _shape_boxes(entry, poses[body.name])))
    reported: set[tuple[str, str]] = set()
    for index, (first, (low_a, high_a)) in enumerate(boxes):
        for second, (low_b, high_b) in boxes[index + 1 :]:
            pair = (min(first, second), max(first, second))
            if first == second or pair in joined or pair in exclusions or pair in reported:
                continue
            if all(low_a[axis] < high_b[axis] and low_b[axis] < high_a[axis] for axis in range(3)):
                reported.add(pair)
                collector.failures.append(
                    f"overlapping bodies '{first}' and '{second}' at the reference configuration (BLD-022)"
                )


# ===== Lumped members ===================================================


def lumped_record(
    body: str, member: LumpedMember, flexible: FlexibleMember, scales: CalibrationScales | None
) -> LumpedRecord:
    """Segment layout per `core/engine` lumped beam: N segments of l = L / N, springs E I / l at segment midpoints;
    rigid spans node to node, a clamped root leaving [0, l/2] on the parent, a pinned root adding [0, l/2]. The
    member's section is the calibrated one; `scales` are the calibration factors (BLD-019), None when uncalibrated."""
    section = member.section
    count = member.segments
    segment = section.length / count
    spans = [segment] * (count - 1) + [segment / 2.0]
    if member.root == "pinned":
        spans = [segment / 2.0, *spans]
    calibration = flexible.calibration
    if isinstance(calibration, OpenValue):
        raise TypeError("open calibration reached the lumped build")
    record: dict[str, Any] = {
        "member": member.name,
        "body": body,
        "segments": count,
        "segment_length": segment,
        "node_stiffness": section.elastic_modulus * section.second_moment_of_area / segment,
        "spans": tuple(spans),
        "masses": tuple(section.density * section.area * span for span in spans),
        "calibrated": scales is not None,
        "first_frequency": structure.loaded_first_frequency(
            member.root,
            member.end,
            count,
            section.length,
            section.elastic_modulus * section.second_moment_of_area,
            section.density * section.area,
        ),
        "node_damping": member.node_damping,
    }
    if flexible.damping_ratio is not None:
        record["damping_ratio"] = _f(flexible.damping_ratio)
    if calibration is not None and scales is not None:
        record["calibration_source"] = calibration.source
        record["calibration_load"] = _f(calibration.load)
        record["calibration_deflection"] = _f(calibration.deflection)
        record["calibration_frequency"] = _f(calibration.first_natural_frequency)
        record["stiffness_scale"] = scales.stiffness_scale
        record["mass_scale"] = scales.mass_scale
    return LumpedRecord(**record)


def member_constants(body: Body, material: Material, registry: Registry) -> dict[str, float]:
    """E, I, rho, A, L of a flexible body: the design section with the body's material, else its catalog part's
    section and material constants (LIB-030)."""
    flexible = body.flexible
    if flexible is None:
        raise TypeError("rigid body passed as flexible")
    if flexible.section is None:
        values = section_part_values(body, registry)
        if values is None:
            raise TypeError(f"flexible body '{body.name}' has neither a section nor a section part")
        return {
            "elastic_modulus": values["elastic_modulus"],
            "second_moment_of_area": values["second_moment"],
            "density": values["density"],
            "area": values["area"],
            "length": values["length"],
        }
    area, moment = flexible.section.area_and_moment()
    constants = {
        "elastic_modulus": material.youngs_modulus.typ,
        "second_moment_of_area": moment,
        "density": material.density.typ,
        "area": area,
        "length": _f(flexible.section.length),
    }
    properties = flexible.section.properties()
    if properties is not None:
        constants.update(
            {
                "second_moment_y": properties.second_moment_y,
                "fibre_y": properties.fibre_y,
                "fibre_z": properties.fibre_z,
                "torsion_constant": properties.torsion_constant,
                "shear_area_y": properties.shear_area_y,
                "shear_area_z": properties.shear_area_z,
            }
        )
        return constants
    axes = flexible.section.bending_axes()
    if axes is not None:
        i_y, _, c_y, c_z = axes
        constants.update({"second_moment_y": i_y, "fibre_y": c_y, "fibre_z": c_z})
    return constants


SECTION_UNITS = {
    "elastic_modulus": "Pa",
    "second_moment_of_area": "m**4",
    "density": "kg/m**3",
    "area": "m**2",
    "length": "m",
    "second_moment_y": "m**4",
    "fibre_y": "m",
    "fibre_z": "m",
    "torsion_constant": "m**4",
    "shear_area_y": "m**2",
    "shear_area_z": "m**2",
}


def _section(constants: Mapping[str, float]) -> dict[str, str]:
    return {name: _q(constants[name], unit) for name, unit in SECTION_UNITS.items() if name in constants}


def _flexible(
    body: Body, material: Material, design: Design, registry: Registry, collector: Collector, rigid: bool
) -> tuple[dict[str, Any], dict[str, Any], CalibrationScales | None]:
    """The lumped member (calibrated, BLD-019), the structural member list entry (true section, BLD-008, BLD-009)
    and the calibration scales of a flexible body."""
    flexible = body.flexible
    if flexible is None:
        raise TypeError("rigid body passed as flexible")
    root, end = flexible.supports
    constants = member_constants(body, material, registry)
    lumped_constants = dict(constants)
    scales: CalibrationScales | None = None
    calibration = flexible.calibration
    segments = structure.default_segments(root, end)
    if "segments" in flexible.model_fields_set:
        segments = flexible.segments
    minimum = structure.calibration_min_segments(root, end)
    lumped_form = root in LUMPED_ROOTS and end in ("free", "roller")
    if rigid:
        scales = None
    elif isinstance(calibration, Calibration) and segments < minimum:
        collector.failures.append(
            f"flexible body '{body.name}': calibrated member has {segments} segments; calibration needs at least "
            f"{minimum} for supports ({root}, {end}) (the 2 percent tolerance holds for N >= 8, and N >= 16 "
            "clamped-clamped, rulings 20 and 32; BLD-018, BLD-019)"
        )
    elif isinstance(calibration, Calibration) and root == "clamped" and end == "clamped":
        try:
            scales = clamped_calibration(
                segments,
                constants["length"],
                constants["elastic_modulus"] * constants["second_moment_of_area"],
                constants["density"] * constants["area"],
                _f(calibration.load),
                _f(calibration.deflection),
                _f(calibration.first_natural_frequency),
            )
        except structure.ChainError as error:
            collector.failures.append(f"flexible body '{body.name}': calibration failed: {error} (BLD-019)")
        else:
            lumped_constants["elastic_modulus"] *= scales.stiffness_scale
            lumped_constants["density"] *= scales.mass_scale
            collector.notes.extend(structure.approximation_notes(body.name, scales))
    elif isinstance(calibration, Calibration) and not lumped_form:
        collector.notes.append(
            f"flexible body '{body.name}': supports ({root}, {end}) have no calibration chain layout yet (owed, "
            "ruling 16); its calibration data is not applied (BLD-019)"
        )
    elif isinstance(calibration, Calibration):
        chain = structure.chain_layout(root, end, segments, constants["length"])
        try:
            scales = structure.calibrate(
                chain,
                constants["elastic_modulus"] * constants["second_moment_of_area"],
                constants["density"] * constants["area"],
                _f(calibration.load),
                _f(calibration.deflection),
                _f(calibration.first_natural_frequency),
            )
        except structure.ChainError as error:
            collector.failures.append(f"flexible body '{body.name}': calibration failed: {error} (BLD-019)")
        else:
            lumped_constants["elastic_modulus"] *= scales.stiffness_scale
            lumped_constants["density"] *= scales.mass_scale
            collector.notes.extend(structure.approximation_notes(body.name, scales))
    elif calibration is None:
        collector.notes.append(
            f"flexible body '{body.name}': no calibration data; the lumped beam uses its section and material as is "
            "(BLD-019)"
        )
    member: dict[str, Any] = {
        "name": body.name + LUMPED_SUFFIX,
        "parent": body.name,
        "position": _v(mass.ORIGIN, "m"),
        "section": _section(lumped_constants),
        "root": root,
        "end": end,
        "structural_member": body.name,
    }
    if len(flexible.carries) > 0:
        child_of = {joint.name: joint.child for joint in design.joints}
        member["carries"] = [child_of[name] for name in flexible.carries]
    member["segments"] = segments
    length = constants["length"]
    supports = [{"at": _q(0.0, "m"), "condition": root}]
    if end != "free":
        supports.append({"at": _q(length, "m"), "condition": end})
    structural = {
        "name": body.name,
        "section": _section(constants),
        "material": material.name,
        "supports": supports,
        "fasteners": [fastener.model_dump(mode="json") for fastener in body.fasteners],
        "mounts": structure.member_mounts(body, design),
    }
    return member, structural, scales


def _number(text: str) -> float:
    return float(text.split()[0])


def _subtree_mass(bodies: Sequence[Mapping[str, Any]], root: str) -> float:
    """Mass of `root` and its descendants; `bodies` lists every parent before its children."""
    names = {root}
    total = 0.0
    for entry in bodies:
        if entry["name"] in names or entry["parent"] in names:
            names.add(entry["name"])
            total += _number(entry["mass"])
    return total


def _member_damping(
    lumped: list[dict[str, Any]],
    flexible_bodies: Mapping[str, tuple[Body, CalibrationScales | None]],
    bodies: Sequence[Mapping[str, Any]],
    collector: Collector,
) -> None:
    """Each lumped member's node damping from its design damping ratio (BLD-040, DES-047, ruling 78), c = 2 zeta k /
    omega_1 (`structure.node_damping`, derived there) on the calibrated chain, with a note stating it, its time
    constant and, for a carrying member, the realised ratio at the lowest loaded first mode over the span; an
    undamped member gets a note that its ringing is set by the scheme."""
    for member in lumped:
        body = flexible_bodies[member["name"]][0]
        flexible = body.flexible
        if flexible is None:
            raise TypeError("rigid body in the lumped members")
        ratio = 0.0
        stated = "absent"
        if flexible.damping_ratio is not None:
            ratio = _f(flexible.damping_ratio)
            stated = "0"
        if ratio == 0.0:
            collector.notes.append(
                f"flexible body '{body.name}': undamped (damping_ratio {stated}); its ringing is removed only by the "
                "integration scheme's own decay, which depends on the step, so its dynamic response does not "
                "converge as the step is refined (DES-047, BLD-040, ruling 78)"
            )
            continue
        section = member["section"]
        flexural = _number(section["elastic_modulus"]) * _number(section["second_moment_of_area"])
        per_length = _number(section["density"]) * _number(section["area"])
        length = _number(section["length"])
        segments = int(member["segments"])
        root, end = member["root"], member["end"]
        try:
            omega = structure.loaded_first_frequency(root, end, segments, length, flexural, per_length)
        except structure.ChainError as error:
            collector.failures.append(structure.chain_failure(body.name, root, end, segments, error))
            continue
        stiffness = flexural * segments / length
        damping = structure.node_damping(ratio, omega, stiffness)
        member["node_damping"] = _q(damping, "N*m*s/rad")
        text = (
            f"flexible body '{body.name}': damping ratio {ratio!r} of the first bending mode as stiffness-proportional "
            f"node damping c = 2 zeta k / omega_1 = {damping:.6g} N m s/rad (k = E I / l = {stiffness:.6g} N m/rad, "
            f"omega_1 = {omega:.6g} rad/s the unloaded chain's first mode), time constant 1 / (zeta omega_1) = "
            f"{1.0 / (ratio * omega):.6g} s; higher modes n get zeta omega_n / omega_1"
        )
        carried = sum(_subtree_mass(bodies, name) for name in member.get("carries", []))
        if carried > 0.0:
            lowest, at = structure.lowest_carried_frequency(root, end, segments, length, flexural, per_length, carried)
            realised = ratio * lowest / omega
            text += (
                f"; its carried mass {carried:.6g} kg lowers the first mode to {lowest:.6g} rad/s at worst (foot at "
                f"{at:.6g} m), so the realised ratio there is zeta omega_c / omega_1 = {realised:.6g}, time constant "
                f"{1.0 / (realised * lowest):.6g} s"
            )
        collector.notes.append(text + " (DES-047, BLD-040, ruling 78)")


# ===== Transmissions and signals ========================================


def transmission_damping(ratio: float, stiffness: float, driven_mass: float) -> float:
    """The output damper D that gives a compliant transmission's driven mode the damping ratio `ratio` (BLD-041,
    ruling 78).

    Derivation: with the shaft held, the driven subtree (mass m along a prismatic output, inertia about a revolute
    one) on the coupling's spring k and damper D at the output obeys m x'' + D x' + k x = 0, omega = sqrt(k / m) and
    D = 2 zeta m omega, so D = 2 zeta sqrt(k m); its free decay has the logarithmic decrement 2 pi zeta /
    sqrt(1 - zeta^2) and the time constant 1 / (zeta omega) = 2 m / D. m is the driven mass the native translation's
    mode line uses (ruling 45; its subtree's bodies and member chains, `driven.driven_mass`); a body added at run
    time raises it, so the realised ratio is D / (2 sqrt(k m_run)), which the run's damping line prints.

    A gear pair's output is revolute (BLD-041, round 8 ruling 1): with the shaft held, the driven subtree turns about
    the driven joint's axis on the gear's rotational spring k (N m/rad) and damper D (N m s/rad) at the output, the
    stretch theta_s / N - theta_o with theta_s = 0, so I theta'' + D theta' + k theta = 0 and the same algebra gives
    D = 2 zeta sqrt(k I), omega = sqrt(k / I), time constant 2 I / D; I is the subtree's inertia about that axis at
    the reference configuration (`driven.driven_inertia`), passed here as `driven_mass`. With the shaft free the
    stiff mode moves the reduced inertia I N^2 I_s / (I + N^2 I_s) as well, so it is damped more than the stated
    ratio, which is defined on the held shaft (ruling 80)."""
    return 2.0 * ratio * math.sqrt(stiffness * driven_mass)


def transmission_values(component: ComponentInstance, registry: Registry) -> Mapping[str, Any]:
    """The transmission instance's part values with its concrete overrides (the build's and the run line's one source
    of its stated `damping_ratio`, BLD-041); raises RegistryError."""
    concrete = {key: value for key, value in component.overrides.items() if open_name(value) is None}
    return registry.resolve_part(component.part, concrete).values


def _no_stiffness(part: str, kind: ComponentType, registry: Registry) -> str:
    """A transmission below the tier that gives it a stiffness has no engine form (BLD-005)."""
    reason = f"part '{part}' at tier '{registry.resolve_part(part).tier}' sets no stiffness, which the engine needs"
    for tier in kind.tiers:
        if "stiffness" in tier.parameters:
            return f"{reason}; choose a part at tier '{tier.name}' (BLD-005)"
    return reason


# The forms without a self-locking row in the engine: what a refusal calls each, and the rows that say so.
UNLOCKED: dict[str, tuple[str, str]] = {
    "belt_pulley": ("a belt", "BLD-005"),
    "gear_pair": ("a gear pair", "LIB-040, BLD-045"),
}


def _transmission(
    component: ComponentInstance,
    registry: Registry,
    child_joints: dict[str, Joint],
    collector: Collector,
) -> tuple[dict[str, Any], float, str] | None:
    """The neutral transmission entry without its damping, its stated damping ratio and its driven body (the damping
    needs the driven mass, counted on the validated model, `_damped`)."""
    kind = registry.component_type(component.type)
    shaft_mounts = {mount.name for mount in kind.mechanical.mounts if mount.kind == "shaft"}
    shaft: str | None = None
    driven: str | None = None
    driven_body = ""
    for binding in component.mechanical:
        if binding.mount in shaft_mounts and isinstance(binding.joint, str):
            shaft = binding.joint
        elif isinstance(binding.body, str):
            joint = child_joints.get(binding.body)
            if joint is not None:
                driven = joint.name
                driven_body = joint.child
    label = f"transmission '{component.name}'"
    if shaft is None or driven is None:
        collector.failures.append(f"{label}: needs a shaft joint and a driven body on a joint (BLD-005)")
        return None
    try:
        values = transmission_values(component, registry)
    except RegistryError as error:
        collector.failures.append(f"{label}: {error} (BLD-027)")
        return None
    if "stiffness" not in values:
        collector.failures.append(f"{label}: {_no_stiffness(component.part, kind, registry)}")
        return None
    ratio = float(values["ratio"])
    entry: dict[str, Any] = {
        "type": kind.transmission,
        "name": component.name,
        "shaft_joint": shaft,
        "driven_joint": driven,
        "efficiency": float(values["efficiency"]),
        "slip": float(values.get("slip", 0.0)),
        "stiffness": _q(float(values["stiffness"]), "N/m"),
        "backlash": _q(float(values.get("backlash", 0.0)), "m"),
    }
    ratio_value = float(values.get("damping_ratio", 0.0))
    if not 0.0 <= ratio_value < 1.0:
        collector.failures.append(
            f"{label}: damping_ratio {ratio_value!r}: a modal damping ratio in [0, 1) (LIB-035, BLD-041)"
        )
        return None
    if kind.transmission in UNLOCKED and bool(values["self_locking"]):
        what, rows = UNLOCKED[kind.transmission]
        collector.failures.append(
            f"{label}: part '{component.part}' is self-locking, which {what} cannot be: the engine's self-locking row "
            f"is the lead screw's ({rows})"
        )
        return None
    if kind.transmission == "gear_pair":
        entry["ratio"] = ratio
        entry["stiffness"] = _q(float(values["stiffness"]), "N*m/rad")
        entry["backlash"] = _q(float(values.get("backlash", 0.0)), "rad")
    elif kind.transmission == "belt_pulley":
        entry["pulley_radius"] = _q(ratio, "m")
    else:
        entry["lead"] = _q(ratio * 2.0 * math.pi, "m")
        entry["self_locking"] = bool(values["self_locking"])
    return entry, ratio_value, driven_body


def _damped(model: PhysicsModel, data: dict[str, Any], stated: Sequence[tuple[float, str]]) -> PhysicsModel:
    """The model with each damped transmission's D = 2 zeta sqrt(k m) (BLD-041), m the driven mass the native
    translation's mode line uses (`driven.driven_mass`: the driven subtree's bodies and the member chains rooted in
    it, the mass the engine moves with the driven joint), for a gear pair D = 2 zeta sqrt(k I) with I that subtree's
    inertia about the driven joint's axis (`driven.driven_inertia`); unchanged when no ratio is above 0."""
    if all(ratio == 0.0 for ratio, _ in stated):
        return model
    for entry, (ratio, driven_body) in zip(data["transmissions"], stated, strict=True):
        if ratio > 0.0:
            stiffness = _number(entry["stiffness"])
            if entry["type"] == "gear_pair":
                inertia = driven_inertia(model, driven_body)
                entry["damping"] = _q(transmission_damping(ratio, stiffness, inertia), "N*m*s/rad")
                continue
            entry["damping"] = _q(transmission_damping(ratio, stiffness, driven_mass(model, driven_body)), "N*s/m")
    return PhysicsModel.model_validate(data)


def _rotor_inertias(design: Design, registry: Registry) -> dict[str, tuple[float, list[str]]]:
    """Shaft joint name -> the rotor inertia of the actuator instances whose shaft mount binds it (kg m^2), and their
    names.

    Rotor inertia has one source, the motor instance's `rotor_inertia` (coordinator ruling 2026-11-04, BLD-034): the
    shaft body's axial inertia is set to it and the signal layer reads the same value (SIG-037)."""
    rotors: dict[str, tuple[float, list[str]]] = {}
    for component in design.components:
        if not registry.has_type(component.type):
            continue
        kind = registry.component_type(component.type)
        if kind.category != "actuator":
            continue
        concrete = {key: value for key, value in component.overrides.items() if open_name(value) is None}
        try:
            values = registry.resolve_part(component.part, concrete).values
        except RegistryError:
            continue
        inertia = values.get("rotor_inertia")
        if not isinstance(inertia, float) or isinstance(inertia, bool):
            continue
        shafts = {mount.name for mount in kind.mechanical.mounts if mount.kind == "shaft"}
        for binding in component.mechanical:
            if binding.mount in shafts and isinstance(binding.joint, str):
                total, motors = rotors.get(binding.joint, (0.0, []))
                rotors[binding.joint] = (total + inertia, [*motors, component.name])
    return rotors


def _check_one_actuator_per_shaft(rotors: Mapping[str, tuple[float, list[str]]], collector: Collector) -> None:
    """Two actuators on one shaft joint would sum their rotor inertias into one body, which the signal layer then
    refuses (SIG-037); the build refuses first, naming both (BLD-034)."""
    for joint in sorted(rotors):
        motors = rotors[joint][1]
        if len(motors) > 1:
            names = ", ".join(f"'{name}'" for name in motors)
            collector.failures.append(
                f"shaft joint '{joint}': driven by actuators {names}; one actuator per shaft joint (BLD-034)"
            )


def _check_rotor_bodies(design: Design, rotors: Mapping[str, tuple[float, list[str]]], collector: Collector) -> None:
    """A shaft body's axial inertia is its motor's rotor inertia (BLD-034); a declared one would be a second source."""
    bodies = {body.name: body for body in design.bodies}
    for joint in design.joints:
        if joint.name not in rotors:
            continue
        body = bodies.get(joint.child)
        if body is not None and isinstance(body.mass_properties, MassProperties):
            motors = ", ".join(f"'{name}'" for name in rotors[joint.name][1])
            collector.failures.append(
                f"body '{body.name}': declares its own mass properties, but its axial inertia is the rotor inertia "
                f"of motor {motors} on shaft joint '{joint.name}' (BLD-034)"
            )


def with_rotor(properties: mass.MassProperties, axis: Sequence[float], rotor: float) -> mass.MassProperties:
    """`properties` with its axial inertia about the joint axis through the center of mass set to `rotor` (kg m^2):
    I + (J - a^T I a) a a^T, so a^T I' a = J. The rotor turns about the shaft axis, which the design puts through the
    shaft body's origin; a shaft body's center of mass on that axis makes the two the same."""
    norm = math.sqrt(sum(value * value for value in axis))
    a = [value / norm for value in axis]
    i = properties.inertia
    axial = sum(a[r] * i[r][c] * a[c] for r in range(3) for c in range(3))
    added = rotor - axial

    def row(r: int) -> mass.Vector:
        return (i[r][0] + added * a[r] * a[0], i[r][1] + added * a[r] * a[1], i[r][2] + added * a[r] * a[2])

    return mass.MassProperties(properties.mass, properties.com, (row(0), row(1), row(2)))


def _load_torque_joints(design: Design, registry: Registry) -> list[str]:
    joints: list[str] = []
    for component in design.components:
        if not registry.has_type(component.type):
            continue
        kind = registry.component_type(component.type)
        if kind.category != "actuator":
            continue
        shafts = {mount.name for mount in kind.mechanical.mounts if mount.kind == "shaft"}
        for binding in component.mechanical:
            if binding.mount in shafts and isinstance(binding.joint, str) and binding.joint not in joints:
                joints.append(binding.joint)
    return joints


# ===== Physics model ====================================================


def element_kinds(model: PhysicsModel) -> list[tuple[str, str]]:
    """Every element of the model as (kind, name); kinds are the vocabulary `supported_elements` uses."""
    elements: list[tuple[str, str]] = []
    for shape in model.world_shapes:
        elements.append((f"shape.{shape.shape}", WORLD))
    if model.contacts is not None:
        elements.append(("contacts", "contacts"))
    for body in model.bodies:
        elements.append(("body", body.name))
        if body.joint is not None:
            elements.append((f"joint.{body.joint.type}", body.joint.name))
        for shape in body.shapes:
            elements.append((f"shape.{shape.shape}", body.name))
    for constraint in model.constraints:
        elements.append((f"constraint.{constraint.type}", constraint.name))
    for member in model.lumped_members:
        elements.append(("lumped_member", member.name))
    for transmission in model.transmissions:
        elements.append((f"transmission.{transmission.type}", transmission.name))
    for rope in model.ropes:
        elements.append(("rope", rope.name))
    return elements


def build_physics(
    design: Design,
    registry: Registry,
    materials: dict[str, Material],
    collector: Collector,
    *,
    blob: str,
    supported_elements: Collection[str] | None,
    adapter: str,
    step_importer: StepImporter | None,
    base: Path | None,
    rigid_members: bool,
) -> PhysicsOutput:
    """`rigid_members` builds flexible bodies as rigid bodies: no lumped members, the member list kept (BLD-033)."""
    empty = PhysicsOutput(None, (), ())
    _scan_pending(design, registry, rigid_members, collector)
    ordered = _order(design, collector)
    _check_bodies(design, materials, collector)
    _check_backlash(design, collector)
    _check_bindings(design, registry, collector)
    if not rigid_members:
        _check_supports(design, collector)
        _check_carried_travel(design, registry, collector)
    rotors = _rotor_inertias(design, registry)
    _check_one_actuator_per_shaft(rotors, collector)
    _check_rotor_bodies(design, rotors, collector)
    collector.failures.extend(drag.missing_density(design))
    if len(collector.pending) > 0 or len(collector.failures) > 0:
        return empty
    if not rigid_members:
        _check_bending_plane(design, ordered, collector)
    child_joints = {joint.child: joint for joint in design.joints}
    bodies: list[dict[str, Any]] = []
    shapes: dict[str, list[dict[str, Any]]] = {}
    lumped: list[dict[str, Any]] = []
    structural: list[dict[str, Any]] = []
    flexible_bodies: dict[str, tuple[Body, CalibrationScales | None]] = {}
    for body, joint in ordered:
        material = materials[_name(body.material)]
        geometry = body.geometry
        body_shapes: list[dict[str, Any]] = []
        if isinstance(geometry, PrimitiveGeometry):
            body_shapes = _primitive_shapes(geometry, material.name)
        if isinstance(body.mass_properties, MassProperties):
            properties = _declared(body.mass_properties)
        elif isinstance(geometry, PrimitiveGeometry):
            properties = primitive_mass(geometry, material.density.typ)
        else:
            raise TypeError(f"body '{body.name}' has neither declared mass properties nor primitives")
        if isinstance(geometry, StepGeometry):
            body_shapes = _step_body(body, geometry, properties, material.density.typ, step_importer, base, collector)
        if joint.name in rotors and joint.axis is not None and not isinstance(joint.axis, OpenValue):
            properties = with_rotor(properties, [float(value) for value in joint.axis], rotors[joint.name][0])
        shapes[body.name] = body_shapes
        bodies.append(
            {
                "name": body.name,
                "mass": _q(properties.mass, "kg"),
                "com": _v(properties.com, "m"),
                "inertia": _inertia_entry(properties),
                "material": material.name,
                "parent": joint.parent,
                "joint": _joint(joint),
                "shapes": body_shapes,
            }
        )
        if body.catalog_part is not None:
            bodies[-1]["catalog_part"] = body.catalog_part.part
        body_drag = drag.body_drag(body, collector.notes, collector.failures)
        if body_drag is not None:
            bodies[-1]["drag"] = body_drag
        if body.flexible is not None:
            member, entry, scales = _flexible(body, material, design, registry, collector, rigid_members)
            structural.append(entry)
            if not rigid_members:
                lumped.append(member)
                flexible_bodies[member["name"]] = (body, scales)
    _member_damping(lumped, flexible_bodies, bodies, collector)
    contact = design.environment.contact
    exclusions: set[tuple[str, str]] = set()
    data: dict[str, Any] = {
        "schema_version": 1,
        "design": {"name": design.name, "version": design.version, "blob": blob},
        "gravity": _v(_floats(design.environment.gravity), "m/s**2"),
        "bodies": bodies,
        "lumped_members": lumped,
        "transmissions": [],
        "signals": {
            "load_torque_joints": _load_torque_joints(design, registry),
            "pose_bodies": [body.name for body, _joint_entry in ordered],
        },
        "structural_members": structural,
        "ropes": _ropes(design, registry, collector),
        "fastenings": structure.fastenings(design),
        **drag.environment_entries(design),
    }
    if len(design.closures) > 0:
        data["constraints"] = _closures(design, ordered)
    if contact is not None:
        exclusions = {(min(pair), max(pair)) for pair in contact.exclusions}

        def parameters(source: Any) -> dict[str, Any]:
            return {
                "stiffness": _q(_f(source.stiffness), "N/m"),
                "damping": _q(_f(source.damping), "N*s/m"),
                "friction": _f(source.friction),
            }

        data["contacts"] = {
            "default": parameters(contact.default),
            "pairs": [{**parameters(pair), "materials": list(pair.materials)} for pair in contact.pairs],
            "exclusions": [list(pair) for pair in contact.exclusions],
        }
        if contact.floor is not None:
            normal = contact.floor.normal
            offset = _f(contact.floor.offset)
            data["world_shapes"] = [
                {
                    "shape": "plane",
                    "position": _v((normal[0] * offset, normal[1] * offset, normal[2] * offset), "m"),
                    "orientation": list(mass.z_to(normal)),
                    "material": FLOOR_MATERIAL,
                }
            ]
    stated: list[tuple[float, str]] = []
    for component in design.components:
        if registry.has_type(component.type) and registry.component_type(component.type).category == "transmission":
            if registry.component_type(component.type).transmission is None:
                collector.failures.append(
                    f"transmission '{component.name}': type '{component.type}' has no neutral transmission model: its "
                    f"catalog entry names none under 'transmission' ({', '.join(get_args(TransmissionForm))})"
                )
                continue
            transmission = _transmission(component, registry, child_joints, collector)
            if transmission is not None:
                data["transmissions"].append(transmission[0])
                stated.append(transmission[1:])
    _check_overlap(ordered, shapes, exclusions, design.closures, collector)
    if len(collector.failures) > 0:
        return empty
    try:
        model = _damped(PhysicsModel.model_validate(data), data, stated)
    except ValidationError as error:
        collector.failures.extend(f"physics model: {message}" for message in format_errors(error))
        return empty
    if supported_elements is not None:
        supported = set(supported_elements)
        for kind, name in element_kinds(model):
            if kind not in supported:
                collector.failures.append(f"element '{name}' ({kind}): adapter '{adapter}' cannot map it (BLD-024)")
        if len(collector.failures) > 0:
            return empty
    records: list[LumpedRecord] = []
    for lumped_member in model.lumped_members:
        flexible, scales = flexible_bodies[lumped_member.name]
        if flexible.flexible is not None:
            try:
                records.append(lumped_record(flexible.name, lumped_member, flexible.flexible, scales))
            except structure.ChainError as error:
                root, end, segments = lumped_member.root, lumped_member.end, int(lumped_member.segments)
                collector.failures.append(structure.chain_failure(flexible.name, root, end, segments, error))
    if len(collector.failures) > 0:
        return empty
    return PhysicsOutput(model, model.structural_members, tuple(records))


def _ropes(design: Design, registry: Registry, collector: Collector) -> list[dict[str, Any]]:
    """Ropes with both ends on bodies, as neutral lumped chains (BLD-032); a rope ending at a case payload is
    noted and left to the case (the payload is placed at run time)."""
    out: list[dict[str, Any]] = []
    for rope in design.ropes:
        part = registry.part(rope.part)
        element = structure.rope_element(rope, part.values)
        if element is not None:
            element.update(drag.rope_drag(rope, part, collector.notes, collector.failures))
        if element is None:
            collector.notes.append(
                f"rope '{rope.name}': its to end is case payload '{rope.to_end.payload}'; not emitted until the case "
                "places the payload (BLD-032)"
            )
            continue
        out.append(element)
    return out


def payload_ropes(design: Design, registry: Registry, collector: Collector) -> tuple[Rope, ...]:
    """The neutral rope of each design rope ending at a case payload, for the run to hang its payload on (BLD-032);
    its drag failures and notes go to `collector` (BLD-042)."""
    out: list[Rope] = []
    for rope in design.ropes:
        part = registry.part(rope.part)
        element = structure.payload_rope_element(rope, part.values)
        if element is not None:
            element.update(drag.rope_drag(rope, part, collector.notes, collector.failures))
            out.append(Rope.model_validate(element))
    return tuple(out)


def _name(value: str | OpenValue) -> str:
    if isinstance(value, str):
        return value
    raise TypeError(f"open value {value} reached the physics build")
