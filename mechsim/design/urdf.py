"""URDF import (DES-021, DES-022, DES-024, DES-027, DES-037, DES-051): a URDF file parsed with the standard library's
XML parser into a `UrdfImportResult`, and from it a design document the loader accepts.

Conventions (DES-021 row): URDF is SI; a joint `origin` (xyz, rpy as fixed-axis roll, pitch, yaw,
R = Rz(yaw) Ry(pitch) Rx(roll)) is the joint frame in the parent link frame, the design's joint `placement`; the child
link frame is the joint frame at zero displacement, as in the design. The inertial `origin` xyz is the centre of mass in
the link frame; its rpy turns the inertia tensor's axes, so the design's tensor about the centre of mass in the body
frame is R I R^T. The root link (the one link that is no joint's child) is the world when it has no `<inertial>`;
with one it becomes a body fixed to the world at the origin by the joint `world_<root>`.

`python -m mechsim.design.urdf <file.urdf> --out <design.yaml> [--material <name>] [--process <kind>]` writes the
design file.
"""

from __future__ import annotations

import argparse
import io
import math
import os
import re
import sys
import xml.etree.ElementTree as ElementTree
from collections.abc import Sequence
from pathlib import Path
from typing import Any, Literal

import numpy
from ruamel.yaml import YAML

from mechsim.design.cad import (
    MassPropertiesSI,
    Quaternion,
    UrdfBody,
    UrdfImporter,
    UrdfImportResult,
    UrdfJoint,
    UrdfMesh,
    UrdfShape,
    Vector3,
)
from mechsim.design.schema import WORLD, JointType
from mechsim.textfiles import write_fresh

DEFAULT_GRAVITY = "-9.81 m/s**2"
DEFAULT_AMBIENT = "298.15 K"
DEFAULT_VERSION = "0.1.0"
SIMPLE_PROCESSES = ("machined", "molded", "extrusion")
TRIANGLE_SLACK = 1e-12
_JOINT_TYPES: dict[str, JointType] = {
    "fixed": "fixed",
    "revolute": "revolute",
    "continuous": "revolute",
    "prismatic": "prismatic",
    "floating": "free",
    "planar": "planar",
}
_LIMITED = ("revolute", "prismatic")
_AXIS_TYPES = ("revolute", "continuous", "prismatic", "planar")
_DOF_COUNTS: dict[str, tuple[int, int]] = {
    "revolute": (0, 1),
    "prismatic": (1, 0),
    "fixed": (0, 0),
    "planar": (2, 1),
    "free": (3, 3),
}
_NAME = re.compile(r"^[a-z][a-z0-9_]*$")


class UrdfError(ValueError):
    """A URDF file that cannot be imported; the message names the file and the element."""


def design_name(text: str) -> str | None:
    """The design name of a URDF name: lower case, every character outside a-z and 0-9 an underscore; None when the
    result does not start with a letter."""
    mapped = re.sub(r"[^a-z0-9]", "_", text.lower())
    if _NAME.match(mapped) is None:
        return None
    return mapped


def rpy_matrix(roll: float, pitch: float, yaw: float) -> tuple[Vector3, Vector3, Vector3]:
    """R = Rz(yaw) Ry(pitch) Rx(roll), rows."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rpy_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """The unit quaternion (w first) of Rz(yaw) Ry(pitch) Rx(roll), the product qz qy qx of half-angle rotations."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


class _Reader:
    def __init__(self, path: Path) -> None:
        self.path = path

    def error(self, message: str) -> UrdfError:
        return UrdfError(f"{self.path}: {message}")

    def numbers(self, element: ElementTree.Element, attribute: str, count: int, what: str, default: str) -> list[float]:
        text = element.get(attribute, default)
        parts = text.split()
        if len(parts) != count:
            raise self.error(f"{what}: {attribute} needs {count} numbers, got {text!r}")
        values: list[float] = []
        for part in parts:
            try:
                value = float(part)
            except ValueError as error:
                raise self.error(f"{what}: {attribute} {text!r} is not a number list") from error
            if not math.isfinite(value):
                raise self.error(f"{what}: {attribute} must be finite, got {text!r}")
            values.append(value)
        return values

    def number(self, element: ElementTree.Element, attribute: str, what: str, default: str | None = None) -> float:
        text = element.get(attribute, default)
        if text is None:
            raise self.error(f"{what}: missing {attribute}")
        return self.numbers(element, attribute, 1, what, text)[0]

    def origin(self, parent: ElementTree.Element, what: str) -> tuple[Vector3, tuple[float, float, float]]:
        element = parent.find("origin")
        if element is None:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        xyz = self.numbers(element, "xyz", 3, f"{what} origin", "0 0 0")
        rpy = self.numbers(element, "rpy", 3, f"{what} origin", "0 0 0")
        return (xyz[0], xyz[1], xyz[2]), (rpy[0], rpy[1], rpy[2])


class XmlUrdfImporter(UrdfImporter):
    """The URDF importer on `xml.etree.ElementTree`; every structure error names its element."""

    def import_file(self, path: Path) -> UrdfImportResult:
        reader = _Reader(path)
        try:
            root = ElementTree.parse(path).getroot()
        except ElementTree.ParseError as error:
            raise reader.error(f"not well-formed XML: {error}") from error
        except OSError as error:
            raise reader.error(f"cannot read: {error}") from error
        if root.tag != "robot":
            raise reader.error(f"root element is <{root.tag}>, not <robot>")
        robot = _mapped(reader, root.get("name", ""), "robot")
        links = _links(reader, root)
        joints = _joints(reader, root, links)
        root_link = _root_link(reader, links, joints)
        bodies: list[UrdfBody] = []
        result_joints: list[UrdfJoint] = []
        root_is_world = links[root_link][1].find("inertial") is None
        world_meshes: list[UrdfMesh] = []
        if root_is_world:
            world_what = f"link {links[root_link][0]!r}"
            shapes, world_meshes = _geometry(reader, world_what, links[root_link][1])
            if len(shapes) > 0:
                raise reader.error(
                    f"{world_what}: the root link is the world, and the design model holds no collision shapes on it; "
                    "give the link an <inertial> so it becomes a body fixed to the world"
                )
        else:
            bodies.append(_body(reader, root_link, links[root_link]))
            fixed = f"world_{root_link}"
            if fixed in {joint.name for joint in joints.values()}:
                raise reader.error(f"joint {fixed!r}: the root link's world joint collides with a joint")
            result_joints.append(UrdfJoint(name=fixed, type="fixed", parent=WORLD, child=root_link))
        order = _tree_order(root_link, joints)
        for link in order:
            bodies.append(_body(reader, link, links[link]))
        for joint in sorted(joints.values(), key=lambda item: order.index(item.child)):
            if root_is_world and joint.parent == root_link:
                joint = joint.model_copy(update={"parent": WORLD})
            result_joints.append(joint)
        if len(bodies) == 0:
            raise reader.error(f"robot {robot!r} has no body: its only link is the world")
        return UrdfImportResult(
            name=robot, source=path.name, bodies=bodies, joints=result_joints, world_meshes=world_meshes
        )


def _mapped(reader: _Reader, text: str, what: str) -> str:
    name = design_name(text)
    if name is None:
        raise reader.error(f"{what} {text!r}: name does not map to a design name (lower case, starting with a letter)")
    return name


_Links = dict[str, tuple[str, ElementTree.Element]]


def _links(reader: _Reader, root: ElementTree.Element) -> _Links:
    """Links by design name, each with its URDF name and element."""
    links: _Links = {}
    seen: set[str] = set()
    for element in root.findall("link"):
        urdf_name = element.get("name")
        if urdf_name is None:
            raise reader.error("a <link> has no name")
        if urdf_name in seen:
            raise reader.error(f"link {urdf_name!r}: duplicate link name")
        seen.add(urdf_name)
        name = _mapped(reader, urdf_name, "link")
        if name in links:
            raise reader.error(f"link {urdf_name!r}: maps to {name!r}, as link {links[name][0]!r} does")
        links[name] = (urdf_name, element)
    if len(links) == 0:
        raise reader.error("robot has no <link>")
    return links


def _joints(reader: _Reader, root: ElementTree.Element, links: _Links) -> dict[str, UrdfJoint]:
    joints: dict[str, UrdfJoint] = {}
    mapped: dict[str, str] = {}
    children: dict[str, str] = {}
    for element in root.findall("joint"):
        urdf_name = element.get("name")
        if urdf_name is None:
            raise reader.error("a <joint> has no name")
        if urdf_name in joints:
            raise reader.error(f"joint {urdf_name!r}: duplicate joint name")
        name = _mapped(reader, urdf_name, "joint")
        if name in mapped:
            raise reader.error(f"joint {urdf_name!r}: maps to {name!r}, as joint {mapped[name]!r} does")
        mapped[name] = urdf_name
        joint = _joint(reader, urdf_name, name, element, links)
        if joint.child in children:
            raise reader.error(
                f"joint {urdf_name!r}: link {links[joint.child][0]!r} is already the child of joint"
                f" {children[joint.child]!r};"
                " URDF is a tree"
            )
        children[joint.child] = urdf_name
        joints[urdf_name] = joint
    return joints


def _joint(reader: _Reader, urdf_name: str, name: str, element: ElementTree.Element, links: _Links) -> UrdfJoint:
    what = f"joint {urdf_name!r}"
    urdf_type = element.get("type")
    if urdf_type is None or urdf_type not in _JOINT_TYPES:
        raise reader.error(f"{what}: type {urdf_type!r} has no library joint type (DES-024)")
    if element.find("mimic") is not None:
        raise reader.error(f"{what}: <mimic> has no library equivalent (DES-024)")
    ends: list[str] = []
    for tag in ("parent", "child"):
        end = element.find(tag)
        link = None
        if end is not None:
            link = end.get("link")
        if link is None:
            raise reader.error(f"{what}: missing <{tag} link=...>")
        mapped = design_name(link)
        if mapped is None or mapped not in links or links[mapped][0] != link:
            raise reader.error(f"{what}: {tag} link {link!r} is not a link of the robot")
        ends.append(mapped)
    if ends[0] == ends[1]:
        raise reader.error(f"{what}: joins link {links[ends[0]][0]!r} to itself")
    position, rpy = reader.origin(element, what)
    axis: Vector3 | None = None
    if urdf_type in _AXIS_TYPES:
        axis = _axis(reader, element, what)
    lower: float | None = None
    upper: float | None = None
    limit = element.find("limit")
    if urdf_type in _LIMITED:
        if limit is None:
            raise reader.error(f"{what}: a {urdf_type} joint needs <limit>")
        lower = reader.number(limit, "lower", f"{what} limit", "0")
        upper = reader.number(limit, "upper", f"{what} limit", "0")
        if lower >= upper:
            raise reader.error(f"{what}: limit lower {lower} must be below upper {upper}")
    damping = 0.0
    friction = 0.0
    dynamics = element.find("dynamics")
    if dynamics is not None:
        damping = reader.number(dynamics, "damping", f"{what} dynamics", "0")
        friction = reader.number(dynamics, "friction", f"{what} dynamics", "0")
        if damping < 0.0 or friction < 0.0:
            raise reader.error(f"{what}: dynamics damping and friction must not be negative")
    return UrdfJoint(
        name=name,
        type=_JOINT_TYPES[urdf_type],
        parent=ends[0],
        child=ends[1],
        position=position,
        orientation=rpy_quaternion(*rpy),
        axis=axis,
        lower=lower,
        upper=upper,
        damping=damping,
        friction=friction,
    )


def _axis(reader: _Reader, element: ElementTree.Element, what: str) -> Vector3:
    axis_element = element.find("axis")
    values = [1.0, 0.0, 0.0]
    if axis_element is not None:
        values = reader.numbers(axis_element, "xyz", 3, f"{what} axis", "1 0 0")
    norm = math.sqrt(sum(value * value for value in values))
    if norm == 0.0:
        raise reader.error(f"{what}: axis is the zero vector")
    return (values[0] / norm, values[1] / norm, values[2] / norm)


def _root_link(reader: _Reader, links: _Links, joints: dict[str, UrdfJoint]) -> str:
    children = {joint.child for joint in joints.values()}
    roots = [link for link in links if link not in children]
    if len(roots) == 0:
        raise reader.error("kinematic loop: every link is a joint's child; URDF is a tree")
    if len(roots) > 1:
        names = ", ".join(repr(links[link][0]) for link in roots)
        raise reader.error(f"more than one root link: {names}; URDF is a tree")
    reached = set(_tree_order(roots[0], joints)) | {roots[0]}
    unreached = [link for link in links if link not in reached]
    if len(unreached) > 0:
        names = ", ".join(repr(links[link][0]) for link in unreached)
        raise reader.error(f"kinematic loop through links {names}")
    if roots[0] != WORLD and WORLD in links:
        raise reader.error(f"link {links[WORLD][0]!r}: the name {WORLD!r} is the world, kept for the root link")
    return roots[0]


def _tree_order(root: str, joints: dict[str, UrdfJoint]) -> list[str]:
    order: list[str] = []
    pending = [root]
    while len(pending) > 0:
        link = pending.pop(0)
        for joint in joints.values():
            if joint.parent == link:
                order.append(joint.child)
                pending.append(joint.child)
    return order


def _body(reader: _Reader, name: str, link: tuple[str, ElementTree.Element]) -> UrdfBody:
    urdf_name, element = link
    what = f"link {urdf_name!r}"
    if name == WORLD:
        raise reader.error(f"{what}: the world link carries no <inertial>")
    inertial = element.find("inertial")
    if inertial is None:
        raise reader.error(f"{what}: no <inertial>; only the root link may go without one (it is then the world)")
    mass_element = inertial.find("mass")
    if mass_element is None:
        raise reader.error(f"{what}: <inertial> has no <mass>")
    mass = reader.number(mass_element, "value", f"{what} mass")
    if mass <= 0.0:
        raise reader.error(f"{what}: mass must be positive, got {mass}")
    inertia_element = inertial.find("inertia")
    if inertia_element is None:
        raise reader.error(f"{what}: <inertial> has no <inertia>")
    terms = [
        reader.number(inertia_element, key, f"{what} inertia") for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    ]
    _check_inertia(reader, what, terms)
    com, rpy = reader.origin(inertial, f"{what} inertial")
    tensor = _rotated(terms, rpy_matrix(*rpy))
    properties = MassPropertiesSI(mass=mass, center_of_mass=com, inertia=tensor)
    shapes, meshes = _geometry(reader, what, element)
    return UrdfBody(name=name, mass_properties=properties, shapes=shapes, meshes=meshes)


def _geometry(reader: _Reader, what: str, element: ElementTree.Element) -> tuple[list[UrdfShape], list[UrdfMesh]]:
    """A link's collision primitives and its visual and collision meshes (checked to exist); visual primitives are
    display only and are not kept."""
    shapes: list[UrdfShape] = []
    meshes: list[UrdfMesh] = []
    roles: tuple[Literal["visual", "collision"], ...] = ("visual", "collision")
    for role in roles:
        for item in element.findall(role):
            geometry = item.find("geometry")
            if geometry is None:
                raise reader.error(f"{what}: a <{role}> has no <geometry>")
            mesh = geometry.find("mesh")
            if mesh is not None:
                meshes.append(_mesh(reader, what, role, mesh))
            elif role == "collision":
                shapes.append(_shape(reader, what, item, geometry))
    return shapes, meshes


def _check_inertia(reader: _Reader, what: str, terms: list[float]) -> None:
    ixx, iyy, izz, ixy, ixz, iyz = terms
    tensor = numpy.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
    principal = sorted(float(value) for value in numpy.linalg.eigvalsh(tensor))
    if principal[0] <= 0.0:
        raise reader.error(f"{what}: inertia tensor is not positive definite (principal moments {principal})")
    if principal[0] + principal[1] < principal[2] * (1.0 - TRIANGLE_SLACK):
        raise reader.error(f"{what}: inertia violates the triangle inequality on its principal moments {principal}")


def _rotated(
    terms: list[float], rotation: tuple[Vector3, Vector3, Vector3]
) -> tuple[float, float, float, float, float, float]:
    ixx, iyy, izz, ixy, ixz, iyz = terms
    tensor = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))
    out = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    for i in range(3):
        for j in range(3):
            out[i][j] = sum(rotation[i][k] * tensor[k][m] * rotation[j][m] for k in range(3) for m in range(3))
    return (out[0][0], out[1][1], out[2][2], out[0][1], out[0][2], out[1][2])


def _mesh(reader: _Reader, what: str, role: Literal["visual", "collision"], mesh: ElementTree.Element) -> UrdfMesh:
    reference = mesh.get("filename")
    if reference is None or reference == "":
        raise reader.error(f"{what}: a <{role}> mesh has no filename")
    if reference.startswith("package://"):
        raise reader.error(f"{what}: {role} mesh {reference!r}: package:// references cannot be resolved without ROS")
    local = reference
    if local.startswith("file://"):
        local = local[len("file://") :]
    path = reader.path.parent / local
    if not path.is_file():
        raise reader.error(f"{what}: missing {role} mesh file {reference!r} ({path})")
    return UrdfMesh(role=role, reference=reference, path=str(path))


def _shape(reader: _Reader, what: str, item: ElementTree.Element, geometry: ElementTree.Element) -> UrdfShape:
    position, rpy = reader.origin(item, f"{what} collision")
    orientation = rpy_quaternion(*rpy)
    box = geometry.find("box")
    cylinder = geometry.find("cylinder")
    sphere = geometry.find("sphere")
    if box is not None:
        size = reader.numbers(box, "size", 3, f"{what} box", "")
        _positive(reader, what, "box size", size)
        return UrdfShape(shape="box", position=position, orientation=orientation, size=(size[0], size[1], size[2]))
    if cylinder is not None:
        radius = reader.number(cylinder, "radius", f"{what} cylinder")
        length = reader.number(cylinder, "length", f"{what} cylinder")
        _positive(reader, what, "cylinder", [radius, length])
        return UrdfShape(shape="cylinder", position=position, orientation=orientation, radius=radius, length=length)
    if sphere is not None:
        radius = reader.number(sphere, "radius", f"{what} sphere")
        _positive(reader, what, "sphere radius", [radius])
        return UrdfShape(shape="sphere", position=position, orientation=orientation, radius=radius)
    raise reader.error(f"{what}: a <collision> geometry is not a box, cylinder, sphere or mesh")


def _positive(reader: _Reader, what: str, label: str, values: Sequence[float]) -> None:
    for value in values:
        if value <= 0.0:
            raise reader.error(f"{what}: {label} must be positive, got {value}")


# ===== Design document =================================================


def _length(values: Sequence[float]) -> list[str]:
    return [f"{value!r} m" for value in values]


def _shape_entry(shape: UrdfShape) -> dict[str, Any]:
    entry: dict[str, Any] = {"shape": shape.shape, "position": _length(shape.position)}
    entry["orientation"] = list(shape.orientation)
    if shape.size is not None:
        entry["size"] = _length(shape.size)
    if shape.radius is not None:
        entry["radius"] = f"{shape.radius!r} m"
    if shape.length is not None:
        entry["length"] = f"{shape.length!r} m"
    return entry


def _body_entry(
    body: UrdfBody, material: str | None, process: str | None, open_parameters: list[dict[str, Any]]
) -> dict[str, Any]:
    entry: dict[str, Any] = {"name": body.name}
    if material is not None:
        entry["material"] = material
    if process is not None:
        entry["process"] = {"kind": process}
    if len(body.shapes) > 0:
        entry["geometry"] = {"kind": "primitives", "shapes": [_shape_entry(shape) for shape in body.shapes]}
    else:
        parameter = f"{body.name}_geometry"
        entry["geometry"] = f"${{{parameter}}}"
        open_parameters.append(
            {
                "name": parameter,
                "dimension": "choice",
                "owed_by": "design owner",
                "note": f"URDF link {body.name!r} has no collision primitive; its meshes stay file references",
            }
        )
    properties = body.mass_properties
    ixx, iyy, izz, ixy, ixz, iyz = properties.inertia
    entry["mass_properties"] = {
        "mass": f"{properties.mass!r} kg",
        "com": _length(properties.center_of_mass),
        "inertia": {
            "ixx": f"{ixx!r} kg*m**2",
            "iyy": f"{iyy!r} kg*m**2",
            "izz": f"{izz!r} kg*m**2",
            "ixy": f"{ixy!r} kg*m**2",
            "ixz": f"{ixz!r} kg*m**2",
            "iyz": f"{iyz!r} kg*m**2",
        },
    }
    return entry


def _dof(joint: UrdfJoint, linear: bool) -> dict[str, Any]:
    entry: dict[str, Any] = {}
    if joint.lower is not None and joint.upper is not None:
        unit = "rad"
        if linear:
            unit = "m"
        entry["limits"] = {"lower": f"{joint.lower!r} {unit}", "upper": f"{joint.upper!r} {unit}"}
    if linear:
        entry["friction"] = f"{joint.friction!r} N"
        entry["damping"] = f"{joint.damping!r} N*s/m"
        entry["backlash"] = "0.0 m"
    else:
        entry["friction"] = f"{joint.friction!r} N*m"
        entry["damping"] = f"{joint.damping!r} N*m*s/rad"
        entry["backlash"] = "0.0 rad"
    return entry


def _joint_entry(joint: UrdfJoint) -> dict[str, Any]:
    entry: dict[str, Any] = {
        "name": joint.name,
        "type": joint.type,
        "parent": joint.parent,
        "child": joint.child,
        "placement": {"position": _length(joint.position), "orientation": list(joint.orientation)},
    }
    if joint.axis is not None:
        entry["axis"] = list(joint.axis)
    linear, angular = _DOF_COUNTS[joint.type]
    if linear > 0:
        entry["linear"] = [_dof(joint, True) for _ in range(linear)]
    if angular > 0:
        entry["angular"] = [_dof(joint, False) for _ in range(angular)]
    return entry


def design_document(
    result: UrdfImportResult, material: str | None = None, process: str | None = None
) -> dict[str, Any]:
    """The design file of `result`. Bodies take `material` and `process` (DES-037: URDF supplies neither); with either
    left None the key is omitted and the load rejects the body. A link with no collision primitive gets an open
    geometry. URDF carries no gravity or ambient temperature: the document states the URDF convention's gravity
    (0, 0, -9.81) m/s**2 and 298.15 K. Draft while any value is open, else release."""
    open_parameters: list[dict[str, Any]] = []
    bodies = [_body_entry(body, material, process, open_parameters) for body in result.bodies]
    status = "release"
    if len(open_parameters) > 0:
        status = "draft"
    document: dict[str, Any] = {
        "name": result.name,
        "version": DEFAULT_VERSION,
        "source_hash": "unset",
        "status": status,
        "description": f"Imported from URDF {result.source}.",
    }
    if len(open_parameters) > 0:
        document["open_parameters"] = open_parameters
    document["environment"] = {
        "gravity": ["0.0 m/s**2", "0.0 m/s**2", DEFAULT_GRAVITY],
        "ambient_temperature": DEFAULT_AMBIENT,
    }
    document["bodies"] = bodies
    document["joints"] = [_joint_entry(joint) for joint in result.joints]
    return document


def design_text(result: UrdfImportResult, out: Path, material: str | None = None, process: str | None = None) -> str:
    """The design file text for `out`: a header listing every mesh reference (DES-051) relative to the design file's
    folder, then the document."""
    lines = [f"# Imported from URDF {result.source} (mechsim.design.urdf); values SI with explicit units."]
    meshes = [(WORLD, mesh) for mesh in result.world_meshes]
    meshes.extend((body.name, mesh) for body in result.bodies for mesh in body.meshes)
    if len(meshes) > 0:
        lines.append("# Mesh references (DES-051), kept as files and never read, relative to this file:")
        for name, mesh in meshes:
            relative = os.path.relpath(mesh.path, out.parent.resolve())
            lines.append(f"#   {name} {mesh.role}: {Path(relative).as_posix()} (URDF: {mesh.reference})")
    yaml = YAML(typ="safe", pure=True)
    yaml.default_flow_style = None
    yaml.width = 120
    stream = io.StringIO()
    yaml.dump(design_document(result, material, process), stream)
    return "\n".join(lines) + "\n" + stream.getvalue()


def import_urdf(path: Path, out: Path, material: str | None = None, process: str | None = None) -> UrdfImportResult:
    """Import the URDF at `path` and write its design file to `out`."""
    if process is not None and process not in SIMPLE_PROCESSES:
        raise UrdfError(f"process {process!r} must be one of {', '.join(SIMPLE_PROCESSES)}")
    result = XmlUrdfImporter().import_file(path)
    write_fresh(out, design_text(result, out, material, process))
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m mechsim.design.urdf", description="Import a URDF as a design file")
    parser.add_argument("urdf", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="the design file to write")
    parser.add_argument("--material", default=None, help="every body's material (URDF supplies none, DES-037)")
    parser.add_argument("--process", default=None, choices=SIMPLE_PROCESSES, help="every body's process (DES-037)")
    arguments = parser.parse_args(argv)
    try:
        import_urdf(arguments.urdf, arguments.out, arguments.material, arguments.process)
    except UrdfError as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    sys.stdout.write(f"wrote {arguments.out}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
