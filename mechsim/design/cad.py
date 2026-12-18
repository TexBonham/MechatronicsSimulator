"""CAD import interface (DES-017 to DES-024): STEP and URDF importers, their result types, and the mass cross-check.

The STEP importer is `mechsim.design.step` (the optional extra `mechsim[cad]`); the URDF importer is
`mechsim.design.urdf`. The mass cross-check: declared values from Fusion or URDF are the design's values, the recomputed
values from STEP are compared with them (decisions log row 22).
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

from mechsim.design.schema import JointType

Name = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*$")]
Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


class _Result(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)


def _finite(values: list[float], what: str) -> None:
    for value in values:
        if not math.isfinite(value):
            raise ValueError(f"{what} must be finite, got {value}")


class MassPropertiesSI(_Result):
    """Mass, center of mass and inertia about it in the body frame, SI units."""

    mass: float = Field(gt=0.0)
    center_of_mass: Vector3
    inertia: tuple[float, float, float, float, float, float] = Field(description="ixx, iyy, izz, ixy, ixz, iyz")

    @model_validator(mode="after")
    def _finite_values(self) -> MassPropertiesSI:
        _finite([self.mass, *self.center_of_mass, *self.inertia], "mass properties")
        for value in self.inertia[:3]:
            if value <= 0.0:
                raise ValueError(f"principal inertia terms must be positive, got {value}")
        return self


class ConvexHull(_Result):
    """A convex hull in the body frame, metres; `faces` index `vertices` (empty when only the points are known)."""

    vertices: list[Vector3] = Field(min_length=4)
    faces: list[tuple[int, int, int]] = Field(default_factory=list)


class StepImportResult(_Result):
    """One body read from a STEP file (DES-017 to DES-020): the solids' volume and mass properties, the convex hulls
    and the DES-020 flag; the file's own length units, the decomposition's threshold and seed and the reader's
    messages are kept for the record (invariant 3, DES-019)."""

    body: Name
    volume: float = Field(gt=0.0)
    mass_properties: MassPropertiesSI
    hulls: list[ConvexHull]
    needs_mesh_contact: bool = Field(description="True when the shape needs true mesh contact, outside v1 (DES-020)")
    hull_volume: float = Field(default=0.0, ge=0.0, description="sum of the hull volumes, m**3")
    body_size: float = Field(default=0.0, ge=0.0, description="largest edge of the solids' bounding box, m")
    solids: int = Field(default=1, ge=1)
    file_units: list[str] = Field(default_factory=list, description="the length unit names the file declares")
    threshold: float | None = None
    seed: int | None = None
    messages: list[str] = Field(default_factory=list, description="the STEP reader's messages, never printed")


class UrdfShape(_Result):
    """A collision primitive in the link frame: URDF box (full size), cylinder (axis along its own z) or sphere."""

    shape: Literal["box", "cylinder", "sphere"]
    position: Vector3 = (0.0, 0.0, 0.0)
    orientation: Quaternion = (1.0, 0.0, 0.0, 0.0)
    size: Vector3 | None = None
    radius: float | None = None
    length: float | None = None


class UrdfMesh(_Result):
    """A visual or collision mesh kept as a file reference (DES-051): `reference` as the URDF writes it, `path` the
    file it resolves to relative to the URDF file; the geometry is never read."""

    role: Literal["visual", "collision"]
    reference: str
    path: str


class UrdfBody(_Result):
    name: Name
    mass_properties: MassPropertiesSI
    shapes: list[UrdfShape] = Field(default_factory=list)
    meshes: list[UrdfMesh] = Field(default_factory=list)


class UrdfJoint(_Result):
    """A URDF joint as a library joint: placement (the URDF origin, in the parent link frame), axis in the joint
    frame, limits (SI, rad or m) and the URDF `dynamics` damping and friction applied to every degree of freedom."""

    name: Name
    type: JointType
    parent: Name
    child: Name
    position: Vector3 = (0.0, 0.0, 0.0)
    orientation: Quaternion = (1.0, 0.0, 0.0, 0.0)
    axis: Vector3 | None = None
    lower: float | None = None
    upper: float | None = None
    damping: float = Field(default=0.0, ge=0.0)
    friction: float = Field(default=0.0, ge=0.0)


class UrdfImportResult(_Result):
    name: Name
    source: str = Field(description="the URDF file's name")
    bodies: list[UrdfBody] = Field(min_length=1)
    joints: list[UrdfJoint]
    world_meshes: list[UrdfMesh] = Field(default_factory=list, description="meshes of a root link that is the world")


class StepImporter(ABC):
    """Reads a STEP file for one body's geometry and mass properties (DES-017, DES-018, DES-019)."""

    @abstractmethod
    def import_body(self, path: Path, body: str, density: float) -> StepImportResult:
        """Geometry of `path` as `body`, with volume and mass properties from `density` (kg/m**3)."""

    @abstractmethod
    def export_collision_mesh(self, result: StepImportResult, directory: Path) -> list[Path]:
        """Write the convex hulls of `result` (from the convex decomposition library) into `directory`."""


class UrdfImporter(ABC):
    """Parses a URDF file directly into bodies and joints (DES-021); an unknown joint type is an error (DES-024)."""

    @abstractmethod
    def import_file(self, path: Path) -> UrdfImportResult:
        """The bodies and joints of the URDF at `path`."""


# ===== Mass cross-check ================================================


class MassMismatch(_Result):
    quantity: Literal["mass", "center_of_mass", "inertia"]
    error: float = Field(ge=0.0, description="Relative error: mass by mass, com offset by body size, inertia by norm")
    tolerance: float


class MassCheckReport(_Result):
    body: Name
    tolerance: float
    mass_error: float
    center_of_mass_error: float
    inertia_error: float
    mismatches: list[MassMismatch]

    @property
    def within_tolerance(self) -> bool:
        return len(self.mismatches) == 0


def cross_check_mass(
    body: str,
    declared: MassPropertiesSI,
    recomputed: MassPropertiesSI,
    tolerance: float,
    body_size: float,
) -> MassCheckReport:
    """Compare recomputed mass properties with the declared ones (DES-022); an error equal to `tolerance` passes.

    Mass error is |m_r - m_d| / m_d; center-of-mass error is the offset distance over `body_size` (a characteristic
    length of the body, m); inertia error is the Frobenius norm of the tensor difference over the declared norm.
    """
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError(f"tolerance must be positive and finite, got {tolerance}")
    if not math.isfinite(body_size) or body_size <= 0.0:
        raise ValueError(f"body_size must be positive and finite, got {body_size}")
    mass_error = abs(recomputed.mass - declared.mass) / declared.mass
    offset = math.dist(recomputed.center_of_mass, declared.center_of_mass)
    center_of_mass_error = offset / body_size
    inertia_error = _tensor_norm(_difference(recomputed.inertia, declared.inertia)) / _tensor_norm(declared.inertia)
    mismatches: list[MassMismatch] = []
    errors: list[tuple[Literal["mass", "center_of_mass", "inertia"], float]] = [
        ("mass", mass_error),
        ("center_of_mass", center_of_mass_error),
        ("inertia", inertia_error),
    ]
    for quantity, error in errors:
        if error > tolerance:
            mismatches.append(MassMismatch(quantity=quantity, error=error, tolerance=tolerance))
    return MassCheckReport(
        body=body,
        tolerance=tolerance,
        mass_error=mass_error,
        center_of_mass_error=center_of_mass_error,
        inertia_error=inertia_error,
        mismatches=mismatches,
    )


def _difference(left: tuple[float, ...], right: tuple[float, ...]) -> tuple[float, ...]:
    return tuple(a - b for a, b in zip(left, right, strict=True))


def _tensor_norm(terms: tuple[float, ...]) -> float:
    diagonal = terms[0] ** 2 + terms[1] ** 2 + terms[2] ** 2
    off_diagonal = terms[3] ** 2 + terms[4] ** 2 + terms[5] ** 2
    return math.sqrt(diagonal + 2.0 * off_diagonal)
