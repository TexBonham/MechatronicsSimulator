"""The OCP adapter (DES-017 to DES-019): every OCP import of the package is here, and no OCP type leaves this module.

`read_step(path)` checks the reader's status before any transfer (a transfer after a failed read ends the process),
refuses a file whose load check reports any failure (an entity with a syntax error or an unresolved reference reads
as done otherwise), reads in metres, requires solids and nothing outside them, integrates each solid exactly and
tessellates it into a welded triangle mesh. OCCT's standard-output printers are removed before each read; the read's
messages go to a file printer, removed on every exit, and come back in the result naming the file by its name only.
"""

from __future__ import annotations

import tempfile
import threading
from dataclasses import dataclass
from pathlib import Path

import numpy
from numpy.typing import NDArray
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.collections import Sequence_TCollection_AsciiString
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_CheckIterator
from OCP.Message import Message, Message_Gravity, Message_PrinterOStream
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from mechsim.design.step import StepError

METRES = 1000.0
LINEAR_DEFLECTION = 1e-3
ANGULAR_DEFLECTION = 0.2
WELD_GRID = 1e-9
OVERLAP = 1e-9

_LOCK = threading.Lock()
_MESSENGER = Message.DefaultMessenger_s()


@dataclass(frozen=True)
class SolidMesh:
    """A solid's welded triangle mesh in the body frame, metres; triangles wound outward."""

    vertices: NDArray[numpy.float64]
    faces: NDArray[numpy.int32]


@dataclass(frozen=True)
class SolidsRead:
    """The solids of one STEP file at unit density: `volume` (m**3), centre of mass, inertia about it per unit
    density (ixx, iyy, izz, ixy, ixz, iyz as tensor entries), the bounding box's largest edge, one mesh per solid."""

    volume: float
    center_of_mass: tuple[float, float, float]
    inertia: tuple[float, float, float, float, float, float]
    body_size: float
    solids: int
    meshes: list[SolidMesh]
    file_units: list[str]
    messages: list[str]


def read_step(path: Path) -> SolidsRead:
    """The solids of the STEP file at `path`; every refusal is a `StepError` naming the file."""
    if not path.is_file():
        raise StepError(f"{path.name}: no such STEP file")
    with _LOCK, tempfile.TemporaryDirectory() as folder:
        log = Path(folder) / "occt.log"
        _MESSENGER.RemovePrinters(Message_PrinterOStream.get_type_descriptor_s())
        printer = Message_PrinterOStream(str(log), False, Message_Gravity.Message_Trace)
        _MESSENGER.AddPrinter(printer)
        read: SolidsRead | None = None
        failure: str | None = None
        cause: BaseException | None = None
        try:
            read = _read(path)
        except StepError as error:
            failure = str(error)
        except Exception as error:
            failure = f"{path.name}: the STEP read failed: {type(error).__name__}: {error}"
            cause = error
        finally:
            _MESSENGER.RemovePrinter(printer)
            del printer
        messages = [line.replace(str(path), path.name) for line in _lines(log)]
    if failure is not None or read is None:
        raise StepError(_with_messages(str(failure), messages)) from cause
    return SolidsRead(
        volume=read.volume,
        center_of_mass=read.center_of_mass,
        inertia=read.inertia,
        body_size=read.body_size,
        solids=read.solids,
        meshes=read.meshes,
        file_units=read.file_units,
        messages=messages,
    )


def _lines(log: Path) -> list[str]:
    if not log.is_file():
        return []
    text = log.read_bytes().decode("utf-8", errors="replace")
    return [line.strip() for line in text.splitlines() if line.strip() != ""]


def _with_messages(message: str, lines: list[str]) -> str:
    if len(lines) == 0:
        return message
    return message + "; reader messages: " + " | ".join(lines)


def _read(path: Path) -> SolidsRead:
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(path))
    if status != IFSelect_RetDone:
        raise StepError(f"{path.name}: the STEP reader refused the file ({status.name})")
    checks = reader.WS().ModelCheckList(True)
    if not checks.IsEmpty(True):
        raise StepError(f"{path.name}: the STEP reader could not load every entity: {_load_failures(checks)}")
    reader.SetSystemLengthUnit(METRES)
    units = _file_units(reader)
    reader.TransferRoots()
    shape = reader.OneShape()
    solids = []
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    while explorer.More():
        solids.append(explorer.Current())
        explorer.Next()
    if len(solids) == 0:
        raise StepError(f"{path.name}: the file holds no solid (faces or shells alone are not a body)")
    for kind, label in ((TopAbs_SHELL, "a shell"), (TopAbs_FACE, "a face")):
        if TopExp_Explorer(shape, kind, TopAbs_SOLID).More():
            raise StepError(f"{path.name}: the file holds {label} outside every solid")
    total = GProp_GProps()
    volumes: list[float] = []
    for index, solid in enumerate(solids):
        properties = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, properties)
        volume = float(properties.Mass())
        if not volume > 0.0:
            raise StepError(f"{path.name}: solid {index} has a non-positive volume {volume!r} m**3")
        volumes.append(volume)
        total.Add(properties)
    _check_disjoint(path, solids, volumes)
    box = Bnd_Box()
    for solid in solids:
        BRepBndLib.AddOptimal_s(solid, box, False, False)
    low = box.CornerMin()
    high = box.CornerMax()
    body_size = max(high.X() - low.X(), high.Y() - low.Y(), high.Z() - low.Z())
    centre = total.CentreOfMass()
    matrix = total.MatrixOfInertia()
    inertia = (
        float(matrix.Value(1, 1)),
        float(matrix.Value(2, 2)),
        float(matrix.Value(3, 3)),
        float(matrix.Value(1, 2)),
        float(matrix.Value(1, 3)),
        float(matrix.Value(2, 3)),
    )
    meshes = [_mesh(path, solid, body_size) for solid in solids]
    return SolidsRead(
        volume=float(total.Mass()),
        center_of_mass=(float(centre.X()), float(centre.Y()), float(centre.Z())),
        inertia=inertia,
        body_size=float(body_size),
        solids=len(solids),
        meshes=meshes,
        file_units=units,
        messages=[],
    )


def _load_failures(checks: Interface_CheckIterator) -> str:
    texts: list[str] = []
    checks.Start()
    while checks.More():
        check = checks.Value()
        for index in range(1, check.NbFails() + 1):
            texts.append(f"entity {checks.Number()}: {check.CFail(index)}")
        checks.Next()
    return f"{len(texts)} load failure(s): " + "; ".join(texts[:5])


def _file_units(reader: STEPControl_Reader) -> list[str]:
    lengths = Sequence_TCollection_AsciiString()
    angles = Sequence_TCollection_AsciiString()
    solid_angles = Sequence_TCollection_AsciiString()
    reader.FileUnits(lengths, angles, solid_angles)
    return [str(lengths.Value(index).ToCString()) for index in range(1, lengths.Size() + 1)]


def _check_disjoint(path: Path, solids: list[object], volumes: list[float]) -> None:
    for first in range(len(solids)):
        for second in range(first + 1, len(solids)):
            common = BRepAlgoAPI_Common(solids[first], solids[second])
            if not common.IsDone():
                raise StepError(
                    f"{path.name}: could not intersect solids {first} and {second} to check they are disjoint"
                )
            properties = GProp_GProps()
            BRepGProp.VolumeProperties_s(common.Shape(), properties)
            shared = abs(float(properties.Mass()))
            if shared > OVERLAP * min(volumes[first], volumes[second]):
                raise StepError(
                    f"{path.name}: solids {first} and {second} share {shared!r} m**3, which the sum would count twice"
                )


def _mesh(path: Path, solid: object, body_size: float) -> SolidMesh:
    BRepMesh_IncrementalMesh(solid, LINEAR_DEFLECTION * body_size, False, ANGULAR_DEFLECTION, False)
    points: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    explorer = TopExp_Explorer(solid, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(face, location)
        if triangulation is None:
            raise StepError(f"{path.name}: a face could not be tessellated")
        transform = location.Transformation()
        base = len(points)
        for node in range(1, triangulation.NbNodes() + 1):
            point = triangulation.Node(node).Transformed(transform)
            points.append((float(point.X()), float(point.Y()), float(point.Z())))
        reversed_face = face.Orientation() == TopAbs_REVERSED
        for index in range(1, triangulation.NbTriangles() + 1):
            first, second, third = triangulation.Triangle(index).Get()
            if reversed_face:
                triangles.append((base + first - 1, base + third - 1, base + second - 1))
            else:
                triangles.append((base + first - 1, base + second - 1, base + third - 1))
        explorer.Next()
    return weld(numpy.array(points, dtype=numpy.float64), numpy.array(triangles, dtype=numpy.int64), body_size)


def weld(vertices: NDArray[numpy.float64], faces: NDArray[numpy.int64], body_size: float) -> SolidMesh:
    """Merge vertices on a grid of `WELD_GRID` of the body size and drop the triangles that collapse (DES-019): each
    face's triangulation repeats the nodes of the edges it shares, which CoACD would otherwise voxel-remesh."""
    keys = numpy.round(vertices / (WELD_GRID * body_size)).astype(numpy.int64)
    _, first, inverse = numpy.unique(keys, axis=0, return_index=True, return_inverse=True)
    inverse = inverse.reshape(-1)
    welded = vertices[first]
    mapped = inverse[faces]
    kept = (mapped[:, 0] != mapped[:, 1]) & (mapped[:, 1] != mapped[:, 2]) & (mapped[:, 0] != mapped[:, 2])
    return SolidMesh(vertices=welded, faces=mapped[kept].astype(numpy.int32))
