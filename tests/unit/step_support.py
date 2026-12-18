"""STEP test support (DES-017 to DES-023, FAC-023): the extra's check, and solids built from OCP primitives written to
temporary STEP files, so no fixture comes from the importer's own output. Importable without the extra; OCP loads
inside the builders."""

from __future__ import annotations

import importlib.util
import os
import re
from pathlib import Path
from typing import Any

import pytest

from mechsim.design.cad import MassPropertiesSI, StepImporter, StepImportResult

CAD_MISSING = importlib.util.find_spec("OCP") is None or importlib.util.find_spec("coacd") is None
SKIP_REASON = "needs the optional extra mechsim[cad] (uv sync --extra cad)"


def require_cad() -> None:
    """Skip naming the extra when it is absent; with MECHSIM_REQUIRE_CAD=1 (CI job python-cad) fail instead."""
    if not CAD_MISSING:
        return
    if os.environ.get("MECHSIM_REQUIRE_CAD") == "1":
        pytest.fail(f"MECHSIM_REQUIRE_CAD=1 and the STEP test {SKIP_REASON}")
    pytest.skip(SKIP_REASON)


def _quiet() -> None:
    from OCP.Message import Message, Message_PrinterOStream

    Message.DefaultMessenger_s().RemovePrinters(Message_PrinterOStream.get_type_descriptor_s())


def write_step(shape: Any, path: Path, unit: str = "MM") -> Path:
    """Write `shape` (built in millimetres) to `path` in the STEP length `unit` (MM, M or INCH)."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

    _quiet()
    writer = STEPControl_Writer()
    Interface_Static.SetCVal_s("write.step.unit", unit)
    writer.Transfer(shape, STEPControl_AsIs)
    status = writer.Write(str(path))
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    assert status == IFSelect_RetDone
    return path


def box(a: float, b: float, c: float, corner: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Any:
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    return BRepPrimAPI_MakeBox(gp_Pnt(*corner), a, b, c).Shape()


def cylinder(radius: float, height: float) -> Any:
    """Axis along z from the origin."""
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder

    return BRepPrimAPI_MakeCylinder(radius, height).Shape()


def torus(major: float, minor: float) -> Any:
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeTorus

    return BRepPrimAPI_MakeTorus(major, minor).Shape()


def l_section() -> Any:
    """40 x 40 x 10 mm less the 30 x 30 mm corner at (10, 10): V = 1600 * 10 - 900 * 10 = 7000 mm**3."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut

    return BRepAlgoAPI_Cut(box(40.0, 40.0, 10.0), box(31.0, 31.0, 12.0, (10.0, 10.0, -1.0))).Shape()


def compound(*shapes: Any) -> Any:
    from OCP.BRep import BRep_Builder
    from OCP.TopoDS import TopoDS_Compound

    builder = BRep_Builder()
    result = TopoDS_Compound()
    builder.MakeCompound(result)
    for shape in shapes:
        builder.Add(result, shape)
    return result


def face_only() -> Any:
    """One 40 x 20 mm planar face, no solid."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.gp import gp_Pln

    return BRepBuilderAPI_MakeFace(gp_Pln(), 0.0, 40.0, 0.0, 20.0).Face()


def shell_of(solid: Any) -> Any:
    """The first shell of `solid`, a shell with no solid around it once written alone."""
    from OCP.TopAbs import TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer

    return TopExp_Explorer(solid, TopAbs_SHELL).Current()


def transformed(
    shape: Any, turns: list[tuple[tuple[float, float, float], float]], move: tuple[float, float, float]
) -> Any:
    """`shape` turned by each (axis through the origin, angle in rad) in order, then moved by `move` (mm)."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

    result = shape
    for axis, angle in turns:
        turn = gp_Trsf()
        turn.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(*axis)), angle)
        result = BRepBuilderAPI_Transform(result, turn, True).Shape()
    shift = gp_Trsf()
    shift.SetTranslation(gp_Vec(*move))
    return BRepBuilderAPI_Transform(result, shift, True).Shape()


def remove_one_face(text: str) -> str:
    """The STEP text with the last face reference dropped from its CLOSED_SHELL list (report T's one-face-removed
    file: well formed, reads as done)."""
    match = re.search(r"CLOSED_SHELL\('[^']*',\(([^)]*)\)\)", text)
    assert match is not None
    references = match.group(1).split(",")
    assert len(references) == 6
    kept = ",".join(references[:-1])
    return text[: match.start(1)] + kept + text[match.end(1) :]


class ExactImporter(StepImporter):
    """A stand-in importer with exact values and no OCP: recomputed mass 21 kg, body size 1 m, no hulls."""

    def import_body(self, path: Path, body: str, density: float) -> StepImportResult:
        return StepImportResult(
            body=body,
            volume=1.0,
            mass_properties=MassPropertiesSI(
                mass=21.0, center_of_mass=(0.0, 0.0, 0.0), inertia=(1.0, 1.0, 1.0, 0.0, 0.0, 0.0)
            ),
            hulls=[],
            needs_mesh_contact=False,
            hull_volume=1.0,
            body_size=1.0,
            threshold=0.05,
            seed=0,
        )

    def export_collision_mesh(self, result: StepImportResult, directory: Path) -> list[Path]:
        return []
