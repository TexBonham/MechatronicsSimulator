"""The imported body's design entry and hull files (DES-019, DES-022, DES-023, FAC-023); no OCP or CoACD import here.

`python -m mechsim.design.step <file.step> --body <name> --material <name> --out <dir> [--process <kind>] [--seed N]
[--part <name>] [--declared <design.yaml>]` writes into `out` the body's entry `<body>.yaml` (a mapping the design's
`bodies` list takes, listing the hull files, the seed, the threshold, the file's length units and the DES-020 flag as
data), the STEP file copied as `<body>.step` and the hulls as `<body>_hull_<n>.obj`, all LF; hull files of the body's
pattern left by an earlier import into the folder are removed. The body frame is the STEP file's own.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import re
import shutil
import sys
from pathlib import Path
from typing import Any

from pydantic import BaseModel, ConfigDict
from ruamel.yaml import YAML

from mechsim.design.cad import MassCheckReport, MassPropertiesSI, StepImporter, StepImportResult, cross_check_mass
from mechsim.design.schema import DesignError, MassProperties, catalog_beside, load_design
from mechsim.design.step import (
    DEFAULT_SEED,
    DEFAULT_THRESHOLD,
    HULL_COUNT_LIMIT,
    HULL_EXCESS_LIMIT,
    MASS_CHECK_TOLERANCE,
    StepError,
    step_importer,
)
from mechsim.design.step.obj import HULL_HEADER
from mechsim.library.registry import Registry
from mechsim.materials.database import MaterialSet
from mechsim.materials.schema import MaterialError
from mechsim.textfiles import lf_text, write_fresh

PROCESSES = ("machined", "molded", "extrusion")
_NAME = re.compile(r"^[a-z][a-z0-9_]*$")


class StepImportOutcome(BaseModel):
    """What one STEP import wrote: the importer's result, the mass check against declared values (None without
    them), the files written (the entry first, then the STEP copy, then the hulls) and notes."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    result: StepImportResult
    mass_check: MassCheckReport | None
    files: list[Path]
    notes: list[str]


def hull_name(body: str, index: int) -> str:
    return f"{body}_hull_{index}.obj"


def hull_text(result: StepImportResult, index: int) -> str:
    """Hull `index` of `result` as Wavefront OBJ: the unit header `HULL_HEADER` first, vertices in metres in the body
    frame (`repr`), 1-based triangles."""
    hull = result.hulls[index]
    if len(hull.faces) == 0:
        raise StepError(f"body {result.body!r}: hull {index} has no triangles to write")
    lines = [HULL_HEADER, f"# convex hull {index} of body {result.body} (DES-019), metres, body frame"]
    lines.extend(f"v {x!r} {y!r} {z!r}" for x, y, z in hull.vertices)
    lines.extend(f"f {a + 1} {b + 1} {c + 1}" for a, b, c in hull.faces)
    return "\n".join(lines) + "\n"


def hull_digest(result: StepImportResult, index: int) -> str:
    """The SHA-256 of hull `index`'s file as `write_hulls` writes it (UTF-8, LF), which the entry records (DES-019)."""
    return hashlib.sha256(lf_text(hull_text(result, index)).encode("utf-8")).hexdigest()


def write_hulls(result: StepImportResult, directory: Path) -> list[Path]:
    """Write every hull of `result` into `directory` as `<body>_hull_<n>.obj`, LF on every platform."""
    texts = [hull_text(result, index) for index in range(len(result.hulls))]
    directory.mkdir(parents=True, exist_ok=True)
    paths: list[Path] = []
    for index, text in enumerate(texts):
        path = directory / hull_name(result.body, index)
        write_fresh(path, text)
        paths.append(path)
    return paths


def declared_mass(design_path: Path, body: str, registry: Registry | None = None) -> MassPropertiesSI:
    """The declared mass properties of `body` in the design file at `design_path` (a URDF import's included), which is
    loaded against `registry`, default the shipped one."""
    try:
        design = load_design(design_path, registry)
    except DesignError as error:
        raise StepError(f"{design_path}: the declared design does not load: {error}") from error
    for item in design.bodies:
        if item.name != body:
            continue
        properties = item.mass_properties
        if not isinstance(properties, MassProperties):
            raise StepError(f"{design_path}: body {body!r} declares no mass properties")
        tensor = properties.inertia
        values = [
            properties.mass,
            *properties.com,
            tensor.ixx,
            tensor.iyy,
            tensor.izz,
            tensor.ixy,
            tensor.ixz,
            tensor.iyz,
        ]
        numbers = [value for value in values if isinstance(value, float)]
        if len(numbers) != len(values):
            raise StepError(f"{design_path}: body {body!r} leaves a mass property open")
        return MassPropertiesSI(
            mass=numbers[0],
            center_of_mass=(numbers[1], numbers[2], numbers[3]),
            inertia=(numbers[4], numbers[5], numbers[6], numbers[7], numbers[8], numbers[9]),
        )
    raise StepError(f"{design_path}: no body {body!r} to take declared mass properties from")


def _length(values: tuple[float, float, float]) -> list[str]:
    return [f"{value!r} m" for value in values]


def _mass_entry(properties: MassPropertiesSI) -> dict[str, Any]:
    ixx, iyy, izz, ixy, ixz, iyz = properties.inertia
    return {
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


def body_entry(
    result: StepImportResult,
    material: str,
    process: str | None,
    declared: MassPropertiesSI | None,
    part: tuple[str, str] | None,
    digest: str | None = None,
) -> dict[str, Any]:
    """The body's design entry: the STEP copy as its geometry with the import's record (the hull files relative to
    the entry's folder, each with its SHA-256 (brief M6-S1), seed, threshold, the file's length units, the DES-020
    flag, the STEP file's SHA-256 `digest`;
    DES-019, round 8 rulings 9 and 11), the
    declared mass properties when given (Decisions row 22) else the recomputed ones, the catalog part (type, part)
    when given (DES-023)."""
    entry: dict[str, Any] = {"name": result.body, "material": material}
    if process is not None:
        entry["process"] = {"kind": process}
    geometry: dict[str, Any] = {
        "kind": "step",
        "file": f"{result.body}.step",
        "mass_check_tolerance": f"{MASS_CHECK_TOLERANCE * 100.0!r} percent",
        "hulls": [
            {"file": hull_name(result.body, index), "sha256": hull_digest(result, index)}
            for index in range(len(result.hulls))
        ],
    }
    if result.seed is not None:
        geometry["seed"] = result.seed
    if result.threshold is not None:
        geometry["threshold"] = result.threshold
    geometry["file_units"] = list(result.file_units)
    geometry["needs_mesh_contact"] = result.needs_mesh_contact
    if digest is not None:
        geometry["sha256"] = digest
    entry["geometry"] = geometry
    if declared is not None:
        entry["mass_properties"] = _mass_entry(declared)
    else:
        entry["mass_properties"] = _mass_entry(result.mass_properties)
    if part is not None:
        entry["catalog_part"] = {"type": part[0], "part": part[1]}
    return entry


def scope_note(result: StepImportResult) -> str:
    """DES-020's two quantities and the flag, one line."""
    ratio = result.hull_volume / result.volume
    quantities = (
        f"hull volume / solid volume {ratio!r} (limit {1.0 + HULL_EXCESS_LIMIT!r}), "
        f"{len(result.hulls)} hulls (limit {HULL_COUNT_LIMIT})"
    )
    if result.needs_mesh_contact:
        return (
            f"{quantities}: outside the v1 contact scope, needs mesh contact (DES-020); the body still imports, "
            "flagged in its entry, and the build refuses it (BLD-012)"
        )
    return f"{quantities}: inside the v1 contact scope (DES-020)"


def mass_notes(check: MassCheckReport | None) -> list[str]:
    if check is None:
        return ["mass properties recomputed from the STEP geometry (no declared values given)"]
    errors = (
        f"mass {check.mass_error!r}, centre of mass {check.center_of_mass_error!r}, inertia {check.inertia_error!r}"
    )
    notes = [f"mass check against the declared values (DES-022), tolerance {check.tolerance!r}: {errors}"]
    for mismatch in check.mismatches:
        notes.append(
            f"mismatch: declared {mismatch.quantity} differs from the STEP geometry by {mismatch.error!r}, over the "
            f"tolerance {mismatch.tolerance!r}; the declared values are written"
        )
    return notes


def entry_text(
    result: StepImportResult,
    source: str,
    material: str,
    process: str | None,
    declared: MassPropertiesSI | None,
    part: tuple[str, str] | None,
    check: MassCheckReport | None,
    digest: str | None = None,
) -> str:
    """The body entry file: a header comment carrying the import record, then the entry mapping."""
    units = ", ".join(result.file_units)
    if units == "":
        units = "none declared"
    lines = [
        f"# Imported from STEP {source} (mechsim.design.step); values SI with explicit units.",
        f"# STEP file: {result.body}.step (copied byte for byte); length units in the file: {units}; "
        f"solids: {result.solids}.",
        f"# Volume {result.volume!r} m**3; body size {result.body_size!r} m (largest bounding-box edge).",
        "# Body frame: the STEP file's own frame, in metres; with --declared, the declared design's body frame must be "
        "this frame.",
        f"# Convex hulls (DES-019): {len(result.hulls)} files listed under geometry with CoACD threshold "
        f"{result.threshold!r} and seed {result.seed!r}; the build reads them as the body's collision geometry "
        "(BLD-044).",
        f"# {scope_note(result)}.",
    ]
    lines.extend(f"# {note}." for note in mass_notes(check))
    if len(result.messages) > 0:
        lines.append("# STEP reader messages:")
        lines.extend(f"#   {message}" for message in result.messages)
    yaml = YAML(typ="safe", pure=True)
    yaml.default_flow_style = None
    yaml.width = 120
    stream = io.StringIO()
    yaml.dump(body_entry(result, material, process, declared, part, digest), stream)
    return "\n".join(lines) + "\n" + stream.getvalue()


def _density(material: str, materials: MaterialSet | None) -> float:
    chosen = materials
    if chosen is None:
        chosen = MaterialSet.from_files()
    try:
        record = chosen.material(material)
    except MaterialError as error:
        raise StepError(f"material {material!r}: {error}") from error
    return float(record.density.typ)


def _part(part: str | None, out: Path, registry: Registry | None) -> tuple[str, str] | None:
    if part is None:
        return None
    try:
        chosen = catalog_beside(out, registry)
    except DesignError as error:
        raise StepError(str(error)) from error
    if not chosen.has_part(part):
        raise StepError(f"unknown catalog part {part!r} (DES-023)")
    return (chosen.part(part).type, part)


def import_step(
    step: Path,
    out: Path,
    body: str,
    material: str,
    *,
    process: str | None = None,
    seed: int = DEFAULT_SEED,
    threshold: float = DEFAULT_THRESHOLD,
    declared: MassPropertiesSI | None = None,
    part: str | None = None,
    registry: Registry | None = None,
    materials: MaterialSet | None = None,
    importer: StepImporter | None = None,
) -> StepImportOutcome:
    """Import `body` from the STEP file `step` into the folder `out`; nothing is written before the import succeeds. A
    `part` is one of `registry` (default the shipped catalog) or of the catalog folder a `design.yaml` in `out` names
    (DES-060)."""
    if _NAME.fullmatch(body) is None:
        raise StepError(
            f"body name {body!r} must be lower case letters, digits and underscores, starting with a letter"
        )
    if process is not None and process not in PROCESSES:
        raise StepError(f"process {process!r} must be one of {', '.join(PROCESSES)}")
    density = _density(material, materials)
    reference = _part(part, out, registry)
    chosen = importer
    if chosen is None:
        chosen = step_importer(seed, threshold)
    result = chosen.import_body(step, body, density)
    check = None
    if declared is not None:
        check = cross_check_mass(body, declared, result.mass_properties, MASS_CHECK_TOLERANCE, result.body_size)
    digest = hashlib.sha256(step.read_bytes()).hexdigest()
    text = entry_text(result, step.name, material, process, declared, reference, check, digest)
    out.mkdir(parents=True, exist_ok=True)
    stale = re.compile(rf"{re.escape(body)}_hull_[0-9]+\.obj")
    for path in sorted(out.iterdir()):
        if stale.fullmatch(path.name) is not None and path.is_file():
            path.unlink()
    copy = out / f"{body}.step"
    if not copy.exists() or not copy.samefile(step):
        shutil.copyfile(step, copy)
    hulls = chosen.export_collision_mesh(result, out)
    entry = out / f"{body}.yaml"
    write_fresh(entry, text)
    notes = [scope_note(result), *mass_notes(check)]
    if process is None:
        notes.append("no process given: the loader rejects the body until it states one (DES-037)")
    return StepImportOutcome(result=result, mass_check=check, files=[entry, copy, *hulls], notes=notes)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m mechsim.design.step", description="Import a body from STEP")
    add_arguments(parser)
    arguments = parser.parse_args(argv)
    try:
        declared = None
        if arguments.declared is not None:
            declared = declared_mass(arguments.declared, arguments.body)
        outcome = import_step(
            arguments.step,
            arguments.out,
            arguments.body,
            arguments.material,
            process=arguments.process,
            seed=arguments.seed,
            declared=declared,
            part=arguments.part,
        )
    except StepError as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    for path in outcome.files:
        sys.stdout.write(f"wrote {path}\n")
    for note in outcome.notes:
        sys.stdout.write(note + "\n")
    return 0


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """The arguments `python -m mechsim.design.step` and `mechsim import-step` share (FAC-023)."""
    parser.add_argument("step", type=Path, help="the STEP file (.step or .stp)")
    parser.add_argument("--body", required=True, help="the body's name in the design")
    parser.add_argument("--material", required=True, help="the body's material; its density gives the mass (DES-018)")
    parser.add_argument("--out", type=Path, required=True, help="folder for the body entry, STEP copy and hull files")
    parser.add_argument("--process", default=None, choices=PROCESSES, help="the body's process (DES-037)")
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED, help="CoACD seed, kept in the entry (DES-019)")
    parser.add_argument("--part", default=None, help="declare the body as this catalog part (DES-023)")
    parser.add_argument(
        "--declared",
        type=Path,
        default=None,
        help="a design whose body of this name declares the mass (DES-022); the body frame is the STEP file's own, "
        "and the declared design's body frame must match it",
    )


if __name__ == "__main__":
    sys.exit(main())
