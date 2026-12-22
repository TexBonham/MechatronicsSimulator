"""The hull files `mechsim import-step` writes, read back (DES-019, BLD-044); no OCP or CoACD import here, so a core
install without the extra reads them.

`read_hull(path, shown, sha256)` parses one Wavefront OBJ file in the form `document.hull_text` writes: the unit
header `HULL_HEADER` as the first line (metres the only unit; the reader never rescales), then `#` comment lines,
`v x y z` vertices (metres, body frame), `f a b c` triangles indexing the vertices from 1. With `sha256`, the file's
bytes are checked against it before they are parsed (BLD-044). A digest mismatch, a missing or other first line, a
header stating another unit, any other line, a non-finite or missing coordinate, an index outside the vertices, fewer
than four vertices or no triangle is a `StepError` naming the file as `shown` gives it (the builder's path relative to
the design folder), else by its name, never by an absolute path.
"""

from __future__ import annotations

import hashlib
import math
import re
from pathlib import Path

from mechsim.design.cad import ConvexHull
from mechsim.design.step import StepError

HULL_UNIT = "m"
HULL_HEADER = f"# mechsim hull, unit: {HULL_UNIT}"
_HEADER = re.compile(r"# mechsim hull, unit: (\S+)")


def read_hull(path: Path, shown: str | None = None, sha256: str | None = None) -> ConvexHull:
    """The convex hull in the OBJ file at `path`, vertices exactly as written (`repr` floats parse back unchanged);
    with `sha256`, the file's bytes must have that SHA-256 (lower-case hex)."""
    label = path.name
    if shown is not None:
        label = shown
    try:
        data = path.read_bytes()
    except FileNotFoundError:
        raise StepError(f"{label}: no such hull file") from None
    except OSError as error:
        raise StepError(f"{label}: cannot read the hull file: {error.strerror}") from error
    if sha256 is not None:
        digest = hashlib.sha256(data).hexdigest()
        if digest != sha256:
            raise StepError(
                f"{label}: SHA-256 {digest}, the entry records {sha256}: the hull file changed after the import, "
                "import the STEP file again"
            )
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError as error:
        raise StepError(f"{label}: cannot read the hull file: {error.reason}") from error
    if text == "":
        raise StepError(f"{label}: the hull file is empty; its first line must be {HULL_HEADER!r}")
    lines = text.split("\n")
    _check_header(label, lines[0])
    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, tuple[int, int, int]]] = []
    for number, line in enumerate(lines[1:], start=2):
        fields = line.split()
        if len(fields) == 0 or fields[0].startswith("#"):
            continue
        if fields[0] == "v" and len(fields) == 4:
            vertices.append(_vertex(label, number, fields[1:]))
            continue
        if fields[0] == "f" and len(fields) == 4:
            triangles.append((number, _triangle(label, number, fields[1:])))
            continue
        raise StepError(f"{label}: line {number}: neither a vertex nor a triangle: {line.strip()!r}")
    if len(vertices) < 4:
        raise StepError(f"{label}: a hull needs at least 4 vertices, the file has {len(vertices)}")
    if len(triangles) == 0:
        raise StepError(f"{label}: the hull file has no triangles")
    faces: list[tuple[int, int, int]] = []
    for number, (first, second, third) in triangles:
        for index in (first, second, third):
            if index < 1 or index > len(vertices):
                raise StepError(f"{label}: line {number}: vertex {index} outside 1 to {len(vertices)}")
        faces.append((first - 1, second - 1, third - 1))
    return ConvexHull(vertices=vertices, faces=faces)


def _check_header(label: str, first: str) -> None:
    """Lines are split on LF alone, so the header is literally the file's first line: a CR, a form feed or any other
    character after it is refused."""
    match = _HEADER.fullmatch(first)
    if match is None:
        raise StepError(f"{label}: line 1 must be the unit header {HULL_HEADER!r}, got {first!r}")
    if match.group(1) != HULL_UNIT:
        raise StepError(
            f"{label}: unit {match.group(1)!r}: a hull file is in metres ({HULL_HEADER!r}); the build never rescales"
        )


def _vertex(label: str, number: int, fields: list[str]) -> tuple[float, float, float]:
    try:
        x, y, z = (float(field) for field in fields)
    except ValueError:
        raise StepError(f"{label}: line {number}: a vertex needs three numbers, got {' '.join(fields)!r}") from None
    for value in (x, y, z):
        if not math.isfinite(value):
            raise StepError(f"{label}: line {number}: vertex coordinate {value!r} is not finite")
    return (x, y, z)


def _triangle(label: str, number: int, fields: list[str]) -> tuple[int, int, int]:
    try:
        first, second, third = (int(field) for field in fields)
    except ValueError:
        raise StepError(
            f"{label}: line {number}: a triangle needs three vertex numbers, got {' '.join(fields)!r}"
        ) from None
    return (first, second, third)
