"""The hull files `mechsim import-step` writes, read back (DES-019, BLD-044); no OCP or CoACD import here, so a core
install without the extra reads them.

`read_hull(path)` parses one Wavefront OBJ file in the form `document.hull_text` writes: `#` comment lines, `v x y z`
vertices (metres, body frame), `f a b c` triangles indexing the vertices from 1. Any other line, a non-finite or
missing coordinate, an index outside the vertices, fewer than four vertices or no triangle is a `StepError` naming the
file.
"""

from __future__ import annotations

import math
from pathlib import Path

from mechsim.design.cad import ConvexHull
from mechsim.design.step import StepError


def read_hull(path: Path) -> ConvexHull:
    """The convex hull in the OBJ file at `path`, vertices exactly as written (`repr` floats parse back unchanged)."""
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        raise StepError(f"{path}: no such hull file") from None
    except (OSError, UnicodeDecodeError) as error:
        raise StepError(f"{path}: cannot read the hull file: {error}") from error
    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, tuple[int, int, int]]] = []
    for number, line in enumerate(text.splitlines(), start=1):
        fields = line.split()
        if len(fields) == 0 or fields[0].startswith("#"):
            continue
        if fields[0] == "v" and len(fields) == 4:
            vertices.append(_vertex(path, number, fields[1:]))
            continue
        if fields[0] == "f" and len(fields) == 4:
            triangles.append((number, _triangle(path, number, fields[1:])))
            continue
        raise StepError(f"{path}: line {number}: neither a vertex nor a triangle: {line.strip()!r}")
    if len(vertices) < 4:
        raise StepError(f"{path}: a hull needs at least 4 vertices, the file has {len(vertices)}")
    if len(triangles) == 0:
        raise StepError(f"{path}: the hull file has no triangles")
    faces: list[tuple[int, int, int]] = []
    for number, (first, second, third) in triangles:
        for index in (first, second, third):
            if index < 1 or index > len(vertices):
                raise StepError(f"{path}: line {number}: vertex {index} outside 1 to {len(vertices)}")
        faces.append((first - 1, second - 1, third - 1))
    return ConvexHull(vertices=vertices, faces=faces)


def _vertex(path: Path, number: int, fields: list[str]) -> tuple[float, float, float]:
    try:
        x, y, z = (float(field) for field in fields)
    except ValueError:
        raise StepError(f"{path}: line {number}: a vertex needs three numbers, got {' '.join(fields)!r}") from None
    for value in (x, y, z):
        if not math.isfinite(value):
            raise StepError(f"{path}: line {number}: vertex coordinate {value!r} is not finite")
    return (x, y, z)


def _triangle(path: Path, number: int, fields: list[str]) -> tuple[int, int, int]:
    try:
        first, second, third = (int(field) for field in fields)
    except ValueError:
        raise StepError(
            f"{path}: line {number}: a triangle needs three vertex numbers, got {' '.join(fields)!r}"
        ) from None
    return (first, second, third)
