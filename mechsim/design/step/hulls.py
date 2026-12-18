"""The CoACD adapter (DES-019): every CoACD import of the package is here."""

from __future__ import annotations

import coacd
import numpy
from numpy.typing import NDArray

coacd.set_log_level("off")


def decompose(
    vertices: NDArray[numpy.float64], faces: NDArray[numpy.int32], threshold: float, seed: int
) -> list[tuple[NDArray[numpy.float64], NDArray[numpy.int64]]]:
    """Convex hulls of a welded, outward-wound triangle mesh by `coacd.run_coacd` (preprocess `auto`); the hulls'
    bytes depend on `seed` (DES-019)."""
    parts = coacd.run_coacd(coacd.Mesh(vertices, faces), threshold=threshold, preprocess_mode="auto", seed=seed)
    hulls: list[tuple[NDArray[numpy.float64], NDArray[numpy.int64]]] = []
    for part_vertices, part_faces in parts:
        hulls.append((numpy.asarray(part_vertices, dtype=numpy.float64), numpy.asarray(part_faces, dtype=numpy.int64)))
    return hulls
