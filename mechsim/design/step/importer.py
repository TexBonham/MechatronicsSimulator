"""`OcpStepImporter`, the `StepImporter` on OCP and CoACD (DES-017 to DES-020); loaded through `step_importer`."""

from __future__ import annotations

import math
import threading
from pathlib import Path

from scipy.spatial import ConvexHull as QhullHull  # type: ignore[import-untyped]

from mechsim.design.cad import ConvexHull, MassPropertiesSI, StepImporter, StepImportResult
from mechsim.design.step import DEFAULT_SEED, DEFAULT_THRESHOLD, StepError, needs_mesh_contact
from mechsim.design.step.document import write_hulls
from mechsim.design.step.hulls import decompose
from mechsim.design.step.occt import read_step

SEED_LIMIT = 2**32

_LOCK = threading.Lock()


class OcpStepImporter(StepImporter):
    """Reads one body from a STEP file: exact mass properties at the material's density, CoACD hulls of each solid
    with the `seed` and `threshold` given here, and the DES-020 flag."""

    def __init__(self, seed: int = DEFAULT_SEED, threshold: float = DEFAULT_THRESHOLD) -> None:
        if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0 or seed >= SEED_LIMIT:
            raise StepError(f"seed must be an integer in 0 to {SEED_LIMIT - 1}, got {seed!r}")
        if not math.isfinite(threshold) or threshold <= 0.0 or threshold > 1.0:
            raise StepError(f"threshold must lie in (0, 1], got {threshold!r}")
        self.seed = seed
        self.threshold = threshold

    def import_body(self, path: Path, body: str, density: float) -> StepImportResult:
        if not math.isfinite(density) or density <= 0.0:
            raise StepError(f"density must be positive and finite, got {density!r} kg/m**3")
        with _LOCK:
            read = read_step(path)
            hulls: list[ConvexHull] = []
            for mesh in read.meshes:
                for vertices, faces in decompose(mesh.vertices, mesh.faces, self.threshold, self.seed):
                    hulls.append(
                        ConvexHull(
                            vertices=[(float(x), float(y), float(z)) for x, y, z in vertices],
                            faces=[(int(a), int(b), int(c)) for a, b, c in faces],
                        )
                    )
        hull_volume = sum(float(QhullHull(hull.vertices).volume) for hull in hulls)
        ixx, iyy, izz, ixy, ixz, iyz = read.inertia
        return StepImportResult(
            body=body,
            volume=read.volume,
            mass_properties=MassPropertiesSI(
                mass=density * read.volume,
                center_of_mass=read.center_of_mass,
                inertia=(density * ixx, density * iyy, density * izz, density * ixy, density * ixz, density * iyz),
            ),
            hulls=hulls,
            needs_mesh_contact=needs_mesh_contact(read.volume, hull_volume, len(hulls)),
            hull_volume=hull_volume,
            body_size=read.body_size,
            solids=read.solids,
            file_units=read.file_units,
            threshold=self.threshold,
            seed=self.seed,
            messages=read.messages,
        )

    def export_collision_mesh(self, result: StepImportResult, directory: Path) -> list[Path]:
        return write_hulls(result, directory)
