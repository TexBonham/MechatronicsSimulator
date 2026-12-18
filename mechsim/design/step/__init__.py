"""STEP import (DES-017 to DES-020, DES-022, DES-023), the optional extra `mechsim[cad]`.

Importing this package needs neither OCP nor CoACD: `occt.py` holds every OCP import and `hulls.py` every CoACD import
(`tools/check_imports.py`), and both load only through `step_importer`, which raises `CadExtraMissingError` naming the
extra when either is absent. `document.py` writes the imported body's design entry and its hull files.
"""

from __future__ import annotations

from mechsim.design.cad import StepImporter

CAD_EXTRA = "mechsim[cad]"
INSTALL_HINT = "pip install mechsim[cad] or uv sync --extra cad"
DEFAULT_THRESHOLD = 0.05
DEFAULT_SEED = 0
HULL_EXCESS_LIMIT = 0.05
HULL_COUNT_LIMIT = 32
MASS_CHECK_TOLERANCE = 0.05


class StepError(ValueError):
    """A STEP file or an import argument the importer refuses; the message names the file or the argument."""


class CadExtraMissingError(StepError):
    """STEP import was asked for without the optional extra installed."""

    def __init__(self, missing: str) -> None:
        super().__init__(
            f"STEP import needs the optional extra {CAD_EXTRA} ({missing} is not installed): {INSTALL_HINT}"
        )


def needs_mesh_contact(volume: float, hull_volume: float, hull_count: int) -> bool:
    """DES-020's flag: the hulls' volume more than `HULL_EXCESS_LIMIT` above the solid's, or more than
    `HULL_COUNT_LIMIT` hulls; a value on a limit is inside the v1 contact scope."""
    return (hull_volume - volume) / volume > HULL_EXCESS_LIMIT or hull_count > HULL_COUNT_LIMIT


def step_importer(seed: int = DEFAULT_SEED, threshold: float = DEFAULT_THRESHOLD) -> StepImporter:
    """The OCP and CoACD importer (DES-017); `seed` and `threshold` go to the convex decomposition (DES-019)."""
    try:
        from mechsim.design.step.importer import OcpStepImporter
    except ImportError as error:
        missing = error.name
        if missing is None:
            missing = "OCP or coacd"
        raise CadExtraMissingError(missing.split(".")[0]) from error
    return OcpStepImporter(seed=seed, threshold=threshold)
