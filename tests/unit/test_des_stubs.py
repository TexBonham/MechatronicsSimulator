"""Unit tier stubs for the design spec (DES), strict xfail until converted."""

import pytest


@pytest.mark.req("DES-017")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_017() -> None:
    """STEP files shall be read with Open CASCADE through the OCP Python bindings for body geometry."""
    raise NotImplementedError


@pytest.mark.req("DES-019")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_019() -> None:
    """STEP import shall export collision meshes by convex decomposition with a library (CoACD), producing convex
    hulls.
    """
    raise NotImplementedError


@pytest.mark.req("DES-020")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_020() -> None:
    """An imported body whose collision geometry needs true mesh contact shall be flagged at import as outside the v1
    contact scope.
    """
    raise NotImplementedError


@pytest.mark.req("DES-022")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_022() -> None:
    """Declared mass properties from Fusion or URDF shall be used as the design's values, and the values recomputed
    from STEP shall be compared with them and a mismatch beyond tolerance reported at import.
    """
    raise NotImplementedError


@pytest.mark.req("DES-023")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_023() -> None:
    """An imported STEP body shall be declarable as a catalog part, and the design shall then take its component type
    and parameters from that part.
    """
    raise NotImplementedError
