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


@pytest.mark.req("DES-021")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_021() -> None:
    """URDF files shall be parsed directly into bodies and joints."""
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


@pytest.mark.req("DES-024")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_024() -> None:
    """A URDF joint type with no matching library joint type shall be rejected at import with an error naming the
    joint.
    """
    raise NotImplementedError


@pytest.mark.req("DES-048")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_048() -> None:
    """The environment states the air density for drag; absent, no drag is modelled."""
    raise NotImplementedError


@pytest.mark.req("DES-049")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_049() -> None:
    """A body or a rope may declare drag data or a shape to derive it from; absent, no drag acts on it."""
    raise NotImplementedError


@pytest.mark.req("DES-050")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_050() -> None:
    """Mass change and release act on the payload a document field names; ropes on one payload release together."""
    raise NotImplementedError


@pytest.mark.req("DES-051")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_051() -> None:
    """URDF import keeps mesh references relative to the URDF file and reports a missing mesh file."""
    raise NotImplementedError


@pytest.mark.req("DES-052")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_052() -> None:
    """The chip peripheral-mode vocabulary carries I2C and SPI modes."""
    raise NotImplementedError


@pytest.mark.req("DES-053")
@pytest.mark.xfail(strict=True, reason="stub")
def test_des_053() -> None:
    """The pin-binding table binds a serial bus and rejects an address or chip-select used twice on one bus."""
    raise NotImplementedError
