"""Strict-xfail stubs for the REC spec (unit tier)."""

import pytest


@pytest.mark.req("REC-001")
@pytest.mark.xfail(strict=True, reason="stub")
def test_rec_001() -> None:
    """The recorder shall be the single sink of run data: integrity, scoring, the viewer and exports read the recording
    and never live run state, except the tier 1 integrity party, which reads live member loads through the kernel.
    """
    raise NotImplementedError


@pytest.mark.req("REC-029")
@pytest.mark.xfail(strict=True, reason="stub")
def test_rec_029() -> None:
    """The run archive shall record which of FMA, FMA4 and AVX2 the C library's math functions may use, and a run on
    x86-64 without both FMA and AVX2 shall carry a report note; no stored digest is compared with it.
    """
    raise NotImplementedError
