"""Strict-xfail stubs for the INT spec (unit tier)."""

import pytest


@pytest.mark.req("INT-016")
@pytest.mark.xfail(strict=True, reason="stub")
def test_int_016() -> None:
    """The clearance design rule shall flag two bodies whose clearance anywhere in their joint range is
    below the rule's limit.
    """
    raise NotImplementedError


@pytest.mark.req("INT-029")
@pytest.mark.xfail(strict=True, reason="stub")
def test_int_029() -> None:
    """A tier 2 buckling failure shall collapse the member's stiffness for the rest of the run."""
    raise NotImplementedError


@pytest.mark.req("INT-030")
@pytest.mark.xfail(strict=True, reason="stub")
def test_int_030() -> None:
    """A tier 2 fastener break shall disable that fastener's constraint for the rest of the run."""
    raise NotImplementedError
