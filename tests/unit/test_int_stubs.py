"""Strict-xfail stubs for the INT spec (unit tier)."""

import pytest


@pytest.mark.req("INT-016")
@pytest.mark.xfail(strict=True, reason="stub")
def test_int_016() -> None:
    """The clearance design rule shall flag two bodies whose clearance anywhere in their joint range is
    below the rule's limit.
    """
    raise NotImplementedError
