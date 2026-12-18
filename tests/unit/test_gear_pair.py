"""Stubs for the gear pair transmission and the rotary limit switch (brief M5-G1, round 8 ruling 1); the code is in
place, the oracle tests are owed (handoff note of the M5-G1 run). Fixtures: `tests/reference/gear_support.py`."""

from __future__ import annotations

import pytest


@pytest.mark.req("LIB-040")
@pytest.mark.xfail(strict=True, reason="stub")
def test_gear_pair_catalog_type_and_part() -> None:
    raise NotImplementedError


@pytest.mark.req("LIB-041")
@pytest.mark.xfail(strict=True, reason="stub")
def test_rotary_limit_switch_catalog_type() -> None:
    raise NotImplementedError


@pytest.mark.req("BLD-044")
@pytest.mark.xfail(strict=True, reason="stub")
def test_gear_pair_builds_the_neutral_gear_and_its_oracles() -> None:
    raise NotImplementedError
