"""Unit tier stubs for the STM32 H7 board layer (FW-050 to FW-052) that need the image running on Renode; the host
checks of the same rows are Catch2 cases in firmware/tests/test_board_stm32h7.cpp. Strict xfail until converted. FW-034,
FW-035, FW-037, FW-038, FW-039 (the exact count across a run that would have wrapped from 0), FW-050, FW-052 and
FW-051's framing run on Renode in core/controller/renode/tests/test_renode_runtime.cpp (label renode)."""

import pytest


@pytest.mark.req("FW-051")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: the framing, the repeated-start read and NACK from a flagged device run on Renode "
        "(test_renode_runtime.cpp, FW-051); the timeout needs a stuck bus, which Renode's I2C controller model cannot "
        "hold (R3 decides)"
    ),
)
def test_h7_i2c_framing_and_status_on_renode() -> None:
    raise NotImplementedError
