"""Unit tier stubs for the STM32 H7 board layer (FW-050 to FW-052) that need the image running on Renode; the host
checks of the same rows are Catch2 cases in firmware/tests/test_board_stm32h7.cpp. Strict xfail until converted. FW-034,
FW-035, FW-037, FW-038 and FW-039 (the exact count across a run that would have wrapped from 0) run on Renode in
core/controller/renode/tests/test_renode_runtime.cpp (label renode)."""

import pytest


@pytest.mark.req("FW-050")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: needs the gantry image and the overlay's I2C target on Renode; R2 checks replies one tick later in "
        "completion order and a burst of nine refused, listed the next tick"
    ),
)
def test_h7_bus_mailbox_on_renode() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-051")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: needs the overlay's write log on Renode; R2 checks one log entry per write (pointer and data joined, "
        "framed by the STOP), the repeated-start read and NACK from a flagged device; the timeout needs a stuck bus, "
        "which Renode's controller cannot hold (R3 decides)"
    ),
)
def test_h7_i2c_framing_and_status_on_renode() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-052")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: needs the overlay's HX711 frame source on Renode; R2 checks the logged pulse counts, the word in the "
        "next tick and no pulses on a read while not ready"
    ),
)
def test_h7_hx711_frame_on_renode() -> None:
    raise NotImplementedError
