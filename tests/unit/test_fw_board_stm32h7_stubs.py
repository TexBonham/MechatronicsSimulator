"""Unit tier stubs for the STM32 H7 board layer (FW-034 to FW-039, FW-050 to FW-052) that need the image running on
Renode; the host checks of the same rows are Catch2 cases in firmware/tests/test_board_stm32h7.cpp. Strict xfail until
converted."""

import pytest


@pytest.mark.req("FW-034")
@pytest.mark.xfail(
    strict=True, reason="stub: needs the gantry image on Renode; R2 reads the tick phase and one tick per period"
)
def test_h7_tick_phase_and_one_tick_per_period_on_renode() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-035")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "stub: needs step callbacks from Renode; R2 checks direction before the first edge and the burst inside "
        "the period"
    ),
)
def test_h7_step_burst_inside_window_on_renode() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-037")
@pytest.mark.xfail(
    strict=True, reason="stub: needs the runtime's sysbus reads of the blocks at load and per period (R2)"
)
def test_h7_blocks_read_by_runtime_on_renode() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-038")
@pytest.mark.xfail(
    strict=True, reason="stub: needs a forced fault on Renode and the runtime's ControllerError (R2, R3)"
)
def test_h7_fault_record_on_forced_fault() -> None:
    raise NotImplementedError


@pytest.mark.req("FW-039")
@pytest.mark.xfail(
    strict=True, reason="stub: needs quadrature edges from the runtime; R2's exact-count exit criterion across the wrap"
)
def test_h7_encoder_count_exact_on_renode() -> None:
    raise NotImplementedError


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
