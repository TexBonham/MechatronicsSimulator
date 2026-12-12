"""Unit tier stubs for the STM32 H7 board layer (FW-034 to FW-039) that need the image running on Renode; the host
checks of the same rows are Catch2 cases in firmware/tests/test_board_stm32h7.cpp. Strict xfail until converted."""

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
