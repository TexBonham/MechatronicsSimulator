"""CTL stubs, unit tier (T3); Catch2 tests replace them with the C++ code (CTL-008, CTL-016, CTL-019 and CTL-031 by
core/controller/renode/tests/test_renode_runtime.cpp, label renode)."""

import pytest


@pytest.mark.req("CTL-009")
@pytest.mark.xfail(strict=True, reason="stub")
def test_ctl_009() -> None:
    """The emulated runtime shall wire the signal layer to the emulated peripherals: GPIO, timer encoder and PWM
    channels, ADC and USART.
    """
    raise NotImplementedError


@pytest.mark.req("CTL-010")
@pytest.mark.xfail(strict=True, reason="stub")
def test_ctl_010() -> None:
    """Interrupt semantics shall exist only in emulated mode."""
    raise NotImplementedError


@pytest.mark.req("CTL-023")
@pytest.mark.xfail(strict=True, reason="stub")
def test_ctl_023() -> None:
    """The runtime interface shall admit a further implementation, such as hardware in the loop, without a change to
    its callers.
    """
    raise NotImplementedError


@pytest.mark.req("CTL-024")
@pytest.mark.xfail(strict=True, reason="stub")
def test_ctl_024() -> None:
    """Both controller runtimes carry serial bus transactions."""
    raise NotImplementedError
