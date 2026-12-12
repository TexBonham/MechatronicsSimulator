"""CTL stubs, unit tier (T3); Catch2 tests replace them with the C++ code (CTL-008, CTL-016, CTL-019 and CTL-031 by
core/controller/renode/tests/test_renode_runtime.cpp, label renode), and CTL-009's refusals by the wiring here."""

from collections.abc import Sequence
from types import SimpleNamespace
from typing import Any, get_args

import pytest

from mechsim import _core as core
from mechsim.design.chip import PeripheralMode
from mechsim.testing.core_wiring import UNREFUSED_EMULATED_MODES, emulated_refusals

# CTL-009's Python half: what the wiring refuses by name before a Renode child starts (ADR 0019 decision 3); the C++
# half (the pin map itself) is core/controller/renode/tests/test_renode_runtime.cpp's [CTL-009] cases.
SERVED = ("digital_input", "digital_output", "counter_input", "adc_input", "pulse_output", "uart_rx", "uart_tx")


def _binding(mode: str, pin: str = "PA0", signal: str = "part.signal") -> SimpleNamespace:
    return SimpleNamespace(signal=signal, pin=pin, mode=mode)


def _bus(index: int = 0, kind: str = "i2c", name: str = "sensor_bus") -> SimpleNamespace:
    return SimpleNamespace(name=name, kind=kind, index=index)


def _build(bindings: list[Any], buses: Sequence[Any] = (), frames: int = 0) -> Any:
    frame_devices = [SimpleNamespace(channel=channel) for channel in range(frames)]
    return SimpleNamespace(
        chip=SimpleNamespace(bindings=bindings), wiring=SimpleNamespace(buses=list(buses), frame_devices=frame_devices)
    )


def _fault(kind: str, target: str) -> Any:
    return SimpleNamespace(kind=kind, target=target)


@pytest.mark.req("CTL-009")
def test_ctl_009_served_modes_one_bus_and_one_frame_channel_are_not_refused() -> None:
    bindings = [_binding(mode, f"P{index}", f"part.s{index}") for index, mode in enumerate(SERVED)]
    bindings += [_binding("i2c_scl", "PB8"), _binding("i2c_sda", "PB9")]
    faults = [_fault("bus_nack", "imu"), _fault("controller_freeze", "controller"), _fault("sensor_stuck", "enc")]
    assert emulated_refusals(_build(bindings, [_bus(0), _bus(0, name="same_bus")], 1), faults) == []
    assert emulated_refusals(_build([]), []) == []


@pytest.mark.req("CTL-009")
def test_ctl_009_the_binding_vocabulary_has_no_duty_cycle_or_can_mode() -> None:
    """A duty-cycle PWM or CAN binding cannot reach either runtime: the design's peripheral modes (DES-052) and the
    core's are the served ones plus the bus modes, so such a binding is refused when the design loads."""
    modes = set(get_args(PeripheralMode))
    assert modes == set(SERVED) | {"i2c_scl", "i2c_sda", "spi_sck", "spi_mosi", "spi_miso", "spi_cs"}
    assert set(core.PeripheralMode.__members__) == modes
    assert set(SERVED) | {"i2c_scl", "i2c_sda"} == UNREFUSED_EMULATED_MODES


@pytest.mark.req("CTL-009")
@pytest.mark.parametrize("mode", ["spi_sck", "spi_mosi", "spi_miso", "spi_cs"])
def test_ctl_009_an_spi_binding_is_refused_by_name(mode: str) -> None:
    problems = emulated_refusals(_build([_binding("digital_input"), _binding(mode, "PA5", "flash.sck")]), [])
    assert problems == [
        f"emulated mode: flash.sck on PA5 in mode {mode} is not served (duty-cycle PWM, CAN and SPI are refused by "
        "name, ADR 0019 decision 3)"
    ]


@pytest.mark.req("CTL-009")
def test_ctl_009_an_spi_bus_a_second_bus_and_a_second_frame_channel_are_refused() -> None:
    assert emulated_refusals(_build([], [_bus(0, "spi", "flash_bus")]), []) == [
        "emulated mode: bus 'flash_bus' is spi; the overlay serves I2C only"
    ]
    assert emulated_refusals(_build([], [_bus(1), _bus(0)]), []) == [
        "emulated mode: devices on buses [0, 1]; the overlay's I2C target serves one bus"
    ]
    assert emulated_refusals(_build([], [], 2), []) == ["emulated mode: 2 frame channels; the overlay serves one"]


@pytest.mark.req("CTL-009")
@pytest.mark.parametrize("kind", ["bus_stuck", "bus_corrupt"])
def test_ctl_009_bus_stuck_and_bus_corrupt_windows_are_refused_by_name(kind: str) -> None:
    problems = emulated_refusals(_build([]), [_fault("bus_nack", "imu"), _fault(kind, "imu")])
    assert problems == [
        f"emulated mode: fault {kind!r} on 'imu' is refused by name (ADR 0019 decision 3: Renode's I2C controller "
        "cannot hold a stuck bus or corrupt per transaction)"
    ]


@pytest.mark.req("CTL-009")
def test_ctl_009_every_refusal_is_listed_and_a_design_without_a_chip_is_refused() -> None:
    build = _build([_binding("spi_cs", "PA4", "flash.cs")], [_bus(0, "spi", "flash_bus"), _bus(2)], 3)
    problems = emulated_refusals(build, [_fault("bus_stuck", "flash_bus"), _fault("bus_corrupt", "imu")])
    assert len(problems) == 6
    assert emulated_refusals(SimpleNamespace(chip=None), []) == ["emulated mode: the design binds no chip"]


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
