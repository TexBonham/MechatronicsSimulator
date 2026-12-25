"""What wiring a build and building its firmware ask of a design, each condition stated once (DES-058).

`mechsim/builder/preflight.py` asks these of a design file and says what to add; `mechsim/testing/core_wiring.py` asks
them of a build, for a caller that wires one by hand: a run has been refused by the first before it comes to the second.
What a component's part must give is `not_given` of the library's registry, which asks it of a part when its catalog
loads, and what a limit switch must be told is `BUILT_INS`' `required`. Nothing here needs the compiled core.

Five refusals of `core_wiring.py` on the design alone are stated there alone:
- `driven_per_shaft_radian`, a transmission without a driven ratio: the neutral model takes the three forms alone, so no
  design comes to it.
- `component_parameters`, an amplifier without a chip: the check asks the design for its `firmware`, the wiring asks
  the build for its chip, two absences of two things.
- `serial_device_data`, a part on a bus without a `serial_device`: the design's schema refuses it when the file loads.
- `_rail_voltage`, a controller's rail without a supply: only an open value or a missing `power` leaves one; `prepare`
  refuses the first, the check the second.
- `signal_layer`, a rail whose supply is not set: an open value again, which `prepare` refuses."""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sized
from fractions import Fraction
from typing import Literal

from mechsim.library.registry import BUILT_INS
from mechsim.library.schema import CatalogPart, DataRegister, FrameDevice

# Decimal digits a rate or time is read to, so that a unit conversion's last bits are no part of it.
SIGNIFICANT_DIGITS = 12
# The joint types a sensor's coordinate reads.
READ_JOINTS = ("revolute", "prismatic")
# The native frame channel's two's complement words and its selections (ADR 0018).
FRAME_BITS = 24
FRAME_PULSES = (25, 26, 27)
# The rate table of `imu_rates` by the data register that names it.
_IMU_RATES = {"accel_x": "accel_rate", "gyro_x": "gyro_rate"}


def rate_fraction(hertz: float) -> Fraction:
    return Fraction(f"{hertz:.{SIGNIFICANT_DIGITS}g}")


def whole_hertz(rate: float | Fraction) -> bool:
    """The controller's tick is given to the firmware's build as an integer."""
    if isinstance(rate, float):
        rate = rate_fraction(rate)
    return rate.denominator == 1


def broken_rate(field: str, rate: float) -> str:
    """The line for a rate that is no `whole_hertz`, by the field it stands in."""
    return f"{field}: {rate!r} Hz is not a whole number of hertz: give one, such as '1 kHz'"


def modelled(built_in: str) -> bool:
    """Whether there is the C++ built-in a type of the signal layer names under `plugin.cpp`."""
    return built_in in BUILT_INS


def shaft_joint(mounts: Iterable[tuple[str | None, object]]) -> object | None:
    """What the first shaft mount that names a joint names, of (mount kind, joint) pairs."""
    for kind, joint in mounts:
        if kind == "shaft" and joint is not None:
            return joint
    return None


def moves_nothing(transmissions: Sized) -> bool:
    """Of a motor's shaft joint: no transmission is driven from it."""
    return len(transmissions) == 0


def turns_several(transmissions: Sized) -> bool:
    """Of a shaft joint: more transmissions are driven from it than the one it can drive."""
    return len(transmissions) > 1


def brake_fault(joint: str, joint_type: str, moved: Mapping[str, object]) -> Literal["moved", "type"] | None:
    """Why a brake cannot hold `joint`: a transmission of `moved` (driven joint to its transmission) moves it, whose
    drive is the one drive there (PHY-034), or it is no shaft."""
    if joint in moved:
        return "moved"
    if joint_type != "revolute":
        return "type"
    return None


def readable_joint(joint_type: str) -> bool:
    return joint_type in READ_JOINTS


def has_curve(torque_speed: Sized | None) -> bool:
    return torque_speed is not None and len(torque_speed) > 0


def imu_rates(part: CatalogPart) -> dict[str, str] | None:
    """The rate tables that gate a serial IMU's accelerometer and gyroscope, from its part's data registers; None when
    a register for either is missing."""
    device = part.serial_device
    if device is None:
        return None
    tables: dict[str, str] = {}
    for register in device.registers:
        if isinstance(register, DataRegister) and register.output in _IMU_RATES:
            tables[_IMU_RATES[register.output]] = register.rate
    if len(tables) < len(_IMU_RATES):
        return None
    return tables


def carried_words(device: FrameDevice) -> bool:
    """Whether the native frame channel carries the device's words."""
    return device.word_bits == FRAME_BITS and device.signed


def carried_selections(device: FrameDevice) -> bool:
    return {item.pulses for item in device.selections} == set(FRAME_PULSES)
