"""The behavioral stepper's pull-out torque against its catalog part's published curve (LIB-022, brief M7-P1).

A dynamometer: the part's bare rotor on a revolute joint of the native engine, driven by the shipped stepper component
as the signal layer drives it, one step command a tick of 1 ms. The step rate rises to the speed over SPIN_UP ticks
without load and stays there; after SETTLE ticks a load torque against the rotation rises from zero at a constant rate
r. The pull-out torque is the load at the first missed step.

How slowly the load rises. With T the motor's torque at the shaft (the drive's read-back, net of its drag) the rotor
obeys J a = T - T_load, so the load is the motor's torque but for J a. The detent holds the rotor on a spring of
stiffness K = pi T_hold / (2 step) (T_hold times the 50 rotor teeth), and what the start of a ramp at rate r sets
ringing in that spring is a torque of amplitude r / w, w = sqrt(K / J): J a stays within r / w, and the engine's
backward Euler step only takes from it. NEGLIGIBLE of the smallest torque of the curve,

    r = NEGLIGIBLE x T_min x w,

makes the inertia term one thousandth of the smallest value compared, a hundredth of the 10 % allowed: 0.44 N m/s for
the 17HS19 (K = 29.5 N m/rad, J = 8.2e-6 kg m^2, w = 1897 rad/s, T_min = 0.23 N m) and 0.31 N m/s for the 23HS22 (63,
3.0e-5, 1449, 0.215). One tick adds r h, 4e-4 N m, about the same.

The steps come from `step_dir_driver_generic`, the driver of every shipped design, at its 16 microsteps. A tick carries
whole microsteps, so where the rate is not a whole number of them a tick (the 17HS19 at 60, 90 and 180 rpm: 3.2, 4.8,
9.6) the commanded angle runs up to one microstep off the steady one, a torque of up to K step / 16 = 0.058 N m on top
of the load, and the shaft speed the model reads its curve at moves with it. That is 19 % of the 0.30 N m at 60 rpm, so
the 10 % is not given there by construction; at whole microsteps a tick it is, to the band asserted beside it.

The graphs' own drive is a half step, which the model does not reproduce at low speed: docs/spec/lib.md, Open
parameters, "Stepper pull-out torque" has the numbers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from functools import cache
from typing import Any

import pytest

from mechsim import _core as core
from mechsim.library.registry import default_registry
from mechsim.library.schema import CatalogPart
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import PhysicsModel
from tests.reference.spec_tolerances import LIB_022

STEPPER = "stepper_behavioral"
DRIVER_PART = "step_dir_driver_generic"
# The parts whose curve is a published graph. The other two carry placeholder curves (lib.md, Open parameters).
# (rpm, N m) as read off the graphs, so an edit of a catalog's curve does not move the reference with it.
GRAPHS = {
    "stepperonline_17hs19_2004s1": (
        (0, 0.59),
        (60, 0.30),
        (90, 0.42),
        (180, 0.43),
        (300, 0.42),
        (450, 0.39),
        (600, 0.33),
        (750, 0.23),
    ),
    "stepperonline_23hs22_2804s": ((0, 1.26), (75, 0.81), (150, 0.76), (300, 0.70), (600, 0.43), (900, 0.215)),
}
PUBLISHED = {name: tuple(rpm for rpm, _ in points) for name, points in GRAPHS.items()}
PLACEHOLDER_CURVES = {"nema17_class_generic", "nema23_class_generic"}
RATE = 1000
H = 1.0 / RATE
NEGLIGIBLE = 1e-3
# Unloaded, the motor accelerates the rotor with J dw/dt, at most 3.0e-5 x 62.8 / 0.5 s = 4e-3 N m. The ring of the last
# rate change loses a factor 1 / sqrt(1 + (w h)^2) <= 0.57 per backward Euler step: 1e-9 in 37 ticks.
SPIN_UP = 500
SETTLE = 100
# Ticks watched after the loss: the load stays above the pull-out torque and the motor falls behind by a step or more
# in each.
LOST = 20


def catalog_part(name: str) -> CatalogPart:
    return default_registry().part(name)


def value(part: CatalogPart, parameter: str) -> float:
    found = part.values[parameter]
    assert isinstance(found, float)
    return found


def curve(part: CatalogPart) -> list[tuple[float, float]]:
    """The catalog's (rad/s, N m) points."""
    assert part.torque_speed_curve is not None
    return [(point.speed, point.torque) for point in part.torque_speed_curve]


def published(part: CatalogPart, rpm: int) -> float:
    """The curve's torque at one of its own points; at standstill the holding torque."""
    if rpm == 0:
        return value(part, "holding_torque")
    speed = rpm * math.pi / 30.0
    (torque,) = [torque for at, torque in curve(part) if math.isclose(at, speed, rel_tol=1e-12)]
    return torque


@dataclass(frozen=True)
class Detent:
    """The motor's holding spring on its bare rotor, and the load ramp slow enough for it."""

    stiffness: float
    frequency: float
    ramp: float

    @classmethod
    def of(cls, part: CatalogPart) -> Detent:
        stiffness = math.pi * value(part, "holding_torque") / (2.0 * value(part, "step_angle"))
        frequency = math.sqrt(stiffness / value(part, "rotor_inertia"))
        smallest = min(torque for _, torque in curve(part))
        return cls(stiffness, frequency, NEGLIGIBLE * smallest * frequency)


def rotor(inertia: float) -> Any:
    """The native adapter on one body with axial inertia `inertia`, turning without friction about world z."""
    model = PhysicsModel.model_validate(
        {
            "schema_version": 1,
            "design": {"name": "dynamometer", "version": "1.0.0", "blob": "0" * 40},
            "gravity": ["0 m/s**2"] * 3,
            "bodies": [
                {
                    "name": "rotor",
                    "mass": "0.1 kg",
                    "com": ["0 m"] * 3,
                    "inertia": dict.fromkeys(("ixx", "iyy", "izz"), f"{inertia!r} kg*m**2"),
                    "material": "steel",
                    "parent": "world",
                    "joint": {
                        "name": "spin",
                        "type": "revolute",
                        "position": ["0 m"] * 3,
                        "axis": [0.0, 0.0, 1.0],
                        "angular": [{}],
                    },
                }
            ],
            "signals": {"drive_joints": ["spin"]},
        }
    )
    prepared = prepare_model(model, {}, H)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(RATE))
    return adapter


def stepper(part: CatalogPart) -> Any:
    motor = core.make_signal_component(
        STEPPER,
        "motor",
        {
            "step_angle": value(part, "step_angle"),
            "rotor_inertia": value(part, "rotor_inertia"),
            "holding_torque": value(part, "holding_torque"),
            "damping": value(part, "viscous_damping"),
            "joint": 0,
            "torque_speed": curve(part),
            "transmission": 0,
        },
    )
    motor.start(core.ComponentClock(core.Rate(RATE), core.Duration(1), 0))
    return motor


def microsteps_per_tick(part: CatalogPart, rpm: int) -> Fraction:
    steps_per_turn = round(2.0 * math.pi / value(part, "step_angle"))
    microsteps = int(value(catalog_part(DRIVER_PART), "microsteps"))
    return Fraction(rpm * steps_per_turn * microsteps, 60 * RATE)


@cache
def pull_out(name: str, rpm: int) -> float:
    """The load (N m) at the first missed step at a steady `rpm`; zero when a step is missed before any load."""
    part = catalog_part(name)
    motor = stepper(part)
    adapter = rotor(value(part, "rotor_inertia"))
    ramp = Detent.of(part).ramp
    step = value(part, "step_angle")
    microsteps = int(value(catalog_part(DRIVER_PART), "microsteps"))
    rate = microsteps_per_tick(part, rpm)
    phase = Fraction(0)
    commanded = 0
    shaft = 0.0
    behind = 0.0
    applied: list[Any] = []
    load = 0.0
    lost_at: int | None = None
    tick = 0
    while lost_at is None or tick < lost_at + LOST:
        phase += rate * min(Fraction(tick + 1, SPIN_UP), Fraction(1))
        pulses = math.floor(phase) - commanded
        commanded += pulses
        state = core.PhysicsOutputs()
        state.joint_positions = [shaft]
        state.joint_drive_torques = applied
        state.transmissions = [core.TransmissionState()]
        motor.begin_tick(core.SimTime(tick))
        missed = float(core.signal_component_tick(motor, state, [pulses / microsteps, 1.0, 1.0, 24.0])[2])
        if lost_at is None:
            load = ramp * H * max(0, tick - SPIN_UP - SETTLE)
            assert load <= 2.0 * value(part, "holding_torque"), f"{name} at {rpm} rpm never lost a step"
            if missed > 0.0:
                lost_at = tick
            else:
                # The loss is the shaft's, not only the model's word: until it the shaft is within the detent's two
                # steps of its command, and under the load it was lost at it stays behind (below).
                assert abs(behind) < 2.0 * step, (rpm, tick, behind / step)
        inputs = core.PhysicsInputs()
        inputs.generalized_forces = [-load]
        inputs.joint_drives = motor.joint_drives()
        adapter.set_inputs(inputs)
        adapter.step()
        outputs = adapter.outputs()
        shaft = float(outputs.joint_positions[0])
        applied = outputs.joint_drive_torques
        tick += 1
        behind = commanded * step / microsteps - shaft
    if load > 0.0:
        assert behind > 2.0 * step, (rpm, behind / step)
    return load


def compare(name: str, rpm: int) -> None:
    part = catalog_part(name)
    target = published(part, rpm)
    measured = pull_out(name, rpm)
    print(
        f"LIB-022 {name} at {rpm} rpm: published {target:.4f} N m, pull-out {measured:.4f} N m "
        f"({100.0 * (measured / target - 1.0):+.2f} %)"
    )
    assert abs(measured / target - 1.0) <= LIB_022


def within_the_curve() -> list[tuple[str, int]]:
    return [(name, rpm) for name, speeds in PUBLISHED.items() for rpm in speeds[:-1]]


@pytest.mark.req("LIB-022", "LIB-021")
@pytest.mark.parametrize(("name", "rpm"), within_the_curve())
def test_the_pull_out_torque_is_the_published_curves_below_its_last_speed(name: str, rpm: int) -> None:
    """The behavioral stepper type shall reproduce the pull-out torque of its catalog part against the published
    torque-speed curve, at every published speed but the last. LIB-021: `stepper_behavioral`."""
    compare(name, rpm)


@pytest.mark.req("LIB-022")
@pytest.mark.xfail(
    strict=True,
    raises=AssertionError,
    reason="no torque is available above a curve's last speed (LIB-034) and the model reads its speed from the shaft's "
    "travel over a tick, so the first tick above the last speed loses the motor. The step ripple puts one there from "
    "about 1 % under it (745 and 895 rpm at 16 microsteps), so at 750 and 900 rpm the motor is lost even unloaded (0 "
    "against 0.23 and 0.215 N m). Owed: what the curve does past its last point, or the pull-out "
    "judged at the commanded rate; the owner's call (lib.md, Open parameters)",
)
@pytest.mark.parametrize("name", sorted(PUBLISHED))
def test_the_pull_out_torque_is_the_published_curves_at_its_last_speed(name: str) -> None:
    compare(name, PUBLISHED[name][-1])


@pytest.mark.req("LIB-022")
@pytest.mark.parametrize(
    ("name", "rpm"),
    [
        (name, rpm)
        for name, rpm in within_the_curve()
        if rpm > 0 and microsteps_per_tick(catalog_part(name), rpm).denominator == 1
    ],
)
def test_at_whole_microsteps_a_tick_the_pull_out_is_the_curve_to_the_ramps_resolution(name: str, rpm: int) -> None:
    # The model loses a step in the first tick its torque T over the last one exceeds the curve at the shaft's speed.
    # With no step ripple T is the load within r / w. The tick that sees it already carries the next load, so the load
    # read is T of one tick before plus r h, and the crossing falls anywhere in a tick, another r h. A rising load also
    # turns the shaft back at r / K_t, K_t = K cos(asin((T + D speed) / T_hold)) the detent's stiffness under it, so
    # the curve is read that much slower: its slope there times r / K_t.
    part = catalog_part(name)
    detent = Detent.of(part)
    target = published(part, rpm)
    speed = rpm * math.pi / 30.0
    points = curve(part)
    at = [torque for _, torque in points].index(target)
    slope = max(abs((points[i + 1][1] - points[i][1]) / (points[i + 1][0] - points[i][0])) for i in (at - 1, at))
    carried = (target + value(part, "viscous_damping") * speed) / value(part, "holding_torque")
    sag = detent.ramp / (detent.stiffness * math.sqrt(1.0 - carried**2))
    band = detent.ramp / detent.frequency + 2.0 * detent.ramp * H + slope * sag
    measured = pull_out(name, rpm)
    print(f"LIB-022 {name} at {rpm} rpm: {measured!r} N m, curve {target!r} N m within {band:.3g} N m")
    assert abs(measured - target) <= band


@pytest.mark.req("LIB-022")
def test_every_part_of_the_type_has_a_published_or_a_placeholder_curve() -> None:
    registry = default_registry()
    parts = {name for name in registry.part_names() if registry.part(name).type == STEPPER}
    assert parts == set(PUBLISHED) | PLACEHOLDER_CURVES
    for name, points in GRAPHS.items():
        held = [(round(speed * 30.0 / math.pi, 9), torque) for speed, torque in curve(catalog_part(name))]
        assert held == list(points)
