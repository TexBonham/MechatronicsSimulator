"""Reference tests of the shipped drive, sensor, power, safety and link types (LIB-021, brief M7-V6), each through a run
of the one-axis fixture design of `screw_axis_support.py`, which builds them from their shipped catalog parts.

Tolerances: `docs/spec/lib.md`, "Shipped type reference tolerances" (proposed, owner reviews). Times are in ticks of
1 ms. A row holds the state after the layer's step, stamped at that step's end, and a value another party publishes
reaches the layer at most one step late, so an event the layer decides is first seen 0 to 2 ticks after its instant.
"""

from __future__ import annotations

import math
from fractions import Fraction
from functools import cache
from typing import Any

import pytest

from mechsim.testing.driver import ScheduledCommand, ScheduledFault
from tests.reference.gear_support import G, pin_level
from tests.reference.screw_axis_support import (
    CARRIAGE,
    DRIVER_PART,
    ENCODER_PART,
    LINK_PART,
    LOGIC_RAIL,
    MESSAGE,
    MOTOR_PART,
    MOTOR_RAIL,
    RATE,
    RELAY_PART,
    SCREW_PART,
    SUPPLY_PART,
    SWITCH_PART,
    WATCHDOG_PART,
    H,
    Outputs,
    at,
    axis_design,
    beating,
    first,
    rail,
    ramp,
    run,
    shaft,
    slide,
    value,
)

# A settled static or steady value against its closed form: the engine's static tolerance (lib.md row).
EXACT = 1e-9
# Ticks for the axis to come to rest: its slowest mode, the shaft and the carriage it moves on the motor's detent
# (0.40 N m x 50 per radian on 7.0e-6 kg m^2), x = omega h = 1.7, loses a factor 1 / sqrt(1 + x^2) = 0.51 per backward
# Euler step, 1e-9 in 31 steps.
SETTLE = 100
# The screw's Tr 8 x 8 designation: 8 mm of travel per turn.
LEAD = 0.008
PER_RADIAN = LEAD / (2.0 * math.pi)


# ===== The driven axis: lead screw, linear encoder ==========================

TURNS = 3
FULL_STEPS_PER_TURN = 200
START = 200
MOVE = 1200
END = START + MOVE + SETTLE


@cache
def turned() -> list[dict[str, Any]]:
    """The axis at rest, lifted by TURNS turns at a constant 150 rpm (8 microsteps a tick), and at rest again."""
    pulses = ramp(round(TURNS * FULL_STEPS_PER_TURN * value(DRIVER_PART, "microsteps")), START, MOVE)
    return run(axis_design(), END, lambda k: Outputs(pulses=pulses(k), heartbeat=beating(k)))


@pytest.mark.req("LIB-018", "LIB-021", "ENG-044")
def test_a_turn_of_the_screw_lifts_the_nut_by_its_lead_and_takes_the_weights_torque_over_the_efficiency() -> None:
    """LIB-021: `lead_screw`."""
    # The nut's carriage hangs on the screw, weight W = m g along the axis. At rest the screw's flank carries W, so
    # with x the slide, theta the shaft, n = lead / 2 pi, k the stiffness and b the backlash (a total dead band, the
    # flank in contact at b / 2, eng.md "Transmission coupling model"): x = n theta - b / 2 - W / k at every rest.
    # Between two rests the offset drops out: the travel is n times the shaft's turn, 8 mm a turn by the Tr 8 x 8
    # designation. Each is a static balance settled below 1e-9 (SETTLE), asserted at 1e-9 of the travel.
    #
    # Raw: 3 commanded turns are 24 mm of travel. The shaft trails the command by the motor's detent angle under the
    # screw's torque, at most delta with tau_hold sin(pi delta / (2 step)) = W n (the efficiency's creep keeps it
    # between 0 and that), so the travel is within n delta of 24 mm: 7.9e-7 m.
    #
    # Lifting at a constant speed the screw pushes W and the motor turns it against W n / efficiency (power in times
    # the efficiency is power out). 150 rpm is 15.7 rad/s, far above the friction regularisation.
    rows = turned()
    weight = CARRIAGE * G
    before, after = at(rows, START), at(rows, END)
    offset = -value(SCREW_PART, "backlash") / 2.0 - weight / value(SCREW_PART, "stiffness")
    travel = slide(after) - slide(before)
    turned_by = shaft(after) - shaft(before)
    step = value(MOTOR_PART, "step_angle")
    holding = value(MOTOR_PART, "holding_torque")
    trail = PER_RADIAN * 2.0 * step / math.pi * math.asin(weight * PER_RADIAN / holding)
    print(f"lead: travel {travel!r} m for {turned_by!r} rad, closed form {PER_RADIAN * turned_by!r} m")
    print(f"lead raw: {travel!r} m for {TURNS} turns, closed form {TURNS * LEAD!r} m within {trail:.3g} m")
    assert travel == pytest.approx(PER_RADIAN * turned_by, rel=EXACT, abs=0.0)
    assert abs(travel - TURNS * LEAD) <= trail
    for row in (before, after):
        measured = slide(row) - PER_RADIAN * shaft(row)
        print(f"flank offset {measured!r} m, closed form {offset!r} m")
        assert measured == pytest.approx(offset, abs=EXACT * TURNS * LEAD)
    torque = weight * PER_RADIAN / value(SCREW_PART, "efficiency")
    lifting = float(at(rows, START + MOVE)["physics"]["transmissions"][0]["shaft_load_torque"])
    print(f"lifting torque {lifting!r} N m, closed form {torque!r} N m")
    assert lifting == pytest.approx(torque, rel=EXACT, abs=0.0)


@pytest.mark.req("SIG-011", "LIB-021")
def test_the_linear_encoder_counts_a_known_travel_exactly() -> None:
    """LIB-021: `linear_encoder`."""
    # 60000 quadrature counts per metre (the part's data): the screw's 24 mm are 1440 counts, 720 edges of each
    # channel. The count is floor(x / r) at each rest. The first rest is b / 2 + W / k = 3.03 counts below zero, the
    # second 1440 counts above that, each less the motor's trail of at most 7.9e-7 m = 0.05 counts: both keep the same
    # fraction of a count to within 0.05 and clear of an edge, so the difference is 1440 exactly.
    rows = turned()
    a = sum(round(pin_level(row, "scale.channel_a")) for row in rows if int(row["time"]) > START)
    b = sum(round(pin_level(row, "scale.channel_b")) for row in rows if int(row["time"]) > START)
    target = round(TURNS * LEAD / value(ENCODER_PART, "resolution"))
    print(f"counts {a + b} (A {a}, B {b}), closed form {target}")
    assert target == 1440
    assert (a, b) == (720, 720)


# ===== Step driver ==========================================================


@pytest.mark.req("SIG-012", "LIB-021")
@pytest.mark.parametrize("forward", [True, False])
@pytest.mark.parametrize("microsteps", [None, 1, 2, 8, 256])
def test_a_step_pulse_turns_the_shaft_by_the_step_angle_over_the_microsteps(
    microsteps: int | None, forward: bool
) -> None:
    """LIB-021: `step_dir_driver`."""
    # N pulses at M microsteps turn a motor of step angle s by N s / M, the direction pin giving the sign. N = 3 M + 1
    # makes it 3 steps and one microstep, so a pulse lost or doubled at any M is seen. M: the shipped part's setting
    # (None), then the ends of the type's range and two between. The screw's torque (efficiency 1: no creep) trails
    # the shaft by the same angle at both rests, so the difference is exact: settled below 1e-9 (SETTLE).
    count = round(value(DRIVER_PART, "microsteps"))
    override: str | None = None
    if microsteps is not None:
        count = microsteps
        override = str(microsteps)
    pulses = 3 * count + 1
    script = ramp(pulses, SETTLE, SETTLE)
    rows = run(
        axis_design(efficiency="1", microsteps=override),
        3 * SETTLE,
        lambda k: Outputs(pulses=script(k), forward=forward, heartbeat=beating(k)),
    )
    target = pulses * math.radians(1.8) / count
    if not forward:
        target = -target
    turned_by = shaft(at(rows, 3 * SETTLE)) - shaft(at(rows, SETTLE))
    print(f"M {count}, {pulses} pulses: shaft {turned_by!r} rad, closed form {target!r} rad")
    assert turned_by == pytest.approx(target, rel=EXACT, abs=0.0)


# ===== Power, E-stop relay, watchdog ========================================


def fall_rate() -> float:
    """The carriage's acceleration down a loss-free screw (efficiency 1) with the motor off. The screw's force F holds
    it back and turns the rotor: m a = m g - F, J a / n = F n, so a = g / (1 + J / (m n^2))."""
    inertia = value(MOTOR_PART, "rotor_inertia")
    return G / (1.0 + inertia / (CARRIAGE * PER_RADIAN**2))


def measured_fall(rows: list[dict[str, Any]], tick: int) -> float:
    """The mean acceleration over rows `tick` to `tick` + 60, by a second difference: under a constant a either Euler
    scheme moves by a h^2 n (n + 1) / 2 in n steps, whose second difference over 30 steps is (30 h)^2 a exactly."""
    x = [slide(at(rows, tick + 30 * index)) for index in range(3)]
    return -(x[2] - 2.0 * x[1] + x[0]) / (30.0 * H) ** 2


def check_cut(rows: list[dict[str, Any]], opened: int, last: int) -> None:
    """Up to row `opened` the motor rail is at 24 V and the motor holds the carriage; from it to row `last` the rail is
    at 0 V and the carriage falls at `fall_rate`; the logic rail is untouched. The screw's force settles in the first
    20 ticks (the carriage on the screw's stiffness, omega h = 4.5: a factor 0.22 a step); the second difference of
    positions exact to 1e-17 m over (30 ms)^2 is exact to 1e-13 m/s^2."""
    assert {rail(row, MOTOR_RAIL) for row in rows[: opened - 1]} == {24.0}
    assert {rail(row, MOTOR_RAIL) for row in rows[opened - 1 : last]} == {0.0}
    assert {rail(row, LOGIC_RAIL) for row in rows} == {3.3}
    assert slide(at(rows, opened - 1)) == pytest.approx(slide(at(rows, SETTLE)), abs=EXACT * LEAD)
    measured, target = measured_fall(rows, opened + 20), fall_rate()
    print(f"fall after the cut {measured!r} m/s^2, closed form {target!r} m/s^2")
    assert measured == pytest.approx(target, rel=EXACT, abs=0.0)


@pytest.mark.req("SIG-015", "SIG-019", "LIB-021")
def test_the_supply_holds_its_voltage_under_load_and_drops_it_for_the_loss_window() -> None:
    """LIB-021: `power_supply`."""
    # An ideal source: V = E - R I with R = 0, so the rail reads the part's 24 V (its nominal voltage) to the bit with
    # the motor holding and lifting alike, and 0 V while the supply is lost; the 3.3 V supply on the logic rail keeps
    # its own. The loss acts for layer steps 200 to 299, rows 201 to 300, both ends exact: a fault window reaches its
    # component by tick, not through another party. The motor carries nothing without it, so the carriage falls.
    # The lift, 320 microsteps or a tenth of a turn, ends at tick 140 and settles before the loss.
    lifting = ramp(320, SETTLE, 40)
    lost = ScheduledFault("signals", "power_loss", MOTOR_RAIL, 200, 300)
    rows = run(
        axis_design(efficiency="1"),
        400,
        lambda k: Outputs(pulses=lifting(k), heartbeat=beating(k)),
        faults=(lost,),
    )
    assert value(SUPPLY_PART, "output_voltage") == 24.0
    assert slide(at(rows, 200)) - slide(at(rows, SETTLE)) == pytest.approx(0.1 * LEAD, rel=EXACT, abs=0.0)
    assert {rail(row, MOTOR_RAIL) for row in rows[:200]} == {24.0}
    assert {rail(row, MOTOR_RAIL) for row in rows[200:300]} == {0.0}
    assert {rail(row, MOTOR_RAIL) for row in rows[300:]} == {24.0}
    assert {rail(row, LOGIC_RAIL) for row in rows} == {3.3}
    measured, target = measured_fall(rows, 221), fall_rate()
    print(f"fall under power loss {measured!r} m/s^2, closed form {target!r} m/s^2")
    assert measured == pytest.approx(target, rel=EXACT, abs=0.0)


@pytest.mark.req("SIG-017", "LIB-021")
def test_the_relay_drops_the_motor_rail_out_its_cutoff_delay_after_the_press_and_the_load_falls() -> None:
    """LIB-021: `estop_relay`."""
    # Pressed at tick 200 the relay's contacts open its drop-out time, 20 ms, later: the rail reads 0 V from row
    # 220 to 222 on (0 to 2 ticks late, see above), with nothing from the controller, which keeps commanding.
    pressed = 200
    delay = round(value(RELAY_PART, "cutoff_delay") * RATE)
    rows = run(
        axis_design(efficiency="1"), pressed + 150, lambda k: Outputs(heartbeat=beating(k)), press=(pressed, 10**6)
    )
    opened = first(rows, lambda row: rail(row, MOTOR_RAIL) == 0.0)
    print(f"rail off {opened - pressed} ticks after the press, closed form {delay} (to {delay + 2})")
    assert delay == 20
    assert delay <= opened - pressed <= delay + 2
    check_cut(rows, opened, pressed + 150)


@pytest.mark.req("SIG-018", "LIB-021")
def test_the_watchdog_opens_the_motor_rail_its_timeout_and_cutoff_after_the_last_beat() -> None:
    """LIB-021: `watchdog`."""
    # Edges exactly one timeout (50 ms) apart are not "longer than" the timeout, so the rail stays on through 200 ms of
    # them. After the last edge, at tick 200, the timeout passes and the contacts open 10 ms later: 60 ticks, seen 0 to
    # 2 ticks late as above, and one more because the first sample longer than 50 ticks after the edge is the 51st.
    timeout = round(value(WATCHDOG_PART, "timeout") * RATE)
    delay = timeout + round(value(WATCHDOG_PART, "cutoff_delay") * RATE)
    last = 4 * timeout
    rows = run(axis_design(efficiency="1"), last + 200, lambda k: Outputs(heartbeat=beating(min(k, last) // timeout)))
    opened = first(rows, lambda row: rail(row, MOTOR_RAIL) == 0.0)
    print(f"rail off {opened - last} ticks after the last edge, closed form {delay} (to {delay + 3})")
    assert (timeout, delay) == (50, 60)
    assert delay <= opened - last <= delay + 3
    check_cut(rows, opened, last + 200)


# ===== Limit switch =========================================================


@pytest.mark.req("SIG-009", "SIG-001", "LIB-021")
@pytest.mark.parametrize("rising", [True, False])
def test_a_moving_carriage_closes_the_switch_as_it_passes_its_position(rising: bool) -> None:
    """LIB-021: `limit_switch`."""
    # The carriage moves freely from rest at a = 0.05 m/s^2, up or down the slide: it has gone d after
    # sqrt(2 d / a), 1.265 s for the switch's 40 mm, at 63 mm/s. The switch reads its position rounded down to a
    # multiple of its resolution r = 0.1 mm (sig.md "Operation order", x = r floor(x / r)): rising it closes at 40 mm,
    # sinking one resolution early, at 39.9 mm. It is read 0 to 2 ticks late, and the physics' steps h_p = 0.1 ms lead
    # the closed form by h_p / 2 (x = a h_p^2 n (n + 1) / 2), taken as h_p. Normally open: 0 before, 1 from there on.
    pull, position, substeps, ticks = 0.05, 0.04, 10, 1400
    distance = position
    if not rising:
        pull, position = -pull, -position
        distance = distance - value(SWITCH_PART, "resolution")
    design = axis_design(driven=False, gravity=-pull, switch_position=f"{position!r} m", actuate_above=rising)
    rows = run(design, ticks, lambda k: Outputs(heartbeat=beating(k)), substeps=substeps)
    instant = math.sqrt(2.0 * distance / abs(pull)) * RATE
    closed = first(rows, lambda row: pin_level(row, "switch.out") == 1.0)
    print(f"closed at {closed} ticks, closed form {instant:.3f}, window [{instant - 0.1:.3f}, {instant + 2.0:.3f}]")
    assert instant - RATE * H / substeps <= closed <= instant + 2.0
    assert {pin_level(row, "switch.out") for row in rows[: closed - 1]} == {0.0}
    assert {pin_level(row, "switch.out") for row in rows[closed - 1 :]} == {1.0}


# ===== UART link ============================================================


@pytest.mark.req("SIG-026", "LIB-021")
def test_the_uart_link_delivers_a_byte_every_ten_bits_at_its_baud() -> None:
    """LIB-021: `uart_link`."""
    # A byte takes 10 bit times (8N1: a start bit, 8 data, a stop bit), so 115200 baud carries 11.52 bytes a
    # millisecond: k ticks after 60 commands of 10 bytes each are queued, floor(11.52 k) of the 600 bytes have
    # arrived, all of them after 53 ticks. The line may be up to one byte ahead (the bit times of the tick the bytes
    # were queued in), and the queue starts 0 to 2 ticks late.
    posted, commands = 10, 60
    baud = Fraction(round(value(LINK_PART, "baud")))
    text = f"{MESSAGE} 0.25\n".encode() * commands
    queued = tuple(ScheduledCommand(posted, MESSAGE, (("x", 0.25),)) for _ in range(commands))
    rows = run(axis_design(driven=False), 80, lambda k: Outputs(heartbeat=beating(k)), commands=queued)
    arrived = bytearray()
    totals: list[int] = []
    for row in rows:
        pins = row["coupling"]["signals.pin_inputs"]
        arrived += bytes(list(pins.uart_rx)[: int(pins.uart_rx_count)])
        totals.append(len(arrived))
    assert baud == 115200
    assert bytes(arrived) == text

    def expected(k: int) -> int:
        return min(max(math.floor(baud * k / (10 * RATE)), 0), len(text))

    def follows(late: int) -> bool:
        pairs = [(total, expected(tick - posted - late)) for tick, total in enumerate(totals, start=1)]
        return all(target <= total <= target + 1 for total, target in pairs)

    lates: list[int] = [late for late in range(3) if follows(late)]
    print(f"bytes arrived per tick from tick {posted}: {totals[posted : posted + 56]}, late by {lates}")
    assert len(lates) == 1
