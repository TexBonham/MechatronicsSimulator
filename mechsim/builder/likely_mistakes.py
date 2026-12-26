"""What a run takes and is likely not meant, found in the files alone (DES-061): `design_warnings` of a design
`design_problems` has nothing against, `start_warnings` of where a case puts its joints.

A line names the instance, says what is odd and what a run makes of it, and what to do. It refuses nothing: `mechsim
validate` tells it before `valid`, a run's report as a note that neither the recording nor the baseline has. An open
value is no mistake."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass

from mechsim.builder.preflight import _first, _is_open, _listed, _View
from mechsim.design.chip import shipped_chips
from mechsim.design.schema import AngularDof, ComponentInstance, Design, Joint, LinearDof, OpenValue
from mechsim.library.registry import (
    BRAKE,
    FORMS,
    INCREMENTAL_ENCODER,
    LIMIT_SWITCH,
    LOAD_CELL,
    LOAD_CELL_AMPLIFIER,
    SERIAL_IMU,
    STEP_DIR_DRIVER,
    STEPPER,
    Registry,
    RegistryError,
)
from mechsim.physics.driven import _rotate

WARNING = "warning: "
CHECK_FAILED = "the look for likely mistakes failed: "
READING_CATEGORIES = ("sensor", "front_end")
PULSES = "pulse_output"
# The part of its joint's travel from which on a switch that reads pressed is taken for one of the wrong side. Chosen: a
# home or an end switch takes the last tenth of the travel at most, so one that is turned round leaves no more than
# that; a flag and a zone switch, sound on either side, stand between.
TURNED_ROUND = 0.9
# How far a supply may be from the voltage a part asks for, and a driver's current below its motor's, as a share of the
# part's own number, before a line says so. Chosen: data sheets allow a coil and a logic supply about a tenth either
# way, and a motor's curve is no better known than that. A part's highest voltage allows nothing above it.
OFF_BY = 0.1
# A step driver states its highest voltage and no lowest. Chosen: under this part of the highest no motor supply is
# meant: common drivers' data sheets allow from about an eighth of it on.
LEAST_OF_HIGHEST = 0.1
# What the shipped type of a built-in calls the voltage its part asks for. A rating of another name, in a type of a
# user's own, may be the highest its part takes, so that less is no mistake.
ASKED_FOR = {
    BRAKE: "coil_voltage",
    INCREMENTAL_ENCODER: "supply_voltage",
    LOAD_CELL: "excitation_voltage",
    LOAD_CELL_AMPLIFIER: "supply_voltage",
    SERIAL_IMU: "supply_voltage",
}
# A number that no data sheet gave, and an amplifier's one number for the range its data sheet allows, tell the kind of
# supply and no more. Chosen: another kind is half or less, or double or more: 12, 24 and 48 V are told apart, and an
# HX711 of 5 V takes 2.6 V to 5.5 V.
OTHER_KIND = 0.5


def design_warnings(design: Design, registry: Registry) -> list[str]:
    """Every likely mistake of `design`, a line each; empty for one that shows none. `registry` is the run's catalog."""
    looks = (
        _coils,
        _currents,
        _steps,
        _supplies,
        _voltages,
        _unread,
        _grounds,
        _encoder_lines,
        _switches,
        _unused_overrides,
    )
    return _told(design, registry, looks)


def start_warnings(design: Design, registry: Registry, starts: Mapping[str, float | None]) -> list[str]:
    """The switches a case starts on, `starts` its joints' positions (None for an open one, 0 for one it does not
    name)."""
    return _told(design, registry, (lambda view: _started_on(view, starts),))


def _told(design: Design, registry: Registry, looks: Sequence[Callable[[_View], Iterator[str]]]) -> list[str]:
    lines: list[str] = []
    try:
        view = _View(design, registry)
    except Exception as error:
        return [f"{CHECK_FAILED}{type(error).__name__}: {error}"]
    for look in looks:
        try:
            lines.extend(look(view))
        except Exception as error:  # A look that fails is told and stops no run: it is no reason to refuse one.
            lines.append(f"{CHECK_FAILED}{type(error).__name__}: {error}")
    return lines


# ===== Wires ============================================================


def _pins(view: _View, name: str, direction: str) -> list[str]:
    return [pin.name for pin in view.kinds[name].electrical.pins if pin.direction == direction]


def _ends(port: str) -> tuple[str, str]:
    name, _, pin = port.partition(".")
    return name, pin


def _coils(view: _View) -> Iterator[str]:
    """A motor and its one driver are joined whatever wire joins them, and the motor has all its torque."""
    for motor in view.of(STEPPER):
        taken = [pin.name for pin in view.kinds[motor.name].electrical.pins if pin.signal_kind == "coil"]
        wired = [
            (_ends(wire.source), _ends(wire.destination)[1])
            for wire in view.design.wiring
            if _ends(wire.destination)[0] == motor.name and view.built_in(_ends(wire.source)[0]) == STEP_DIR_DRIVER
        ]
        if len(wired) == 0:
            continue
        driver = wired[0][0][0]
        given = [pin.name for pin in view.kinds[driver].electrical.pins if pin.signal_kind == "coil"]
        pairs = zip(given, taken, strict=False)
        if set(given) == set(taken):
            pairs = zip(taken, taken, strict=True)
        advice = "wire " + " and ".join(f"'{driver}.{out}' to '{motor.name}.{into}'" for out, into in pairs)
        missing = [coil for coil in taken if coil not in [into for _, into in wired]]
        if len(missing) > 0:
            yield (
                f"{view.label(motor.name)}: no wire reaches its {_listed(missing)}, and a run turns it as if one did: "
                f"{advice}"
            )
        # Of a pin a coil the names tell the order; of two pins a coil more than one order turns the motor as it should.
        elif len(taken) == 2 and set(given) == set(taken) and any(out != into for (_, out), into in wired):
            yield (
                f"{view.label(motor.name)}: its coils are crossed, and a run turns it as if they were not, where the "
                f"real motor turns the other way: {advice}"
            )


@dataclass(frozen=True)
class _Rating:
    """A number of a part as a run has it. `placeholder`: its part lists it as one, and no override states it."""

    parameter: str
    value: float
    placeholder: bool

    @property
    def named(self) -> str:
        if self.placeholder:
            return f"'{self.parameter}', a placeholder"
        return f"'{self.parameter}'"


def _stated(view: _View, name: str, parameter: str | None) -> _Rating | None:
    """What a run has for the instance's parameter; None where there is none above zero or the design holds it open."""
    component = view.components[name]
    if parameter is None or _is_open(component.part) or _is_open(component.overrides.get(parameter)):
        return None
    overrides = {key: value for key, value in component.overrides.items() if not _is_open(value)}
    try:
        part = view.registry.resolve_part(component.part, overrides)
    except RegistryError:
        return None
    value = part.values.get(parameter)
    if not isinstance(value, float) or value <= 0.0:
        return None
    return _Rating(parameter, value, parameter in part.placeholders and parameter not in overrides)


def _coil_current(view: _View, name: str) -> _Rating | None:
    """The current the instance's coil pins name as their rating."""
    for pin in view.kinds[name].electrical.pins:
        if pin.signal_kind == "coil" and pin.current_rating is not None:
            found = _stated(view, name, pin.current_rating)
            if found is not None:
                return found
    return None


def _currents(view: _View) -> Iterator[str]:
    """A motor on a driver that cannot give it the current its curve was measured at."""
    for motor in view.of(STEPPER):
        sources = [_ends(wire.source)[0] for wire in view.design.wiring if _ends(wire.destination)[0] == motor.name]
        drivers = [name for name in sources if view.built_in(name) == STEP_DIR_DRIVER]
        rated = _coil_current(view, motor.name)
        if len(drivers) == 0 or rated is None:
            continue
        given = _coil_current(view, drivers[0])
        if given is None:
            continue
        share = round(given.value / rated.value, 9)
        if share < 1.0 - OFF_BY:
            yield (
                f"{view.label(motor.name)}: it is rated for {rated.value:.6g} A ({rated.named}) and its driver "
                f"'{drivers[0]}' gives {given.value:.6g} A at most ({given.named}): a run gives it the torque of its "
                f"whole 'torque_speed_curve', which holds for the rated current, where a real one has about "
                f"{100.0 * share:.0f} percent of it at low speed: 'torque_margin' reads too high, and steps it would "
                f"lose may not show: take a driver for {rated.value:.6g} A, or give the motor a part whose curve was "
                f"measured at {given.value:.6g} A"
            )


def _steps(view: _View) -> Iterator[str]:
    modes = {binding.signal: binding.mode for binding in view.design.pin_bindings}
    for driver in view.of(STEP_DIR_DRIVER):
        for signal in driver.signals:
            if signal.pin == "step" and modes.get(signal.name, PULSES) != PULSES:
                yield (
                    f"{view.label(driver.name)}: its '{signal.name}' is bound in mode {modes[signal.name]}, which "
                    "makes no pulses: the firmware's 'step_count' does not reach it, and it takes one pulse in each "
                    f"tick the pin is high: bind it to a pin with mode {PULSES}"
                )


def _source_of(view: _View, name: str, pin: str, seen: frozenset[str] = frozenset()) -> str | None:
    """The supply whose power reaches the pin, through any gates."""
    for wire in view.design.wiring:
        source = _ends(wire.source)[0]
        if wire.destination != f"{name}.{pin}" or source in seen:
            continue
        if view.category(source) == "power":
            return source
        for inlet in _pins(view, source, "power_in"):
            found = _source_of(view, source, inlet, seen | {source})
            if found is not None:
                return found
    return None


def _supplies(view: _View) -> Iterator[str]:
    """A driver and a brake without power are refused (`preflight`); what only reads is not."""
    for name in view.components:
        if view.category(name) not in READING_CATEGORIES:
            continue
        for pin in _pins(view, name, "power_in"):
            if _source_of(view, name, pin) is None:
                yield (
                    f"{view.label(name)}: no supply reaches its pin '{pin}', and it reads in a run as if one did: wire "
                    f"a supply's power pin to '{name}.{pin}' and its ground to '{name}.{_ground(view, name)}' under "
                    f"'wiring', and add '{name}' to that rail's 'consumers' under 'power.rails'"
                )


def _given(view: _View, supply: str) -> float | None:
    for pin in view.kinds[supply].electrical.pins:
        if pin.direction == "power_out":
            found = _stated(view, supply, pin.voltage_rating)
            if found is not None:
                return found.value
    return None


def _voltages(view: _View) -> Iterator[str]:
    """A supply pin on a voltage its part does not work at, by the value the pin names as its rating: by a name that
    opens with `max_` or on a contact that passes power on the highest the part takes, by one of `ASKED_FOR` what it
    asks for; of another name nothing is said of less."""
    for name in view.components:
        passes = len(_pins(view, name, "power_out")) > 0
        for pin in view.kinds[name].electrical.pins:
            if pin.direction != "power_in" or pin.voltage_rating is None:
                continue
            supply = _source_of(view, name, pin.name)
            stated = _stated(view, name, pin.voltage_rating)
            if supply is None or stated is None:
                continue
            given = _given(view, supply)
            if given is None:
                continue
            highest = passes or pin.voltage_rating.startswith("max_")
            line = _voltage(view, name, stated, highest, round(given / stated.value, 9))
            if line is None:
                continue
            said, advice = line
            yield (
                f"{view.label(name)}: its pin '{pin.name}' gets {given:.6g} V from '{supply}', and its part "
                f"{said.format(stated=stated.value, named=stated.named)}: "
                f"{advice.format(stated=stated.value, given=given, rating=stated.parameter)}"
            )


MOVE = "wire the pin to it, and list the part under the 'consumers' of that supply's rail"
STATE = "or, if its data sheet allows {given:.6g} V, set its '{rating}' to that under 'overrides'"


def _voltage(view: _View, name: str, rating: _Rating, highest: bool, share: float) -> tuple[str, str] | None:
    """What the part has against `share` of its rating, and what to do; None for nothing."""
    built_in = view.built_in(name)
    if built_in == STEP_DIR_DRIVER and share < LEAST_OF_HIGHEST:
        return (
            "takes up to {stated:.6g} V ({named}): a run drives the motor as if this were enough, where a real "
            "driver does not work at so little",
            f"take the motor's supply and {MOVE}",
        )
    if highest:
        if share > 1.0:
            return (
                "takes {stated:.6g} V at most ({named}), which a run does not look at, where a real one may burn",
                f"take a supply of {{stated:.6g}} V or less and {MOVE}, or a part for {{given:.6g}} V",
            )
        return None
    low, high = share < 1.0 - OFF_BY, share > 1.0 + OFF_BY
    if built_in == LOAD_CELL_AMPLIFIER:
        low = share <= OTHER_KIND
    if rating.placeholder:
        low, high = share <= OTHER_KIND, share >= 1.0 / OTHER_KIND
    asks = ASKED_FOR.get(built_in or "") == rating.parameter
    said = "states"
    if asks:
        said = "asks for"
    if high:
        return (
            f"{said} {{stated:.6g}} V ({{named}}), which a run does not look at, where a real one may burn",
            f"take a supply of {{stated:.6g}} V and {MOVE}, {STATE}",
        )
    # A load cell is a passive bridge: at less it reads less, and works.
    if low and asks and built_in != LOAD_CELL:
        does = "it works in a run as if it had that, where a real one may not work"
        if built_in == BRAKE:
            does = "a run releases it as if it had that, where a real one may stay shut"
        return (
            f"{said} {{stated:.6g}} V ({{named}}): {does}",
            f"take a supply of {{stated:.6g}} V and {MOVE}, {STATE}",
        )
    return None


def _ground(view: _View, name: str) -> str:
    return _first(_pins(view, name, "ground"))


def _grounds(view: _View) -> Iterator[str]:
    wired = {port for wire in view.design.wiring for port in (wire.source, wire.destination)}
    for name in view.components:
        grounds = _pins(view, name, "ground")
        supplies = [_source_of(view, name, pin) for pin in _pins(view, name, "power_in")]
        supply = next((found for found in supplies if found is not None), None)
        if supply is None or len(grounds) == 0 or any(f"{name}.{pin}" in wired for pin in grounds):
            continue
        yield (
            f"{view.label(name)}: no wire on its ground pin '{grounds[0]}', and a run powers it all the same: wire "
            f"'{supply}.{_ground(view, supply)}' to '{name}.{grounds[0]}' under 'wiring'"
        )


def _encoder_lines(view: _View) -> Iterator[str]:
    """An encoder's two lines the wrong way round on one of the chip's encoder timers: a run adds up what the two
    channels count, whichever comes first."""
    firmware = view.design.firmware
    if firmware is None or not isinstance(firmware.chip, str):
        return
    chip = shipped_chips().get(firmware.chip)
    if chip is None or chip.emulation is None:
        return
    pins = chip.emulation.channels.get("counter_input", [])
    line_b = {pins[timer.a]: pins[timer.b] for timer in chip.emulation.encoders}
    bound = {binding.signal: binding.pin for binding in view.design.pin_bindings}
    for encoder in view.of(INCREMENTAL_ENCODER):
        signals = {signal.pin: signal.name for signal in encoder.signals}
        first, second = signals.get("channel_a"), signals.get("channel_b")
        if first is None or second is None:
            continue
        on_first, on_second = bound.get(first), bound.get(second)
        if on_first is None or not isinstance(on_second, str) or line_b.get(on_second) != on_first:
            continue
        yield (
            f"{view.label(encoder.name)}: '{first}' is bound to {on_first}, where the chip's timer takes line B, and "
            f"'{second}' to {on_second}, where it takes line A: a run counts as if they were not changed over, where "
            f"the real counter runs the other way: bind '{first}' to {on_second} and '{second}' to {on_first} under "
            "'pin_bindings', then write 'channels.h' again, which alone does not cure it"
        )


def _unread(view: _View) -> Iterator[str]:
    """A part read over a bus or a frame channel that is on none."""
    on_bus = {device.component for bus in view.design.buses for device in bus.devices}
    framed = {frame.component for frame in view.design.frame_devices}
    sources = {wire.source for wire in view.design.wiring}
    for name, component in view.components.items():
        part = view.part(name)
        if part.serial_device is not None and view.built_in(name) == SERIAL_IMU and name not in on_bus:
            yield (
                f"{view.label(name)}: it is on no bus, so the firmware cannot read it, and a run goes on without it: "
                "list it under 'devices' of a bus under 'buses', with its address"
            )
        used = len(component.signals) > 0 or any(f"{name}.{pin}" in sources for pin in _pins(view, name, "output"))
        if part.frame_device is not None and name not in framed and not used:
            yield (
                f"{view.label(name)}: it has no lines to the controller, so the firmware cannot read it, and a run "
                "goes on without it: list it under 'frame_devices' with its 'channel', its 'pins' (clock and data) and "
                "a 'data_rate'"
            )


# ===== Switches =========================================================


# How far from its end stop a joint may come to rest, m or rad: the engine's joints are within 1e-15 of it, and no
# switch reads this finely. Within it, whether a switch at the very stop is pressed is a matter of rounding.
AT_THE_STOP = 1e-9


@dataclass(frozen=True)
class _Switch:
    """A limit switch on a joint, as the signal layer reads it (`LimitSwitch::convert`, `core/signals/src/sensors.cpp`):
    the coordinate and the position both from the joint's `offset` (`joint_places`, `core_wiring.py`), the first rounded
    down to the resolution."""

    joint: str
    position: float
    above: bool
    resolution: float
    offset: float
    normally_open: bool
    unit: str
    limits: tuple[float, float] | None

    def pressed(self, coordinate: float) -> bool:
        reading = coordinate + self.offset
        if self.resolution > 0.0:
            reading = self.resolution * math.floor(reading / self.resolution)
        if self.above:
            return reading >= self.position + self.offset
        return reading <= self.position + self.offset

    def share(self, lower: float, upper: float) -> float:
        """The part of the travel over which a switch placed inside it reads pressed, to nine digits: a place stated
        at a tenth of the travel is at a tenth, from either end."""
        pressed = self.position - lower
        if self.above:
            pressed = upper - self.position
        return round(pressed / (upper - lower), 9)

    def text(self, value: float) -> str:
        return f"{value:.6g} {self.unit}"


def _reading_at_zero(joint: Joint) -> float | None:
    """What the signal layer reads of the joint at 0, and None where an open value leaves it unknown."""
    if isinstance(joint.placement, OpenValue) or not isinstance(joint.axis, list):
        return None
    turn = joint.placement.orientation
    position = [value for value in joint.placement.position if isinstance(value, float)]
    if len(position) < 3:
        return None
    norm = math.sqrt(sum(value * value for value in joint.axis))
    axis = [value / norm for value in joint.axis]
    if joint.type == "prismatic":
        placed = _rotate(turn, axis)
        return sum(p * a for p, a in zip(position, placed, strict=True))
    along = sum(v * a for v, a in zip(turn[1:], axis, strict=True))
    if math.hypot(turn[0], along) < 1e-12:
        return 0.0
    return math.remainder(2.0 * math.atan2(along, turn[0]), 2.0 * math.pi)


def _limits(joint: Joint) -> tuple[float, float] | None:
    freedoms: list[LinearDof | AngularDof] = [*joint.linear, *joint.angular]
    limits = freedoms[0].limits
    if limits is None or not isinstance(limits.lower, float) or not isinstance(limits.upper, float):
        return None
    return limits.lower, limits.upper


def _switch(view: _View, component: ComponentInstance) -> _Switch | None:
    """None where the design holds something of it open."""
    senses = component.senses
    if senses is None or not isinstance(senses.joint, str) or not isinstance(senses.position, float):
        return None
    joint = next(item for item in view.design.joints if item.name == senses.joint)
    offset = _reading_at_zero(joint)
    if offset is None:
        return None
    try:
        values = view.registry.resolve_part(component.part, component.overrides).values
    except RegistryError:
        return None
    unit = "m"
    if joint.type == "revolute":
        unit = "rad"
    return _Switch(
        joint=joint.name,
        position=float(senses.position),
        above=senses.actuate_above is True,
        resolution=float(values.get("resolution", 0.0)),
        offset=offset,
        normally_open=values.get("normally_open") is True,
        unit=unit,
        limits=_limits(joint),
    )


def _misplaced(view: _View, name: str, switch: _Switch) -> str | None:
    """What the joint's end stops alone say of the switch."""
    if switch.limits is None:
        return None
    lower, upper = switch.limits
    if upper - lower <= 2.0 * AT_THE_STOP:
        return None
    far, near, inward, toward = lower, upper, AT_THE_STOP, "lower"
    if switch.above:
        far, near, inward, toward = upper, lower, -AT_THE_STOP, "upper"
    label = view.label(name)
    travel = f"joint '{switch.joint}' goes from {switch.text(lower)} to {switch.text(upper)}"
    place = f"it changes at {switch.text(switch.position)}, and {travel}"
    inside = f"put its 'position' inside the {toward} limit by more than its resolution, "
    inside += switch.text(switch.resolution)
    if not switch.pressed(far - inward):
        return f"{label}: {place}, so nothing presses it in a run: {inside}"
    if not switch.pressed(far + inward):
        return f"{label}: {place}, so the joint may stop before a run reads it pressed: {inside}"
    if switch.pressed(near - inward):
        return (
            f"{label}: {place}, so it reads pressed in a run wherever the joint is: put its 'position' inside the "
            "limits, and see that 'actuate_above' names the side that is to press it"
        )
    pressed = switch.share(lower, upper)
    # One that is open while pressed is read by its other level: the files do not tell it from one turned round.
    if switch.normally_open and pressed >= TURNED_ROUND:
        return (
            f"{label}: it reads pressed over {100.0 * pressed:.0f} percent of the travel, since {place}: write "
            f"'actuate_above: {_flag(not switch.above)}' if the other side is to press it"
        )
    return None


def _flag(value: bool) -> str:
    return str(value).lower()


def _switches(view: _View) -> Iterator[str]:
    for component in view.of(LIMIT_SWITCH):
        switch = _switch(view, component)
        if switch is None:
            continue
        line = _misplaced(view, component.name, switch)
        if line is not None:
            yield line


def _stands_between(switch: _Switch) -> bool:
    """A flag or a zone switch: no end of the travel is its place, and a machine may well start on it."""
    if switch.limits is None:
        return False
    lower, upper = switch.limits
    if upper - lower <= 2.0 * AT_THE_STOP:
        return False
    return round(1.0 - TURNED_ROUND, 9) < switch.share(lower, upper) < TURNED_ROUND


def _started_on(view: _View, starts: Mapping[str, float | None]) -> Iterator[str]:
    for component in view.of(LIMIT_SWITCH):
        switch = _switch(view, component)
        if switch is None or not switch.normally_open or _stands_between(switch):
            continue
        # A joint of a loop that the case does not name starts where the others put it.
        if switch.joint not in starts and len(view.design.closures) > 0:
            continue
        start = starts.get(switch.joint, 0.0)
        if start is not None and switch.pressed(start):
            side = "below"
            if switch.above:
                side = "above"
            yield (
                f"{view.label(component.name)}: it reads pressed from the start, with joint '{switch.joint}' at "
                f"{switch.text(start)}, since it is pressed {side} {switch.text(switch.position)}: firmware that takes "
                "the first pressed reading for home takes the place it starts from: start the joint on the other side "
                "of the switch under 'initial_state.joints', or turn its 'actuate_above' round in the design"
            )


# ===== Values no run reads ==============================================


def _unused_overrides(view: _View) -> Iterator[str]:
    """Of the parts that make the motion, where a value set for one component is meant to change it. The report names a
    part's mass."""
    for name, component in view.components.items():
        kind = view.kinds[name]
        pins = view.pins(name)
        if kind.transmission is not None:
            read = set(FORMS[kind.transmission].reads())
        elif pins is not None and view.built_in(name) in (STEPPER, STEP_DIR_DRIVER):
            read = set(pins.reads())
        else:
            continue
        # A class of the type's own may read what the built-in does not.
        if kind.plugin.python is not None:
            continue
        # The two ratings of a driver are held against its supply and its motor (`_voltages`, `_currents`): one that is
        # set to state the driver there is, is no mistake.
        held = {"mass"}
        if view.built_in(name) == STEP_DIR_DRIVER:
            held |= {str(pin.voltage_rating) for pin in kind.electrical.pins if pin.direction == "power_in"}
            held |= {str(pin.current_rating) for pin in kind.electrical.pins if pin.signal_kind == "coil"}
        idle = [value for value in component.overrides if value not in read and value not in held]
        if len(idle) == 0:
            continue
        known = [item.name for item in kind.parameters if item.name in read]
        words = [f"'{value}'" for value in known]
        if view.built_in(name) == STEPPER:
            words.append("the part's 'torque_speed_curve'")
        yield (
            f"{view.label(name)}: its 'overrides' set {_listed(idle)}, which no run reads, so nothing the machine does "
            f"changes with it: what a run reads of it is {', '.join(words)}"
        )
