"""Signal layer, operator link and native controller assembled from a build (TST-012, TST-013, TST-036, KER-023).

`assemble` turns the builder's wiring table and the neutral model into the core parties: the `SignalLayer` (slots from
the pin table, driver-to-motor connections from the coil wires, rails with their gates and consumers, each stepper's
joint drive on its shaft joint with its torque recorded, sensors on their sensed joints, BLD-035), the operator link
from the design's messages, the `ControllerParty` over the native runtime, and the runner party that delivers scheduled
operator commands and E-stop presses at its first step at or after their tick (KER-023). Sensor and actuator faults are
injected into their component before t = 0 with their tick window, so the component applies them on its first step
inside it.

Milestone 2 instances (BLD-035): a signal wire between two layer instances (an output port to an input port, not
power, ground or a driver-to-motor coil) is a layer connection; a load cell reads its payload's attachment force by the
payload's index among the model's welded payload bodies, or with `senses.joint_reaction` the reaction of that joint
(a payload attached at t = 0 is a fixed child on `<payload>_fixed`, ruling 24; a welded one falls back to its weld
force); the amplifier converts with the design chip's ADC (`Chip.adc`); a
brake registers at the actuator stage by type and acts on its `acts_on` joint. On a motor shaft joint (a revolute
joint some transmission is driven from, ruling 23) the brake torque applies as given and its drive's inverse inertia is
A0 = 1 / (J + m c^2), J the shaft body's axial inertia (the rotor inertia, BLD-034), m the mass of the driven joint's
child body and every body below it (a payload fixed to the carrier included, ruling 24, at the mass in force when a
fault changes it, `RemassedBrake`, TST-052), c the transmission's driven
travel per shaft radian (lead / 2 pi for a lead screw, the pulley radius for a belt): the shaft's inverse inertia at
the reference configuration with the driven mass reflected rigidly onto it. Through a gear pair (a revolute output,
round 8 ruling 1) A0 = 1 / (J + I / N^2), I the driven subtree's inertia about the driven joint's axis at the
reference configuration (`driven.driven_inertia`) and 1 / N the driven angle per shaft radian. The layer combines
the brake's drive with the motor's on that joint as parallel springs (SIG-020, ruling 23). On a revolute joint
driven by no transmission the brake torque applies as given and A0 is not set. A brake on any other joint (a
transmission's driven joint, whose one drive is the transmission's, or any prismatic joint) is a WiringError naming
the brake and the joint (ruling 29). A payload welded to a carrier (mid-run attach or release) is a separate free
body and enters no m.

What is wrong with the design alone is told before a run comes here, all of it and with what to do about it
(`mechsim/builder/preflight.py`, DES-058). The same conditions (`mechsim/builder/run_rules.py`) are asked here again for
a caller that wires a build by hand, and named without advice.

Firmware event-log entries whose code the design names in `firmware.event_codes` are collected by the runner party
from `controller.pin_outputs` and recorded as `controller` events of that name, the argument decoded by the entry's
kind (DES-045, ruling 28): `axis` the instance of the pulse_output binding with that channel, `fault` and `state` the
design's code name (a state argument above 255 is a (from << 8) | to pair, read `from>to`), `number` verbatim, `none`
empty; a code without a name reads as its number. With a firmware fault table the party also records the controller's
reported fault code whenever it changes, as a `controller_fault` event whose detail is the fault's name (ruling 30;
the `fault:<name>` criterion ref reads them).
"""

from __future__ import annotations

import bisect
import contextlib
import errno
import hashlib
import math
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field
from fractions import Fraction
from pathlib import Path, PurePosixPath
from typing import Any

from mechsim import _core as core
from mechsim.builder.application import (
    APPLICATION_TARGET,
    application_folder,
    application_problems,
    application_sources,
    sources_digest,
)
from mechsim.builder.result import BuildResult as CoreBuild
from mechsim.builder.result import InstanceWiring, WiringTable
from mechsim.builder.run_rules import (
    FRAME_BITS,
    FRAME_PULSES,
    SIGNIFICANT_DIGITS,
    brake_fault,
    carried_selections,
    carried_words,
    has_curve,
    imu_rates,
    modelled,
    moves_nothing,
    readable_joint,
    shaft_joint,
    turns_several,
    whole_hertz,
)
from mechsim.builder.wiring import core_type as core_type
from mechsim.design.chip import CHIPS_DIR, Chip, ChipEmulation, shipped_chips
from mechsim.design.schema import design_registry
from mechsim.library.plugin import PluginError, check_slow_path, python_calls, resolve_signal_plugin
from mechsim.library.registry import (
    BRAKE,
    BUILT_INS,
    ESTOP_RELAY,
    INCREMENTAL_ENCODER,
    LIMIT_SWITCH,
    LOAD_CELL,
    LOAD_CELL_AMPLIFIER,
    POWER_SUPPLY,
    SERIAL_IMU,
    STEP_DIR_DRIVER,
    STEPPER,
    UART_LINK,
    WATCHDOG,
    Registry,
    built_in_of,
    not_given,
)
from mechsim.library.schema import (
    CatalogPart,
    ComponentType,
    ConstantRegister,
    ControlRegister,
    DataRegister,
    StatusRegister,
)
from mechsim.physics.driven import driven_inertia
from mechsim.physics.neutral import DOF_COUNTS, Body, PhysicsModel
from mechsim.run_lines import Approximation, Plain
from mechsim.testing.driver import FAULT_KIND, RenodeRunSettings, ScheduledCommand, ScheduledFault
from mechsim.testing.runner import RunnerError
from mechsim.testing.schema import ROOT as ROOT
from mechsim.textfiles import write_fresh

STAGES: dict[str, Any] = {
    "power": core.Stage.power,
    "safety": core.Stage.power,
    "sensor": core.Stage.sensor,
    "front_end": core.Stage.front_end,
    "driver": core.Stage.driver,
    "actuator": core.Stage.actuator,
}
PIN_FIELDS: dict[str, Any] = {
    "digital_input": core.PinField.digital_in,
    "counter_input": core.PinField.counter_delta,
    "adc_input": core.PinField.adc_sample,
    "uart_rx": core.PinField.uart_rx,
    "pulse_output": core.PinField.step_count,
    "digital_output": core.PinField.digital_out,
    "uart_tx": core.PinField.uart_tx,
}
PIN_SLOTS: dict[str, Any] = {
    "digital_input": core.PinSlot.digital_in,
    "counter_input": core.PinSlot.counter_delta,
    "adc_input": core.PinSlot.adc_sample,
    "uart_rx": core.PinSlot.uart_rx,
    "pulse_output": core.PinSlot.step_count,
    "digital_output": core.PinSlot.digital_out,
    "uart_tx": core.PinSlot.uart_tx,
}
SENSOR_FAULTS: dict[str, Any] = {
    "sensor_stuck": core.FailureMode.stuck,
    "sensor_noisy": core.FailureMode.noisy,
    "sensor_dropped": core.FailureMode.dropped,
    "sensor_forced": core.FailureMode.forced_level,
    "motor_stall": core.FailureMode.stall,
}
LAYER_FAULTS: dict[str, Any] = {**SENSOR_FAULTS, "power_loss": core.FailureMode.power_loss}
# Bus faults (SIG-041): bus_stuck on a bound bus by name, bus_nack and bus_corrupt on a bus-bound component.
BUS_FAULTS: dict[str, Any] = {
    "bus_nack": core.FailureMode.bus_nack,
    "bus_stuck": core.FailureMode.bus_stuck,
    "bus_corrupt": core.FailureMode.bus_corrupt,
}
WIRED_FAULTS: tuple[str, ...] = (*LAYER_FAULTS, *BUS_FAULTS, "estop_press")
DRIVER_TO_MOTOR = ("full_steps", "direction", "enabled", "supply")
# By C++ built-in, as every table below: a type is known by the built-in it declares (`core_type`), never by its name.
RAIL_INPUTS = {
    name: port
    for name, built_in in BUILT_INS.items()
    for port, direction in built_in.ports.items()
    if direction == "power_in"
}
BUILT_IN_STAGES: dict[str, Any] = {BRAKE: core.Stage.actuator}
SIGNAL_PORT_KINDS = ("power", "ground")
CONTROLLER_OUTPUTS = "controller.pin_outputs"
NO_FAULT = 0
NATIVE_BUILD_DIR = Path(tempfile.gettempdir()) / "mechsim-native-build"
_LIBRARIES: dict[tuple[str | int, ...], str] = {}
_TARGET_IMAGES: dict[tuple[str | int, ...], str] = {}


# ===== Errors and runner state ==============================================
class WiringError(RunnerError):
    """The build cannot be assembled into core parties; the message names the instance and what is missing."""


@dataclass
class RunnerState:
    """What the runner party delivers, kept outside the party object (the kernel owns the party, ADR 0005)."""

    commands: list[tuple[int, Any]] = field(default_factory=list)
    presses: list[tuple[str, int, int]] = field(default_factory=list)
    externals: dict[str, float] = field(default_factory=dict)
    posted: int = 0
    sequence: int = 0
    messages: list[Any] = field(default_factory=list)
    tick: int = 0
    faults: list[str] = field(default_factory=list)
    hook_errors: list[str] = field(default_factory=list)
    event_names: dict[int, str] = field(default_factory=dict)
    event_arguments: dict[int, str] = field(default_factory=dict)
    axes: dict[int, str] = field(default_factory=dict)
    fault_names: dict[int, str] = field(default_factory=dict)
    state_names: dict[int, str] = field(default_factory=dict)
    track_faults: bool = False
    fault_code: int | None = None
    reported_fault: int | None = None
    control_period: int = 1
    events: list[tuple[int, str, str]] = field(default_factory=list)
    pending: list[tuple[int, int]] = field(default_factory=list)

    def note_fault(self, fault: Any) -> None:
        self.faults.append(f"{fault.party}: {fault.cause}")

    def listens(self) -> bool:
        return len(self.event_names) > 0 or self.track_faults

    def decode(self, code: int, arg: int) -> str:
        """An event argument as the design's table reads it (DES-045, ruling 28)."""
        kind = self.event_arguments.get(code, "number")
        if kind == "axis":
            return self.axes.get(arg, str(arg))
        if kind == "fault":
            return self.fault_names.get(arg, str(arg))
        if kind == "state":
            if arg > 255:
                source = self.state_names.get(arg >> 8, str(arg >> 8))
                target = self.state_names.get(arg & 0xFF, str(arg & 0xFF))
                return f"{source}>{target}"
            return self.state_names.get(arg, str(arg))
        if kind == "none":
            return ""
        return str(arg)


# ===== Runner party =========================================================
class RunnerParty(core.Party):  # type: ignore[misc]
    """Publishes `signals.operator_commands` and `signals.external_inputs` (KER-008): a command or E-stop press reaches
    the signal layer at this party's first step at or after its tick; a press window holding none of its steps is
    refused at `start` (KER-023). `config` is the run configuration of the kernel that takes the party: its nominal rate
    is the physics rate, and the kernel steps it at `party_rates["runner"]` where that is set."""

    def __init__(self, state: RunnerState, config: Any) -> None:
        super().__init__()
        self._state = state
        self._rate = config.physics_rate
        self._stepped_rate = config.party_rates.get(self.name(), config.physics_rate)

    def name(self) -> str:
        return "runner"

    def nominal_rate(self) -> Any:
        return self._rate

    def published(self) -> list[str]:
        names = ["signals.operator_commands"]
        if len(self._state.externals) > 0:
            names.append("signals.external_inputs")
        return names

    def consumed(self) -> list[str]:
        if self._state.listens():
            return [CONTROLLER_OUTPUTS]
        return []

    def start(self, base_rate: Any) -> None:
        self._state.posted = 0
        self._state.events = []
        self._state.fault_code = None
        self._state.reported_fault = None
        period = core.period_in_ticks(self._stepped_rate, base_rate).count()
        for instance, start, end in self._state.presses:
            first = math.ceil(Fraction(start, period)) * period
            if first >= end:
                raise core.KernelConfigError(
                    f"E-stop press window [{start}, {end}) on '{instance}' holds none of the runner party's steps, one "
                    f"every {period} ticks (KER-023)"
                )

    def read_inputs(self, inputs: Any) -> None:
        state = self._state
        state.pending = []
        state.fault_code = None
        if not state.listens() or not inputs.has_value(CONTROLLER_OUTPUTS):
            return
        outputs = inputs.value(CONTROLLER_OUTPUTS)
        state.fault_code = int(outputs.fault_code)
        state.pending = [
            (int(outputs.event_log[index].code), int(outputs.event_log[index].arg))
            for index in range(int(outputs.event_count))
        ]

    def step(self, t: Any, dt: Any) -> None:
        """Controller outputs are read once per controller step (t a multiple of its period, before the controller
        steps at t), so each tick's event log is recorded once, stamped with the controller step that wrote it."""
        state = self._state
        state.tick = int(t.count())
        if state.tick == 0 or state.tick % state.control_period != 0:
            return
        stamp = state.tick - state.control_period
        if state.track_faults and state.fault_code is not None and state.reported_fault is None:
            state.reported_fault = NO_FAULT
        if state.track_faults and state.fault_code is not None and state.fault_code != state.reported_fault:
            state.reported_fault = state.fault_code
            name = state.fault_names.get(state.fault_code, str(state.fault_code))
            state.events.append((stamp, FAULT_KIND, name))
        for code, arg in state.pending:
            event_name = state.event_names.get(code)
            if event_name is not None:
                state.events.append((stamp, event_name, state.decode(code, arg)))

    def write_outputs(self, outputs: Any) -> None:
        state = self._state
        due: list[Any] = []
        while state.posted < len(state.commands) and state.commands[state.posted][0] <= state.tick:
            due.append(state.commands[state.posted][1])
            state.posted += 1
        if len(due) > 0:
            state.sequence += 1
            state.messages = due
        outputs.set("signals.operator_commands", core.OperatorCommands(state.sequence, state.messages))
        if len(state.externals) > 0:
            levels = dict(state.externals)
            for instance, start, end in state.presses:
                if start <= state.tick < end:
                    levels[f"{instance}.estop_loop"] = 0.0
            outputs.set("signals.external_inputs", levels)

    def on_fault(self, fault: Any) -> None:
        """A raise here could not propagate (the kernel calls on_fault noexcept), so it is kept for the run report."""
        try:
            self._state.note_fault(fault)
        except Exception as error:
            self._state.hook_errors.append(f"runner.on_fault: {type(error).__name__}: {error}")


# ===== Joint places and inertia =============================================
@dataclass(frozen=True)
class JointPlace:
    body: int
    parent: int | None
    kind: str
    axis: tuple[float, float, float]
    offset: float | None
    dof: int


def _rotate(q: Sequence[float], v: Sequence[float]) -> tuple[float, float, float]:
    w, x, y, z = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    )


def joint_places(model: PhysicsModel) -> tuple[dict[str, JointPlace], int]:
    """Each joint's child and parent body index, kind, axis in the parent frame, the reading at the neutral placement
    (the linear reader's offset along the axis; for a revolute joint the angular reader's value at zero, the
    placement's twist about the axis, `revolute_offset`), and its first generalized-force index (neutral body order,
    DOF_COUNTS per joint); and the DOF total."""
    index = {body.name: position for position, body in enumerate(model.bodies)}
    places: dict[str, JointPlace] = {}
    dof = 0
    for body in model.bodies:
        joint = body.joint
        if joint is None:
            raise WiringError(f"body '{body.name}': no joint to its parent")
        parent: int | None = None
        if body.parent != "world":
            parent = index[body.parent]
        raw = (0.0, 0.0, 1.0)
        if joint.axis is not None:
            norm = math.sqrt(sum(value * value for value in joint.axis))
            raw = (joint.axis[0] / norm, joint.axis[1] / norm, joint.axis[2] / norm)
        axis = _rotate(joint.orientation, raw)
        offset: float | None = sum(p * a for p, a in zip(joint.position, axis, strict=True))
        if joint.type == "revolute":
            offset = revolute_offset(joint.orientation, raw)
        places[joint.name] = JointPlace(index[body.name], parent, joint.type, axis, offset, dof)
        linear, angular = DOF_COUNTS[joint.type]
        dof += linear + angular
    return places, dof


def revolute_offset(orientation: Sequence[float], axis: Sequence[float]) -> float | None:
    """The angular reader's value at q = 0 for a joint placed with quaternion (w, v) about the joint-frame unit axis a
    (BLD-035), wrapped into (-pi, pi]. The child's orientation relative to the parent is t(q) o, t(q) the turn by q
    about a' = R(o) a, so the reader's 2 atan2(r_v . a', r_w) is q + phi with phi = 2 atan2(v . a, w) (v . a' = v . a
    since R(o) v = v); the reader takes the joint and phi and primes its first sample on the published q0 + phi, so the
    reading is q + phi from the start (SIG-030). With w = 0 and v normal to a both terms vanish for every q and the
    pose holds no angle: None, and the reader reads the joint coordinate itself (`_coordinate`)."""
    w = float(orientation[0])
    along = sum(float(v) * float(a) for v, a in zip(orientation[1:], axis, strict=True))
    if math.hypot(w, along) < 1e-12:
        return None
    return math.remainder(2.0 * math.atan2(along, w), 2.0 * math.pi)


def _coordinate(place: JointPlace, instance: str) -> Any:
    if not readable_joint(place.kind):
        raise WiringError(f"sensor '{instance}': senses a {place.kind} joint; only revolute and prismatic are read")
    kind = core.CoordinateKind.angular
    if place.kind == "prismatic":
        kind = core.CoordinateKind.linear
    if kind == core.CoordinateKind.linear:
        return core.JointCoordinate(kind, place.body, place.parent, list(place.axis))
    if place.offset is None:
        return core.JointCoordinate(kind, place.body, place.parent, list(place.axis), place.body, 0.0, True)
    return core.JointCoordinate(kind, place.body, place.parent, list(place.axis), place.body, place.offset)


def _shaft_joint(instance: InstanceWiring) -> str:
    joint = shaft_joint((mount.kind, mount.joint) for mount in instance.mounts)
    if joint is None:
        raise WiringError(f"actuator '{instance.name}': no shaft mount bound to a joint")
    return str(joint)


def axial_inertia(body: Body) -> float:
    """a^T I a about the body's joint axis (joint frame, as the builder sets it, BLD-034); z without an axis."""
    axis: Sequence[float] = (0.0, 0.0, 1.0)
    if body.joint is not None and body.joint.axis is not None:
        axis = body.joint.axis
    norm = math.sqrt(sum(value * value for value in axis))
    a = [value / norm for value in axis]
    i = body.inertia
    tensor = ((i.ixx, i.ixy, i.ixz), (i.ixy, i.iyy, i.iyz), (i.ixz, i.iyz, i.izz))
    return sum(a[r] * tensor[r][c] * a[c] for r in range(3) for c in range(3))


# ===== Component parameters =================================================
def _value(instance: InstanceWiring, name: str) -> float | bool:
    if len(not_given(instance.parameters, name)) > 0:
        raise WiringError(
            f"instance '{instance.name}': part '{instance.part}' of type '{instance.type}' gives no '{name}' at its "
            "tier"
        )
    return instance.parameters[name]


def built_in_values(instance: InstanceWiring) -> dict[str, Any]:
    """The part values the instance's C++ built-in reads, by the parameters' names in the catalog
    (`library.registry.BUILT_INS`): each it needs, an error when the part does not give it, and each other the part's
    tier gives."""
    if not modelled(core_type(instance)):
        raise WiringError(
            f"instance '{instance.name}': type '{instance.type}' has no signal-layer model: no C++ built-in is named "
            f"'{core_type(instance)}'; known: {', '.join(sorted(BUILT_INS))}"
        )
    built_in = BUILT_INS[core_type(instance)]
    needed = {name: _value(instance, name) for name in built_in.needs}
    return {**needed, **{name: value for name, value in instance.parameters.items() if name in built_in.reads()}}


def _subtree_mass(model: PhysicsModel, root: str) -> float:
    children: dict[str, list[str]] = {}
    for body in model.bodies:
        children.setdefault(body.parent, []).append(body.name)
    masses = {body.name: body.mass for body in model.bodies}
    total = 0.0
    frontier = [root]
    while len(frontier) > 0:
        name = frontier.pop()
        total += masses[name]
        frontier.extend(children.get(name, []))
    return total


def driven_per_shaft_radian(transmission: Any) -> float:
    """The driven coordinate per shaft radian, the engine's n: lead / 2 pi for a lead screw and the pulley radius for
    a belt (metres), 1 / ratio for a gear pair (radians, signed)."""
    if transmission.type == "lead_screw":
        return float(transmission.lead) / (2.0 * math.pi)
    if transmission.type == "belt_pulley":
        return float(transmission.pulley_radius)
    if transmission.type == "gear_pair":
        return 1.0 / float(transmission.ratio)
    raise WiringError(f"transmission '{transmission.name}': type '{transmission.type}' has no driven ratio")


def _child_of(model: PhysicsModel, joint: str) -> Body:
    return next(body for body in model.bodies if body.joint is not None and body.joint.name == joint)


def brake_parameters(instance: InstanceWiring, places: Mapping[str, JointPlace], model: PhysicsModel) -> dict[str, Any]:
    """Brake on its `acts_on` revolute joint (module docstring); any other joint is a build error (ruling 29)."""
    joint = instance.acts_on
    if joint is None or joint not in places:
        raise WiringError(f"brake '{instance.name}': acts on no joint of the model (DES-043 acts_on)")
    place = places[joint]
    params: dict[str, Any] = {**built_in_values(instance), "joint": place.body}
    line = undrivable_brake(instance, places, model)
    if line is not None:
        raise WiringError(line)
    driven = [item for item in model.transmissions if item.shaft_joint == joint]
    if len(driven) == 0:
        return params
    if turns_several(driven):
        raise WiringError(f"brake '{instance.name}': shaft joint '{joint}' drives {len(driven)} transmissions")
    shaft = _child_of(model, joint)
    c = driven_per_shaft_radian(driven[0])
    driven_child = _child_of(model, driven[0].driven_joint).name
    if driven[0].type == "gear_pair":
        params["inverse_inertia"] = 1.0 / (axial_inertia(shaft) + driven_inertia(model, driven_child) * c * c)
        return params
    params["inverse_inertia"] = 1.0 / (axial_inertia(shaft) + _subtree_mass(model, driven_child) * c * c)
    return params


def _with_mass(model: PhysicsModel, name: str, mass: float) -> PhysicsModel:
    """`model` with the body's mass changed and its inertia in proportion, the engine's payload change (TST-052)."""
    bodies = []
    for body in model.bodies:
        if body.name == name:
            scale = mass / float(body.mass)
            terms = {term: float(getattr(body.inertia, term)) * scale for term in type(body.inertia).model_fields}
            inertia = body.inertia.model_copy(update=terms)
            bodies.append(body.model_copy(update={"mass": mass, "inertia": inertia}))
        else:
            bodies.append(body)
    return model.model_copy(update={"bodies": tuple(bodies)})


def brake_mass_changes(
    instance: InstanceWiring,
    places: Mapping[str, JointPlace],
    model: PhysicsModel,
    payload: str | None,
    changes: Sequence[tuple[int, float]],
) -> list[tuple[int, PhysicsModel]]:
    """(base tick, the model from there on) of each of `changes` (base tick, mass kg) to the fixed case payload's mass
    that changes the brake's inverse inertia A0 (TST-052), in time order: none for another component, a brake without
    an A0, a payload outside what its shaft drives, or a change to the mass the payload already has."""
    if core_type(instance) != BRAKE or payload is None or len(changes) == 0:
        return []
    held = brake_parameters(instance, places, model).get("inverse_inertia")
    if held is None:
        return []
    found: list[tuple[int, PhysicsModel]] = []
    for tick, mass in sorted(changes):
        changed = _with_mass(model, payload, mass)
        value = brake_parameters(instance, places, changed)["inverse_inertia"]
        if value != held:
            found.append((tick, changed))
        held = value
    return found


class RemassedBrake(core.SignalComponent):  # type: ignore[misc]
    """A brake whose joint's inverse inertia changes with the fixed case payload's mass (TST-052): the brake wired at
    the start mass and one brake per change. The engine takes a change in its first step at or after the change's tick,
    and that step applies the drive the layer published one period earlier, so the new brake publishes from the layer
    step whose next one is at or after the tick. Every brake gets every call: a brake engages, slips, sticks and rests
    by the coil, the joint's motion and its read-back torque, never by its stiffness (SIG-020), so all hold one state
    and a change moves the published stiffness alone. The rows agree because the layer steps at the physics rate."""

    def __init__(self, first: Any, later: Sequence[tuple[int, Any]]) -> None:
        super().__init__()
        self._brakes = [first, *(brake for _, brake in later)]
        self._ticks = [tick for tick, _ in later]
        self._period = 0
        self._now = first

    def instance_name(self) -> str:
        return str(self._now.instance_name())

    def inputs(self) -> list[str]:
        return list(self._now.inputs())

    def outputs(self) -> list[str]:
        return list(self._now.outputs())

    def start(self, clock: Any) -> None:
        self._period = clock.period.count()
        for brake in self._brakes:
            brake.start(clock)

    def begin_tick(self, t: Any) -> None:
        self._now = self._brakes[bisect.bisect_right(self._ticks, t.count() + self._period)]
        for brake in self._brakes:
            brake.begin_tick(t)

    def set_inputs(self, values: Sequence[float]) -> None:
        for brake in self._brakes:
            brake.set_inputs(values)

    def sample(self, state: Any) -> None:
        for brake in self._brakes:
            brake.sample(state)

    def latch_outputs(self) -> None:
        for brake in self._brakes:
            brake.latch_outputs()

    def output_values(self) -> list[float]:
        return list(self._now.output_values())

    def inject(self, injection: Any) -> None:
        for brake in self._brakes:
            brake.inject(injection)

    def joint_drives(self) -> list[Any]:
        return list(self._now.joint_drives())

    def take_notes(self) -> list[str]:
        taken = [(brake is self._now, brake.take_notes()) for brake in self._brakes]
        return [note for now, notes in taken if now for note in notes]


def component_parameters(
    instance: InstanceWiring,
    places: Mapping[str, JointPlace],
    model: PhysicsModel,
    payloads: Sequence[str] = (),
    chip: Chip | None = None,
    case_payload: str | None = None,
    registry: Registry | None = None,
) -> dict[str, Any]:
    """The `make_signal_component` parameters of one instance from its part values and placement (BLD-035);
    `registry` gives a serial IMU's part its rate tables (the device's ODR sets its noise bandwidth, SIG-045);
    `payloads` are the model's welded payload bodies in body order, `chip` the design's chip (ADC of an
    amplifier), `case_payload` the name of the run's payload body if the case attaches one. A load cell whose target
    does not resolve reads zero only when the run has no payload at all (BLD-036); with one, it is a WiringError
    naming the cell and the target (invariant 7)."""
    built_in = core_type(instance)
    values = built_in_values(instance)
    if built_in == LOAD_CELL:
        senses = instance.senses
        if senses is None:
            raise WiringError(f"load cell '{instance.name}': no senses block (DES-043)")
        cell = values
        reaction = senses.joint_reaction
        if reaction is not None:
            places_of = joint_places(model)[0]
            if reaction in places_of:
                cell["joint_reaction"] = places_of[reaction].body
                return cell
            if f"{reaction}_fixed" in places_of:
                cell["joint_reaction"] = places_of[f"{reaction}_fixed"].body
                return cell
            if reaction in payloads:
                cell["payload"] = list(payloads).index(reaction)
                return cell
            if case_payload is None:
                return cell
            raise WiringError(f"load cell '{instance.name}': senses '{reaction}', no joint or payload of the run")
        if senses.payload is not None:
            if senses.payload in payloads:
                cell["payload"] = list(payloads).index(senses.payload)
                return cell
            if case_payload is None:
                return cell
            raise WiringError(
                f"load cell '{instance.name}': senses payload '{senses.payload}', not a payload of the run"
            )
        if senses.joint is None or senses.joint not in places:
            raise WiringError(f"load cell '{instance.name}': senses unknown joint '{senses.joint}'")
        cell["joint"] = places[senses.joint].body
        return cell
    if built_in == SERIAL_IMU:
        senses = instance.senses
        names = [body.name for body in model.bodies]
        if senses is None or senses.body is None or senses.body not in names:
            raise WiringError(f"serial imu '{instance.name}': senses no body of the model (DES-043)")
        offsets = tuple(float(values.pop(f"gyro_offset_{axis}", 0.0)) for axis in ("x", "y", "z"))
        found: dict[str, Any] = {
            **values,
            "body": names.index(senses.body),
            "gravity": tuple(float(value) for value in model.gravity),
        }
        if any(offset != 0.0 for offset in offsets):
            found["gyro_offset"] = offsets
        if registry is not None and registry.has_part(instance.part):
            found.update(_imu_rate_tables(instance.name, registry.part(instance.part)))
        return found
    if built_in == LOAD_CELL_AMPLIFIER:
        if chip is None:
            raise WiringError(f"amplifier '{instance.name}': the design names no chip, so no ADC")
        amp = {name: value for name, value in values.items() if name != "supply_voltage"}
        amp["adc_bits"] = int(chip.adc.resolution_bits)
        amp["adc_reference"] = float(chip.adc.reference_voltage)
        return amp
    if built_in == BRAKE:
        return brake_parameters(instance, places, model)
    if built_in in (LIMIT_SWITCH, INCREMENTAL_ENCODER):
        senses = instance.senses
        if senses is None:
            raise WiringError(f"sensor '{instance.name}': no senses block (DES-043)")
        if senses.joint is None or senses.joint not in places:
            raise WiringError(f"sensor '{instance.name}': senses unknown joint '{senses.joint}'")
        place = places[senses.joint]
        params: dict[str, Any] = {**values, "coordinate": _coordinate(place, instance.name)}
        if built_in == LIMIT_SWITCH:
            # What the design's schema asks under `senses`, by the type's declaration held to the same table (LIB-008).
            needed = {name: getattr(senses, name) for name in BUILT_INS[built_in].required}
            missing = [name for name, value in needed.items() if value is None]
            if len(missing) > 0:
                raise WiringError(f"limit switch '{instance.name}': needs {' and '.join(missing)} (DES-043)")
            offset = 0.0
            if place.offset is not None:
                offset = place.offset
            params["position"] = needed["position"] + offset
            params["actuate_above"] = needed["actuate_above"]
        else:
            params["reversed"] = senses.reversed
            if "resolution" in instance.length_parameters:
                params["linear"] = True
        return params
    if built_in == STEP_DIR_DRIVER:
        return {"microsteps": int(values["microsteps"])}
    if built_in == STEPPER:
        shaft = _shaft_joint(instance)
        transmissions = [item.name for item in model.transmissions if item.shaft_joint == shaft]
        if moves_nothing(transmissions) or turns_several(transmissions):
            raise WiringError(f"actuator '{instance.name}': {len(transmissions)} transmissions on shaft '{shaft}'")
        if not has_curve(instance.torque_speed):
            raise WiringError(
                f"actuator '{instance.name}': part '{instance.part}' of type '{instance.type}' has no torque-speed "
                f"curve, which the C++ built-in '{built_in}' needs"
            )
        position = [item.name for item in model.transmissions].index(transmissions[0])
        body = model.bodies[places[shaft].body]
        return {
            "step_angle": values["step_angle"],
            "rotor_inertia": values["rotor_inertia"],
            "holding_torque": values["holding_torque"],
            "damping": values["viscous_damping"],
            "joint": places[shaft].body,
            "torque_speed": list(instance.torque_speed),
            "transmission": position,
            "shaft_axial_inertia": axial_inertia(body),
            "shaft_body": body.name,
        }
    if built_in == POWER_SUPPLY:
        return {"voltage": values["output_voltage"]}
    if built_in in (ESTOP_RELAY, WATCHDOG):
        return values
    raise WiringError(f"instance '{instance.name}': type '{instance.type}' has no signal-layer model")


# ===== Fault injection and ticks ============================================
def _ticks(tick: int) -> Any:
    return core.SimTime(tick)


def _injection(fault: ScheduledFault, base_rate: Fraction) -> Any:
    if fault.end_tick is None:
        raise WiringError(f"fault '{fault.kind}': needs a window")
    injection = core.FailureInjection()
    injection.mode = {**LAYER_FAULTS, **BUS_FAULTS}[fault.kind]
    injection.start = _ticks(fault.start_tick)
    injection.end = _ticks(fault.end_tick)
    parameters = dict(fault.parameters)
    if fault.kind == "sensor_noisy":
        injection.noise_magnitude = float(parameters["standard_deviation"])
    if fault.kind == "sensor_forced":
        level = 0.0
        if parameters["level"] == "high":
            level = 1.0
        injection.forced_level = level
    if fault.kind == "motor_stall":
        injection.fraction = float(parameters["available_torque"])
    if fault.kind == "bus_corrupt":
        injection.fraction = float(parameters["fraction"])
    return injection


# ===== Buses and frame devices ==============================================
def _imu_rate_tables(name: str, part: CatalogPart) -> dict[str, str]:
    """The rate tables that gate a serial IMU's accelerometer and gyroscope outputs, from its part's data registers."""
    tables = imu_rates(part)
    if tables is None:
        raise WiringError(f"serial imu '{name}': part '{part.name}' has no data registers for accel_x and gyro_x")
    return tables


def serial_device_data(part: CatalogPart) -> dict[str, Any]:
    """A part's `serial_device` as the plain dict `core.serial_device_map` reads: registers, rates in millihertz,
    scales in SI per LSB (`CatalogPart.serial_scales`), write policy and SPI access (SIG-044, ruling 8)."""
    device = part.serial_device
    if device is None:
        raise WiringError(f"part '{part.name}' has no serial_device, so it cannot sit on a bus")
    registers: list[dict[str, Any]] = []
    for register in device.registers:
        entry: dict[str, Any] = {
            "name": register.name,
            "address": register.address,
            "width": register.width,
            "little_endian": register.byte_order == "little",
            "signed": register.signed,
            "kind": register.kind,
            "value": 0,
            "fields": [],
            "ready_bits": [],
            "output": "",
            "rate": "",
            "scale": "",
        }
        if isinstance(register, ConstantRegister):
            entry["value"] = register.value
        else:
            entry["value"] = register.reset
        if isinstance(register, ControlRegister):
            entry["fields"] = [(item.name, item.low_bit, item.bits) for item in register.fields]
        if isinstance(register, StatusRegister):
            entry["ready_bits"] = [(item.bit, item.rate) for item in register.ready_bits]
        if isinstance(register, DataRegister):
            entry.update(output=register.output, rate=register.rate, scale=register.scale)
        registers.append(entry)
    rates = [
        {
            "name": table.name,
            "register": table.field.split(".")[0],
            "field": table.field.split(".")[1],
            "power_down": table.power_down,
            "codes": [(item.code, round(float(item.rate) * 1000)) for item in table.codes],
        }
        for table in device.rates
    ]
    scales = [
        {
            "name": table.name,
            "register": table.field.split(".")[0],
            "field": table.field.split(".")[1],
            "codes": sorted(part.serial_scales[table.name].items()),
        }
        for table in device.scales
    ]
    spi: dict[str, int] | None = None
    if device.spi is not None:
        spi = {"read_bit": device.spi.read_bit, "read_level": device.spi.read_level}
    return {"write_policy": device.write_policy, "spi": spi, "registers": registers, "rates": rates, "scales": scales}


def _device_rail(instance: InstanceWiring) -> str:
    if len(instance.rails) == 0:
        return ""
    return instance.rails[0]


def bus_bindings(
    wiring: WiringTable, instances: Mapping[str, InstanceWiring], registry: Registry, table: Any
) -> tuple[list[Any], list[Any]]:
    """The design's buses and frame devices into the pin table (SIG-040, SIG-043), with each bus device's register map
    and each frame device's part data; a device is powered from its component's first rail (ADR 0018)."""
    serial: list[Any] = []
    frames: list[Any] = []
    for bus in wiring.buses:
        binding = core.BusBinding()
        binding.name = bus.name
        binding.kind = getattr(core.BusKind, bus.kind)
        binding.index = bus.index
        binding.clock_hz = round(bus.clock)
        binding.pins = [core.BusPin(pin.pin, getattr(core.PeripheralMode, pin.mode)) for pin in bus.pins]
        binding.devices = [core.BusDevice(device.component, device.address) for device in bus.devices]
        table.add_bus(binding)
        for device in bus.devices:
            instance = instances[device.component]
            data = serial_device_data(registry.part(instance.part))
            serial.append(core.SerialDeviceSpec(device.component, core.serial_device_map(data), _device_rail(instance)))
    for frame in wiring.frame_devices:
        instance = instances[frame.component]
        part = registry.part(instance.part)
        facet = part.frame_device
        if facet is None or not carried_words(facet):
            raise WiringError(
                f"frame device '{frame.component}': the native frame channel carries {FRAME_BITS}-bit signed words"
            )
        by_pulses = {item.pulses: item for item in facet.selections}
        if not carried_selections(facet):
            raise WiringError(f"frame device '{frame.component}': selections must be 25, 26 and 27 pulses")
        rate = Fraction(frame.data_rate).limit_denominator(1_000_000)
        binding = core.FrameBinding()
        binding.component = frame.component
        binding.channel = frame.channel
        binding.rate_num = rate.numerator
        binding.rate_den = rate.denominator
        binding.clock_pin = frame.clock_pin
        binding.data_pin = frame.data_pin
        table.add_frame(binding)
        spec = core.FrameDeviceSpec()
        spec.component = frame.component
        spec.part = instance.part
        spec.avdd = float(_value(instance, "supply_voltage"))
        spec.gains = [float(by_pulses[pulses].gain) for pulses in FRAME_PULSES]
        spec.channel_a = [by_pulses[pulses].channel == "A" for pulses in FRAME_PULSES]
        spec.power_up_selection = facet.power_up_selection
        spec.settling_conversions = facet.settling_conversions
        spec.rail = _device_rail(instance)
        frames.append(spec)
    return serial, frames


# ===== Assembly =============================================================
@dataclass
class Assembly:
    """The parties for one run in registration order, the runner's state and the operator label table."""

    parties: list[Any]
    runner: RunnerState
    labels: dict[str, str]
    velocity_dofs: int


def _message_specs(build: CoreBuild) -> tuple[list[Any], dict[str, str]]:
    specs: list[Any] = []
    labels: dict[str, str] = {}
    for message in build.design.operator_messages:
        direction = core.MessageDirection.from_controller
        if message.destination == "controller":
            direction = core.MessageDirection.to_controller
        specs.append(core.MessageSpec(message.name, message.label, [item.name for item in message.fields], direction))
        labels[message.label] = message.name
    return specs, labels


# ===== Controller build =====================================================
def tree_key(tree: Path) -> str:
    """A firmware tree's identity in the host build cache: the hash of its resolved path."""
    return hashlib.sha1(str(tree.resolve()).encode()).hexdigest()[:12]


def host_build_dir(tree: Path, tick_hz: int, target: str, application: Path | None = None) -> Path:
    """One host build directory per firmware tree, target and tick rate: a CMake build tree binds to one source tree,
    so two checkouts sharing a temp directory must not share a build. `application` is the folder of a design's own
    firmware (FW-072), which all build the same target: one directory each, or one design ran another's controller."""
    return NATIVE_BUILD_DIR / f"{target}-{tick_hz}-{_source_key(tree, application)}"


def _source_key(tree: Path, application: Path | None) -> str:
    if application is None:
        return tree_key(tree)
    return f"{tree_key(tree)}-{tree_key(application)}"


@dataclass(frozen=True)
class FirmwareSource:
    """What a design's controller is built from: the firmware tree, its CMake target, and the design's own folder of C
    sources (None: the target's are the tree's)."""

    tree: Path
    target: str
    application: Path | None

    def key(self, tick_hz: int) -> tuple[str | int, ...]:
        """The build in the in-process caches."""
        return (str(self.tree), tick_hz, self.target, str(self.application or ""))

    def digest(self) -> str:
        """What the design's own folder holds now; empty without one."""
        if self.application is None:
            return ""
        return sources_digest(self.files())

    def files(self) -> tuple[tuple[str, bytes], ...]:
        """The files of the design's own folder as it holds them now, path below it and bytes; none without one."""
        if self.application is None:
            return ()
        try:
            return tuple(application_sources(self.application))
        except OSError as error:
            reason = f"{error.filename} cannot be read: {error.strerror}"
            raise self.failure("firmware load failed", reason) from error

    def failure(self, what: str, error: object) -> WiringError:
        """`what` failed: for a design's own folder with its name, and in words when an entry point is missing."""
        if self.application is None:
            return WiringError(f"{what}: {error}")
        missing = dict.fromkeys(_MISSING_ENTRY.findall(str(error)))
        if len(missing) > 0:
            return WiringError(
                f"{what}: the C files in {self.application} define no {' and no '.join(missing)}, which the simulator "
                f"calls ({', '.join(ENTRY_POINTS)}): {error}"
            )
        return WiringError(f"{what}: the C files in {self.application}: {error}")


ENTRY_POINTS = ("mechsim_app_init", "mechsim_app_tick", "mechsim_app_tick_hz", "mechsim_app_board_interface_version")
_MISSING_ENTRY = re.compile(rf"(?:does not export |undefined reference to \W?)({'|'.join(ENTRY_POINTS)})\b")


def firmware_source(build: CoreBuild) -> FirmwareSource:
    """The design's firmware, refused in the words `mechsim validate` uses when its own folder cannot be built or holds
    a stale `channels.h` (DES-058, DES-059)."""
    firmware = build.design.firmware
    if firmware is None or build.chip is None:
        raise WiringError("the design has no firmware")
    problems = application_problems(build.design, build.chip.channels_header, ROOT / str(firmware.path))
    if len(problems) > 0:
        raise WiringError("\n".join(problems))
    return FirmwareSource(ROOT / str(firmware.path), app_target(build), application_folder(build.design))


LOCK_WAIT_S = 3600.0
"""The longest a process waits for a host build lock: far above one host build (minutes), so reaching it means a
holder is stuck, and the wait ends in an error naming the lock file (invariant 7)."""
_CONTENTION = (errno.EACCES, errno.EAGAIN, errno.EDEADLK)


def _try_lock(handle: Any) -> bool:
    """One non-blocking attempt: True when taken, False on contention; any other failure is raised."""
    try:
        if sys.platform == "win32":
            import msvcrt

            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl

            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as error:
        if error.errno in _CONTENTION:
            return False
        raise
    return True


def _unlock(handle: Any) -> None:
    if sys.platform == "win32":
        import msvcrt

        handle.seek(0)
        msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
    else:
        import fcntl

        fcntl.flock(handle.fileno(), fcntl.LOCK_UN)


@contextlib.contextmanager
def exclusive_lock(path: Path, wait: float = LOCK_WAIT_S) -> Iterator[None]:
    """Hold an exclusive lock on `path` (created if absent) across processes until the block ends; a second holder
    retries every 50 ms on contention only (`fcntl.flock` on POSIX, `msvcrt.locking` on Windows; the lock goes with
    the process if it dies) and after `wait` seconds raises `WiringError` naming the lock file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a+b") as handle:
        deadline = time.monotonic() + wait
        while not _try_lock(handle):
            if time.monotonic() >= deadline:
                raise WiringError(f"host build lock {path} still held after {wait:g} s")
            time.sleep(0.05)
        try:
            yield
        finally:
            _unlock(handle)


_BUILD_SESSION: list[str] = []


def set_build_session(token: str) -> None:
    """Name the session the calling process shares host builds with (every pytest-xdist worker of one run gives the
    same token). Inside one session a finished build is reused by the next process without rebuilding; without a
    token every process runs the (incremental) build once, so a firmware edit is never missed across sessions."""
    _BUILD_SESSION.clear()
    _BUILD_SESSION.append(token)


def shared_build(directory: Path, build: Callable[[], str], content: Callable[[], str] | None = None) -> str:
    """The library `build` makes in `directory`, built by one process at a time under `<directory>.lock`. A process
    of the same build session that finds the stamp `<directory>.done` naming its session and an existing library
    takes that library and does not call `build`.

    `content` gives the digest of the sources a design brings itself, which the stamp then holds too. Another digest is
    no edit CMake is left to find: a file older than the build it replaces (a copy, an archive unpacked) is no news to
    Ninja, so the directory starts empty. Sources that change while they are built are an error."""
    with exclusive_lock(_lock(directory)):
        now = ""
        if content is not None:
            now = content()
        return _build_held(directory, build, now, content)


def _build_held(directory: Path, build: Callable[[], str], now: str, content: Callable[[], str] | None) -> str:
    """`shared_build` for a caller that holds the lock of `directory` and has the sources' digest `now`."""
    stamp = _stamp(directory)
    session, library, built = _stamped(directory)
    if built == now and _BUILD_SESSION and session == _BUILD_SESSION[0] and Path(library).is_file():
        return library
    if content is not None:
        stamp.unlink(missing_ok=True)
        if built != now and directory.exists():
            try:
                shutil.rmtree(directory)
            except OSError as error:
                raise WiringError(f"firmware load failed: old build {directory} cannot be removed: {error}") from error
    library = build()
    if content is not None and content() != now:
        raise WiringError("firmware load failed: its files changed while they were built: run again")
    session = ""
    if _BUILD_SESSION:
        session = _BUILD_SESSION[0]
    lines = [session, library]
    if content is not None:
        lines.append(now)
    write_fresh(stamp, "".join(f"{line}\n" for line in lines))
    return library


def _lock(directory: Path) -> Path:
    return directory.with_name(directory.name + ".lock")


Files = tuple[tuple[str, bytes], ...]
Take = Callable[[str, Files], None]


@dataclass
class _Taken:
    """What a run loads, `path`, and the `files` of the design's own folder it was built from. Both runtimes read their
    file again at every reset, and the folder that a design's own is built in may be another build's as soon as its lock
    is let go: so its product is copied while the lock is held, under the digest of its bytes."""

    work_dir: Path
    path: str = ""
    files: Files = ()

    def take(self, built: str, files: Files) -> None:
        self.path, self.files = built, files
        if len(files) == 0:
            return
        content = Path(built).read_bytes()
        kept = self.work_dir / "kept" / hashlib.sha256(content).hexdigest() / Path(built).name
        # One that was cut or edited since would end the process, not the run: it is written again.
        if not kept.is_file() or kept.read_bytes() != content:
            kept.parent.mkdir(parents=True, exist_ok=True)
            part = kept.with_name(f"{kept.name}.{os.getpid()}")
            part.write_bytes(content)
            part.replace(kept)
        self.path = str(kept)


def _stamp(directory: Path) -> Path:
    return directory.with_name(directory.name + ".done")


def _stamped(directory: Path) -> tuple[str, str, str]:
    """The stamp's session, library and content digest (empty for the tree's own sources); all empty without one."""
    try:
        lines = _stamp(directory).read_text(encoding="utf-8").splitlines()
    except FileNotFoundError:
        return "", "", ""
    if len(lines) not in (2, 3):
        return "", "", ""
    return lines[0], lines[1], "".join(lines[2:])


def _built(
    cache: dict[tuple[str | int, ...], str],
    key: tuple[str | int, ...],
    directory: Path,
    build: Callable[[], str],
    source: FirmwareSource,
    take: Take | None = None,
) -> str:
    """`build`'s product, once per process and key, and given to `take` with the files of the design's own folder it was
    built from. That folder is edited between the runs of one process, and another process may have built it since, so
    its product is reused only while folder and stamp still agree, and taken before the lock is let go: after that both
    may be another's."""
    if source.application is None:
        if key not in cache:
            cache[key] = shared_build(directory, build)
        if take is not None:
            take(cache[key], ())
        return cache[key]
    with exclusive_lock(_lock(directory)):
        files = source.files()
        now = sources_digest(files)
        if key not in cache or _stamped(directory)[1:] != (cache[key], now):
            cache.pop(key, None)
            cache[key] = _build_held(directory, build, now, source.digest)
        if take is not None:
            take(cache[key], files)
    return cache[key]


def _library(source: FirmwareSource, tick_hz: int, take: Take) -> str:
    directory = host_build_dir(source.tree, tick_hz, source.target, source.application)

    def build() -> str:
        request = core.HostBuildRequest()
        request.firmware_tree = str(source.tree)
        request.work_dir = str(directory)
        request.tick_hz = tick_hz
        request.app_target = source.target
        if source.application is not None:
            request.application = source.application.as_posix()
        try:
            result = core.build_host_firmware(request)
        except core.ControllerConfigError as error:
            raise source.failure("firmware host build failed", error) from error
        return str(result.library)

    return _built(_LIBRARIES, source.key(tick_hz), directory, build, source, take)


def work_directory() -> Path:
    """The per-process directory the native runtime copies firmware libraries into (CTL-012 isolation)."""
    path = NATIVE_BUILD_DIR / "runs"
    path.mkdir(parents=True, exist_ok=True)
    return path


def app_target(build: CoreBuild) -> str:
    """The firmware tree's target for a design (firmware/CMakeLists.txt): `mechsim_fw_<design name>` (DES-040), and the
    one target of every design that brings its own folder (FW-072)."""
    firmware = build.design.firmware
    if firmware is not None and firmware.application is not None:
        return APPLICATION_TARGET
    return f"mechsim_fw_{build.design.name}"


def native_runtime(build: CoreBuild, control_rate: Fraction, work_dir: Path) -> tuple[Any, Files]:
    """A loaded native runtime over the design's firmware (CTL-002 to CTL-007), and the files of the design's own folder
    that is made of."""
    source = firmware_source(build)
    if build.chip is None:
        raise WiringError("the design has no firmware")
    if not whole_hertz(control_rate):
        raise WiringError(f"control rate {control_rate} Hz is not a whole number of hertz")
    tick_hz = int(control_rate)
    channels = core.ChannelMap()
    steps: dict[str, int] = {}
    outs: dict[str, int] = {}
    for binding in build.chip.bindings:
        channels.add(core.ChannelAssignment(binding.signal, PIN_SLOTS[binding.mode], binding.channel))
        if binding.mode == "pulse_output":
            steps[binding.instance] = binding.channel
        if binding.mode == "digital_output":
            outs[binding.signal] = binding.channel
    for instance, axis in sorted(steps.items(), key=lambda item: item[1]):
        direction = outs.get(f"{instance}.dir")
        enable = outs.get(f"{instance}.enable")
        if direction is not None and enable is not None:
            channels.assign_axis(axis, core.AxisChannels(direction, enable))
    config = core.NativeRuntimeConfig()
    config.control_rate = core.Rate(tick_hz)
    config.work_dir = str(work_dir)
    config.channels = channels
    config.app_target = source.target
    runtime = core.NativeControllerRuntime(config)
    image = core.FirmwareImage()
    taken = _Taken(work_dir)
    _library(source, tick_hz, taken.take)
    image.path = taken.path
    image.tick_hz = tick_hz
    try:
        runtime.load(image)
    except core.ControllerConfigError as error:
        raise source.failure("firmware load failed", error) from error
    return runtime, taken.files


def power_on_state(build: CoreBuild, control_rate: Fraction, work_dir: Path) -> dict[str, bool | str]:
    """The firmware's reported state before t = 0 (TST, DES-045): a private runtime reset at the controller rail's
    supply voltage and ticked once with idle inputs; its state and fault codes named by the design's tables."""
    firmware = build.design.firmware
    if firmware is None:
        return {}
    runtime, _ = native_runtime(build, control_rate, work_dir)
    rail = core.PowerRail()
    rail.name = build.wiring.controller_rail or ""
    rail.voltage = _rail_voltage(build)
    rail.on = rail.voltage > 0.0
    runtime.reset(rail)
    outputs = core.PinOutputs()
    runtime.tick(core.PinInputs(), outputs)
    reported: dict[str, bool | str] = {}
    state = firmware.state_name(int(outputs.state_code))
    fault = firmware.fault_name(int(outputs.fault_code))
    if state is None:
        raise WiringError(f"firmware state code {outputs.state_code} has no name in firmware.state_codes")
    reported["state"] = state
    if fault is not None:
        reported["fault"] = fault
    return reported


def _rail_voltage(build: CoreBuild) -> float:
    for rail in build.wiring.rails:
        if rail.name == build.wiring.controller_rail and rail.supply is not None:
            for instance in build.wiring.instances:
                if instance.name == rail.supply:
                    return float(_value(instance, "output_voltage"))
    raise WiringError("the controller rail has no supply")


# Emulated mode (ADR 0019): every chip-specific fact comes from the chip file's `emulation` block (DES-052).
RENODE_LOCK = ROOT / "tools" / "renode.lock"
UNREFUSED_EMULATED_MODES = {
    "digital_input",
    "digital_output",
    "pulse_output",
    "counter_input",
    "adc_input",
    "uart_tx",
    "uart_rx",
    "i2c_scl",
    "i2c_sda",
}
REFUSED_FAULTS = {
    "bus_stuck": (
        "a stuck bus cannot be held for a write, since Renode's I2C controller completes a write in one call; a read "
        "can be held, FW-051"
    ),
    "bus_corrupt": "Renode's I2C controller cannot corrupt per transaction",
}


def chip_emulation(build: CoreBuild) -> ChipEmulation:
    """The design's chip's `emulation` block (DES-052); a chip without one runs native only (CTL-039)."""
    chip = design_chip(build)
    if chip is None:
        raise WiringError("emulated mode: the design binds no chip")
    if chip.emulation is None:
        raise WiringError(_no_emulation(chip.name))
    return chip.emulation


def _no_emulation(chip: str) -> str:
    return f"emulated mode: chip {chip!r} has no emulation block (DES-052): it runs native only"


def line_refusals(bindings: Sequence[Any], chip: str, emulation: ChipEmulation) -> list[str]:
    """Each pin binding whose pin is not the pin its channel uses on the chip, by the block's line map (CTL-039): the
    builder counts channels per mode in binding order, the board layer serves channel n of a mode on one pin. A
    counter binding also needs an encoder timer with both lines bound: the runtime drives no other counter channel."""
    problems: list[str] = []
    counters = {binding.channel for binding in bindings if binding.mode == "counter_input"}
    partners = {timer.a: timer.b for timer in emulation.encoders} | {timer.b: timer.a for timer in emulation.encoders}
    for binding in bindings:
        if binding.mode not in PIN_SLOTS:
            continue
        mode, channel = binding.mode, binding.channel
        expected = emulation.channel_pin(mode, channel)
        where = f"emulated mode: pin binding {binding.signal!r} on {binding.pin} is {mode} channel {channel}"
        if expected is None:
            count = len(emulation.channels.get(mode, []))
            problems.append(f"{where}, which chip {chip} has no pin for ({count} {mode} channels)")
            continue
        if expected != binding.pin:
            problems.append(f"{where}, which chip {chip} uses on {expected}")
        if mode == "counter_input":
            partner = partners.get(channel)
            if partner is None:
                problems.append(f"{where}, which is in no encoder timer of chip {chip}: it would never count")
            elif partner not in counters:
                problems.append(
                    f"{where}, whose encoder timer's other line, channel {partner} on "
                    f"{emulation.channel_pin(mode, partner)} of chip {chip}, is not bound: it would never count"
                )
    return problems


def serial_refusals(wiring: Any, chip: str, emulation: ChipEmulation) -> list[str]:
    """Each I2C bus and frame device off the peripheral or pins the board layer opens for it (CTL-039); an SPI bus is
    refused by its kind."""
    problems: list[str] = []
    bus_pins = {"i2c_scl": emulation.bus.scl, "i2c_sda": emulation.bus.sda}
    for bus in wiring.buses:
        if bus.kind != "i2c":
            continue
        if bus.peripheral != emulation.bus.peripheral:
            problems.append(
                f"emulated mode: bus {bus.name!r} is on {bus.peripheral}, where chip {chip} opens "
                f"{emulation.bus.peripheral}"
            )
        for pin in bus.pins:
            if pin.pin != bus_pins[pin.mode]:
                problems.append(
                    f"emulated mode: bus {bus.name!r} has {pin.mode} on {pin.pin}, which chip {chip} uses on "
                    f"{bus_pins[pin.mode]}"
                )
    for frame in wiring.frame_devices:
        for line, pin, expected in (
            ("clock", frame.clock_pin, emulation.frame_pins.clock),
            ("data", frame.data_pin, emulation.frame_pins.data),
        ):
            if pin != expected:
                problems.append(
                    f"emulated mode: frame device {frame.component!r} has its {line} on {pin}, which chip {chip} "
                    f"uses on {expected}"
                )
    return problems


def emulated_refusals(build: CoreBuild, faults: Sequence[ScheduledFault]) -> list[str]:
    """What emulated mode refuses by name (ADR 0019 decision 3, CTL-009, CTL-039): a chip without an emulation block,
    a binding, bus or frame device off the pins the chip uses, a counter that would never count, duty-cycle PWM, CAN
    and SPI bindings, devices on a bus other than the chip's one I2C bus, more than one frame channel, and `bus_stuck`
    or `bus_corrupt` windows."""
    problems: list[str] = []
    if build.chip is None:
        return ["emulated mode: the design binds no chip"]
    chip = design_chip(build)
    if chip is None or chip.emulation is None:
        problems.append(_no_emulation(build.chip.name))
    else:
        problems += line_refusals(build.chip.bindings, chip.name, chip.emulation)
        problems += serial_refusals(build.wiring, chip.name, chip.emulation)
    for binding in build.chip.bindings:
        if binding.mode not in UNREFUSED_EMULATED_MODES:
            problems.append(
                f"emulated mode: {binding.signal} on {binding.pin} in mode {binding.mode} is not served "
                "(duty-cycle PWM, CAN and SPI are refused by name, ADR 0019 decision 3)"
            )
    for bus in build.wiring.buses:
        if bus.kind != "i2c":
            problems.append(f"emulated mode: bus {bus.name!r} is {bus.kind}; the overlay serves I2C only")
    buses = {bus.index for bus in build.wiring.buses}
    if len(buses) > 1:
        problems.append(f"emulated mode: devices on buses {sorted(buses)}; the overlay's I2C target serves one bus")
    if len(build.wiring.frame_devices) > 1:
        problems.append(f"emulated mode: {len(build.wiring.frame_devices)} frame channels; the overlay serves one")
    for fault in faults:
        if fault.kind in REFUSED_FAULTS:
            problems.append(
                f"emulated mode: fault {fault.kind!r} on {fault.target!r} is refused by name (ADR 0019 "
                f"decision 3: {REFUSED_FAULTS[fault.kind]})"
            )
    return problems


def target_settings(build: CoreBuild) -> list[str]:
    """The board layer's cache settings from the design's bindings (FW-050 to FW-052): the bus index and I2C clock
    of its I2C bus, the frame channel, under the names the chip's `emulation.build_settings` gives (its board layer's
    cache variables); passed as CMake cache variables, never as `CMAKE_C_FLAGS`, which would replace the preset's CPU
    flags."""
    names = chip_emulation(build).build_settings
    settings: list[str] = []
    for bus in build.wiring.buses:
        settings += [f"-D{names.i2c_bus}={bus.index}", f"-D{names.i2c_clock}={round(bus.clock)}"]
    for frame in build.wiring.frame_devices:
        settings.append(f"-D{names.frame_channel}={frame.channel}")
    return settings


def _target_directory(build: CoreBuild, source: FirmwareSource, tick_hz: int) -> Path:
    digest = hashlib.sha1(" ".join(target_settings(build)).encode()).hexdigest()[:8]
    preset = chip_emulation(build).firmware_preset
    name = f"{preset}-{source.target}-{tick_hz}-{_source_key(source.tree, source.application)}-{digest}"
    return NATIVE_BUILD_DIR / "target" / name


def _target_image(build: CoreBuild, tick_hz: int, take: Take | None = None) -> Path:
    """The firmware tree built for the target preset with the design's bus, frame and clock settings (ADR 0019
    decision 1, CTL-008): `<dir>/<app>.elf`, one build directory per tree, folder of a design's own firmware, tick
    rate, target and settings, built by one process at a time and reused inside a build session as the host library is
    (`shared_build`, TST-045)."""
    source = firmware_source(build)
    preset = chip_emulation(build).firmware_preset
    settings = target_settings(build)
    out = _target_directory(build, source, tick_hz)

    def make() -> str:
        defines = [f"-DMECHSIM_APP_TICK_HZ={tick_hz}", "-DMECHSIM_FW_BUILD_TESTS=OFF", *settings]
        if source.application is not None:
            defines.append(f"-DMECHSIM_FW_APPLICATION={source.application.as_posix()}")
        configure = ["cmake", "--preset", preset, "-S", str(source.tree), "-B", str(out), *defines]
        build_cmd = ["cmake", "--build", str(out), "--target", f"{source.target}_image"]
        for command in (configure, build_cmd):
            done = subprocess.run(command, capture_output=True, text=True, check=False)
            if done.returncode != 0:
                raise source.failure("target firmware build failed", f"{' '.join(command)}\n{done.stdout}{done.stderr}")
        image = out / f"{source.target}.elf"
        if not image.is_file():
            raise WiringError(f"target firmware build made no image at {image}")
        return str(image)

    return Path(_built(_TARGET_IMAGES, (*source.key(tick_hz), *settings), out, make, source, take))


def emulated_runtime(
    build: CoreBuild, control_rate: Fraction, work_dir: Path, renode: RenodeRunSettings, seed: int
) -> tuple[Any, Files]:
    """A loaded Renode runtime over the design's firmware built for the chip's target (CTL-008, ADR 0019), and the files
    of the design's own folder that is made of."""
    if not core.renode_runtime_available():
        raise WiringError(
            f"emulated mode is not built on this host ({platform.system()}): Linux only (ADR 0019 decision 7)"
        )
    emulation = chip_emulation(build)
    chip = design_chip(build)
    if chip is None or build.chip is None or chip.platform_overlay is None:
        raise WiringError("emulated mode: the design's chip has no Renode platform overlay")
    path = renode.path or os.environ.get("MECHSIM_RENODE_PATH")
    if path is None:
        raise WiringError("emulated mode: no Renode (controller.renode.path, or MECHSIM_RENODE_PATH)")
    if not whole_hertz(control_rate):
        raise WiringError(f"control rate {control_rate} Hz is not a whole number of hertz")
    tick_hz = int(control_rate)
    chip_dir = CHIPS_DIR / chip.name
    pins = {pin.name: pin for pin in chip.pins}
    config = core.RenodeRuntimeConfig()
    config.control_rate = core.Rate(tick_hz)
    config.renode_path = path
    config.pinned_build = core.renode_lock_build(str(RENODE_LOCK))
    config.work_dir = str(work_dir)
    config.platform_description = str(chip_dir / str(chip.platform_description))
    config.platform_overlay = str(chip_dir / str(chip.platform_overlay))
    config.peripheral_models = [str(model) for model in sorted((chip_dir / "models").glob("*.cs"))]
    config.unregister_peripherals = list(emulation.unregister)
    config.machine_name = emulation.machine
    config.vector_table_offset = emulation.vector_table_offset
    config.quantum_us = round(renode.quantum * 1e6)
    config.startup_limit_periods = renode.startup_limit
    config.connect_timeout_s = renode.connect_timeout
    config.run_for_timeout_s = renode.run_for_timeout
    config.reply_timeout_s = renode.reply_timeout
    config.callback_timeout_s = renode.callback_timeout
    config.run_seed = seed
    config.brownout_threshold_v = float(chip.brownout_threshold)
    config.adc_resolution_bits = chip.adc.resolution_bits
    config.adc_reference_v = float(chip.adc.reference_voltage)
    channels = core.ChannelMap()
    handles: list[Any] = []
    counters: dict[int, str] = {}
    steps: dict[str, int] = {}
    outs: dict[str, int] = {}

    def handle(slot: Any, channel: int, pin: str, mode: str) -> Any:
        entry = pins[pin].renode.get(mode)  # type: ignore[call-overload]
        if entry is None:
            raise WiringError(f"emulated mode: pin {pin} in mode {mode} has no Renode handle in chip {chip.name}")
        made = core.RenodePinHandle()
        made.slot = slot
        made.channel = channel
        made.peripheral = entry.peripheral
        made.index = 0
        if entry.index is not None:
            made.index = entry.index
        return made

    for binding in build.chip.bindings:
        if binding.mode not in PIN_SLOTS:
            continue
        slot = PIN_SLOTS[binding.mode]
        channels.add(core.ChannelAssignment(binding.signal, slot, binding.channel))
        handles.append(handle(slot, binding.channel, binding.pin, binding.mode))
        if binding.mode == "counter_input":
            counters[binding.channel] = binding.pin
        if binding.mode == "pulse_output":
            steps[binding.instance] = binding.channel
        if binding.mode == "digital_output":
            outs[binding.signal] = binding.channel
    # An encoder timer's line B handle rides on its line A channel, after line A's own (the chip's `encoders`).
    for timer in sorted(emulation.encoders, key=lambda item: item.a):
        partner = counters.get(timer.b)
        if timer.a in counters and partner is not None:
            handles.append(handle(PIN_SLOTS["counter_input"], timer.a, partner, "counter_input"))
    for instance, axis in sorted(steps.items(), key=lambda item: item[1]):
        direction = outs.get(f"{instance}.dir")
        enable = outs.get(f"{instance}.enable")
        if direction is not None and enable is not None:
            channels.assign_axis(axis, core.AxisChannels(direction, enable))
    config.channels = channels
    config.pins = sorted(handles, key=lambda item: (int(item.slot), item.channel))
    for bus in build.wiring.buses:
        target = core.RenodeBusTarget()
        target.peripheral = emulation.bus_target
        target.bus = bus.index
        config.bus_target = target
    for frame in build.wiring.frame_devices:
        source = core.RenodeFrameSource()
        source.peripheral = emulation.frame_source
        source.channel = frame.channel
        config.frame_source = source
    runtime = core.RenodeControllerRuntime(config)
    image = core.FirmwareImage()
    taken = _Taken(work_dir)
    _target_image(build, tick_hz, taken.take)
    image.path = taken.path
    image.tick_hz = tick_hz
    try:
        runtime.load(image)
    except core.ControllerConfigError as error:
        raise WiringError(f"emulated firmware load failed: {error}") from error
    return runtime, taken.files


def controller_party(
    build: CoreBuild, control_rate: Fraction, work_dir: Path, renode: RenodeRunSettings | None = None, seed: int = 0
) -> tuple[Any, Files]:
    """The controller, loaded, and the design's own firmware (DES-059) it was built from, for the run's archive
    (REC-030): each file's path below the design's folder and its bytes, taken with the build under its lock (TST-045);
    none for a design whose firmware is the tree's."""
    if renode is not None:
        runtime, files = emulated_runtime(build, control_rate, work_dir, renode, seed)
    else:
        runtime, files = native_runtime(build, control_rate, work_dir)
    tick_hz = int(control_rate)
    party = core.ControllerPartyConfig()
    party.rate = core.Rate(tick_hz)
    party.pin_inputs = "signals.pin_inputs"
    party.rails = "signals.rails"
    if build.wiring.controller_rail is not None:
        party.rail = build.wiring.controller_rail
    firmware = build.design.firmware
    if firmware is not None and firmware.application is not None:
        within = PurePosixPath(firmware.application)
        files = tuple(((within / name).as_posix(), data) for name, data in files)
    return core.ControllerParty(runtime, party), files


# ===== Signal layer =========================================================
def signal_layer(
    build: CoreBuild,
    model: PhysicsModel,
    physics_rate: Fraction,
    seed: int,
    faults: Sequence[ScheduledFault],
    base_rate: Fraction,
    control_rate: Fraction | None = None,
    payloads: Sequence[str] = (),
    case_payload: str | None = None,
    registry: Registry | None = None,
    slow_path: Sequence[str] = (),
    emulated: bool = False,
    mass_changes: Sequence[tuple[int, float]] = (),
) -> tuple[Any, dict[str, float], dict[str, str], int, list[tuple[str, str, int]]]:
    """Each instance runs as its type's plugin (LIB-009): the C++ built-in `plugin.cpp` names, or the Python class
    of `plugin.python` when the type has no built-in or the run's `slow_path` names it; the Python class is called
    as `cls(instance, params)` with the parameters the built-in would get, or the part's SI values for a type with no
    built-in. The fifth value lists (instance, type, calls into Python per layer step) of every slow-path
    instance. `registry` is the run's catalog
    (default the shipped one). `mass_changes` (base tick, mass kg) are the fixed case payload's: a brake whose shaft
    drives it follows them as a `RemassedBrake` (TST-052), a Python component and so in the fifth value; without one
    it is the built-in alone. A brake that cannot be carried (on a transmission's driven joint, whose one drive is
    the transmission's, PHY-034) ends the build with an error naming the brake and the joint (invariant 7,
    ruling 29)."""
    registry = design_registry(build.design, registry)
    try:
        check_slow_path(
            slow_path,
            registry,
            [(instance.type, instance.category) for instance in build.wiring.instances],
        )
    except PluginError as error:
        raise WiringError(str(error)) from error
    places, dofs = joint_places(model)
    chip = design_chip(build)
    wiring = build.wiring
    instances = {instance.name: instance for instance in wiring.instances}
    config = core.SignalLayerConfig()
    config.serve_bus_images = emulated
    config.rate = core.Rate(physics_rate.numerator, physics_rate.denominator)
    if control_rate is not None:
        config.controller_rate = core.Rate(control_rate.numerator, control_rate.denominator)
    config.seed = seed
    for instance in wiring.instances:
        line = undrivable_brake(instance, places, model)
        if line is not None:
            raise WiringError(line)
    table = core.PinBindingTable()
    slots: list[Any] = []
    for binding in wiring.bindings:
        table.add(core.PinBinding(binding.signal, binding.pin, getattr(core.PeripheralMode, binding.mode)))
        slots.append(core.ChannelSlot(binding.signal, PIN_FIELDS[binding.mode], binding.channel))
    config.serial_devices, config.frame_devices = bus_bindings(wiring, instances, registry, table)
    config.bindings = table
    config.slots = slots
    connections: list[Any] = []
    paired: set[tuple[str, str]] = set()
    for wire in build.design.wiring:
        source, destination = wire.source.split(".")[0], wire.destination.split(".")[0]
        if source not in instances or destination not in instances:
            continue
        coil = core_type(instances[source]) == STEP_DIR_DRIVER and core_type(instances[destination]) == STEPPER
        if coil and (source, destination) not in paired:
            paired.add((source, destination))
            for port in DRIVER_TO_MOTOR:
                connections.append(core.Connection(f"{source}.{port}", f"{destination}.{port}"))
            continue
        if not coil and _signal_wire(
            instances[source], wire.source, instances[destination], wire.destination, registry
        ):
            connections.append(core.Connection(wire.source, wire.destination))
    config.connections = connections
    externals: dict[str, float] = {}
    for instance in wiring.instances:
        if core_type(instance) == ESTOP_RELAY:
            externals[f"{instance.name}.estop_loop"] = 1.0
            externals[f"{instance.name}.reset"] = 0.0
    config.externals = [core.ExternalInput(name, value) for name, value in externals.items()]
    rails: list[Any] = []
    for rail in wiring.rails:
        if rail.supply is None:
            raise WiringError(f"rail '{rail.name}': supply is not set")
        consumers = [
            f"{name}.{RAIL_INPUTS[core_type(instances[name])]}"
            for name in rail.consumers
            if core_type(instances[name]) in RAIL_INPUTS
        ]
        gates = [f"{gate}.contact_closed" for gate in rail.gates]
        rails.append(core.RailSpec(rail.name, f"{rail.supply}.voltage", gates, consumers))
    config.rails = rails
    if wiring.controller_rail is not None:
        config.controller_rail = wiring.controller_rail
    actuators: list[Any] = []
    for instance in wiring.instances:
        if core_type(instance) == STEPPER:
            actuators.append(
                core.ActuatorOutput(f"{instance.name}.torque", places[_shaft_joint(instance)].dof, applied=False)
            )
    config.actuators = actuators
    config.velocity_dofs = dofs
    layer = core.SignalLayer(config)
    by_instance: dict[str, list[ScheduledFault]] = {}
    supplies = {rail.name: rail.supply for rail in wiring.rails}
    bus_faults: list[ScheduledFault] = []
    for fault in faults:
        target = fault.target
        if fault.kind in BUS_FAULTS:
            bus_faults.append(fault)
            continue
        if fault.kind == "power_loss":
            target = supplies.get(str(fault.target))
            if target is None:
                raise WiringError(f"fault 'power_loss': rail '{fault.target}' has no supply")
        if fault.kind in LAYER_FAULTS:
            if target not in instances:
                raise WiringError(f"fault '{fault.kind}': unknown instance '{target}'")
            by_instance.setdefault(str(target), []).append(fault)
    specs, labels = _message_specs(build)
    slow: list[tuple[str, str, int]] = []

    def parameters(of: PhysicsModel) -> Callable[[InstanceWiring], dict[str, Any]]:
        return lambda item: component_parameters(item, places, of, payloads, chip, case_payload, registry)

    for instance in wiring.instances:
        if core_type(instance) == UART_LINK:
            layer.add_operator_link(core.make_operator_link(instance.name, specs, int(_value(instance, "baud"))))
            continue
        if instance.category not in STAGES:
            continue
        component = _component(instance, registry, slow_path, parameters(model))
        later = [
            (tick, _component(instance, registry, slow_path, parameters(changed)))
            for tick, changed in brake_mass_changes(instance, places, model, case_payload, mass_changes)
        ]
        if len(later) > 0:
            component = SlowPathMark(RemassedBrake(_unmarked(component), [(at, _unmarked(item)) for at, item in later]))
        if isinstance(component, SlowPathMark):
            slow.append((instance.name, instance.type, python_calls(type(component.component), core.SignalComponent)))
            component = component.component
        for fault in by_instance.get(instance.name, []):
            component.inject(_injection(fault, base_rate))
        layer.add_component(component, BUILT_IN_STAGES.get(core_type(instance), STAGES[instance.category]))
    for fault in bus_faults:
        layer.inject_bus_fault(str(fault.target), _injection(fault, base_rate))
    return layer, externals, labels, dofs, slow


def unevaluated_tiers(kind: ComponentType) -> tuple[str, ...]:
    """The tiers a type accepts in data and its built-in does not evaluate (sig.md note "Tiers accepted, not
    evaluated"): those above the first with no parameter the built-in reads (`BUILT_INS`)."""
    built_in = built_in_of(kind)
    if built_in is None:
        return ()
    return tuple(tier.name for tier in kind.tiers[1:] if set(tier.parameters).isdisjoint(built_in.reads()))


def tier_approximations(build: CoreBuild, registry: Registry | None = None) -> list[Approximation]:
    """One line per signal-layer instance whose part selects a tier its component does not evaluate
    (`unevaluated_tiers`, SIG-031): the results are those of the highest evaluated tier below it."""
    registry = design_registry(build.design, registry)
    lines: list[Approximation] = []
    for instance in build.wiring.instances:
        if instance.category not in STAGES or not registry.has_part(instance.part):
            continue
        kind = registry.component_type(instance.type)
        skipped = unevaluated_tiers(kind)
        tier = registry.part(instance.part).tier
        if tier not in skipped:
            continue
        lower = tier
        for candidate in kind.tiers:
            if candidate.name == tier:
                break
            if candidate.name not in skipped:
                lower = candidate.name
        detail = f"{instance.name}: tier {tier} of {instance.type} is not evaluated; results are tier {lower}'s"
        text = f"the part states `tier: {tier}`, which is not simulated: results are those of `{lower}`. Nothing to do."
        lines.append(Approximation(detail, Plain(text, "Component", ((instance.name, ""),))))
    return lines


def undamped_motors(build: CoreBuild | None) -> frozenset[str]:
    """The shaft joints of the steppers whose part states no damping."""
    if build is None:
        return frozenset()
    return frozenset(
        _shaft_joint(instance)
        for instance in build.wiring.instances
        if core_type(instance) == STEPPER and not float(_value(instance, "viscous_damping")) > 0.0
    )


# The longest physics step (s) in which a stepper's lost steps and `torque_margin` are judged without a line, from 108
# random screw drives (SIG-033).
MOTOR_STEP = 2e-4


def motor_step(step: Fraction) -> str:
    """The longest physics step up to `MOTOR_STEP`, in ms, that is a whole part of `step` (s) and can be written out: a
    run takes only whole parts of the firmware's tick (`rate_refusal`), and `step` is one. A step of a case has at most
    `SIGNIFICANT_DIGITS` digits, so a tenth, a hundredth and so on of it always can."""
    parts = math.ceil(step / Fraction(repr(MOTOR_STEP)))
    while True:
        part = 1000 * step / parts
        text = f"{float(part):.{SIGNIFICANT_DIGITS}g}"
        if Fraction(text) == part:
            return text
        parts += 1


def stepper_step_lines(build: CoreBuild, step: Fraction, static_start: bool = False) -> tuple[Approximation, ...]:
    """One line per stepper in a run whose physics step (s) is longer than `MOTOR_STEP`: its drive, the detent's tangent
    at the angle predicted for the step's end, is renewed once per physics step however many engine steps follow it
    (SIG-033, PHY-034). `static_start` whether the run starts at rest, which a finer step can refuse (ENG-054)."""
    if step <= Fraction(repr(MOTOR_STEP)):
        return ()
    end = "."
    if static_start:
        end = "; if `static_start` fails, do as the error says."
    text = (
        "lost steps and `torque_margin` can be wrong at this time step. Judge both with "
        f"`rates: {{physics_step: {motor_step(step)} ms}}`, not more `substeps`{end}"
    )
    lines: list[Approximation] = []
    for instance in build.wiring.instances:
        if core_type(instance) != STEPPER:
            continue
        detail = (
            f"motor '{instance.name}': the detent tangent (K, rest) at the angle predicted for the step's end is "
            f"renewed once per physics step of {float(step):.6g} s (SIG-033, PHY-034): what the rotor does within the "
            "step is not in the torque margin nor in the loss of synchronism, and with more engine steps per physics "
            "step the held tangent can feed the rotor's swing until steps are lost that the machine keeps; judged at "
            f"{MOTOR_STEP:g} s or less"
        )
        lines.append(Approximation(detail, Plain(text, "Motor", ((instance.name, ""),))))
    return tuple(lines)


@dataclass(frozen=True)
class SlowPathMark:
    """A component built from its Python class (the slow path)."""

    component: Any


def _unmarked(component: Any) -> Any:
    if isinstance(component, SlowPathMark):
        return component.component
    return component


def _component(
    instance: InstanceWiring,
    registry: Registry,
    slow_path: Sequence[str],
    parameters: Callable[[InstanceWiring], dict[str, Any]],
) -> Any:
    """The instance's component by the LIB-009 resolution rule, given only its part's tier's parameters (SIG-031);
    a plugin that cannot be loaded or built is a WiringError naming the type, the module path and the cause."""
    if not registry.has_type(instance.type):
        return core.make_signal_component(core_type(instance), instance.name, parameters(instance))
    kind = registry.component_type(instance.type)
    if registry.has_part(instance.part):
        tier = registry.part(instance.part).tier
        instance = instance.model_copy(update={"parameters": kind.tier_values(tier, instance.parameters)})
    try:
        plugin = resolve_signal_plugin(kind, slow_path, core.SignalComponent)
    except PluginError as error:
        raise WiringError(str(error)) from error
    if plugin.python is None:
        return core.make_signal_component(core_type(instance), instance.name, parameters(instance))
    params: dict[str, Any] = dict(instance.parameters)
    if kind.plugin.cpp is not None:
        params = parameters(instance)
    try:
        return SlowPathMark(plugin.python(instance.name, params))
    except Exception as error:
        raise WiringError(
            f"type '{instance.type}': plugin.python '{plugin.path}': {type(error).__name__}: {error}"
        ) from error


# ===== Event and operator wiring ============================================
def undrivable_brake(instance: InstanceWiring, places: Mapping[str, JointPlace], model: PhysicsModel) -> str | None:
    """Why the brake cannot hold the joint it acts on; None for one that can, and for any other component."""
    joint = instance.acts_on
    if core_type(instance) != BRAKE or joint is None or joint not in places:
        return None
    driven = {item.driven_joint: item.name for item in model.transmissions}
    fault = brake_fault(joint, places[joint].kind, driven)
    if fault == "moved":
        return (
            f"brake '{instance.name}': cannot be applied on joint '{joint}': it is driven by transmission "
            f"'{driven[joint]}' and its transmission's drive is the one drive there (PHY-034)"
        )
    if fault == "type":
        return (
            f"brake '{instance.name}': acts on {places[joint].kind} joint '{joint}'; a brake acts on a revolute "
            "(shaft) joint (ruling 29)"
        )
    return None


def design_chip(build: CoreBuild) -> Chip | None:
    if build.chip is None:
        return None
    chips = shipped_chips()
    if build.chip.name not in chips:
        raise WiringError(f"chip '{build.chip.name}': not a shipped chip")
    return chips[build.chip.name]


def _port_kind(instance: InstanceWiring, port: str, registry: Registry) -> tuple[str, str] | None:
    if not registry.has_type(instance.type):
        return None
    for pin in registry.component_type(instance.type).electrical.pins:
        if pin.name == port:
            return pin.direction, pin.signal_kind
    return None


def _signal_wire(
    source: InstanceWiring,
    source_port: str,
    destination: InstanceWiring,
    destination_port: str,
    registry: Registry,
) -> bool:
    """An output port wired to an input port, neither power nor ground: a signal-layer connection (DES-041)."""
    if source.category not in STAGES or destination.category not in STAGES:
        return False
    out = _port_kind(source, source_port.split(".")[1], registry)
    into = _port_kind(destination, destination_port.split(".")[1], registry)
    if out is None or into is None:
        return False
    if out[1] in SIGNAL_PORT_KINDS or into[1] in SIGNAL_PORT_KINDS:
        return False
    return out[0] in ("output", "bidirectional") and into[0] in ("input", "bidirectional")


def event_axes(build: CoreBuild) -> dict[int, str]:
    """Axis index (pulse_output channel) to the instance of that step binding (FW-028 event arguments)."""
    axes: dict[int, str] = {}
    if build.chip is None:
        return axes
    for binding in build.chip.bindings:
        if binding.mode == "pulse_output":
            axes[binding.channel] = binding.instance
    return axes


def operator_message(build: CoreBuild, command: ScheduledCommand) -> Any:
    for message in build.design.operator_messages:
        if message.name == command.message:
            payload = dict(command.payload)
            return core.OperatorMessage(command.message, [float(payload[item.name]) for item in message.fields])
    raise WiringError(f"command '{command.message}': not an operator message of the design")
