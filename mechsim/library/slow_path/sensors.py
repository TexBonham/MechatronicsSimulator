"""Python counterparts of three shipped sensors (SIG-030), written from their spec rows (SIG-001 to SIG-011,
SIG-014, SIG-036) and the `sig.md` note "Operation order, both paths", which fixes the order of each floating-point
operation so the two paths agree to the bit. They take the parameters `make_signal_component` takes, by the same
names, and are the worked example a user copies for a type of their own."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from mechsim import _core as core
from mechsim.library.slow_path.base import (
    SlowPathComponent,
    c_round,
    check_known,
    flag,
    index,
    number,
    periods_ceil,
    periods_floor,
    require_non_negative,
    require_positive,
)

RATE_SLACK = 1e-9
MAX_DELAY_PERIODS = 1000000
FIDELITY_KEYS = ("noise", "delay", "sample_rate")

Quat = tuple[float, float, float, float]
Vec3 = tuple[float, float, float]


def _conjugate(q: Sequence[float]) -> Quat:
    return (q[0], -q[1], -q[2], -q[3])


def _multiply(a: Sequence[float], b: Sequence[float]) -> Quat:
    return (
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )


def _rotate(q: Sequence[float], v: Sequence[float]) -> Vec3:
    r = _multiply(_multiply(q, (0.0, v[0], v[1], v[2])), _conjugate(q))
    return (r[1], r[2], r[3])


def _wrap_pi(angle: float) -> float:
    two_pi = 2.0 * math.pi
    wrapped = math.fmod(angle + math.pi, two_pi)
    if wrapped < 0.0:
        wrapped += two_pi
    return wrapped - math.pi


def _body_at(bodies: Sequence[Any], body: int) -> Any:
    if body >= len(bodies):
        raise RuntimeError(f"body index {body} is outside the published state")
    return bodies[body]


class CoordinateReader:
    """A body coordinate from the published state (the reference body's frame, world when absent), unwrapped across
    ticks when angular; the joint must turn less than half a revolution per layer period."""

    def __init__(self, coordinate: Any) -> None:
        a = [float(component) for component in coordinate.axis]
        norm = math.sqrt((a[0] * a[0]) + (a[1] * a[1]) + (a[2] * a[2]))
        if not math.isfinite(norm) or norm == 0.0:
            raise ValueError("coordinate axis must be finite and non-zero")
        self.axis = (a[0] / norm, a[1] / norm, a[2] / norm)
        self.linear = coordinate.kind == core.CoordinateKind.linear
        self.body = int(coordinate.body)
        self.reference: int | None = None
        if coordinate.reference is not None:
            self.reference = int(coordinate.reference)
        self.joint: int | None = None
        if coordinate.joint is not None:
            self.joint = int(coordinate.joint)
        self.twist = float(coordinate.twist)
        self.read_joint = bool(coordinate.read_joint)
        if not math.isfinite(self.twist):
            raise ValueError("coordinate twist must be finite")
        if self.linear and (self.joint is not None or self.read_joint):
            raise ValueError("a joint coordinate prime applies to an angular coordinate only")
        if self.read_joint and self.joint is None:
            raise ValueError("a coordinate that reads its joint needs the joint's index")
        self._primed = False
        self._last_wrapped = 0.0
        self._unwrapped = 0.0

    def _joint_position(self, state: Any) -> float:
        positions = state.joint_positions
        assert self.joint is not None
        if self.joint >= len(positions):
            raise RuntimeError(f"joint index {self.joint} is outside the published joint positions")
        return float(positions[self.joint])

    def read(self, state: Any) -> float:
        bodies = state.bodies
        body = _body_at(bodies, self.body)
        position: Sequence[float] = (0.0, 0.0, 0.0)
        orientation: Sequence[float] = (1.0, 0.0, 0.0, 0.0)
        if self.reference is not None:
            reference = _body_at(bodies, self.reference)
            position = reference.position
            orientation = reference.orientation
        a = self.axis
        if self.linear:
            p = body.position
            offset = (p[0] - position[0], p[1] - position[1], p[2] - position[2])
            local = _rotate(_conjugate(orientation), offset)
            return (local[0] * a[0]) + (local[1] * a[1]) + (local[2] * a[2])
        if self.read_joint:
            return self._joint_position(state) + self.twist
        relative = _multiply(_conjugate(orientation), body.orientation)
        along = (relative[1] * a[0]) + (relative[2] * a[1]) + (relative[3] * a[2])
        wrapped = _wrap_pi(2.0 * math.atan2(along, relative[0]))
        if not self._primed:
            self._primed = True
            self._unwrapped = wrapped
            if self.joint is not None:
                two_pi = 2.0 * math.pi
                turns = float(math.floor((((self._joint_position(state) + self.twist) - wrapped) / two_pi) + 0.5))
                if turns != 0.0:
                    self._unwrapped = wrapped + (two_pi * turns)
        else:
            self._unwrapped += _wrap_pi(wrapped - self._last_wrapped)
        self._last_wrapped = wrapped
        return self._unwrapped


class SampledSensor(SlowPathComponent):
    """The shared sensor pipeline of SIG-002 to SIG-008 and SIG-036: measure every step; on a sample step add part
    noise then fault noise (one draw each from the child generator, none at 0), convert to the frame; deliver the
    frame from `periods_ceil(delay)` steps back; stuck and dropped hold, forced_level per output kind."""

    DIGITAL = "digital"
    ANALOG = "analog"
    COUNTER = "counter"

    def __init__(
        self, instance: str, outputs: Sequence[str], kind: str, quantities: int, params: Mapping[str, Any]
    ) -> None:
        modes = [core.FailureMode.stuck, core.FailureMode.noisy, core.FailureMode.dropped]
        if kind != self.ANALOG:
            modes.append(core.FailureMode.forced_level)
        super().__init__(instance, [], outputs, modes)
        self.kind = kind
        self.noise = number(params, "noise", 0.0)
        self.delay = number(params, "delay", 0.0)
        self.sample_rate = number(params, "sample_rate", 0.0)
        name = f"sensor '{instance}' "
        require_non_negative(self.noise, name + "noise")
        require_non_negative(self.delay, name + "delay")
        require_non_negative(self.sample_rate, name + "sample_rate")
        self._quantities = [0.0] * quantities
        self._frame = [0.0] * len(outputs)
        self._ring: list[list[float]] = []
        self.sample_period = 1
        self.delay_periods = 0
        self._pushed = 0

    def inject(self, injection: Any) -> None:
        if injection.mode == core.FailureMode.forced_level:
            if self.kind == self.ANALOG:
                raise ValueError(
                    f"sensor '{self.instance_name()}' is analog: a forced_level fault has no level to present (SIG-036)"
                )
            if self.kind == self.DIGITAL and injection.forced_level not in (0.0, 1.0):
                raise ValueError("a digital forced level must be 0 or 1")
        super().inject(injection)

    def on_start(self) -> None:
        name = f"sensor '{self.instance_name()}'"
        period = self.period_seconds()
        if self.sample_rate * period > 1.0 + RATE_SLACK:
            raise ValueError(
                f"{name} sample_rate {self.sample_rate:f} Hz exceeds the signal layer rate {1.0 / period:f} Hz"
            )
        self.sample_period = 1
        if self.sample_rate > 0.0:
            self.sample_period = max(1, periods_floor(1.0 / self.sample_rate, period))
        self.delay_periods = periods_ceil(self.delay, period)
        if self.delay_periods > MAX_DELAY_PERIODS:
            raise ValueError(f"{name} delay {self.delay:f} s is longer than {MAX_DELAY_PERIODS} layer periods")
        faults = self._faults
        for i, first in enumerate(faults):
            for second in faults[i + 1 :]:
                if first.start.count() < second.end.count() and second.start.count() < first.end.count():
                    raise ValueError(
                        f"{name} has two fault injections with overlapping windows, [{first.start.count()}, "
                        f"{first.end.count()}) and [{second.start.count()}, {second.end.count()}) ticks"
                    )
        self._frame = [0.0] * len(self._frame)
        self._ring = [list(self._frame) for _ in range(self.delay_periods + 1)]
        self._pushed = 0
        self.on_sensor_start()

    def on_sensor_start(self) -> None:
        return None

    def part_noise(self, quantity: int) -> float:
        return self.noise

    def measure(self, state: Any, quantities: list[float]) -> None:
        raise NotImplementedError

    def convert(self, quantities: Sequence[float], step: int, frame: list[float]) -> None:
        raise NotImplementedError

    def sample(self, state: Any) -> None:
        quantities = self._quantities
        self.measure(state, quantities)
        step = self.sample_index()
        fault = self.active_fault()
        due = step % self.sample_period == 0
        if fault is not None and fault.mode == core.FailureMode.dropped and self.kind != self.COUNTER:
            due = False
        if due:
            for q in range(len(quantities)):
                sd = self.part_noise(q)
                if sd > 0.0:
                    quantities[q] += sd * self._rng.gaussian()
                if fault is not None and fault.mode == core.FailureMode.noisy and fault.noise_magnitude > 0.0:
                    quantities[q] += fault.noise_magnitude * self._rng.gaussian()
            self.convert(quantities, step, self._frame)
        depth = self.delay_periods + 1
        if self._pushed == 0:
            self._ring = [list(self._frame) for _ in range(depth)]
        self._ring[step % depth] = list(self._frame)
        self._pushed += 1

    def latch_outputs(self) -> None:
        depth = self.delay_periods + 1
        delivered = self._ring[(self.sample_index() - self.delay_periods) % depth]
        self.present(delivered, self.active_fault())

    @staticmethod
    def holds(fault: Any | None) -> bool:
        return fault is not None and fault.mode in (core.FailureMode.stuck, core.FailureMode.dropped)

    def present(self, delivered: Sequence[float], fault: Any | None) -> None:
        if self.holds(fault):
            return
        if fault is not None and fault.mode == core.FailureMode.forced_level:
            self._output_values = [float(fault.forced_level)] * len(self._output_values)
            return
        self._output_values = list(delivered)


class LimitSwitch(SampledSensor):
    """Catalog type limit_switch (SIG-009, SIG-010): output `out`, the contact level."""

    KEYS = ("coordinate", "position", "actuate_above", "hysteresis", "resolution", "debounce_time", "normally_open")

    def __init__(self, instance: str, params: Mapping[str, Any]) -> None:
        check_known("limit_switch", params, (*self.KEYS, *FIDELITY_KEYS))
        coordinate = _coordinate(params)
        super().__init__(instance, ["out"], self.DIGITAL, 1, params)
        self.position = number(params, "position", 0.0)
        self.actuate_above = flag(params, "actuate_above", True)
        self.hysteresis = number(params, "hysteresis", 0.0)
        self.resolution = number(params, "resolution", 0.0)
        self.debounce_time = number(params, "debounce_time", 0.0)
        self.normally_open = flag(params, "normally_open", True)
        self._reader = CoordinateReader(coordinate)
        if not math.isfinite(self.position):
            raise ValueError("limit switch position must be finite")
        require_non_negative(self.hysteresis, "limit switch hysteresis")
        require_non_negative(self.resolution, "limit switch resolution")
        require_non_negative(self.debounce_time, "limit switch debounce time")
        self._debounce_periods = 0
        self._primed = False
        self._actuated = False
        self._debounced = False
        self._pending = False
        self._pending_since = 0

    def on_sensor_start(self) -> None:
        self._debounce_periods = periods_ceil(self.debounce_time, self.period_seconds())
        self._primed = False
        self._pending = False

    def measure(self, state: Any, quantities: list[float]) -> None:
        quantities[0] = self._reader.read(state)

    def convert(self, quantities: Sequence[float], step: int, frame: list[float]) -> None:
        x = quantities[0]
        if self.resolution > 0.0:
            x = self.resolution * math.floor(x / self.resolution)
        toward = x - self.position
        if not self.actuate_above:
            toward = -toward
        if not self._primed:
            self._actuated = toward >= 0.0
        elif not self._actuated and toward >= 0.0:
            self._actuated = True
        elif self._actuated and toward < -self.hysteresis:
            self._actuated = False
        if not self._primed:
            self._primed = True
            self._debounced = self._actuated
        else:
            if self._pending and step - self._pending_since >= self._debounce_periods:
                self._debounced = not self._debounced
                self._pending = False
            if self._actuated == self._debounced:
                self._pending = False
            elif not self._pending:
                self._pending = True
                self._pending_since = step
            if self._pending and self._debounce_periods == 0:
                self._debounced = self._actuated
                self._pending = False
        closed = self._debounced
        if not self.normally_open:
            closed = not self._debounced
        frame[0] = float(closed)


class IncrementalEncoder(SampledSensor):
    """Catalog types incremental_encoder and linear_encoder (SIG-011): outputs `channel_a`, `channel_b`, the signed
    quadrature edges on each phase between the last two delivered count positions n = floor(coordinate /
    resolution)."""

    def __init__(self, instance: str, params: Mapping[str, Any]) -> None:
        check_known("incremental_encoder", params, ("coordinate", "resolution", "reversed", "linear", *FIDELITY_KEYS))
        coordinate = _coordinate(params)
        super().__init__(instance, ["channel_a", "channel_b"], self.COUNTER, 1, params)
        self.resolution = number(params, "resolution", 0.0)
        self.reversed = flag(params, "reversed", False)
        self.linear = flag(params, "linear", False)
        self._reader = CoordinateReader(coordinate)
        name = f"encoder '{instance}' "
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError(name + "resolution must be finite and positive")
        if self.linear and not self._reader.linear:
            raise ValueError(name + "has a linear resolution (m per count) on an angular coordinate")
        if not self.linear and self._reader.linear:
            raise ValueError(name + "has an angular resolution (rad per count) on a linear (prismatic) coordinate")
        self._primed = False
        self._last_count = 0

    def on_sensor_start(self) -> None:
        self._primed = False
        self._last_count = 0

    def measure(self, state: Any, quantities: list[float]) -> None:
        quantities[0] = self._reader.read(state)

    def convert(self, quantities: Sequence[float], step: int, frame: list[float]) -> None:
        position = quantities[0]
        if self.reversed:
            position = -position
        frame[0] = float(math.floor(position / self.resolution))

    def present(self, delivered: Sequence[float], fault: Any | None) -> None:
        count = int(delivered[0])
        if not self._primed:
            self._primed = True
            self._last_count = count
        low = min(self._last_count, count)
        high = max(self._last_count, count)
        a_edges = 0
        b_edges = 0
        if high > low:
            a_edges = (high - 1) // 2 - (low - 1) // 2
            b_edges = (high - low) - a_edges
        if count < self._last_count:
            a_edges = -a_edges
            b_edges = -b_edges
        self._last_count = count
        if self.holds(fault):
            a_edges = 0
            b_edges = 0
        elif fault is not None and fault.mode == core.FailureMode.forced_level:
            a_edges = int(c_round(fault.forced_level))
            b_edges = 0
        self._output_values = [float(a_edges), float(b_edges)]


class LoadCell(SampledSensor):
    """Catalog type load_cell (SIG-014 source, LIB-019): output `signal`, V."""

    def __init__(self, instance: str, params: Mapping[str, Any]) -> None:
        check_known(
            "load_cell",
            params,
            (
                "payload",
                "joint",
                "joint_reaction",
                "capacity",
                "sensitivity",
                "excitation_voltage",
                "resolution",
                "overload_limit",
                "nonlinearity",
                *FIDELITY_KEYS,
            ),
        )
        super().__init__(instance, ["signal"], self.ANALOG, 1, params)
        self.payload = index(params, "payload")
        self.joint = index(params, "joint")
        self.joint_reaction = index(params, "joint_reaction")
        self.capacity = number(params, "capacity", 0.0)
        self.sensitivity = number(params, "sensitivity", 0.0)
        self.excitation_voltage = number(params, "excitation_voltage", 0.0)
        self.resolution = number(params, "resolution", 0.0)
        self.overload_limit = number(params, "overload_limit", 0.0)
        self.nonlinearity = number(params, "nonlinearity", 0.0)
        name = f"load cell '{instance}' "
        targets = [self.payload, self.joint, self.joint_reaction]
        if len([target for target in targets if target is not None]) > 1:
            raise ValueError(name + "senses at most one of a payload, a joint and a joint reaction")
        require_positive(self.capacity, name + "capacity")
        require_positive(self.sensitivity, name + "sensitivity")
        require_positive(self.excitation_voltage, name + "excitation voltage")
        require_positive(self.overload_limit, name + "overload limit")
        require_non_negative(self.resolution, name + "resolution")
        require_non_negative(self.nonlinearity, name + "nonlinearity")
        if self.nonlinearity > 1.0:
            raise ValueError(name + "nonlinearity must be at most 1")
        self._noted = False

    def on_sensor_start(self) -> None:
        self._noted = False

    def measure(self, state: Any, quantities: list[float]) -> None:
        name = f"load cell '{self.instance_name()}'"
        if self.payload is not None:
            payloads = state.payloads
            if self.payload >= len(payloads):
                raise RuntimeError(f"{name}: payload index {self.payload} is outside the published state")
            quantities[0] = _magnitude(payloads[self.payload].force)
            return
        if self.joint_reaction is not None:
            joints = state.joints
            if self.joint_reaction >= len(joints):
                raise RuntimeError(f"{name}: reaction joint index {self.joint_reaction} is outside the published state")
            quantities[0] = _magnitude(joints[self.joint_reaction].reaction.force)
            return
        if self.joint is None:
            quantities[0] = 0.0
            return
        joints = state.joints
        if self.joint >= len(joints) or len(joints[self.joint].generalized_force) == 0:
            raise RuntimeError(f"{name}: joint index {self.joint} has no published generalized force")
        quantities[0] = joints[self.joint].generalized_force[0]

    def convert(self, quantities: Sequence[float], step: int, frame: list[float]) -> None:
        force = quantities[0]
        if self.resolution > 0.0:
            force = self.resolution * c_round(quantities[0] / self.resolution)
        if math.fabs(quantities[0]) > self.overload_limit:
            force = math.copysign(self.overload_limit, quantities[0])
            if not self._noted:
                self._noted = True
                self.note(
                    f"load cell '{self.instance_name()}' saturated at its overload limit {self.overload_limit:f} N "
                    f"(first at layer step {step}); the output is held at the limit, not modelled beyond it"
                )
        full_scale = self.sensitivity * self.excitation_voltage
        ratio = force / self.capacity
        frame[0] = (full_scale * ratio) + (self.nonlinearity * ratio * ratio * full_scale)


def _magnitude(f: Sequence[float]) -> float:
    return math.sqrt((f[0] * f[0]) + (f[1] * f[1]) + (f[2] * f[2]))


def _coordinate(params: Mapping[str, Any]) -> Any:
    if "coordinate" not in params:
        raise ValueError("parameter 'coordinate' (JointCoordinate) is required")
    return params["coordinate"]
