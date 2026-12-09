"""The Python tier's shared surface (ADR 0005, SIG-030): the same per-tick interface a C++ built-in has, the failure
window schedule, the clock and the child generator, which is the core's own `SignalRng` seeded from the clock's
child seed (SIG-005), so a slow-path component draws the stream its C++ counterpart draws."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from mechsim import _core as core

PERIOD_SLACK = 1e-9


def c_round(value: float) -> float:
    """`std::round`: halves away from zero (Python's `round` rounds halves to even)."""
    if not math.isfinite(value):
        return value
    if value < 0.0:
        return -c_round(-value)
    whole = float(math.floor(value))
    if value - whole >= 0.5:
        return whole + 1.0
    return whole


def periods_floor(seconds: float, period: float) -> int:
    """Whole layer periods in a time parameter, rounded down; the slack counts 0.02 / 0.001 as 20."""
    _check_time(seconds, period)
    return math.floor((seconds / period) + PERIOD_SLACK)


def periods_ceil(seconds: float, period: float) -> int:
    """Whole layer periods in a time parameter, rounded up, at least 0."""
    _check_time(seconds, period)
    return max(0, math.ceil((seconds / period) - PERIOD_SLACK))


def _check_time(seconds: float, period: float) -> None:
    if not math.isfinite(seconds) or seconds < 0.0 or not period > 0.0:
        raise ValueError("a time parameter must be finite and non-negative")


def check_known(type_name: str, params: Mapping[str, Any], known: Sequence[str]) -> None:
    for key in params:
        if key not in known:
            raise ValueError(f"component type '{type_name}' has no parameter '{key}'")


def number(params: Mapping[str, Any], key: str, fallback: float) -> float:
    if key not in params:
        return fallback
    return float(params[key])


def flag(params: Mapping[str, Any], key: str, fallback: bool) -> bool:
    if key not in params:
        return fallback
    return bool(params[key])


def index(params: Mapping[str, Any], key: str) -> int | None:
    if key not in params:
        return None
    return int(params[key])


def require_non_negative(value: float, what: str) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{what} must be finite and non-negative")


def require_positive(value: float, what: str) -> None:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{what} must be finite and positive")


class SlowPathComponent(core.SignalComponent):  # type: ignore[misc]
    """Names prefixed with the instance, parallel value lists, the fault schedule, clock and generator."""

    def __init__(self, instance: str, inputs: Sequence[str], outputs: Sequence[str], supported: Sequence[Any]) -> None:
        super().__init__()
        if not core.is_instance_name(instance):
            raise core.SignalNameError(f"instance name '{instance}' is not a single identifier")
        self._instance = instance
        self._inputs = [f"{instance}.{name}" for name in inputs]
        self._outputs = [f"{instance}.{name}" for name in outputs]
        for name in (*self._inputs, *self._outputs):
            if not core.is_dotted_signal_name(name):
                raise core.SignalNameError(f"signal '{name}' is not a dotted instance.signal name")
        self._input_values = [0.0] * len(self._inputs)
        self._output_values = [0.0] * len(self._outputs)
        self._supported = list(supported)
        self._faults: list[Any] = []
        self._notes: list[str] = []
        self._clock: Any = None
        self._now = 0
        self._samples = -1
        self._rng = core.SignalRng(0)

    def instance_name(self) -> str:
        return self._instance

    def inputs(self) -> list[str]:
        return list(self._inputs)

    def outputs(self) -> list[str]:
        return list(self._outputs)

    def set_inputs(self, values: Sequence[float]) -> None:
        if len(values) != len(self._inputs):
            raise ValueError(f"instance '{self._instance}' takes {len(self._inputs)} inputs, got {len(values)}")
        self._input_values = list(values)

    def output_values(self) -> list[float]:
        return list(self._output_values)

    def inject(self, injection: Any) -> None:
        core.validate_injection(injection)
        if injection.mode not in self._supported:
            raise ValueError(f"instance '{self._instance}' does not support this failure mode")
        self._faults.append(injection)

    def start(self, clock: Any) -> None:
        self._clock = clock
        self._rng = core.SignalRng(clock.seed)
        self._samples = -1
        self.on_start()

    def begin_tick(self, t: Any) -> None:
        self._now = t.count()
        self._samples += 1

    def take_notes(self) -> list[str]:
        taken = self._notes
        self._notes = []
        return taken

    def on_start(self) -> None:
        return None

    def active_fault(self) -> Any | None:
        for fault in reversed(self._faults):
            if fault.start.count() <= self._now < fault.end.count():
                return fault
        return None

    def period_seconds(self) -> float:
        return float(core.to_seconds(self._clock.period, self._clock.base_rate))

    def sample_index(self) -> int:
        return self._samples

    def note(self, line: str) -> None:
        self._notes.append(line)
