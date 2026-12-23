"""KER-023: a scheduled operator command or injected fault reaches its owning party at that party's first step at or
after its time (`docs/spec/ker.md`, the scheduling rule). Operator commands and E-stop presses, the runner party's,
are delivered here on kernels of equal and unequal rates; the physics party's faults are
`core/kernel/tests/test_physics_party.cpp`'s [KER-023] cases and the controller's
`core/controller/tests/test_controller_faults.cpp`'s."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import pytest

from mechsim import _core as core
from mechsim.testing.core_wiring import RunnerParty, RunnerState

COMMANDS = "signals.operator_commands"
EXTERNALS = "signals.external_inputs"
PRESSED = "estop.estop_loop"


@dataclass
class Seen:
    """What the listening party read, by its own step ticks."""

    commands: list[tuple[int, str]] = field(default_factory=list)
    pressed: list[int] = field(default_factory=list)
    steps: list[int] = field(default_factory=list)


class Listener(core.Party):  # type: ignore[misc]
    """Reads the runner's two values at the kernel's finest rate, after the runner in each tick."""

    def __init__(self, seen: Seen, rate: Any) -> None:
        super().__init__()
        self._seen = seen
        self._rate = rate
        self._sequence = 0
        self._names: list[str] = []
        self._level = 1.0

    def name(self) -> str:
        return "signals"

    def nominal_rate(self) -> Any:
        return self._rate

    def published(self) -> list[str]:
        return []

    def consumed(self) -> list[str]:
        return [COMMANDS, EXTERNALS]

    def start(self, base_rate: Any) -> None:
        return None

    def read_inputs(self, inputs: Any) -> None:
        posted = inputs.value(COMMANDS)
        self._names = []
        if posted.sequence != self._sequence:
            self._sequence = posted.sequence
            self._names = [message.name for message in posted.messages]
        self._level = inputs.value(EXTERNALS)[PRESSED]

    def step(self, t: Any, dt: Any) -> None:
        tick = int(t.count())
        self._seen.steps.append(tick)
        self._seen.commands.extend((tick, name) for name in self._names)
        if self._level == 0.0:
            self._seen.pressed.append(tick)

    def on_fault(self, fault: Any) -> None:
        return None


def deliver(commands: list[tuple[int, str]], press: tuple[int, int], runner_hz: int, finest_hz: int) -> Seen:
    """20 ms of a kernel holding the runner party at `runner_hz` and a listener at `finest_hz`; ticks are base ticks,
    1 / `finest_hz` each."""
    state = RunnerState(externals={PRESSED: 1.0})
    state.commands = [(tick, core.OperatorMessage(name, [])) for tick, name in commands]
    state.presses = [("estop", *press)]
    config = core.RunConfig()
    config.physics_rate = core.Rate(runner_hz)
    kernel = core.make_kernel(config)
    seen = Seen()
    kernel.register_party(RunnerParty(state, core.Rate(runner_hz)))
    kernel.register_party(Listener(seen, core.Rate(finest_hz)))
    report = kernel.run(core.EndCondition(core.Seconds(20, 1000)), core.InMemoryRecorderSink())
    assert report.outcome == core.RunOutcome.end_condition_met, report.fault
    assert seen.steps == list(range(finest_hz // 50))
    return seen


@pytest.mark.req("KER-023")
@pytest.mark.parametrize("scheduled", [0, 11, 12, 13])
def test_ker_023_at_equal_rates_a_command_and_a_press_act_at_their_own_tick(scheduled: int) -> None:
    """Every tick is a sync point of every party: delivery is at the scheduled tick itself."""
    seen = deliver([(scheduled, "home")], (scheduled, scheduled + 2), 1000, 1000)
    assert seen.commands == [(scheduled, "home")]
    assert seen.pressed == [scheduled, scheduled + 1]


@pytest.mark.req("KER-023")
@pytest.mark.parametrize(("scheduled", "delivered"), [(0, 0), (1, 6), (11, 12), (12, 12), (13, 18), (17, 18), (18, 18)])
def test_ker_023_at_unequal_rates_both_wait_for_the_owning_party(scheduled: int, delivered: int) -> None:
    """A runner at 500 Hz under a 3 kHz party steps every 6th tick: ticks 11, 12 and 13 stand just before, on and just
    after its sync point at 12. The press covers one runner period, so it shows for that period from its delivery."""
    seen = deliver([(scheduled, "home")], (scheduled, scheduled + 6), 500, 3000)
    assert seen.commands == [(delivered, "home")]
    assert seen.pressed == list(range(delivered, delivered + 6))


@pytest.mark.req("KER-023")
def test_ker_023_commands_due_at_one_step_arrive_together_in_their_order() -> None:
    seen = deliver([(7, "first"), (12, "second"), (13, "third")], (0, 6), 500, 3000)
    assert seen.commands == [(12, "first"), (12, "second"), (18, "third")]


@pytest.mark.req("KER-023")
@pytest.mark.xfail(
    strict=True,
    reason=(
        "KER-023 not met: an E-stop press window that holds none of the runner party's steps is dropped without a "
        "word, where the physics and controller parties refuse such a window at start (brief M7-V3; core_wiring.py is "
        "not this brief's to change)"
    ),
)
def test_ker_023_a_press_between_two_steps_is_refused_or_delivered() -> None:
    """Ticks 13 to 16 lie between the runner's steps at 12 and 18."""
    try:
        seen = deliver([], (13, 17), 500, 3000)
    except (AssertionError, core.KernelConfigError):
        return
    assert seen.pressed != []
