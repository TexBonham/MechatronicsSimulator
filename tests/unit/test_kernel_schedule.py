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


def run(
    commands: list[tuple[int, str]],
    presses: list[tuple[int, int]],
    runner_hz: int,
    finest_hz: int,
    configured_hz: int | None = None,
) -> tuple[Any, Seen]:
    """20 ms of a kernel holding the runner party at `runner_hz`, or at `configured_hz` where the run configuration
    gives it another rate, and a listener at `finest_hz`; ticks are base ticks, 1 / `finest_hz` each."""
    state = RunnerState(externals={PRESSED: 1.0})
    state.commands = [(tick, core.OperatorMessage(name, [])) for tick, name in commands]
    state.presses = [("estop", *press) for press in presses]
    config = core.RunConfig()
    config.physics_rate = core.Rate(runner_hz)
    if configured_hz is not None:
        config.party_rates = {"runner": core.Rate(configured_hz)}
    kernel = core.make_kernel(config)
    seen = Seen()
    kernel.register_party(RunnerParty(state, kernel.config))
    kernel.register_party(Listener(seen, core.Rate(finest_hz)))
    return kernel.run(core.EndCondition(core.Seconds(20, 1000)), core.InMemoryRecorderSink()), seen


def deliver(commands: list[tuple[int, str]], press: tuple[int, int], runner_hz: int, finest_hz: int) -> Seen:
    """What the listener saw of a run that went to its end."""
    report, seen = run(commands, [press], runner_hz, finest_hz)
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


def refusal(press: tuple[int, int], period: int) -> str:
    return (
        f"KernelConfigError: E-stop press window [{press[0]}, {press[1]}) on 'estop' holds none of the runner party's "
        f"steps, one every {period} ticks (KER-023)"
    )


@pytest.mark.req("KER-023")
@pytest.mark.parametrize("press", [(1, 6), (13, 17), (13, 18), (17, 18), (13, 14)])
def test_ker_023_a_press_holding_none_of_the_runners_steps_is_refused_before_t_0(press: tuple[int, int]) -> None:
    """The runner steps at 0, 6, 12 and 18: no party takes a step, no command is delivered."""
    report, seen = run([(0, "home")], [press], 500, 3000)
    assert report.outcome == core.RunOutcome.run_error
    assert report.end_reason == core.EndReason.run_error
    assert report.fault.party == "runner"
    assert report.fault.time.count() == 0
    assert report.fault.cause == refusal(press, 6)
    assert seen == Seen()


@pytest.mark.req("KER-023")
@pytest.mark.parametrize(("press", "delivered"), [((0, 1), 0), ((1, 7), 6), ((12, 13), 12), ((13, 19), 18)])
def test_ker_023_a_press_holding_one_step_is_delivered_for_one_period(press: tuple[int, int], delivered: int) -> None:
    seen = deliver([], press, 500, 3000)
    assert seen.pressed == list(range(delivered, delivered + 6))


@pytest.mark.req("KER-023")
def test_ker_023_one_refused_press_among_others_is_named() -> None:
    report, seen = run([], [(0, 6), (13, 17), (18, 24)], 500, 3000)
    assert report.fault.cause == refusal((13, 17), 6)
    assert seen == Seen()


@pytest.mark.req("KER-023")
@pytest.mark.parametrize("scheduled", [0, 11, 12, 13])
def test_ker_023_at_equal_rates_a_press_of_one_tick_is_delivered(scheduled: int) -> None:
    """As every shipped design runs: a window holds a step wherever it lies."""
    assert deliver([], (scheduled, scheduled + 1), 1000, 1000).pressed == [scheduled]


@pytest.mark.req("KER-023")
@pytest.mark.parametrize(
    ("configured_hz", "press", "delivered", "period"),
    [
        (250, (12, 13), 12, 12),
        (250, (7, 13), 12, 12),
        (250, (13, 25), 24, 12),
        (1000, (3, 4), 3, 3),
        (3000, (13, 14), 13, 1),
    ],
)
def test_ker_023_a_press_is_checked_and_delivered_at_the_rate_the_configuration_gives_the_runner(
    configured_hz: int, press: tuple[int, int], delivered: int, period: int
) -> None:
    """The nominal rate, 500 Hz, steps every 6th tick: the last three windows hold none of those steps or start between
    two, and each holds one at the configured rate."""
    report, seen = run([], [press], 500, 3000, configured_hz=configured_hz)
    assert report.outcome == core.RunOutcome.end_condition_met, report.fault
    assert seen.pressed == list(range(delivered, delivered + period))


@pytest.mark.req("KER-023")
def test_ker_023_a_press_holding_no_step_of_the_configured_rate_is_refused_before_t_0() -> None:
    """The press at 6 holds a step of the nominal 500 Hz, and none of the 250 Hz the configuration gives the runner."""
    report, seen = run([(0, "home")], [(6, 7)], 500, 3000, configured_hz=250)
    assert report.outcome == core.RunOutcome.run_error
    assert report.fault.party == "runner"
    assert report.fault.time.count() == 0
    assert report.fault.cause == refusal((6, 7), 12)
    assert seen == Seen()
