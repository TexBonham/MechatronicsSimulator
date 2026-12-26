"""SIG-030: the Python counterparts of three built-ins (limit switch, incremental and linear encoder, load cell) and
the C++ built-ins run the shared reference tests through one parametrised fixture, agree bit for bit on long
trajectories with noise, delay, sample rate and every fault, and give bit-identical G1 archives (SIG-030, LIB-009,
invariant 4).

The reference cases are the shipped Catch2 cases of `core/signals/tests/test_sensors.cpp` and
`test_m2_components.cpp`, restated here: each bound comes from the spec row (exact counts, exact binary positions,
closed-form switching steps), never from a measured output."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest

from mechsim import _core as core
from mechsim.library.slow_path import IncrementalEncoder, LimitSwitch, LoadCell
from mechsim.record.compare import archives_identical
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

COUNTERPARTS: dict[str, Callable[[str, dict[str, Any]], Any]] = {
    "limit_switch": LimitSwitch,
    "incremental_encoder": IncrementalEncoder,
    "load_cell": LoadCell,
}
RESOLUTION = 2.0 * math.pi / 2400.0
TICK_STEP = 1.0 / 1024.0
G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
SLOW_TYPES = "limit_switch,linear_encoder,load_cell"


@pytest.fixture(params=["cpp", "python"])
def make(request: pytest.FixtureRequest) -> Callable[[str, str, dict[str, Any]], Any]:
    def build(type_name: str, instance: str, params: dict[str, Any]) -> Any:
        if request.param == "cpp":
            return core.make_signal_component(type_name, instance, params)
        return COUNTERPARTS[type_name](instance, params)

    return build


def both(type_name: str, instance: str, params: dict[str, Any]) -> tuple[Any, Any]:
    return core.make_signal_component(type_name, instance, params), COUNTERPARTS[type_name](instance, params)


def body(angle: float, x: float, y: float = 0.0) -> Any:
    state = core.BodyState()
    state.position = [x, y, 0.0]
    state.orientation = [math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0)]
    return state


def state_at(angle: float, x: float, load: float = 0.0, force: Sequence[float] = (0.0, 0.0, 0.0)) -> Any:
    """One body turned by `angle` about z at `x` along x; one joint with generalized force `load` and reaction
    `force`; one payload with weld force `force`."""
    state = core.PhysicsOutputs()
    state.bodies = [body(angle, x)]
    joint = core.JointForce()
    joint.generalized_force = [load]
    wrench = core.Wrench()
    wrench.force = list(force)
    joint.reaction = wrench
    state.joints = [joint]
    payload = core.PayloadState()
    payload.force = list(force)
    state.payloads = [payload]
    return state


def injection(mode: Any, start: int, end: int, noise: float = 0.0, level: float = 0.0) -> Any:
    fault = core.FailureInjection()
    fault.mode = mode
    fault.start = core.SimTime(start)
    fault.end = core.SimTime(end)
    fault.noise_magnitude = noise
    fault.forced_level = level
    return fault


class Stepper:
    """Drives one component as the layer does, through the C++ interface (`signal_component_tick`)."""

    def __init__(self, component: Any, seed: int = 7) -> None:
        self.component = component
        self.notes: list[str] = []
        self._tick = 0
        component.start(core.ComponentClock(core.Rate(1000), core.Duration(1), seed))

    def step(self, state: Any) -> list[float]:
        self.component.begin_tick(core.SimTime(self._tick))
        self._tick += 1
        out = list(core.signal_component_tick(self.component, state, []))
        self.notes.extend(self.component.take_notes())
        return out


def linear() -> Any:
    return core.JointCoordinate(core.CoordinateKind.linear, 0, None, [1.0, 0.0, 0.0])


def angular() -> Any:
    return core.JointCoordinate(core.CoordinateKind.angular, 0, None, [0.0, 0.0, 1.0])


def cell(**extra: Any) -> dict[str, Any]:
    params: dict[str, Any] = {
        "capacity": 49.05,
        "sensitivity": 2e-3,
        "excitation_voltage": 5.0,
        "overload_limit": 73.575,
    }
    params.update(extra)
    return params


# ===== Limit switch (SIG-001, SIG-006 to SIG-010, SIG-036) ===================


@pytest.mark.req("SIG-030", "SIG-009")
def test_limit_switch_actuates_at_its_position_and_releases_past_the_hysteresis(make: Any) -> None:
    # Positions are multiples of 1/1024 m, so every comparison is exact: x_k = 0.5 - (10 - k) / 1024 reaches 0.5 at
    # k = 10; with hysteresis 4/1024 it stays actuated down to 0.5 - 4/1024 and releases at 0.5 - 5/1024.
    run = Stepper(
        make("limit_switch", "x_max_switch", {"coordinate": linear(), "position": 0.5, "hysteresis": 4.0 * TICK_STEP})
    )
    for k in range(10):
        assert run.step(state_at(0.0, 0.5 - (10 - k) * TICK_STEP)) == [0.0]
    assert run.step(state_at(0.0, 0.5)) == [1.0]
    for k in range(1, 5):
        assert run.step(state_at(0.0, 0.5 - k * TICK_STEP)) == [1.0]
    assert run.step(state_at(0.0, 0.5 - 5.0 * TICK_STEP)) == [0.0]
    home = Stepper(
        make(
            "limit_switch",
            "x_min_switch",
            {"coordinate": linear(), "position": 0.5, "actuate_above": False, "normally_open": False},
        )
    )
    assert home.step(state_at(0.0, 0.75)) == [1.0]
    assert home.step(state_at(0.0, 0.5)) == [0.0]


@pytest.mark.req("SIG-030", "SIG-001")
def test_limit_switch_quantizes_before_the_threshold(make: Any) -> None:
    # floor(0.49 / 0.25) * 0.25 = 0.25 < 0.5: open; 0.5 quantizes to itself: actuated.
    run = Stepper(make("limit_switch", "s", {"coordinate": linear(), "position": 0.5, "resolution": 0.25}))
    assert run.step(state_at(0.0, 0.49)) == [0.0]
    assert run.step(state_at(0.0, 0.5)) == [1.0]


@pytest.mark.req("SIG-030", "SIG-010")
def test_debounce_delays_a_change_by_ceil_debounce_over_period(make: Any) -> None:
    # 5 ms at 1 kHz: N = 5; a change first sampled at i appears at sample i + N.
    run = Stepper(make("limit_switch", "s", {"coordinate": linear(), "position": 0.5, "debounce_time": 0.005}))
    assert run.step(state_at(0.0, 0.25)) == [0.0]
    for _ in range(5):
        assert run.step(state_at(0.0, 0.75)) == [0.0]
    assert run.step(state_at(0.0, 0.75)) == [1.0]


@pytest.mark.req("SIG-030", "SIG-006", "SIG-008", "SIG-036")
def test_limit_switch_stuck_dropped_and_forced_hold_for_the_window_only(make: Any) -> None:
    params = {"coordinate": linear(), "position": 0.5}
    stuck = make("limit_switch", "s", params)
    stuck.inject(injection(core.FailureMode.stuck, 1, 3))
    run = Stepper(stuck)
    assert [run.step(state_at(0.0, x))[0] for x in (0.0, 1.0, 1.0, 1.0)] == [0.0, 0.0, 0.0, 1.0]
    dropped = make("limit_switch", "s", params)
    dropped.inject(injection(core.FailureMode.dropped, 1, 2))
    run = Stepper(dropped)
    assert [run.step(state_at(0.0, x))[0] for x in (1.0, 0.0, 0.0)] == [1.0, 1.0, 0.0]
    forced = make("limit_switch", "s", params)
    forced.inject(injection(core.FailureMode.forced_level, 1, 2, level=1.0))
    run = Stepper(forced)
    assert [run.step(state_at(0.0, 0.0))[0] for _ in range(3)] == [0.0, 1.0, 0.0]
    with pytest.raises(ValueError):  # noqa: PT011 - the C++ side raises invalid_argument, a bare ValueError
        forced.inject(injection(core.FailureMode.forced_level, 1, 2, level=0.5))
    with pytest.raises(ValueError):  # noqa: PT011
        forced.inject(injection(core.FailureMode.stall, 1, 2))


@pytest.mark.req("SIG-030", "SIG-006")
def test_overlapping_fault_windows_are_refused_at_start_adjacent_ones_are_not(make: Any) -> None:
    params = {"coordinate": linear(), "position": 0.5}
    overlapping = make("limit_switch", "s", params)
    overlapping.inject(injection(core.FailureMode.stuck, 0, 5))
    overlapping.inject(injection(core.FailureMode.dropped, 4, 8))
    with pytest.raises(ValueError, match=r"overlapping windows, \[0, 5\) and \[4, 8\)"):
        Stepper(overlapping)
    adjacent = make("limit_switch", "s", params)
    adjacent.inject(injection(core.FailureMode.stuck, 0, 5))
    adjacent.inject(injection(core.FailureMode.dropped, 5, 8))
    Stepper(adjacent)


# ===== Encoder (SIG-001, SIG-011) ===========================================


@pytest.mark.req("SIG-030", "SIG-011", "SIG-001")
def test_encoder_counts_whole_counts_only(make: Any) -> None:
    # 10.7 counts from n = 0: floor(11.2) - floor(0.5) = 11; the fractional 0.2 count is not reported.
    run = Stepper(make("incremental_encoder", "x_encoder", {"coordinate": angular(), "resolution": RESOLUTION}))
    run.step(state_at(0.5 * RESOLUTION, 0.0))
    out = run.step(state_at(11.2 * RESOLUTION, 0.0))
    assert out[0] + out[1] == 11.0
    with pytest.raises(ValueError, match="resolution must be finite and positive"):
        make("incremental_encoder", "e", {"coordinate": angular()})
    with pytest.raises(ValueError, match="linear"):
        make("incremental_encoder", "e", {"coordinate": linear(), "resolution": RESOLUTION})
    with pytest.raises(ValueError, match="angular coordinate"):
        make("incremental_encoder", "e", {"coordinate": angular(), "resolution": 1e-5, "linear": True})


@pytest.mark.req("SIG-030", "SIG-006", "SIG-008")
@pytest.mark.parametrize("mode", ["stuck", "dropped"])
def test_encoder_stuck_and_dropped_lose_the_window_s_counts(make: Any, mode: str) -> None:
    # One turn over 1000 ticks is 2400 counts; a window over ticks 1 to 100 delivers no edges while the count
    # position moves on: floor(0.5 + 240) - floor(0.5) = 240 counts are lost, 2160 delivered.
    encoder = make("incremental_encoder", "e", {"coordinate": angular(), "resolution": RESOLUTION})
    encoder.inject(injection(getattr(core.FailureMode, mode), 1, 101))
    run = Stepper(encoder)
    start = 0.5 * RESOLUTION
    run.step(state_at(start, 0.0))
    total = 0
    for k in range(1, 1001):
        out = run.step(state_at(start + 2.0 * math.pi * k / 1000, 0.0))
        if k <= 100:
            assert out == [0.0, 0.0]
        total += int(out[0] + out[1])
    assert total == 2400 - 240


@pytest.mark.req("SIG-030", "SIG-011")
def test_a_linear_encoder_counts_quadrature_edges_at_its_counts_per_metre(make: Any) -> None:
    # 60000 counts per metre: 0.1 m is 6000 counts; A and B edges split them evenly (an A edge from 2k to 2k + 1,
    # a B edge from 2k + 1 to 2k + 2). Positions are offset by half a count so no sample lies on an edge.
    resolution = 1.0 / 60000.0
    run = Stepper(make("incremental_encoder", "e", {"coordinate": linear(), "resolution": resolution, "linear": True}))
    run.step(state_at(0.0, 0.5 * resolution))
    a = 0.0
    b = 0.0
    for k in range(1, 101):
        out = run.step(state_at(0.0, (0.5 + 60.0 * k) * resolution))
        a += out[0]
        b += out[1]
    assert (a, b) == (3000.0, 3000.0)


@pytest.mark.req("SIG-030", "SIG-001")
@pytest.mark.parametrize(
    ("force", "held"),
    [(0.25, 0.5), (-0.25, -0.5), (1.25, 1.5), (-1.25, -1.5), (0.75, 1.0), (-0.75, -1.0)],
)
def test_load_cell_rounds_exact_halves_away_from_zero(make: Any, force: float, held: float) -> None:
    # Resolution 0.5 N: F / res is exactly k + 1/2 (0.5, 1.5, 2.5 and their negatives, all binary-exact), and the
    # sig.md note "Operation order, both paths" rounds halves away from zero (C `round`): 0.5 -> 1, 2.5 -> 3,
    # 1.5 -> 2, with the sign kept. Round-half-even would give 0, 2 and 2: the first two cases tell them apart.
    run = Stepper(make("load_cell", "cell", cell(joint=0, resolution=0.5)))
    full_scale = 2e-3 * 5.0
    assert run.step(state_at(0.0, 0.0, load=force)) == [full_scale * (held / 49.05)]


@pytest.mark.req("SIG-030", "SIG-002", "SIG-005")
def test_part_noise_at_zero_force_is_the_draw_scaled_by_sigma_alone(make: Any) -> None:
    # At 0 N the sample is 0 + sigma g_k exactly, so any change of sigma, even by one unit in the last place, shows.
    sigma = 0.5
    seed = 99
    run = Stepper(make("load_cell", "cell", cell(joint=0, noise=sigma)), seed)
    stream = core.SignalRng(seed)
    for _ in range(50):
        force = 0.0 + sigma * stream.gaussian()
        ratio = force / 49.05
        assert run.step(state_at(0.0, 0.0, load=0.0)) == [(2e-3 * 5.0) * ratio + 0.0 * ratio * ratio * (2e-3 * 5.0)]


# ===== Sensor pipeline (SIG-002 to SIG-005) ==================================


@pytest.mark.req("SIG-030", "SIG-003", "SIG-004")
def test_delay_and_sample_rate_shift_and_hold_the_counts(make: Any) -> None:
    # x_k = k counts (+ half a count). Delay 3.5 ms rounds up to D = 4 periods: edges at k are those of k - 4.
    # 250 Hz on a 1 kHz layer samples every 4th step: the edges gather at the sample steps.
    late = Stepper(
        make("incremental_encoder", "e", {"coordinate": angular(), "resolution": RESOLUTION, "delay": 0.0035})
    )
    out = [sum(late.step(state_at((k + 0.5) * RESOLUTION, 0.0))) for k in range(12)]
    assert out == [0.0] * 5 + [1.0] * 7
    slow = Stepper(
        make("incremental_encoder", "e", {"coordinate": angular(), "resolution": RESOLUTION, "sample_rate": 250.0})
    )
    held = [sum(slow.step(state_at((k + 0.5) * RESOLUTION, 0.0))) for k in range(12)]
    assert held == [0.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0]
    with pytest.raises(ValueError, match="exceeds the signal layer rate"):
        Stepper(
            make("incremental_encoder", "e", {"coordinate": angular(), "resolution": RESOLUTION, "sample_rate": 2000.0})
        )


@pytest.mark.req("SIG-030", "SIG-002", "SIG-005")
def test_part_noise_is_one_draw_of_the_child_generator_per_sample(make: Any) -> None:
    # A load cell at a constant 10 N with noise sigma: sample k is 10 + sigma g_k, g_k the k-th gaussian of
    # SignalRng(seed), the stream SIG-005 gives the instance; no resolution, so V = S E F / C exactly.
    sigma = 0.5
    seed = 1234
    run = Stepper(make("load_cell", "cell", cell(joint=0, noise=sigma)), seed)
    stream = core.SignalRng(seed)
    for _ in range(50):
        force = 10.0 + sigma * stream.gaussian()
        ratio = force / 49.05
        expected = (2e-3 * 5.0) * ratio + 0.0 * ratio * ratio * (2e-3 * 5.0)
        assert run.step(state_at(0.0, 0.0, load=10.0)) == [expected]


# ===== Load cell (SIG-014 source, LIB-019) ===================================


@pytest.mark.req("SIG-030", "SIG-001")
def test_load_cell_rounds_to_resolution_and_saturates_once_noted(make: Any) -> None:
    # 19.62 N on a 0.01 N step stays 19.62; past +-73.575 N it is held at the limit with one approximation line.
    run = Stepper(make("load_cell", "cell", cell(joint=0, resolution=0.01)))
    full_scale = 2e-3 * 5.0
    assert run.step(state_at(0.0, 0.0, load=19.62)) == [full_scale * ((0.01 * round(19.62 / 0.01)) / 49.05)]
    assert run.step(state_at(0.0, 0.0, load=-100.0)) == [full_scale * (-73.575 / 49.05)]
    assert run.step(state_at(0.0, 0.0, load=200.0)) == [full_scale * (73.575 / 49.05)]
    assert len(run.notes) == 1
    assert "saturated at its overload limit 73.575000 N (first at layer step 1)" in run.notes[0]


@pytest.mark.req("SIG-030")
def test_load_cell_nonlinear_tier_and_its_targets(make: Any) -> None:
    # V = S E F / C + nonlinearity (F / C)^2 S E; payload and reaction read |force| = 5 N of (3, 4, 0) N.
    full_scale = 2e-3 * 5.0
    ratio = 5.0 / 49.05
    expected = (full_scale * ratio) + (0.5 * ratio * ratio * full_scale)
    for target in ("payload", "joint_reaction"):
        run = Stepper(make("load_cell", "cell", cell(nonlinearity=0.5, **{target: 0})))
        assert run.step(state_at(0.0, 0.0, force=(3.0, 4.0, 0.0))) == [expected]
    nothing = Stepper(make("load_cell", "cell", cell()))
    assert nothing.step(state_at(0.0, 0.0, load=9.0)) == [0.0]
    with pytest.raises(ValueError, match="at most one"):
        make("load_cell", "cell", cell(joint=0, payload=0))
    with pytest.raises(ValueError, match="nonlinearity must be at most 1"):
        make("load_cell", "cell", cell(nonlinearity=1.5))
    with pytest.raises(ValueError, match="has no parameter 'gain'"):
        make("load_cell", "cell", cell(gain=2.0))
    analog = make("load_cell", "cell", cell())
    with pytest.raises(ValueError, match="is analog"):
        analog.inject(injection(core.FailureMode.forced_level, 0, 2, level=1.0))
    far = Stepper(make("load_cell", "cell", cell(payload=3)))
    with pytest.raises(RuntimeError, match="payload index 3 is outside the published state"):
        far.step(state_at(0.0, 0.0))


# ===== Bit for bit on long trajectories ======================================


def _trajectory(k: int) -> Any:
    angle = 3.0 * math.sin(0.01 * k) + 0.002 * k
    x = 0.6 * math.sin(0.013 * k)
    load = 80.0 * math.sin(0.007 * k)
    force = (40.0 * math.sin(0.011 * k), 60.0 * math.cos(0.005 * k), 1.0)
    state = state_at(angle, x, load, force)
    reference = body(0.3 * math.sin(0.02 * k), 0.1, 0.2 * math.cos(0.003 * k))
    state.bodies = [state.bodies[0], reference]
    return state


FAULTS = (
    ("noisy", 100, 200, 0.1, 0.0),
    ("stuck", 300, 350, 0.0, 0.0),
    ("dropped", 400, 420, 0.0, 0.0),
    ("forced_level", 500, 510, 0.0, 1.0),
)
ANALOG_FAULTS = FAULTS[:3]
DIFFERENTIAL = (
    (
        "limit_switch",
        {
            "coordinate": linear(),
            "position": 0.1,
            "hysteresis": 0.05,
            "resolution": 0.001,
            "debounce_time": 0.003,
            "noise": 0.02,
            "delay": 0.0025,
            "sample_rate": 400.0,
        },
        FAULTS,
    ),
    (
        "limit_switch",
        {
            "coordinate": core.JointCoordinate(core.CoordinateKind.linear, 0, 1, [0.3, 1.0, 0.2]),
            "position": -0.05,
            "actuate_above": False,
            "normally_open": False,
            "noise": 0.01,
        },
        FAULTS,
    ),
    (
        "incremental_encoder",
        {
            "coordinate": angular(),
            "resolution": RESOLUTION,
            "noise": 0.001,
            "delay": 0.002,
            "sample_rate": 500.0,
            "reversed": True,
        },
        (*FAULTS[:3], ("forced_level", 500, 510, 0.0, 3.0)),
    ),
    (
        "incremental_encoder",
        {
            "coordinate": core.JointCoordinate(core.CoordinateKind.angular, 0, 1, [0.1, 0.2, 1.0]),
            "resolution": RESOLUTION,
            "noise": 0.0005,
        },
        FAULTS[:1],
    ),
    (
        "incremental_encoder",
        {"coordinate": linear(), "resolution": 1.0 / 60000.0, "linear": True, "noise": 1e-5, "delay": 0.001},
        FAULTS[:3],
    ),
    ("load_cell", cell(payload=0, resolution=0.01, noise=0.05, nonlinearity=0.02, delay=0.003), ANALOG_FAULTS),
    ("load_cell", cell(joint=0, resolution=0.003, noise=0.5, sample_rate=80.0), ANALOG_FAULTS),
    ("load_cell", cell(joint_reaction=0, overload_limit=50.0), ANALOG_FAULTS),
)


@pytest.mark.req("SIG-030", "SIG-005")
@pytest.mark.parametrize(("type_name", "params", "faults"), DIFFERENTIAL)
def test_both_paths_agree_bit_for_bit_with_noise_delay_rate_and_faults(
    type_name: str, params: dict[str, Any], faults: Sequence[tuple[str, int, int, float, float]]
) -> None:
    # Same seed, same states, same faults: every output and note identical to the bit (`float.hex`), 1000 ticks.
    cpp, python = both(type_name, "probe", params)
    for component in (cpp, python):
        for mode, start, end, noise, level in faults:
            component.inject(injection(getattr(core.FailureMode, mode), start, end, noise, level))
    seed = core.derive_child_seed(42, "probe")
    runs = (Stepper(cpp, seed), Stepper(python, seed))
    for k in range(1000):
        state = _trajectory(k)
        outputs = [[value.hex() for value in run.step(state)] for run in runs]
        assert outputs[0] == outputs[1], f"tick {k}"
    assert runs[0].notes == runs[1].notes
    assert cpp.outputs() == python.outputs()
    assert cpp.inputs() == python.inputs()
    assert cpp.instance_name() == python.instance_name()


# ===== A full G1 run on the slow path (SIG-030, LIB-009, invariant 4) =========


def _datasets(path: Path) -> dict[str, bytes]:
    found: dict[str, bytes] = {}

    def visit(name: str, item: Any) -> None:
        if isinstance(item, h5py.Dataset):
            found[name] = np.asarray(item[()]).tobytes()

    with h5py.File(path, "r") as file:
        file.visititems(visit)
    return found


def _root_attributes(path: Path) -> dict[str, Any]:
    with h5py.File(path, "r") as file:
        return {key: file.attrs[key] for key in file.attrs}


@pytest.mark.req("SIG-030", "LIB-009")
def test_g1_on_the_slow_path_archives_the_same_data_sets_bit_for_bit(tmp_path: Path) -> None:
    services = core_services()
    default = run_case(G1, services, None, tmp_path / "default")
    slow = run_case(G1, services, {"signals.slow_path": SLOW_TYPES}, tmp_path / "slow")
    again = run_case(G1, services, {"signals.slow_path": "load_cell,limit_switch,linear_encoder"}, tmp_path / "again")
    for result in (default, slow, again):
        assert result.report is not None
        assert not result.report.errored, result.report.error
        assert result.archive is not None
    assert default.archive is not None
    assert slow.archive is not None
    assert again.archive is not None
    plain = _datasets(default.archive)
    python = _datasets(slow.archive)
    assert sorted(plain) == sorted(python)
    differing = [name for name in plain if plain[name] != python[name]]
    # Every data set is identical; three root attributes differ: `signals_slow_path` (the identity), `meta_notes` (the
    # report's notes, which gain the slow-path line) and `meta_notes_plain`, their plain texts in the same order.
    assert differing == []
    attributes = _root_attributes(slow.archive)
    plain_attributes = _root_attributes(default.archive)
    changed = sorted(
        key
        for key in set(attributes) | set(plain_attributes)
        if key not in attributes or key not in plain_attributes or str(attributes[key]) != str(plain_attributes[key])
    )
    assert changed == ["meta_notes", "meta_notes_plain", "signals_slow_path"]
    assert str(attributes["signals_slow_path"]) == SLOW_TYPES
    assert slow.report is not None
    lines = [line for line in slow.report.notes if line.startswith("slow path:")]
    assert len(lines) == 1
    assert "load_cell (load_cell, 6 per step)" in lines[0]
    assert "x_encoder (linear_encoder, 6 per step)" in lines[0]
    assert "x_min_switch (limit_switch, 6 per step)" in lines[0]
    assert default.report is not None
    assert not any(line.startswith("slow path:") for line in default.report.notes)
    # Oracle 5, invariant 4: the slow-path run twice gives identical archives; the second names the same set in
    # another order, which is the same recorded (sorted) list and so the same identity.
    assert archives_identical(slow.archive, again.archive).content_identical


NOISY = {
    "instance:x_encoder.noise": "0.02 mm",
    "instance:x_encoder.delay": "2 ms",
    "instance:x_min_switch.noise": "0.05 mm",
    "instance:x_min_switch.delay": "1 ms",
    "instance:load_cell.noise": "0.05 N",
    "instance:load_cell.delay": "3 ms",
}


@pytest.mark.req("SIG-030", "SIG-002", "SIG-003", "SIG-005", "LIB-009", "BLD-035", "REC-028")
def test_g1_with_sensor_noise_and_delay_archives_the_same_data_sets_on_both_paths(tmp_path: Path) -> None:
    """G1's parts have noise 0 and delay 0, so the plain G1 comparison never draws from the seeded stream nor fills
    a delay line; here an encoder, a switch and the load cell get both through `--set` on their parameters.

    Where the noise must show (M4-K3c): the encoder's sigma 0.02 mm is 1.2 of its 16.7 micrometre counts, so its
    quadrature level `x_encoder.channel_a` cannot stay as in the quiet run; the load cell reaches the firmware only
    on the HX711 frame channel, recorded through the digest of the pin inputs (`frame_value`, REC-028), so a run
    with noise on the load cell alone changes that digest. The switch sits 0.1 m from its trigger in G1, beyond any
    0.05 mm draw, so no level of it can show its noise; its draws are covered by the both-path equality alone."""
    services = core_services()
    default = run_case(G1, services, NOISY, tmp_path / "default")
    slow = run_case(G1, services, {**NOISY, "signals.slow_path": SLOW_TYPES}, tmp_path / "slow")
    for result in (default, slow):
        assert result.report is not None
        assert not result.report.errored, result.report.error
        assert result.archive is not None
    assert default.archive is not None
    assert slow.archive is not None
    plain = _datasets(default.archive)
    python = _datasets(slow.archive)
    assert sorted(plain) == sorted(python)
    assert [name for name in plain if plain[name] != python[name]] == []
    quiet = run_case(G1, services, None, tmp_path / "quiet")
    assert quiet.archive is not None
    silent = _datasets(quiet.archive)
    assert silent["signals/pins/x_encoder.channel_a"] != plain["signals/pins/x_encoder.channel_a"]
    cell_only = {name: value for name, value in NOISY.items() if name.startswith("instance:load_cell.")}
    cell = run_case(G1, services, cell_only, tmp_path / "cell")
    assert cell.report is not None
    assert not cell.report.errored, cell.report.error
    assert cell.archive is not None
    weighed = _datasets(cell.archive)
    assert weighed["coupling/digest/signals.pin_inputs"] != silent["coupling/digest/signals.pin_inputs"]
