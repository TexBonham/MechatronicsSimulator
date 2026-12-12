"""The Python slow path (ADR 0005, R-09): a user type with only `plugin.python` runs through `CoreDriver` with no
build step (LIB-009), plugin errors name type, module path and cause before any step, a Python party steps exactly
as a C++ party does (KER-019), and a Python component reaches what a C++ one does through the binding (SIG-030)."""

from __future__ import annotations

import json
import math
import textwrap
from dataclasses import replace
from fractions import Fraction
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim import _core as core
from mechsim.cli import main
from mechsim.library.plugin import (
    LAYER_CALLS,
    PluginError,
    check_slow_path,
    import_plugin,
    python_calls,
    resolve_signal_plugin,
    signal_component_class,
)
from mechsim.library.registry import CATALOG_DIR, default_registry, load_registry
from mechsim.library.slow_path import LoadCell
from mechsim.testing.core_driver import CoreDriver, DriverError, core_builder, slow_path_line
from mechsim.testing.driver import EndSpec, RunConfig
from mechsim.testing.runner import RunnerError, prepare
from mechsim.testing.schema import ROOT

# ===== LIB-009: a user type in its own package, no compilation ================

PACKAGE = "slowpath_user_types"
COMPONENTS = textwrap.dedent(
    """
    from mechsim.library.slow_path import SlowPathComponent


    class Ramp(SlowPathComponent):
        def __init__(self, instance, params):
            super().__init__(instance, [], ["out"], [])
            self.slope = params["slope"]
            self.peak = params["peak_time"]

        def sample(self, state):
            t = self._now * self.period_seconds()
            if t > self.peak:
                t = 2.0 * self.peak - t
            self._output_values = [self.slope * t]

        def latch_outputs(self):
            return None


    class Threshold(SlowPathComponent):
        def __init__(self, instance, params):
            super().__init__(instance, ["in"], ["out"], [])
            self.rise = params["threshold"] + params["hysteresis"] / 2.0
            self.fall = params["threshold"] - params["hysteresis"] / 2.0
            self.level = 0.0

        def sample(self, state):
            return None

        def latch_outputs(self):
            if self._input_values[0] > self.rise:
                self.level = 1.0
            elif self._input_values[0] < self.fall:
                self.level = 0.0
            self._output_values = [self.level]


    class NotAComponent:
        pass


    class Incomplete(SlowPathComponent):
        def __init__(self, instance, params):
            super().__init__(instance, [], ["out"], [])
    """
)


def _sensor_type(name: str, plugin: str, pins: list[dict[str, str]], extra: list[dict[str, str]]) -> dict[str, Any]:
    return {
        "name": name,
        "version": "1.0.0",
        "category": "sensor",
        "parameters": [
            {"name": "mass", "dimension": "[mass]", "minimum": "0 kg"},
            {"name": "resolution", "dimension": "[length]", "default": "0 m"},
            {"name": "noise", "dimension": "[length]", "default": "0 m"},
            {"name": "delay", "dimension": "[time]", "default": "0 s"},
            {"name": "sample_rate", "dimension": "1 / [time]", "default": "1 kHz"},
            *extra,
        ],
        "tiers": [
            {
                "name": "ideal",
                "parameters": ["mass", "resolution", "noise", "delay", "sample_rate", *[p["name"] for p in extra]],
            }
        ],
        "mechanical": {
            "mass": {"source": "parameter", "parameter": "mass"},
            "mounts": [{"name": "body", "kind": "bolt_pattern", "offset": ["0 mm", "0 mm", "0 mm"]}],
        },
        "electrical": {"pins": pins},
        "ratings": {"absolute_maximums": []},
        "thermal": {"held_constant": True, "temperature": "298.15 K"},
        "failure_modes": ["stuck"],
        "plugin": {"python": plugin},
    }


def _user_catalog(folder: Path, ramp_plugin: str, threshold_plugin: str) -> Path:
    catalog = folder / "catalog"
    catalog.mkdir(parents=True, exist_ok=True)
    out = [{"name": "out", "direction": "output", "signal_kind": "analog"}]
    into = [{"name": "in", "direction": "input", "signal_kind": "analog"}, *out]
    data = {
        "types": [
            _sensor_type(
                "test_ramp",
                ramp_plugin,
                out,
                [
                    {"name": "slope", "dimension": "[length] / [time]"},
                    {"name": "peak_time", "dimension": "[time]"},
                ],
            ),
            _sensor_type(
                "test_threshold",
                threshold_plugin,
                into,
                [
                    {"name": "threshold", "dimension": "[length]"},
                    {"name": "hysteresis", "dimension": "[length]"},
                ],
            ),
        ],
        "parts": [
            {
                "name": "ramp_1",
                "type": "test_ramp",
                "tier": "ideal",
                "values": {"mass": "0 kg", "slope": "1 m/s", "peak_time": "0.5 s"},
            },
            {
                "name": "threshold_1",
                "type": "test_threshold",
                "tier": "ideal",
                "values": {"mass": "0 kg", "threshold": "0.3005 m", "hysteresis": "0.1 m"},
            },
        ],
    }
    (catalog / "user.yaml").write_text(json.dumps(data), encoding="utf-8")
    return catalog


@pytest.fixture
def user_package(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    package = tmp_path / "site" / PACKAGE
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("", encoding="utf-8")
    (package / "components.py").write_text(COMPONENTS, encoding="utf-8")
    (package / "broken.py").write_text("raise RuntimeError('cannot load')\n", encoding="utf-8")
    monkeypatch.syspath_prepend(str(tmp_path / "site"))
    return tmp_path


def _design(folder: Path) -> Path:
    """The shipped gantry (it has the firmware and chip that record a bound signal) with the ramp and the switch
    added; the switch's output takes the load amplifier's ADC pin, which this test does not read."""
    data = YAML(typ="safe").load((ROOT / "designs" / "gantry" / "design.yaml").read_text(encoding="utf-8"))
    senses = {"joint": "x_axis"}
    mount = [{"mount": "body", "body": "rail_x"}]
    for component in data["components"]:
        if component["name"] == "load_amp":
            component.pop("signals")
    data["components"] += [
        {"name": "ramp", "type": "test_ramp", "part": "ramp_1", "mechanical": mount, "senses": senses},
        {
            "name": "switch",
            "type": "test_threshold",
            "part": "threshold_1",
            "mechanical": mount,
            "senses": senses,
            "signals": [{"name": "switch.out", "pin": "out", "direction": "emits"}],
        },
    ]
    data["wiring"].append({"source": "ramp.out", "destination": "switch.in"})
    for binding in data["pin_bindings"]:
        if binding["signal"] == "load_amp.out":
            binding["signal"] = "switch.out"
    design = folder / "designs" / "gantry" / "design.yaml"
    design.parent.mkdir(parents=True)
    design.write_text(json.dumps(data), encoding="utf-8")
    case = YAML(typ="safe").load((ROOT / "test_cases" / "gantry" / "G1.yaml").read_text(encoding="utf-8"))
    case["end"] = {"at": "1 s", "max_duration": "1 s"}
    path = folder / "cases" / "G1.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(case), encoding="utf-8")
    return path


TICKS = 1000
CONFIG = RunConfig(Fraction(1000), Fraction(1000), Fraction(1000), 1, (), "native")


def _run(folder: Path, registry: Any, config: RunConfig = CONFIG) -> CoreDriver:
    prepared = prepare(_design(folder), None, folder / "designs", None, registry)
    driver = CoreDriver(registry=registry)
    driver.load(core_builder(prepared.design, registry=registry), prepared.case)
    driver.configure(config)
    driver.set_initial_state(prepared.case.initial_state)
    driver.report = driver.run(EndSpec(max_tick=TICKS, at_tick=TICKS))  # type: ignore[attr-defined]
    return driver


@pytest.mark.req("LIB-009")
def test_a_python_only_type_runs_through_core_driver_with_closed_form_switching(user_package: Path) -> None:
    # The ramp is x_k = r t_k with t_k = k h (h = 1 ms, r = 1 m/s) up to the peak at 0.5 s, then r (1 s - t_k).
    # The switch rises when x > T + h_s / 2 = 0.3505 m and falls when x < T - h_s / 2 = 0.2505 m. Both thresholds lie
    # half a millimetre off the 1 mm sample grid, so rounding of k h cannot move a crossing: the rise is the first k
    # with k h > 0.3505, k = 351; the fall the first k with 1 - k h < 0.2505, k = 750. Held 1 from 351 to 749.
    plugin = f"{PACKAGE}.components"
    registry = load_registry(CATALOG_DIR, _user_catalog(user_package, f"{plugin}:Ramp", f"{plugin}:Threshold"))
    driver = _run(user_package, registry)
    report = driver.report  # type: ignore[attr-defined]
    assert not report.errored, report.error
    switch = driver.recording().series("signal:switch.out").values
    assert len(switch) == TICKS
    h = 0.001
    rise = math.floor(0.3505 / h) + 1
    fall = math.floor((1.0 - 0.2505) / h) + 1
    assert (rise, fall) == (351, 750)
    assert list(switch) == [1.0 if rise <= k < fall else 0.0 for k in range(len(switch))]
    # Calls into Python per layer step: SlowPathComponent defines begin_tick, set_inputs, take_notes and
    # output_values, Ramp and Threshold sample and latch_outputs: 6; joint_drives is left to the C++ interface. The
    # layer runs at the physics rate, equal to the base rate here, so it steps once per tick: 2 x 6 x 1000 calls.
    assert driver.slow_path == [("ramp", "test_ramp", 6), ("switch", "test_threshold", 6)]
    line = slow_path_line(driver.slow_path, TICKS)
    assert line in report.notes
    assert "ramp (test_ramp, 6 per step), switch (test_threshold, 6 per step)" in line
    assert f"{6 * 2 * TICKS} calls into Python over {TICKS} layer steps" in line


@pytest.mark.req("LIB-009")
@pytest.mark.parametrize(
    ("ramp", "cause"),
    [
        ("no_such_package_xyz.mod:Ramp", "cannot import module 'no_such_package_xyz.mod': ModuleNotFoundError"),
        (f"{PACKAGE}.broken:Ramp", f"cannot import module '{PACKAGE}.broken': RuntimeError: cannot load"),
        (f"{PACKAGE}.components:Missing", f"module '{PACKAGE}.components' has no attribute 'Missing'"),
        (f"{PACKAGE}.components:NotAComponent", "not a SignalComponent subclass"),
        (f"{PACKAGE}.components:Incomplete", "lacks required method(s) sample, latch_outputs"),
    ],
)
def test_a_plugin_that_cannot_load_is_a_driver_error_naming_type_path_and_cause(
    user_package: Path, ramp: str, cause: str
) -> None:
    registry = load_registry(CATALOG_DIR, _user_catalog(user_package, ramp, f"{PACKAGE}.components:Threshold"))
    with pytest.raises(DriverError) as raised:
        _run(user_package, registry)
    assert f"type 'test_ramp': plugin.python '{ramp}'" in str(raised.value)
    assert cause in str(raised.value)
    with pytest.raises(PluginError, match="type 'test_ramp'"):
        signal_component_class("test_ramp", ramp, core.SignalComponent)


@pytest.mark.req("LIB-009")
def test_plugin_resolution_rule() -> None:
    registry = default_registry()
    switch = registry.component_type("limit_switch")
    assert resolve_signal_plugin(switch, (), core.SignalComponent).cpp == "limit_switch"
    slow = resolve_signal_plugin(switch, ("limit_switch",), core.SignalComponent)
    assert slow.cpp is None
    assert slow.path == "mechsim.library.slow_path:LimitSwitch"
    with pytest.raises(PluginError, match="not of the form"):
        import_plugin("t", "no_colon")
    used = [(name, registry.component_type(name).category) for name in ("limit_switch", "load_cell", "serial_imu")]
    with pytest.raises(PluginError, match="'hydraulic_ram' is not a component type"):
        check_slow_path(["hydraulic_ram"], registry, used)
    with pytest.raises(PluginError, match=r"type 'serial_imu' has no plugin\.python"):
        check_slow_path(["serial_imu"], registry, used)
    with pytest.raises(PluginError, match="type 'load_cell' is named more than once"):
        check_slow_path(["load_cell", "load_cell"], registry, used)
    with pytest.raises(PluginError, match="type 'linear_encoder' is the type of no signal-layer instance"):
        check_slow_path(["linear_encoder"], registry, used)
    with pytest.raises(PluginError, match="type 'load_cell' is the type of no signal-layer instance"):
        check_slow_path(["load_cell"], registry, [("load_cell", "transmission")])
    check_slow_path(["limit_switch", "load_cell"], registry, used)


@pytest.mark.req("LIB-009")
def test_python_calls_counts_the_layer_methods_a_class_defines_in_python() -> None:
    # The layer calls seven methods per step (LAYER_CALLS); one a class leaves to the C++ interface is answered in
    # C++. The shipped counterparts define six (no joint_drives); Probe below defines begin_tick, sample, set_inputs,
    # latch_outputs and output_values; a subclass adding joint_drives and take_notes defines all seven.
    assert len(LAYER_CALLS) == 7
    assert python_calls(LoadCell, core.SignalComponent) == 6
    assert python_calls(Probe, core.SignalComponent) == 5

    class Driving(Probe):
        def joint_drives(self) -> list[Any]:
            return []

        def take_notes(self) -> list[str]:
            return []

    assert python_calls(Driving, core.SignalComponent) == 7


@pytest.mark.req("LIB-009")
def test_a_slow_path_entry_without_a_python_class_fails_before_any_step(user_package: Path) -> None:
    plugin = f"{PACKAGE}.components"
    registry = load_registry(CATALOG_DIR, _user_catalog(user_package, f"{plugin}:Ramp", f"{plugin}:Threshold"))
    with pytest.raises(DriverError, match=r"type 'serial_imu' has no plugin\.python"):
        _run(
            user_package,
            registry,
            replace(CONFIG, signals_slow_path=("serial_imu",)),
        )


@pytest.mark.req("LIB-009")
def test_signals_slow_path_reaches_the_run_config_from_the_case_and_set() -> None:
    g1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
    assert prepare(g1).case.signals.slow_path == []
    chosen = prepare(g1, {"signals.slow_path": "limit_switch, load_cell"})
    assert chosen.case.signals.slow_path == ["limit_switch", "load_cell"]
    reordered = prepare(g1, {"signals.slow_path": "load_cell,limit_switch"})
    assert reordered.case.signals.slow_path == ["limit_switch", "load_cell"]


@pytest.mark.req("LIB-009")
@pytest.mark.parametrize(
    ("names", "message"),
    [
        ("hydraulic_ram", "signals.slow_path: 'hydraulic_ram' is not a component type"),
        ("serial_imu", r"signals.slow_path: type 'serial_imu' has no plugin\.python"),
        ("load_cell,load_cell", r"signals\.slow_path.*named more than once: load_cell"),
    ],
)
def test_a_bad_slow_path_name_is_a_validation_error_naming_field_and_type(names: str, message: str) -> None:
    g1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
    with pytest.raises(RunnerError, match=message):
        prepare(g1, {"signals.slow_path": names})


@pytest.mark.req("LIB-009")
def test_a_slow_path_name_that_selects_no_instance_is_a_validation_error() -> None:
    # P1's design has no load cell, so the name would select nothing.
    p1 = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
    with pytest.raises(RunnerError, match=r"signals\.slow_path: type 'load_cell' is the type of no signal-layer"):
        prepare(p1, {"signals.slow_path": "load_cell"})


@pytest.mark.req("LIB-009")
@pytest.mark.parametrize(
    ("argv", "message"),
    [
        (["run", "--dry"], "'hydraulic_ram' is not a component type"),
        (["validate"], "'hydraulic_ram' is not a component type"),
    ],
)
def test_dry_run_and_validate_refuse_a_bad_slow_path_name(
    argv: list[str], message: str, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    case = YAML(typ="safe").load((ROOT / "test_cases" / "gantry" / "G1.yaml").read_text(encoding="utf-8"))
    case["signals"] = {"slow_path": ["hydraulic_ram"]}
    case.pop("baseline", None)
    path = tmp_path / "G1.yaml"
    path.write_text(json.dumps(case), encoding="utf-8")
    code = main([*argv, str(path)])
    assert code != 0
    captured = capsys.readouterr()
    assert message in captured.out + captured.err
    assert "signals.slow_path" in captured.out + captured.err


@pytest.mark.req("LIB-009")
def test_set_slow_path_with_a_bad_name_fails_a_dry_run(capsys: pytest.CaptureFixture[str]) -> None:
    g1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
    code = main(["run", "--dry", "--set", "signals.slow_path=hydraulic_ram", str(g1)])
    assert code != 0
    captured = capsys.readouterr()
    assert "signals.slow_path: 'hydraulic_ram' is not a component type" in captured.out + captured.err


# ===== KER-019: a Python party steps as a C++ party ===========================


class Probe(core.SignalComponent):  # type: ignore[misc]
    """Logs each begin_tick of the C++ signal layer that holds it: the C++ party's own step times."""

    def __init__(self, log: list[Any], name: str, fail_at: int | None = None) -> None:
        super().__init__()
        self._log = log
        self._name = name
        self._fail_at = fail_at

    def instance_name(self) -> str:
        return "probe"

    def inputs(self) -> list[str]:
        return []

    def outputs(self) -> list[str]:
        return []

    def begin_tick(self, t: Any) -> None:
        if self._fail_at is not None and t.count() == self._fail_at:
            raise ValueError("boom")
        self._log.append((self._name, t.count()))

    def sample(self, state: Any) -> None:
        return None

    def set_inputs(self, values: list[float]) -> None:
        return None

    def latch_outputs(self) -> None:
        return None

    def output_values(self) -> list[float]:
        return []

    def inject(self, injection: Any) -> None:
        return None


class Stepping(core.Party):  # type: ignore[misc]
    def __init__(
        self,
        name: str,
        rate: Any,
        role: Any,
        log: list[Any],
        fail_at: int | None = None,
        published: tuple[str, ...] = (),
        error: Exception | None = None,
    ) -> None:
        super().__init__()
        self._error: Exception = ValueError("boom")
        if error is not None:
            self._error = error
        self._name = name
        self._rate = rate
        self._role = role
        self._log = log
        self._fail_at = fail_at
        self._published = list(published)

    def name(self) -> str:
        return self._name

    def nominal_rate(self) -> Any:
        return self._rate

    def role(self) -> Any:
        return self._role

    def published(self) -> list[str]:
        return self._published

    def consumed(self) -> list[str]:
        return []

    def start(self, base_rate: Any) -> None:
        return None

    def step(self, t: Any, dt: Any) -> None:
        if self._fail_at is not None and t.count() == self._fail_at:
            raise self._error
        self._log.append((self._name, t.count()))

    def on_fault(self, fault: Any) -> None:
        return None


def _layer(name: str, rate: Any, log: list[Any], fail_at: int | None = None) -> Any:
    config = core.SignalLayerConfig()
    config.name = name
    config.rate = rate
    layer = core.SignalLayer(config)
    layer.add_component(Probe(log, name, fail_at), core.Stage.sensor)
    return layer


def _kernel(log: list[Any]) -> Any:
    kernel = core.make_kernel(core.RunConfig())
    source = Stepping(
        "source", core.Rate(1000), core.PartyRole.physics, [], published=("physics.outputs", "controller.pin_outputs")
    )
    kernel.register_party(source)
    return kernel


@pytest.mark.req("KER-019")
def test_a_python_party_steps_at_the_same_ticks_and_order_as_a_cpp_party() -> None:
    # Base rate lcm(1000, 500, 200) = 1000 Hz; a party of rate r steps when t % (1000 / r) == 0 (the sync-point
    # rule), in registration order within a tick. The C++ layers and the Python parties of the same role and rate
    # must give the same sequence of (party, tick) over 1000 ticks.
    log: list[Any] = []
    kernel = _kernel(log)
    layer = _layer("layer_fast", core.Rate(500), log)
    role = layer.role()
    parties = [
        layer,
        Stepping("python_fast", core.Rate(500), role, log),
        _layer("layer_slow", core.Rate(200), log),
        Stepping("python_slow", core.Rate(200), role, log),
    ]
    for party in parties:
        kernel.register_party(party)
    report = kernel.run(core.EndCondition(core.Seconds(1000, 1000)), core.InMemoryRecorderSink())
    assert report.fault is None
    periods = (("layer_fast", 2), ("python_fast", 2), ("layer_slow", 5), ("python_slow", 5))
    expected = [(name, t) for t in range(1000) for name, period in periods if t % period == 0]
    assert log == expected
    for cpp, python in (("layer_fast", "python_fast"), ("layer_slow", "python_slow")):
        assert [t for name, t in log if name == cpp] == [t for name, t in log if name == python]


@pytest.mark.req("KER-019")
def test_a_python_party_fault_and_a_late_registration_are_handled_as_a_cpp_party_s() -> None:
    faults = []
    for party in (
        lambda log: _layer("layer", core.Rate(1000), log, fail_at=6),
        lambda log: Stepping("layer", core.Rate(1000), core.PartyRole.sensors, log, fail_at=6),
    ):
        log: list[Any] = []
        kernel = _kernel(log)
        kernel.register_party(party(log))
        report = kernel.run(core.EndCondition(core.Seconds(20, 1000)), core.InMemoryRecorderSink())
        assert report.outcome == core.RunOutcome.run_error
        faults.append((report.fault.party, report.fault.time.count(), report.fault.cause, report.end_time.count()))
        refusals = []
        for late in (
            _layer("late", core.Rate(1000), []),
            Stepping("late", core.Rate(1000), core.PartyRole.sensors, []),
        ):
            with pytest.raises(core.KernelConfigError) as raised:
                kernel.register_party(late)
            refusals.append(raised.value.cause)
        assert refusals[0] == refusals[1] == "party registered after the run started"
    assert faults[0] == faults[1] == ("layer", 6, "ValueError: boom", 6)


@pytest.mark.req("KER-019")
def test_a_python_party_fault_has_the_fields_of_a_fault_raised_in_cpp() -> None:
    # A C++ load cell reading payload 3 of a state with none throws in C++ at its first step (t = 0); a Python
    # party raising the same message at t = 0 ends the run with the same party, time and end. The cause of a C++
    # exception is its message; a Python exception's is prefixed with its type name.
    message = "load cell 'cell': payload index 3 is outside the published state"
    cell = core.make_signal_component(
        "load_cell",
        "cell",
        {"capacity": 49.05, "sensitivity": 2e-3, "excitation_voltage": 5.0, "overload_limit": 73.575, "payload": 3},
    )
    config = core.SignalLayerConfig()
    config.name = "layer"
    config.rate = core.Rate(1000)
    layer = core.SignalLayer(config)
    layer.add_component(cell, core.Stage.sensor)
    faults = []
    for party in (layer, Stepping("layer", core.Rate(1000), layer.role(), [], 0, error=RuntimeError(message))):
        kernel = _kernel([])
        kernel.register_party(party)
        report = kernel.run(core.EndCondition(core.Seconds(20, 1000)), core.InMemoryRecorderSink())
        assert report.outcome == core.RunOutcome.run_error
        faults.append((report.fault.party, report.fault.time.count(), report.fault.cause, report.end_time.count()))
    assert faults[0] == ("layer", 0, message, 0)
    assert faults[1] == ("layer", 0, f"RuntimeError: {message}", 0)


# ===== SIG-030: what the binding hands a Python component =====================


@pytest.mark.req("SIG-030", "SIG-005")
def test_signal_rng_is_the_built_ins_stream() -> None:
    # SplitMix64 from the seed: the first output for seed 0 is the published SplitMix64 value 0xE220A8397B1DCDAF.
    rng = core.SignalRng(0)
    assert rng.next() == 0xE220A8397B1DCDAF
    assert rng.state() == 0x9E3779B97F4A7C15
    a = core.SignalRng(99)
    b = core.SignalRng(99)
    assert [a.gaussian() for _ in range(10)] == [b.gaussian() for _ in range(10)]
    u = core.SignalRng(5).uniform()
    assert 0.0 <= u < 1.0


class Noting(core.SignalComponent):  # type: ignore[misc]
    """Raises one approximation line and asks for one joint drive, as a built-in can."""

    def __init__(self) -> None:
        super().__init__()
        self._noted = False

    def instance_name(self) -> str:
        return "noting"

    def inputs(self) -> list[str]:
        return []

    def outputs(self) -> list[str]:
        return []

    def sample(self, state: Any) -> None:
        return None

    def set_inputs(self, values: list[float]) -> None:
        return None

    def latch_outputs(self) -> None:
        return None

    def output_values(self) -> list[float]:
        return []

    def inject(self, injection: Any) -> None:
        return None

    def take_notes(self) -> list[str]:
        if self._noted:
            return []
        self._noted = True
        return ["noting held at its limit"]

    def joint_drives(self) -> list[Any]:
        drive = core.JointDrive()
        drive.joint = 0
        drive.rest = 0.25
        drive.stiffness = 10.0
        drive.damping = 1.0
        drive.enabled = True
        return [drive]


@pytest.mark.req("SIG-030")
def test_a_python_component_s_notes_and_joint_drives_reach_the_layer() -> None:
    layer = core.SignalLayer(core.SignalLayerConfig())
    layer.add_component(Noting(), core.Stage.sensor)
    kernel = _kernel([])
    kernel.register_party(layer)
    sink = core.InMemoryRecorderSink()
    report = kernel.run(core.EndCondition(core.Seconds(3, 1000)), sink)
    assert report.fault is None
    rows = sink.rows()
    events = [(event.source, event.kind, event.detail) for row in rows for event in row.events]
    assert events == [("noting", "approximation", "noting held at its limit")]
    drives = rows[-1].to_dict()["coupling"]["signals.physics_inputs"].joint_drives
    assert [(d.joint, d.rest, d.stiffness, d.damping, d.enabled) for d in drives] == [(0, 0.25, 10.0, 1.0, True)]
