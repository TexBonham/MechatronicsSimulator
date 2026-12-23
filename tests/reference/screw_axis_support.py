"""A one-axis fixture design from shipped catalog parts, and its runs with a scripted controller (LIB-021, brief M7-V6).

A 1 kg carriage on a frictionless prismatic joint `slide` along world x, x up: gravity is (-g, 0, 0), so the carriage's
weight pulls it down the axis. A stepper on the shaft joint `spin` drives it through a lead screw; the stepper's driver
sits on the motor rail, which the E-stop relay and the watchdog gate; a limit switch and a linear encoder sense the
slide and a UART link joins the operator to the controller. Every component is a shipped part, its values the
catalog's unless a test overrides one. `driven=False` leaves the motor, its driver and the screw out: the carriage
falls freely.

The run is the driver's own assembly: `core_wiring.signal_layer` on the build, the runner party that delivers E-stop
presses and operator commands, and the native physics. In place of firmware a party named as the controller publishes
the pin outputs a test scripts (`PinScript`), one control tick each; nothing else reaches the signal layer.

Row n (`time` n) holds the state after the step at tick n - 1, so an event of layer step k is first seen in row k + 1.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass
from fractions import Fraction
from typing import Any

from mechsim import _core as core
from mechsim.builder import BuildResult
from mechsim.library.registry import default_registry
from mechsim.physics.native.prepare import prepare_model
from mechsim.testing import core_wiring
from mechsim.testing.driver import ScheduledCommand, ScheduledFault
from tests.reference.gear_support import G, built

RATE = 1000
H = 1.0 / RATE
CARRIAGE = 1.0
MOTOR_RAIL = "motor_power"
LOGIC_RAIL = "logic"
MESSAGE = "move"

# The shipped part each instance of the fixture uses.
MOTOR_PART = "nema17_class_generic"
DRIVER_PART = "step_dir_driver_generic"
SCREW_PART = "tr8x8_generic"
SWITCH_PART = "microswitch_generic"
ENCODER_PART = "linear_encoder_generic"
SUPPLY_PART = "psu_24v_10a_generic"
RELAY_PART = "estop_relay_24v_generic"
WATCHDOG_PART = "watchdog_24v_generic"
LINK_PART = "uart_link_115200_generic"


def value(part: str, parameter: str) -> float:
    """A shipped part's value (SI), read through the registry."""
    found = default_registry().part(part).values[parameter]
    assert isinstance(found, float)
    return found


def _box(edge: float) -> dict[str, Any]:
    shape = {"shape": "box", "position": ["0 m", "0 m", "0 m"], "size": [f"{edge!r} m"] * 3}
    return {"kind": "primitives", "shapes": [shape]}


def _signals(name: str, pins: Sequence[tuple[str, str]]) -> list[dict[str, str]]:
    return [{"name": f"{name}.{pin}", "pin": pin, "direction": direction} for pin, direction in pins]


def _drive(microsteps: str | None) -> list[dict[str, Any]]:
    driver: dict[str, Any] = {
        "name": "driver",
        "type": "step_dir_driver",
        "part": DRIVER_PART,
        "signals": _signals("driver", [("step", "consumes"), ("dir", "consumes"), ("enable", "consumes")]),
    }
    if microsteps is not None:
        driver["overrides"] = {"microsteps": microsteps}
    return [
        {
            "name": "motor",
            "type": "stepper_behavioral",
            "part": MOTOR_PART,
            "mechanical": [{"mount": "face", "body": "carriage"}, {"mount": "shaft", "joint": "spin"}],
        },
        driver,
    ]


def axis_design(
    driven: bool = True,
    gravity: float = G,
    efficiency: str | None = None,
    microsteps: str | None = None,
    switch_position: str = "0.5 m",
    actuate_above: bool = True,
) -> dict[str, Any]:
    """The design document. `efficiency` overrides the screw's and `microsteps` the driver's; None keeps the part's."""
    screw: dict[str, Any] = {
        "name": "screw",
        "type": "lead_screw",
        "part": SCREW_PART,
        "mechanical": [{"mount": "drive_end", "joint": "spin"}, {"mount": "nut", "body": "carriage"}],
    }
    if efficiency is not None:
        screw["overrides"] = {"efficiency": efficiency}
    components: list[dict[str, Any]] = [
        {
            "name": "switch",
            "type": "limit_switch",
            "part": SWITCH_PART,
            "mechanical": [{"mount": "body", "body": "carriage"}],
            "signals": _signals("switch", [("out", "emits")]),
            "senses": {"joint": "slide", "position": switch_position, "actuate_above": actuate_above},
        },
        {
            "name": "scale",
            "type": "linear_encoder",
            "part": ENCODER_PART,
            "mechanical": [{"mount": "flange", "body": "carriage"}],
            "signals": _signals("scale", [("channel_a", "emits"), ("channel_b", "emits")]),
            "senses": {"joint": "slide"},
        },
        {"name": "motor_psu", "type": "power_supply", "part": SUPPLY_PART},
        {
            "name": "logic_psu",
            "type": "power_supply",
            "part": SUPPLY_PART,
            "overrides": {"output_voltage": "3.3 V"},
        },
        {"name": "estop", "type": "estop_relay", "part": RELAY_PART},
        {
            "name": "watchdog",
            "type": "watchdog",
            "part": WATCHDOG_PART,
            "signals": _signals("watchdog", [("heartbeat", "consumes")]),
        },
        {
            "name": "link",
            "type": "uart_link",
            "part": LINK_PART,
            "signals": _signals("link", [("uart_tx", "consumes"), ("uart_rx", "emits")]),
        },
    ]
    wiring = [
        ("motor_psu.v_out", "estop.contact_in"),
        ("estop.contact_out", "watchdog.contact_in"),
        ("motor_psu.gnd", "watchdog.gnd"),
        ("logic_psu.v_out", "scale.vcc"),
        ("logic_psu.gnd", "scale.gnd"),
    ]
    bindings = [
        ("watchdog.heartbeat", "PJ0", "digital_output"),
        ("switch.out", "PF0", "digital_input"),
        ("scale.channel_a", "PA15", "counter_input"),
        ("scale.channel_b", "PB3", "counter_input"),
        ("link.uart_tx", "PA9", "uart_tx"),
        ("link.uart_rx", "PA10", "uart_rx"),
    ]
    consumers: list[str] = []
    if driven:
        components = [*_drive(microsteps), screw, *components]
        consumers.append("driver")
        wiring += [
            ("watchdog.contact_out", "driver.vmot"),
            ("motor_psu.gnd", "driver.gnd"),
            ("driver.coil_a", "motor.coil_a"),
            ("driver.coil_b", "motor.coil_b"),
        ]
        bindings += [
            ("driver.dir", "PJ1", "digital_output"),
            ("driver.enable", "PJ2", "digital_output"),
            ("driver.step", "PK0", "pulse_output"),
        ]
    carriage = _box(0.04)
    return {
        "name": "screw_axis",
        "version": "1.0.0",
        "source_hash": "unset",
        "status": "release",
        "environment": {"gravity": [f"{-gravity!r} m/s**2", "0 m/s**2", "0 m/s**2"], "ambient_temperature": "293.15 K"},
        "bodies": [
            {
                "name": "rotor",
                "material": "bearing_steel_52100",
                "process": {"kind": "machined"},
                "geometry": _box(0.01),
            },
            {
                "name": "carriage",
                "material": "aluminium_6063_t5_extrusion",
                "process": {"kind": "extrusion"},
                "geometry": carriage,
                "mass_properties": {
                    "mass": f"{CARRIAGE!r} kg",
                    "com": ["0 m", "0 m", "0 m"],
                    "inertia": {"ixx": "1e-3 kg*m**2", "iyy": "1e-3 kg*m**2", "izz": "1e-3 kg*m**2"},
                },
            },
        ],
        "joints": [
            {
                "name": "spin",
                "type": "revolute",
                "parent": "world",
                "child": "rotor",
                "placement": {"position": ["0 m", "0.2 m", "0 m"]},
                "axis": [1.0, 0.0, 0.0],
                "angular": [{"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}],
            },
            {
                "name": "slide",
                "type": "prismatic",
                "parent": "world",
                "child": "carriage",
                "placement": {"position": ["0 m", "0 m", "0 m"]},
                "axis": [1.0, 0.0, 0.0],
                "linear": [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}],
            },
        ],
        "components": components,
        "wiring": [{"source": source, "destination": destination} for source, destination in wiring],
        "pin_bindings": [{"signal": signal, "pin": pin, "mode": mode} for signal, pin, mode in bindings],
        "power": {
            "rails": [
                {
                    "name": MOTOR_RAIL,
                    "supply": "motor_psu",
                    "gated_by": ["estop", "watchdog"],
                    "consumers": consumers,
                },
                {"name": LOGIC_RAIL, "supply": "logic_psu", "consumers": ["scale"]},
            ],
            "controller_rail": LOGIC_RAIL,
        },
        "operator_messages": [
            {
                "name": MESSAGE,
                "label": MESSAGE,
                "source": "operator",
                "destination": "controller",
                "fields": [{"name": "x", "dimension": "[length]"}],
            }
        ],
        "firmware": {"path": "firmware", "chip": "stm32h7", "tick_rate": f"{RATE} Hz"},
    }


@dataclass(frozen=True)
class Outputs:
    """The controller's pins over one control tick."""

    pulses: int = 0
    forward: bool = True
    enable: bool = True
    heartbeat: bool = True


def beating(tick: int) -> bool:
    """A heartbeat toggling every control tick."""
    return tick % 2 == 0


def ramp(total: int, start: int, ticks: int) -> Callable[[int], int]:
    """`total` pulses spread evenly over the `ticks` control ticks from `start`."""

    def pulses(tick: int) -> int:
        done = min(max(tick - start, 0), ticks)
        following = min(max(tick + 1 - start, 0), ticks)
        return total * following // ticks - total * done // ticks

    return pulses


class PinScript(core.Party):  # type: ignore[misc]
    """Publishes `controller.pin_outputs` from a function of the control tick, with the channel each bound output has in
    the build's binding table."""

    def __init__(self, result: BuildResult, script: Callable[[int], Outputs]) -> None:
        super().__init__()
        self._channels = {binding.signal: binding.channel for binding in result.wiring.bindings}
        self._script = script
        self._tick = 0

    def name(self) -> str:
        return "controller"

    def nominal_rate(self) -> Any:
        return core.Rate(RATE)

    def published(self) -> list[str]:
        return ["controller.pin_outputs"]

    def consumed(self) -> list[str]:
        return []

    def start(self, base_rate: Any) -> None:
        self._tick = 0

    def read_inputs(self, inputs: Any) -> None:
        pass

    def step(self, t: Any, dt: Any) -> None:
        self._tick = int(t.count())

    def write_outputs(self, outputs: Any) -> None:
        scripted = self._script(self._tick)
        pins = core.PinOutputs()
        digital = list(pins.digital_out)
        steps = list(pins.step_count)
        levels = {
            "watchdog.heartbeat": scripted.heartbeat,
            "driver.dir": scripted.forward,
            "driver.enable": scripted.enable,
        }
        for signal, level in levels.items():
            if signal in self._channels:
                digital[self._channels[signal]] = int(level)
        if "driver.step" in self._channels:
            steps[self._channels["driver.step"]] = scripted.pulses
        pins.digital_out = digital
        pins.step_count = steps
        outputs.set("controller.pin_outputs", pins)

    def on_fault(self, fault: Any) -> None:
        pass


def run(
    design: dict[str, Any],
    ticks: int,
    script: Callable[[int], Outputs],
    press: tuple[int, int] | None = None,
    faults: Sequence[ScheduledFault] = (),
    commands: Sequence[ScheduledCommand] = (),
    substeps: int = 1,
) -> list[dict[str, Any]]:
    """The recorded rows of `ticks` ticks from rest at the origin; `press` the E-stop's window in ticks."""
    result = built(design)
    model = result.physics
    assert model is not None
    prepared = prepare_model(model, {}, H, substeps=substeps)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(RATE))
    party = core.PhysicsPartyConfig()
    party.rate = core.Rate(RATE)
    party.inputs = ["signals.physics_inputs"]
    rate = Fraction(RATE)
    layer, externals, _, _, _ = core_wiring.signal_layer(result, model, rate, 0, faults, rate, rate)
    state = core_wiring.RunnerState(externals=externals)
    state.commands = [(item.tick, core_wiring.operator_message(result, item)) for item in commands]
    if press is not None:
        state.presses = [("estop", *press)]
    kernel = core.make_kernel(core.RunConfig())
    kernel.register_party(core.PhysicsParty(adapter, party))
    kernel.register_party(core_wiring.RunnerParty(state, core.Rate(RATE)))
    kernel.register_party(layer)
    kernel.register_party(PinScript(result, script))
    sink = core.InMemoryRecorderSink()
    report = kernel.run(core.EndCondition(core.Seconds(ticks, RATE)), sink)
    assert report.outcome == core.RunOutcome.end_condition_met, str(report.fault)
    rows = [row.to_dict() for row in sink.drain()]
    assert [int(row["time"]) for row in rows] == list(range(1, ticks + 1))
    return rows


def at(rows: list[dict[str, Any]], tick: int) -> dict[str, Any]:
    """Row `tick`: the state after the step at tick - 1."""
    return rows[tick - 1]


def shaft(row: dict[str, Any]) -> float:
    return float(row["physics"]["joint_positions"][0])


def slide(row: dict[str, Any]) -> float:
    return float(row["physics"]["joint_positions"][1])


def rail(row: dict[str, Any], name: str) -> float:
    return float(next(sample["value"] for sample in row["rails"] if sample["name"] == f"{name}.voltage"))


def first(rows: list[dict[str, Any]], condition: Callable[[dict[str, Any]], bool]) -> int:
    """The time (ticks) of the first row the condition holds in."""
    return next(int(row["time"]) for row in rows if condition(row))
