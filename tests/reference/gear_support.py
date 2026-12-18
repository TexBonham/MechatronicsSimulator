"""Fixture designs and runs for the gear pair and the rotary limit switch (LIB-040, LIB-041, BLD-044, DES-043; brief
M5-G1). Passive designs, run without firmware: the physics alone through the native adapter, or the physics with the
signal layer the wiring builds and the core's null controller (as `tests/unit/test_bindings.py` drives the layer).

Every design is generic: a shaft body on its own revolute joint, geared to a link on a second revolute joint about
world z. The link carries declared mass properties: mass m, centre of mass c from the joint (below it when
`hanging`, along +x otherwise) and centroidal inertia `LINK_IC` about z, so its inertia about the joint is
I_o = LINK_IC + m c^2.
"""

from __future__ import annotations

from fractions import Fraction
from typing import Any

from mechsim import _core as core
from mechsim.builder import BuildResult, build
from mechsim.design.schema import Design, shipped_materials
from mechsim.library.registry import default_registry
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import PhysicsModel
from mechsim.testing import core_wiring

GEAR_PART = "gear_pair_generic_20to1"
LINK_IC = 0.002
SHAFT_IZZ = 1e-4
G = 9.81
RATE = 1000
LOGIC = "logic"


def _declared(mass: float, com: tuple[float, float, float], izz: float) -> dict[str, Any]:
    return {
        "mass": f"{mass!r} kg",
        "com": [f"{value!r} m" for value in com],
        "inertia": {"ixx": f"{izz!r} kg*m**2", "iyy": f"{izz!r} kg*m**2", "izz": f"{izz!r} kg*m**2"},
    }


def _angular(limits: tuple[float, float] | None) -> list[dict[str, Any]]:
    dof: dict[str, Any] = {"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}
    if limits is not None:
        dof["limits"] = {"lower": f"{limits[0]!r} rad", "upper": f"{limits[1]!r} rad"}
    return [dof]


def geared_design(
    mass: float,
    arm: float,
    hanging: bool,
    gear: dict[str, str] | None = None,
    shaft_izz: float = SHAFT_IZZ,
    shaft_limits: tuple[float, float] | None = None,
    gravity: float = G,
    components: list[dict[str, Any]] | None = None,
    geared: bool = True,
    link_joint: str = "revolute",
    link_axis: tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> dict[str, Any]:
    """The design document: shaft `shaft` on joint `shaft_spin` (axial inertia `shaft_izz`) at y = 0.3 m, link `link`
    on joint `swing` at the origin, the gear `gear` (part `GEAR_PART` with `gear` as overrides) from the shaft to the
    link when `geared`, then `components`."""
    com = (arm, 0.0, 0.0)
    if hanging:
        com = (0.0, -arm, 0.0)
    instances: list[dict[str, Any]] = []
    if geared:
        instances.append(
            {
                "name": "gear",
                "type": "gear_pair",
                "part": GEAR_PART,
                "overrides": dict(gear or {}),
                "mechanical": [{"mount": "input", "joint": "shaft_spin"}, {"mount": "output", "body": "link"}],
            }
        )
    instances += list(components or [])
    instances.append(
        {
            "name": "logic_psu",
            "type": "power_supply",
            "part": "psu_24v_10a_generic",
            "overrides": {"output_voltage": "3.3 V"},
        }
    )
    swing: dict[str, Any] = {
        "name": "swing",
        "type": link_joint,
        "parent": "world",
        "child": "link",
        "placement": {"position": ["0 m", "0 m", "0 m"]},
        "axis": list(link_axis),
    }
    if link_joint == "revolute":
        swing["angular"] = _angular(None)
    else:
        swing["linear"] = [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}]
    return {
        "name": "geared_link",
        "version": "1.0.0",
        "source_hash": "unset",
        "status": "release",
        "environment": {"gravity": ["0 m/s**2", f"{-gravity!r} m/s**2", "0 m/s**2"], "ambient_temperature": "293.15 K"},
        "bodies": [
            {
                "name": "shaft",
                "material": "bearing_steel_52100",
                "process": {"kind": "machined"},
                "geometry": {
                    "kind": "primitives",
                    "shapes": [{"shape": "box", "position": ["0 m", "0 m", "0 m"], "size": ["0.01 m"] * 3}],
                },
                "mass_properties": _declared(0.05, (0.0, 0.0, 0.0), shaft_izz),
            },
            {
                "name": "link",
                "material": "aluminium_6063_t5_extrusion",
                "process": {"kind": "extrusion"},
                "geometry": {
                    "kind": "primitives",
                    "shapes": [
                        {
                            "shape": "box",
                            "position": [f"{com[0]!r} m", f"{com[1]!r} m", "0 m"],
                            "size": ["0.02 m"] * 3,
                        }
                    ],
                },
                "mass_properties": _declared(mass, com, LINK_IC),
            },
        ],
        "joints": [
            {
                "name": "shaft_spin",
                "type": "revolute",
                "parent": "world",
                "child": "shaft",
                "placement": {"position": ["0 m", "0.3 m", "0 m"]},
                "axis": [0.0, 0.0, 1.0],
                "angular": _angular(shaft_limits),
            },
            swing,
        ],
        "components": instances,
        "power": {"rails": [{"name": LOGIC, "supply": "logic_psu", "consumers": []}], "controller_rail": LOGIC},
    }


def built(data: dict[str, Any]) -> BuildResult:
    registry = default_registry()
    design = Design.model_validate(data, context={"registry": registry})
    return build(design, registry, shipped_materials())


def model_of(data: dict[str, Any]) -> PhysicsModel:
    result = built(data)
    assert result.physics is not None
    return result.physics


def physics_samples(
    model: PhysicsModel, starts: dict[str, float], steps: int, rate: int, substeps: int = 1
) -> list[tuple[float, float]]:
    """(shaft angle, link angle) after each adapter step: the physics alone (no signal layer)."""
    prepared = prepare_model(model, starts, 1.0 / rate, substeps=substeps)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(rate))
    samples: list[tuple[float, float]] = []
    for _ in range(steps):
        adapter.step()
        positions = adapter.outputs().joint_positions
        samples.append((float(positions[0]), float(positions[1])))
    return samples


def layer_rows(
    result: BuildResult, starts: dict[str, float], ticks: int, substeps: int = 1, slow_path: tuple[str, ...] = ()
) -> list[dict[str, Any]]:
    """The recorded rows of a run of the physics, the signal layer `core_wiring.signal_layer` builds from `result`,
    and the core's null controller on the logic rail, at `RATE`; `slow_path` names the types run as their Python
    plugin (LIB-009). A layer signal reaches the rows only through a pin
    binding (`pin_signals`); the layer object is the kernel's once registered."""
    model = result.physics
    assert model is not None
    prepared = prepare_model(model, starts, 1.0 / RATE, substeps=substeps)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(RATE))
    kernel = core.make_kernel(core.RunConfig())
    party = core.PhysicsPartyConfig()
    party.rate = core.Rate(RATE)
    party.inputs = ["signals.physics_inputs"]
    kernel.register_party(core.PhysicsParty(adapter, party))
    kernel.register_party(
        core_wiring.signal_layer(result, model, Fraction(RATE), 0, [], Fraction(RATE), slow_path=slow_path)[0]
    )
    runtime = core.make_controller_runtime("null", core.Rate(RATE))
    firmware = core.FirmwareImage()
    firmware.path = "firmware/app"
    firmware.tick_hz = RATE
    runtime.load(firmware)
    config = core.ControllerPartyConfig()
    config.rail = LOGIC
    kernel.register_party(core.ControllerParty(runtime, config))
    sink = core.InMemoryRecorderSink()
    report = kernel.run(core.EndCondition(core.Seconds(ticks, RATE)), sink)
    assert report.outcome == core.RunOutcome.end_condition_met, str(report.fault)
    return [row.to_dict() for row in sink.drain()]


CHIP = "stm32h7"
SWITCH_PIN = "PF0"
RELEASE_PIN = "PJ0"
CHANNEL_PINS = ("PA15", "PB3")


def rotary_switch(position: str, actuate_above: bool, joint: str = "swing") -> dict[str, Any]:
    """A `rotary_limit_switch` instance `switch` on `joint`, resolution 0 (the level flips at `position` exactly)."""
    return {
        "name": "switch",
        "type": "rotary_limit_switch",
        "part": "rotary_microswitch_generic",
        "overrides": {"resolution": "0 rad"},
        "mechanical": [{"mount": "body", "body": "shaft"}],
        "signals": [{"name": "switch.out", "pin": "out", "direction": "emits"}],
        "senses": {"joint": joint, "position": position, "actuate_above": actuate_above},
    }


def brake(torque: float) -> dict[str, Any]:
    """A `brake` instance `brake` on the shaft joint with brake torque `torque` N m, its release pin bound."""
    return {
        "name": "brake",
        "type": "brake",
        "part": "brake_24v_generic",
        "overrides": {"brake_torque": f"{torque!r} N*m"},
        "mechanical": [{"mount": "body", "body": "shaft"}],
        "acts_on": {"joint": "shaft_spin"},
        "signals": [{"name": "brake.release", "pin": "release", "direction": "consumes"}],
    }


def encoder(joint: str = "swing") -> dict[str, Any]:
    """An `incremental_encoder` instance `encoder` on `joint`, both channels bound."""
    return {
        "name": "encoder",
        "type": "incremental_encoder",
        "part": "encoder_600ppr_generic",
        "mechanical": [{"mount": "flange", "body": "shaft"}],
        "signals": [
            {"name": "encoder.channel_a", "pin": "channel_a", "direction": "emits"},
            {"name": "encoder.channel_b", "pin": "channel_b", "direction": "emits"},
        ],
        "senses": {"joint": joint},
    }


def controlled(data: dict[str, Any]) -> dict[str, Any]:
    """The design with the chip and the pin bindings of its `switch`, `brake` and `encoder` instances (so their levels
    reach the recorded `pin_signals`), and the brake's and encoder's supply on the logic rail."""
    names = {component["name"] for component in data["components"]}
    bindings: list[dict[str, str]] = []
    wiring: list[dict[str, str]] = []
    consumers: list[str] = []
    if "switch" in names:
        bindings.append({"signal": "switch.out", "pin": SWITCH_PIN, "mode": "digital_input"})
    if "brake" in names:
        bindings.append({"signal": "brake.release", "pin": RELEASE_PIN, "mode": "digital_output"})
        wiring += [
            {"source": "logic_psu.v_out", "destination": "brake.vcc"},
            {"source": "logic_psu.gnd", "destination": "brake.ground"},
        ]
        consumers.append("brake")
    if "encoder" in names:
        for channel, pin in zip(("channel_a", "channel_b"), CHANNEL_PINS, strict=True):
            bindings.append({"signal": f"encoder.{channel}", "pin": pin, "mode": "counter_input"})
        wiring += [
            {"source": "logic_psu.v_out", "destination": "encoder.vcc"},
            {"source": "logic_psu.gnd", "destination": "encoder.gnd"},
        ]
        consumers.append("encoder")
    data["firmware"] = {"path": "firmware", "chip": CHIP, "tick_rate": f"{RATE} Hz"}
    data["pin_bindings"] = bindings
    data["wiring"] = wiring
    data["power"]["rails"][0]["consumers"] = consumers
    return data


def pin_level(row: dict[str, Any], signal: str) -> float:
    """The recorded value of a bound signal in one row."""
    return float(next(sample["value"] for sample in row["pin_signals"] if sample["name"] == signal))
