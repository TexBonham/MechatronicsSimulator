"""The real simulation driver over the core binding (TST-012, TST-021, TST-036), the record view scoring reads, and
the archive writer and reader the runner and the CLI use (TST-033, L8).

`CoreDriver.run` prepares the neutral model for the physics adapter the run configuration names (`physics.adapter`
of the case or `--set`, TST-040; `native`, the own engine, is the only one since the MuJoCo bridge was retired,
ADR 0004), translation
report kept (ADR 0003); `run` builds
a co-simulation kernel with the physics party and records every row through an in-memory sink into
`mechsim.record.Recorder`. Joint coordinates and poses are derived from the recorded body poses with the model's
kinematics (TST-038): a joint coordinate is zero at the neutral placement; a pose is the body frame's displacement
and rotation from its reference-configuration pose (every joint coordinate zero), world axes.
"""

from __future__ import annotations

import hashlib
import json
import math
import platform
from collections.abc import Callable, Mapping, Sequence
from dataclasses import replace
from fractions import Fraction
from functools import partial
from pathlib import Path
from typing import Any

import numpy as np

from mechsim import _core as core
from mechsim.builder import BuildError, build
from mechsim.builder.breakable import breakable_fastenings, weld_gains
from mechsim.builder.build import component_mass_lines, unused_value_lines
from mechsim.builder.drag import payload_note
from mechsim.builder.payload import PAYLOAD_EDGE, with_payload
from mechsim.builder.preflight import design_problems
from mechsim.builder.result import BuildResult as CoreBuild
from mechsim.builder.run_damping import member_mass_lines, run_damping_lines, stated_ratios
from mechsim.design.schema import DESIGN_FILE, Design, DesignError, blob_hash, design_materials, design_registry
from mechsim.integrity.config import IntegrityConfig
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.service import RulesReport, rules_for_build
from mechsim.integrity.service import IntegrityService
from mechsim.integrity.table import window_note
from mechsim.integrity.tier1 import (
    BEFORE_EVALUATION_KIND,
    MODEL_REQUESTS,
    PARTY,
    Tier1Service,
    Tier1Setup,
    first_springs,
    trace_notes,
)
from mechsim.library.registry import UART_LINK, Registry
from mechsim.materials.schema import MaterialError
from mechsim.physics.native.prepare import prepare_model as prepare_native_model
from mechsim.physics.native.translate import (
    Scheme,
    carried_member_lines,
    carried_validity_lines,
    contact_activation_lines,
    driven_mode_lines,
    efficiency_damping_lines,
    held_tensions,
    member_node_names,
    motor_step_first,
    rope_lines,
    static_start_lines,
    tier_lines,
    transmission_kind,
    within_reach,
    without_ringing_advice,
)
from mechsim.physics.native.translate import StartStateError as NativeStartStateError
from mechsim.physics.native.translate import UnmappableElementError as NativeUnmappableElementError
from mechsim.physics.neutral import PhysicsModel
from mechsim.physics.neutral import Rope as NeutralRope
from mechsim.record.archive import (
    RunEnd,
    RunFault,
    RunIdentity,
    archived_design_files,
    repository_commit,
    tool_version,
)
from mechsim.record.archive import write_archive as write_record_archive
from mechsim.record.cpu import cpu_math_features, level_line
from mechsim.record.layout import (
    CONTACT_ROW,
    COUPLING_DIGEST,
    COUPLING_VALUE,
    DIGEST_LENGTH,
    DRIVE_DRIVEN,
    DRIVE_TORQUE,
    JOINT_POSITIONS,
    MEMBER_SERIES,
    NAMED_GROUPS,
    ROPE_SERIES,
    Columns,
)
from mechsim.record.reader import DriverError as DriverError
from mechsim.record.reader import JointKinematics as JointKinematics
from mechsim.record.reader import Kinematics as Kinematics
from mechsim.record.reader import RecordArchiveReader as RecordArchiveReader
from mechsim.record.reader import RecordingView as RecordingView
from mechsim.record.stream import Recorder, RowBlock, RowLayout
from mechsim.record.tick import (
    WORLD_BODY,
    BodyState,
    ConstraintForce,
    ContactForce,
    CouplingSample,
    JointDriveTorque,
    JointForce,
    MemberEndLoads,
    PayloadState,
    PhysicsOutputs,
    RopeTension,
    SeriesSample,
    TickRecord,
    TransmissionState,
    Wrench,
)
from mechsim.record.tick import RecordedEvent as RowEvent
from mechsim.record.validity import NOT_VALID_KIND, VALIDITY_KEY, CarriedValidity, flagged, validity_json
from mechsim.run_lines import NOTES_PLAIN_KEY, PLAIN_KEY, Approximation, Plain, number_text, plain_json
from mechsim.testing import core_wiring
from mechsim.testing.core_wiring import (
    WIRED_FAULTS,
    RunnerParty,
    RunnerState,
    WiringError,
    controller_party,
    core_type,
    emulated_refusals,
    event_axes,
    operator_message,
    power_on_state,
    signal_layer,
    stepper_step_lines,
    tier_approximations,
    undamped_motors,
    work_directory,
)
from mechsim.testing.driver import (
    INTEGRITY_KIND,
    MATERIAL_OVERRIDES_KEY,
    Builder,
    BuildResult,
    EndReason,
    EndSpec,
    IntegrityCrossing,
    RunConfig,
    RunMetadata,
    RunReport,
    ScheduledCommand,
    ScheduledFault,
    members_json,
)
from mechsim.testing.foreign_lines import own_lines
from mechsim.testing.runner import Services, rate_refusal
from mechsim.testing.schema import (
    CASE_PAYLOAD_BODY,
    DEFAULT_PHYSICS_ADAPTER,
    DESIGNS_ROOT,
    NATIVE_ADAPTER,
    ROOT,
    Case,
    InitialState,
    Quantity,
    adapter_refusal,
    case_payload_body,
)

OPERATOR_EVENT_KINDS = ("operator_status", "operator_command")
SIGNAL_LAYER_CATEGORIES = ("sensor", "front_end", "actuator", "driver", "power", "safety", "communication")
CASES_ROOT = ROOT / "test_cases"
Vec = tuple[float, float, float]
Quat = tuple[float, float, float, float]


# ===== Rows =============================================================


def _vec(values: Sequence[float]) -> Vec:
    return (float(values[0]), float(values[1]), float(values[2]))


def _canonical(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return repr(value)
    if isinstance(value, (list, tuple)):
        return [_canonical(item) for item in value]
    if isinstance(value, dict):
        return {str(key): _canonical(value[key]) for key in sorted(value)}
    if isinstance(value, np.ndarray):
        return _canonical(value.tolist())
    if hasattr(type(value), "__members__"):
        return str(value)
    fields = [name for name in dir(value) if not name.startswith("_") and not callable(getattr(value, name))]
    return {name: _canonical(getattr(value, name)) for name in sorted(fields)}


def payload_digest(value: Any) -> str:
    """SHA-256 of a coupling payload's canonical content: every public field, floats by repr (REC-022, REC-028). A
    bound payload object's text is built in C++ (`canonical_payload_text`), byte for byte the Python form's."""
    text = core.canonical_payload_text(value)
    if text is None:
        text = json.dumps(_canonical(value), sort_keys=True, separators=(",", ":"))
    return _text_digest(text)


def _text_digest(text: str) -> str:
    return hashlib.sha256(text.encode("ascii")).hexdigest()


class CouplingDigests:
    """Digests of the payload texts of one run's rows, per coupling name: a text equal to the name's previous one
    reuses its digest (the digest is a function of the text alone), so an unchanged payload is hashed once."""

    def __init__(self) -> None:
        self._last: dict[str, tuple[str, str]] = {}

    def digest(self, name: str, text: str) -> str:
        last = self._last.get(name)
        if last is not None and last[0] == text:
            return last[1]
        digest = _text_digest(text)
        self._last[name] = (text, digest)
        return digest


def coupling_samples(row: Any, digests: CouplingDigests | None = None) -> tuple[CouplingSample, ...]:
    """A bound row's coupling samples in name order (REC-028), payload texts from C++
    (`TickRecord.coupling_samples`)."""
    if digests is None:
        digests = CouplingDigests()
    samples: list[CouplingSample] = []
    for name, kind, value, text in sorted(row.coupling_samples(), key=lambda entry: entry[0]):
        if kind == "payload":
            samples.append(CouplingSample(name, kind, value, digests.digest(name, text)))
        else:
            samples.append(CouplingSample(name, kind, value))
    return tuple(samples)


def _body_index(value: Any) -> int:
    """A contact body index; the core's world index (size_t max, kWorldBody) is the record's `WORLD_BODY`, -1."""
    index = int(value)
    if index >= 2**63:
        return WORLD_BODY
    return index


def tick_record(
    row: Any, events: Mapping[int, Sequence[RowEvent]] | None = None, digests: CouplingDigests | None = None
) -> TickRecord:
    """The record module's frozen mirror of one bound `TickRecord` (REC-020: a copy, never kernel memory); `events`
    maps a tick to decoded firmware events, which follow the row's own events; `digests` carries payload digests
    from row to row (one per run)."""
    data = row.to_dict(coupling=False)
    physics = data["physics"]
    bodies = tuple(
        BodyState(
            _vec(b["position"]),
            (
                float(b["orientation"][0]),
                float(b["orientation"][1]),
                float(b["orientation"][2]),
                float(b["orientation"][3]),
            ),
            _vec(b["angular_velocity"]),
            _vec(b["linear_velocity"]),
        )
        for b in physics["bodies"]
    )
    joints = tuple(
        JointForce(
            tuple(float(v) for v in j["generalized_force"]),
            Wrench(_vec(j["reaction"]["moment"]), _vec(j["reaction"]["force"])),
        )
        for j in physics["joints"]
    )
    constraints = tuple(
        ConstraintForce(
            tuple(float(v) for v in c["force"]), float(c["translational_error"]), float(c["rotational_error"])
        )
        for c in physics["constraints"]
    )
    contacts = tuple(
        ContactForce(_body_index(c["body_a"]), _body_index(c["body_b"]), _vec(c["point"]), _vec(c["force"]))
        for c in physics["contacts"]
    )
    members = tuple(
        MemberEndLoads(
            Wrench(_vec(m["start"]["moment"]), _vec(m["start"]["force"])),
            Wrench(_vec(m["end"]["moment"]), _vec(m["end"]["force"])),
        )
        for m in physics["members"]
    )
    ropes = tuple(RopeTension(float(r["tension"]), bool(r["slack"]), float(r["max_tension"])) for r in physics["ropes"])
    transmissions = tuple(
        TransmissionState(
            float(t["slip"]),
            bool(t["slipping"]),
            float(t["shaft_load_torque"]),
            float(t["force"]),
            float(t["stretch"]),
            int(t["power_flow"]),
        )
        for t in physics["transmissions"]
    )

    def samples(entries: list[dict[str, Any]]) -> tuple[SeriesSample, ...]:
        return tuple(SeriesSample(e["name"], e["unit"], float(e["value"])) for e in entries)

    positions = tuple(float(value) for value in physics.get("joint_positions", []))
    drives = tuple(
        JointDriveTorque(int(d["joint"]), float(d["torque"])) for d in physics.get("joint_drive_torques", [])
    )
    payloads = tuple(
        PayloadState(int(p["body"]), int(p["carrier"]), bool(p["attached"]), _vec(p["force"]))
        for p in physics.get("payloads", [])
    )
    row_events = tuple(RowEvent(int(e["time"]), e["source"], e["kind"], e["detail"]) for e in data["events"])
    return TickRecord(
        time=int(data["time"]),
        physics=PhysicsOutputs(
            int(physics["steps"]),
            bodies,
            joints,
            constraints,
            contacts,
            members,
            ropes,
            transmissions,
            positions,
            drives,
            payloads,
        ),
        pin_signals=samples(data["pin_signals"]),
        rails=samples(data["rails"]),
        actuator_efforts=samples(data["actuator_efforts"]),
        controller_state=str(data["controller_state"]),
        events=row_events + tuple((events or {}).get(int(data["time"]), ())),
        coupling=coupling_samples(row, digests),
    )


_BLOCK_PATHS = {
    "time": "time/tick",
    "steps": "physics/steps",
    "body_position": "physics/bodies/position",
    "body_orientation": "physics/bodies/orientation",
    "body_angular_velocity": "physics/bodies/angular_velocity",
    "body_linear_velocity": "physics/bodies/linear_velocity",
    "joint_force": "physics/joints/generalized_force",
    "reaction_moment": "physics/joints/reaction_moment",
    "reaction_force": "physics/joints/reaction_force",
    "constraint_force": "physics/constraints/force",
    "translational_error": "physics/constraints/translational_error",
    "rotational_error": "physics/constraints/rotational_error",
    "contact_row": CONTACT_ROW,
    "contact_tick": "physics/contacts/tick",
    "contact_body_a": "physics/contacts/body_a",
    "contact_body_b": "physics/contacts/body_b",
    "contact_point": "physics/contacts/point",
    "contact_force": "physics/contacts/force",
    "member_start_moment": "physics/members/start_moment",
    "member_start_force": "physics/members/start_force",
    "member_end_moment": "physics/members/end_moment",
    "member_end_force": "physics/members/end_force",
    "rope_tension": "physics/ropes/tension",
    "rope_slack": "physics/ropes/slack",
    "rope_max_tension": "physics/ropes/max_tension",
    "transmission_slip": "physics/transmissions/slip",
    "transmission_slipping": "physics/transmissions/slipping",
    "transmission_shaft_load_torque": "physics/transmissions/shaft_load_torque",
    "transmission_force": "physics/transmissions/force",
    "transmission_stretch": "physics/transmissions/stretch",
    "transmission_power_flow": "physics/transmissions/power_flow",
    "joint_positions": JOINT_POSITIONS,
    "drive_torque": DRIVE_TORQUE,
    "drive_driven": DRIVE_DRIVEN,
    "payload_body": "physics/payloads/body",
    "payload_carrier": "physics/payloads/carrier",
    "payload_attached": "physics/payloads/attached",
    "payload_force": "physics/payloads/force",
}
_PAYLOAD_KIND = 4


def row_block(
    raw: Mapping[str, Any],
    decoded: Sequence[RowEvent] = (),
    not_valid: Mapping[str, CarriedValidity] | None = None,
    base_rate: Fraction = Fraction(1000),
    digests: CouplingDigests | None = None,
) -> RowBlock:
    """One `InMemoryRecorderSink.drain_blocks()` block as the recorder's `RowBlock`: the rows `tick_record` would give,
    as columns (REC-019 bulk intake). `decoded` (firmware events in time order, not yet attached) go with the first row
    at or after their tick, after its own events; integrity crossings are canonicalised as `_canonical_crossings` does
    (`time` the row's seconds); payload digests come from `digests` (one per run, REC-028)."""
    if digests is None:
        digests = CouplingDigests()
    layout_values = raw["layout"]
    layout = RowLayout(
        bodies=int(layout_values["bodies"]),
        joint_dofs=tuple(int(value) for value in layout_values["joint_dofs"]),
        constraint_rows=tuple(int(value) for value in layout_values["constraint_rows"]),
        members=int(layout_values["members"]),
        ropes=int(layout_values["ropes"]),
        transmissions=int(layout_values["transmissions"]),
        joint_coordinates=int(layout_values["joint_coordinates"]),
        payloads=int(layout_values["payloads"]),
        named=tuple(tuple((str(name), str(unit)) for name, unit in group) for group in layout_values["named"]),
        coupling=tuple(str(name) for name in layout_values["coupling"]),
    )
    columns: dict[str, Any] = {path: raw[key] for key, path in _BLOCK_PATHS.items()}
    for group, entries, values in zip(NAMED_GROUPS, layout.named, raw["named"], strict=True):
        for (name, _), column in zip(entries, values, strict=True):
            columns[f"{group}/{name}"] = column
    kinds: dict[str, Any] = {}
    for name, codes, values, texts in raw["coupling"]:
        columns[f"{COUPLING_VALUE}/{name}"] = values
        digest_column = [b""] * len(texts)
        for index in np.flatnonzero(codes == _PAYLOAD_KIND):
            digest_column[index] = digests.digest(name, texts[index]).encode("ascii")
        columns[f"{COUPLING_DIGEST}/{name}"] = np.array(digest_column, dtype=f"S{DIGEST_LENGTH}")
        kinds[name] = codes
    ticks = raw["time"]
    own: dict[int, list[RowEvent]] = {}
    for row, time, source, kind, detail in raw["events"]:
        own.setdefault(int(row), []).append(RowEvent(int(time), source, kind, detail))
    due: dict[int, list[RowEvent]] = {}
    for event in decoded[: _taken_count(ticks, decoded)]:
        due.setdefault(int(np.searchsorted(ticks, event.time, side="left")), []).append(event)
    events: list[tuple[int, RowEvent]] = []
    for row in sorted(set(own) | set(due)):
        tick = int(ticks[row])
        record = _canonical_crossings(
            TickRecord(time=tick, events=(*own.get(row, ()), *due.get(row, ()))),
            not_valid,
            float(Fraction(tick) / base_rate),
        )
        events.extend((row, event) for event in record.events)
    drive_error: tuple[int, int, str] | None = None
    if raw["drive_error"] is not None:
        row, joint, reason = raw["drive_error"]
        drive_error = (int(row), int(joint), str(reason))
    return RowBlock(layout, columns, kinds, tuple(raw["states"]), raw["state_index"], tuple(events), drive_error)


def _taken_count(ticks: Any, decoded: Sequence[RowEvent]) -> int:
    """How many of the time-ordered `decoded` events fall at or before the block's last tick."""
    if len(ticks) == 0:
        return 0
    last = int(ticks[-1])
    count = 0
    while count < len(decoded) and decoded[count].time <= last:
        count += 1
    return count


def _taken(block: RowBlock, decoded: Sequence[RowEvent]) -> int:
    return _taken_count(block.columns["time/tick"], decoded)


# ===== Driver ===========================================================


def _rate(value: Fraction) -> Any:
    return core.Rate(value.numerator, value.denominator)


def _seconds(ticks: int, base_rate: Fraction) -> Any:
    value = Fraction(ticks) / base_rate
    return core.Seconds(value.numerator, value.denominator)


def _si(amount: object, joint: str) -> float:
    if isinstance(amount, Quantity):
        return amount.value
    if isinstance(amount, float | int) and not isinstance(amount, bool):
        return float(amount)
    raise DriverError(f"joint '{joint}': start value {amount!r} is not resolved to a quantity")


ROPE_SNAP_OFF = (
    "integrity tier 2 rope snap: off, no rope_snap entry in integrity.yaml (INT-031, ruling 53): the breaking "
    "tension of rope '{}' is not enforced during the run"
)


class CoreDriver:
    """`SimulationDriver` over the core binding. One driver per run (the runner's factory makes a fresh one)."""

    def __init__(
        self,
        subscribers: Sequence[Callable[[Any], None]] = (),
        designs_root: Path = DESIGNS_ROOT,
        tier1: Tier1Service | None = None,
        registry: Registry | None = None,
    ) -> None:
        """`subscribers` receive each row as the kernel writes it (REC-019); one that raises is a recorder error,
        which ends the scoring as a run error and lands in the archive metadata (invariant 7). The physics adapter is
        the run configuration's `physics.adapter`, set by `configure`. The design's `integrity.yaml` (tier 1 party,
        INT-023; tier 2 rope snap, INT-031) is read beside the design file the run loaded, wherever it lives
        (`integrity.tier1.design_folder`); `designs_root` serves only a design not loaded from a file; `tier1` replaces
        that lookup (a `Tier1Service` with its own configuration). The run's catalog is the loaded design's
        (`design_registry`), `registry` the one given for it."""
        self._subscribers = tuple(subscribers)
        self._given = registry
        self._firmware_files: tuple[tuple[str, bytes], ...] = ()
        self.slow_path: list[tuple[str, str, int]] = []
        self._tier1: Tier1Service = Tier1Service(designs_root, registry=registry)
        if tier1 is not None:
            self._tier1 = tier1
        self._case: Case | None = None
        self.integrity_trace: Any = None
        self.adapter: str = DEFAULT_PHYSICS_ADAPTER
        self._build: CoreBuild | None = None
        self._model: PhysicsModel | None = None
        self._config: RunConfig | None = None
        self._starts: dict[str, float] = {}
        self._view: RecordingView | None = None
        self.approximations: tuple[str, ...] = ()
        self.subscriber_errors: tuple[str, ...] = ()
        self._commands: list[ScheduledCommand] = []
        self._faults: list[ScheduledFault] = []
        self._runner: RunnerState | None = None
        self.labels: dict[str, str] = {}
        self._payload: tuple[str, str, float, bool] | None = None
        self._payload_drag = True
        self._physics_faults: list[ScheduledFault] = []
        self._freezes: list[ScheduledFault] = []

    def load(self, build: BuildResult, case: Case) -> None:
        if not isinstance(build, CoreBuild):
            raise DriverError("the core driver runs builds of mechsim.builder")
        if build.physics is None:
            raise DriverError("the design's physics is pending: " + ", ".join(build.pending))
        try:
            design_registry(build.design, self._given)
        except DesignError as error:
            raise DriverError(str(error)) from error
        self._build = build
        self._model = build.physics
        self._case = case

    def _registry(self, build: CoreBuild) -> Registry:
        return design_registry(build.design, self._given)

    def reported_controller_state(self) -> Mapping[str, bool | str]:
        """`{"state": name, "fault": name}` at power on, before t = 0, from the design's code tables (DES-045);
        empty for a design without firmware."""
        build = self._build
        config = self._config
        if build is None or build.design.firmware is None:
            return {}
        if config is None or config.control_rate is None:
            raise DriverError("reported_controller_state before configure")
        try:
            return power_on_state(build, config.control_rate, work_directory())
        except WiringError as error:
            raise DriverError(str(error)) from error

    def _signals(self) -> bool:
        build = self._build
        if build is None:
            return False
        return build.design.firmware is not None or any(
            instance.category in SIGNAL_LAYER_CATEGORIES for instance in build.wiring.instances
        )

    def configure(self, config: RunConfig) -> None:
        firmware = self._build is not None and self._build.design.firmware is not None
        if not firmware and (config.control_rate is not None or config.controller_mode is not None):
            raise DriverError("this build has no controller; the run configuration names one")
        if firmware and config.controller_mode not in ("native", "emulated"):
            raise DriverError(f"controller mode {config.controller_mode!r}: native or emulated")
        if firmware and config.controller_mode == "emulated" and config.renode is None:
            raise DriverError("emulated mode needs the run configuration's controller.renode settings")
        refusal = rate_refusal(config.physics_rate, config.control_rate, config.base_rate)
        if refusal is not None:
            raise DriverError(refusal)
        refusal = adapter_refusal(config.physics_adapter)
        if refusal is not None:
            raise DriverError(refusal)
        self.adapter = config.physics_adapter
        self._config = config

    def _payload_name(self) -> str:
        """The body name the run gives the case payload: `testing.schema.case_payload_body` over the design's
        components and the model's joints (SCO-030), so the driver and scoring agree."""
        if self._build is None:
            return CASE_PAYLOAD_BODY
        joints: set[str] = set()
        if self._model is not None:
            joints = {body.joint.name for body in self._model.bodies if body.joint is not None}
        return case_payload_body((component.senses for component in self._build.design.components), joints)

    def set_initial_state(self, state: InitialState) -> None:
        """The case payload becomes a neutral body (BLD-036) on `initial_state.payload.body`; a case that attaches
        none gets no body, and a load cell reading a payload then has no target and reads zero (A4)."""
        self._payload = None
        self._payload_drag = True
        if state.payload is not None and state.payload.attached:
            name = self._payload_name()
            self._payload = (name, str(state.payload.body), _si(state.payload.mass, "payload"), True)
            self._payload_drag = state.payload.drag is None
        starts: dict[str, float] = {}
        for joint in state.joints:
            if _si(joint.velocity, joint.joint) != 0.0:
                raise DriverError(f"joint '{joint.joint}': a non-zero start velocity has no adapter input yet")
            starts[joint.joint] = _si(joint.position, joint.joint)
        self._starts = starts

    def schedule_command(self, command: ScheduledCommand) -> None:
        build = self._build
        if build is None or not any(core_type(i) == UART_LINK for i in build.wiring.instances):
            raise DriverError(f"command '{command.message}': this build has no operator link")
        self._commands.append(command)

    def schedule_fault(self, fault: ScheduledFault) -> None:
        """Signal faults go to the layer (power loss to the rail's supply), slip and payload changes to the physics
        party, a freeze to the controller party (TST-015 to TST-020)."""
        if fault.kind in ("slip", "payload_change"):
            self._physics_faults.append(fault)
            return
        if fault.kind == "controller_freeze":
            if self._build is None or self._build.design.firmware is None:
                raise DriverError("fault 'controller_freeze': this build has no controller")
            self._freezes.append(fault)
            return
        if fault.kind not in WIRED_FAULTS:
            raise DriverError(f"fault '{fault.kind}': no delivery to the {fault.owner} party")
        if not self._signals():
            raise DriverError(f"fault '{fault.kind}': this build has no signal layer")
        self._faults.append(fault)

    def run(self, end: EndSpec) -> RunReport:
        if self._model is None or self._config is None:
            raise DriverError("run before load and configure")
        if end.message is not None or end.controller_state is not None:
            raise DriverError("message and controller-state end triggers need a controller")
        config = self._config
        try:
            return self._run(end, config, self._model)
        except DriverError:
            raise
        except (NativeStartStateError, NativeUnmappableElementError) as error:
            raise DriverError(str(error)) from error
        except WiringError as error:
            raise DriverError(str(error)) from error
        except (ValueError, RuntimeError, TypeError) as error:
            raise DriverError(f"{type(error).__name__}: {error}") from error

    def _run(self, end: EndSpec, config: RunConfig, model: PhysicsModel) -> RunReport:
        """Binding errors (AdapterError, KernelConfigError, SignalConfigError and the rest, all ValueError or
        RuntimeError) escape to `run`, which types them as DriverError with the cause kept (invariant 7)."""
        payloads: dict[str, str] = {}
        integrity = self._integrity_config()
        model, snap_lines = _rope_snap_gate(model, integrity)
        fitting_lines: tuple[str, ...] = ()
        fixed_changes = False
        if self._payload is not None:
            name, carrier, mass, _ = self._payload
            fixed = self._payload_fixed()
            rope = self._payload_rope(name)
            fixed_changes = fixed and rope is None and self._payload_changes()
            if rope is not None and not fixed:
                raise DriverError(f"payload '{name}': hangs on rope '{rope.name}'; a mid-run release has no rope form")
            fitting: float | None = None
            if rope is not None:
                fitting, line = self._fitting(rope.name, name)
                fitting_lines = (line,)
            try:
                model = with_payload(model, name, carrier, mass, fixed, rope, self._starts, fitting, self._payload_drag)
            except BuildError as failure:
                raise DriverError(str(failure)) from failure
            if self._payload_drag and model.air_density is not None:
                fitting_lines = (*fitting_lines, payload_note(name, PAYLOAD_EDGE))
            if not fixed:
                payloads[name] = carrier
        gains: dict[str, dict[str, Any]] = {}
        if integrity is not None and len(integrity.fastener_break()) > 0:
            try:
                model, welds = breakable_fastenings(model, sorted(integrity.fastener_break()))
                payloads.update(welds)
                listed = integrity.fastener_break()
                named = {str(item.body_b): str(item.name) for item in model.fastenings if str(item.name) in listed}
                for welded in sorted(welds):
                    gains[welded] = weld_gains(model, welded, payloads, self._heaviest_payload(), named.get(welded))
            except BuildError as failure:
                raise DriverError(str(failure)) from failure
        step = float(1 / config.physics_rate)
        tier1: Tier1Setup | None = None
        springs: tuple[int, ...] | None = None
        prepared_native = prepare_native_model(
            model,
            self._starts,
            step,
            payloads,
            config.physics_substeps,
            static_start=config.physics_static_start,
            integrator=config.physics_integrator,
            rho_inf=config.physics_rho_inf,
        )
        scheme = Scheme(config.physics_integrator, config.physics_rho_inf)
        # The native adapter is the only one, so that line says no more than the next, which names its step.
        first = Approximation(f"physics adapter: {NATIVE_ADAPTER}", prepared_native.report[0].plain)
        motors: tuple[Approximation, ...] = ()
        if self._build is not None:
            motors = stepper_step_lines(self._build, 1 / config.physics_rate, config.physics_static_start)
        self.approximations = (first, *motors, *prepared_native.report)
        if self._build is not None:
            self.approximations = (
                *self.approximations,
                *own_lines(unused_value_lines(self._build.design, self._registry(self._build))),
                *own_lines(component_mass_lines(self._build.design, self._registry(self._build))),
            )
        prepared = core.PreparedModel(prepared_native.model_json, "", prepared_native.version)
        document = json.loads(prepared_native.model_json)
        if gains:
            names = [str(body.name) for body in model.bodies]
            for entry in document["payloads"]:
                welded = names[int(entry["body"])]
                if welded in gains:
                    entry["weld"] = gains[welded]
        if self._evaluate_from() > 0.0:
            document["carried_evaluation_start"] = self._evaluate_from()
            document["rope_snap_evaluation_start"] = self._evaluate_from()
        if fixed_changes and self._payload is not None:
            document["fixed_payloads"] = [[str(body.name) for body in model.bodies].index(self._payload[0])]
        if gains or self._evaluate_from() > 0.0 or fixed_changes:
            prepared = core.PreparedModel(json.dumps(document), "", prepared_native.version)
        tier1 = self._tier1_setup(model, document)
        springs = self._first_springs(document)
        self.approximations = (*self.approximations, *snap_lines)
        adapter = core.make_physics_adapter(self.adapter)
        rate = _rate(config.physics_rate)
        adapter.load(prepared, rate)
        run_config = core.RunConfig()
        run_config.physics_rate = rate
        run_config.seed = config.seed
        if config.control_rate is not None:
            run_config.control_rate = _rate(config.control_rate)
        kernel = core.make_kernel(run_config)
        party = core.PhysicsPartyConfig()
        party.rate = rate
        party.inputs = []
        signals = self._signals()
        if signals:
            party.inputs = ["signals.physics_inputs"]
        if tier1 is not None and tier1.publishes_requests:
            party.model_requests = MODEL_REQUESTS
        decay_record = adapter.scheme_decay_record()
        efficiency_record = adapter.efficiency_damping_record()
        carried_record = adapter.carried_record()
        static_record = adapter.static_start_record()
        tier_record = adapter.tier_record()
        rope_record = adapter.rope_record()
        if not scheme.tier:
            contact_record = adapter.contact_activation_record()
            light = contact_activation_lines(model, contact_record.values(), config.physics_substeps)
            self.approximations = (*self.approximations, *light)
        physics = core.PhysicsParty(adapter, party)
        self._schedule_physics(physics, model)
        kernel.register_party(physics)
        halt = False
        self.integrity_trace = None
        if tier1 is not None:
            halt = self._halt()
            self.approximations = (*self.approximations, *tier1.approximations)
            settings = core.IntegrityPartyConfig()
            settings.name = PARTY
            settings.rate = rate
            settings.halt_on_crossing = halt
            start = self._evaluate_from()
            if start > 0.0:
                settings.evaluate_from = core.SimTime(math.ceil(Fraction(repr(start)) * config.base_rate))
                self.approximations = (*self.approximations, *own_lines([window_note(start)]))
            self.integrity_trace = core.IntegrityTrace()
            watcher = core.IntegrityParty(tier1.limits, settings, self.integrity_trace)
            if carried_record is not None:
                watcher.watch_validity(carried_record.validity_source())
            kernel.register_party(watcher)
            if halt:
                kernel.set_end_triggers(core.EndTriggers(None, "", PARTY))
        self.labels = {}
        if signals:
            mass_changes: list[tuple[int, float]] = []
            if fixed_changes:
                mass_changes = self._mass_changes()
            self._register_signals(kernel, config, model, sorted(payloads), mass_changes)
        stop = end.max_tick
        if end.at_tick is not None:
            stop = min(stop, end.at_tick)
        sink = core.InMemoryRecorderSink()
        for subscriber in self._subscribers:
            sink.subscribe(subscriber)
        report = kernel.run(core.EndCondition(_seconds(stop, config.base_rate)), sink)
        bodies = (*(body.name for body in model.bodies), *member_node_names(model))
        if decay_record is not None:
            decays = [(int(joint), float(decay)) for joint, decay in decay_record.values()]
            undamped = undamped_motors(self._build)
            modes = driven_mode_lines(model, decays, scheme, config.physics_substeps, undamped)
            self.approximations = (*self.approximations, *modes)
        if tier_record is not None:
            self.approximations = (*self.approximations, *tier_lines(tier_record.values(), config.physics_substeps))
        if rope_record is not None:
            self.approximations = (
                *self.approximations,
                *rope_lines(model, rope_record.values(), config.physics_substeps),
            )
        if efficiency_record is not None:
            flagged_damping = [
                (int(index), float(ratio), float(time)) for index, ratio, time in efficiency_record.values()
            ]
            self.approximations = (
                *self.approximations,
                *efficiency_damping_lines(model, flagged_damping, config.physics_substeps),
            )
        validity: tuple[CarriedValidity, ...] = ()
        if carried_record is not None:
            carried_values = carried_record.values()
            self.approximations = (
                *without_ringing_advice(self.approximations, model, carried_values),
                *carried_member_lines(model, carried_values),
                *carried_validity_lines(model, carried_values),
            )
            validity = carried_validity(model, carried_values)
        not_valid = flagged(validity)
        recorder = Recorder(config.base_rate, model_columns(model, sorted(payloads)), bodies)
        decoded: list[RowEvent] = []
        if self._runner is not None:
            decoded = [RowEvent(tick, "controller", kind, detail) for tick, kind, detail in self._runner.events]
            decoded.sort(key=lambda event: event.time)
        digests = CouplingDigests()
        for raw in sink.drain_blocks():
            block = row_block(raw, decoded, not_valid, config.base_rate, digests)
            decoded = decoded[_taken(block, decoded) :]
            recorder.write_block(block)
        if rope_record is not None:
            held = held_tensions(rope_record.values())
            self.approximations = (*self.approximations, *held_rope_lines(model, held, self._evaluate_from()))
        if self._build is not None and self._build.physics is not None:
            stated = stated_ratios(self._build, self._registry(self._build))
            built = self._build.physics
            lines = (*member_mass_lines(built), *run_damping_lines(built, model, self._payload, stated))
            kinds = {str(item.name): transmission_kind(item) for item in model.transmissions}
            self.approximations = (*self.approximations, *own_lines(lines, kinds))
        if len(motors) > 0:
            self.approximations = (*motor_step_first(self.approximations),)
        if carried_record is not None:
            takes = carried_record.takes_substeps
            self.approximations = (*within_reach(self.approximations, config.physics_substeps, takes),)
        self.subscriber_errors = tuple(str(error) for error in sink.subscriber_errors())
        self._view = RecordingView(
            recorder.recording(),
            Kinematics.of(model),
            self.approximations,
            self.labels,
            self._actuators(),
            self._states(),
            validity,
            springs,
        )
        reason: EndReason = "max_duration"
        if end.at_tick is not None and end.at_tick <= end.max_tick:
            reason = "end_time"
        notes: tuple[str, ...] = fitting_lines
        if static_record is not None:
            notes = (*notes, *static_start_lines(static_record.values(), model))
        if len(self.slow_path) > 0:
            period = int(config.base_rate / config.physics_rate)
            notes = (*notes, slow_path_line(self.slow_path, -(-int(report.ticks) // period)))
        if tier1 is not None and self.integrity_trace is not None:
            notes = (*notes, *trace_notes(tier1.limits, self.integrity_trace))
        if report.end_reason == core.EndReason.party_state:
            reason = "integrity_halt"
            notes = (*notes, self._halt_line(int(report.ticks), config.base_rate))
        level = level_line(cpu_math_features(), platform.machine())
        if level is not None:
            notes = (*notes, level)
        error: str | None = None
        if report.outcome == core.RunOutcome.run_error:
            reason = "run_error"
            fault = report.fault
            error = "run error"
            if fault is not None:
                error = f"{fault.party}: {fault.cause}"
        sink_errors = list(dict.fromkeys([str(item) for item in report.sink_errors] + list(self.subscriber_errors)))
        if len(sink_errors) > 0 and error is None:
            reason = "run_error"
            error = "recorder: " + "; ".join(sink_errors)
        hook_errors: tuple[str, ...] = ()
        if self._runner is not None:
            hook_errors = tuple(self._runner.hook_errors)
        if len(hook_errors) > 0 and error is None:
            reason = "run_error"
            error = "; ".join(hook_errors)
        return RunReport(
            reason,
            int(report.ticks),
            config.base_rate,
            error,
            tuple(sink_errors),
            hook_errors,
            self.approximations,
            notes,
            self._firmware_files,
        )

    def _integrity_config(self) -> IntegrityConfig | None:
        if self._build is None:
            return None
        try:
            return self._tier1.configuration(self._build)
        except IntegrityError as error:
            raise DriverError(f"integrity: {error}") from error

    def _tier1_setup(self, model: PhysicsModel, native: Mapping[str, Any]) -> Tier1Setup | None:
        if self._build is None:
            return None
        try:
            return self._tier1(self._build, model, native)
        except IntegrityError as error:
            raise DriverError(f"integrity tier 1: {error}") from error

    @staticmethod
    def _first_springs(document: Mapping[str, Any]) -> tuple[int, ...] | None:
        """Each lumped member's first node spring in the prepared native document's order, which run-time bodies
        shift: tier 2 reads its `model_change` spring offsets by it (INT-028, ruling 72). None when a joint type has
        no place in the order: tier 2 then refuses a spring offset with that error, and a run without one is
        unaffected."""
        try:
            return tuple(first_springs(document))
        except IntegrityError:
            return None

    def _halt(self) -> bool:
        """The case's `integrity.halt_on_crossing`, false when the case has no integrity section (rulings 4, 50)."""
        case = self._case
        if case is not None and case.integrity is not None:
            return case.integrity.halt_on_crossing
        return False

    def _evaluate_from(self) -> float:
        """The case's `integrity.evaluate_from` (s), 0 when the case has no integrity section (TST-044)."""
        case = self._case
        if case is not None and case.integrity is not None:
            return case.integrity.start_seconds()
        return 0.0

    def _halt_line(self, ticks: int, base_rate: Fraction) -> str:
        """The report line of a halted run (INT-026, ruling 51): what crossed, by how much, and when."""
        seconds = float(Fraction(ticks) / base_rate)
        what = "its first tier 1 crossing"
        if self.integrity_trace is not None and len(self.integrity_trace.crossings) > 0:
            first = self.integrity_trace.crossings[0]
            what = (
                f"the {first.quantity} of '{first.element}' at {first.value:.12g} against the limit "
                f"{first.limit:.12g} at {float(Fraction(int(first.time.count())) / base_rate):.12g} s"
            )
        return f"integrity halt: the run ended at {seconds:.12g} s on {what} (INT-026)"

    def _states(self) -> dict[str, str]:
        if self._build is None or self._build.design.firmware is None:
            return {}
        return dict(self._build.design.firmware.state_codes)

    def _actuators(self) -> dict[str, str]:
        """Each actuator instance's shaft joint: `actuator:<name>.position` reads it (TST-038)."""
        actuators: dict[str, str] = {}
        if self._build is None:
            return actuators
        for instance in self._build.wiring.instances:
            if instance.category == "actuator":
                for mount in instance.mounts:
                    if mount.kind == "shaft" and mount.joint is not None:
                        actuators[instance.name] = mount.joint
        return actuators

    def _case_payload(self) -> str | None:
        if self._payload is None:
            return None
        return self._payload[0]

    def _payload_rope(self, name: str) -> NeutralRope | None:
        """The design rope ending at the case payload `name` (BLD-032), if any."""
        if self._build is None:
            return None
        for rope in self._build.payload_ropes:
            if rope.to_body == name:
                return rope
        return None

    def _fitting(self, rope: str, payload: str) -> tuple[float, str]:
        """The end fitting mass (kg) of the design rope `rope` from its part's `end_fitting_mass` (LIB-020) and the
        build-note line naming it."""
        if self._build is None:
            raise DriverError(f"rope '{rope}': no build")
        for entry in self._build.design.ropes:
            if entry.name == rope:
                part = str(entry.part)
                value = self._registry(self._build).part(part).values.get("end_fitting_mass")
                if not isinstance(value, float):
                    raise DriverError(f"rope '{rope}': part '{part}' states no end_fitting_mass")
                line = (
                    f"rope '{rope}': payload '{payload}' hangs from the end fitting '{payload}_shackle' of "
                    f"{value!r} kg (part '{part}' end_fitting_mass, LIB-020)"
                )
                return value, line
        raise DriverError(f"rope '{rope}': not a rope of the design")

    def _heaviest_payload(self) -> dict[str, float]:
        """The case payload's heaviest mass over the run (its start mass and every payload change), which a
        breakable fastening holding it is sized for (INT-030)."""
        if self._payload is None:
            return {}
        heaviest = self._payload[2]
        for fault in self._physics_faults:
            if fault.kind == "payload_change":
                heaviest = max(heaviest, float(dict(fault.parameters)["mass"]))
        return {self._payload[0]: heaviest}

    def _payload_fixed(self) -> bool:
        """Ruling 24: a payload attached at t = 0 that no fault releases is a fixed child of its carrier, which the
        native document names in `fixed_payloads` when a fault changes its mass (TST-052); a released or never-attached
        one is welded (BLD-036)."""
        if self._payload is None or not self._payload[3]:
            return False
        for fault in self._physics_faults:
            if fault.kind == "payload_change" and float(dict(fault.parameters)["mass"]) == 0.0:
                return False
        return True

    def _payload_changes(self) -> bool:
        return any(fault.kind == "payload_change" for fault in self._physics_faults)

    def _mass_changes(self) -> list[tuple[int, float]]:
        """(base tick, mass kg) of each payload change, as `_schedule_physics` gives them to the engine (TST-052)."""
        return [
            (fault.start_tick, float(dict(fault.parameters)["mass"]))
            for fault in self._physics_faults
            if fault.kind == "payload_change"
        ]

    def _schedule_physics(self, physics: Any, model: PhysicsModel) -> None:
        """Slip on the transmission named by its instance, payload changes on the payload carried by the target body
        (by the payload's body index; 0 kg releases it to the world, carrier -1), each at its tick (TST-015,
        TST-020)."""
        transmissions = [item.name for item in model.transmissions]
        body = 0
        if self._payload is not None:
            body = [item.name for item in model.bodies].index(self._payload[0])
        for fault in self._physics_faults:
            parameters = dict(fault.parameters)
            if fault.kind == "slip":
                if fault.target not in transmissions or fault.end_tick is None:
                    raise DriverError(f"fault 'slip': no transmission '{fault.target}' in the model")
                physics.schedule_slip(
                    transmissions.index(str(fault.target)),
                    core.SimTime(fault.start_tick),
                    core.SimTime(fault.end_tick),
                    float(parameters["fraction"]),
                )
                continue
            if self._payload is None or not self._payload[3] or self._payload[1] != fault.target:
                raise DriverError(f"fault 'payload_change': no payload attached to '{fault.target}' at the start")
            mass = float(parameters["mass"])
            if mass == 0.0:
                physics.schedule_payload_change(body, core.SimTime(fault.start_tick), carrier=-1)
            else:
                physics.schedule_payload_change(body, core.SimTime(fault.start_tick), mass=mass)
        if self._payload is not None and not self._payload[3]:
            physics.schedule_payload_change(body, core.SimTime(0), carrier=-1)

    def _register_signals(
        self,
        kernel: Any,
        config: RunConfig,
        model: PhysicsModel,
        payloads: Sequence[str],
        mass_changes: Sequence[tuple[int, float]],
    ) -> None:
        """`mass_changes` are the fixed case payload's, which its brakes follow (TST-052)."""
        build = self._build
        if build is None:
            raise DriverError("run before load")
        seeds = dict(config.module_seeds)
        try:
            layer, externals, labels, _, self.slow_path = signal_layer(
                build,
                model,
                config.physics_rate,
                seeds.get("signals", config.seed),
                self._faults,
                config.base_rate,
                config.control_rate,
                payloads,
                self._case_payload(),
                self._registry(build),
                config.signals_slow_path,
                config.controller_mode == "emulated",
                mass_changes,
            )
            self.approximations = (*self.approximations, *tier_approximations(build, self._registry(build)))
            state = RunnerState(externals=externals)
            firmware = build.design.firmware
            if firmware is not None and config.control_rate is not None:
                state.event_names = {int(code): entry.name for code, entry in firmware.event_codes.items()}
                state.event_arguments = {int(code): entry.argument for code, entry in firmware.event_codes.items()}
                state.fault_names = {int(code): name for code, name in firmware.fault_codes.items()}
                state.state_names = {int(code): name for code, name in firmware.state_codes.items()}
                state.track_faults = len(firmware.fault_codes) > 0
                state.axes = event_axes(build)
                state.control_period = int(config.base_rate / config.control_rate)
            for command in sorted(self._commands, key=lambda item: item.tick):
                state.commands.append((command.tick, operator_message(build, command)))
            for fault in self._faults:
                if fault.kind == "estop_press":
                    if fault.end_tick is None:
                        raise WiringError("fault 'estop_press': needs a window")
                    state.presses.append((str(fault.target), fault.start_tick, fault.end_tick))
            self.labels = labels
            self._runner = state
            kernel.register_party(RunnerParty(state, kernel.config))
            kernel.register_party(layer)
            if build.design.firmware is not None:
                if config.control_rate is None:
                    raise DriverError("a firmware design needs a control rate")
                renode = None
                if config.controller_mode == "emulated":
                    refusals = emulated_refusals(build, self._faults)
                    if refusals:
                        raise WiringError("\n".join(refusals))
                    renode = config.renode
                controller, self._firmware_files = controller_party(
                    build, config.control_rate, work_directory(), renode, config.seed
                )
                for fault in self._freezes:
                    if fault.end_tick is None:
                        raise WiringError("fault 'controller_freeze': needs a window")
                    controller.schedule_freeze(core.SimTime(fault.start_tick), core.SimTime(fault.end_tick))
                kernel.register_party(controller)
        except WiringError as error:
            raise DriverError(str(error)) from error
        except (ValueError, RuntimeError, TypeError) as error:
            raise DriverError(f"signal layer: {type(error).__name__}: {error}") from error

    def recording(self) -> RecordingView:
        if self._view is None:
            raise DriverError("no recording before run")
        return self._view


def _canonical_crossings(
    record: TickRecord, not_valid: Mapping[str, CarriedValidity] | None = None, time: float = 0.0
) -> TickRecord:
    """Tier 1 crossing events, counted or before the evaluation start (TST-044), with the detail text of
    `IntegrityCrossing.detail()` (the party writes the same JSON with C++ number formatting). A counted crossing of a
    member the engine flagged (ruling 69), in a row stamped after the flagged step's start (`time` the row's, s),
    becomes kind `integrity_not_valid`: recorded, never counted (rulings 69, 72)."""
    kinds = (INTEGRITY_KIND, BEFORE_EVALUATION_KIND)
    if not any(event.kind in kinds for event in record.events):
        return record
    events = []
    for event in record.events:
        if event.kind in kinds:
            crossing = IntegrityCrossing.parse(event.detail)
            event = replace(event, detail=crossing.detail())
            found: CarriedValidity | None = None
            if not_valid is not None:
                found = not_valid.get(crossing.member)
            if event.kind == INTEGRITY_KIND and found is not None and found.covers(time):
                event = replace(event, kind=NOT_VALID_KIND)
        events.append(event)
    return replace(record, events=tuple(events))


def carried_validity(model: PhysicsModel, values: Sequence[tuple[Any, ...]]) -> tuple[CarriedValidity, ...]:
    """The engine's validity record per carrying member (ENG-052, ruling 69) from `CarriedRecord.values()` (document
    order: ..., work J, force, quasi-static deflection, largest ratio, unresolved, unresolved from s), named by the
    structural member the integrity table uses."""
    out: list[CarriedValidity] = []
    for member, value in zip(model.lumped_members, values, strict=True):
        if len(member.carries) == 0:
            continue
        name = member.structural_member or member.name
        out.append(CarriedValidity(str(name), bool(value[8]), float(value[9]), float(value[7]), float(value[4])))
    return tuple(out)


def model_columns(model: PhysicsModel, payloads: Sequence[str] = ()) -> dict[str, Columns]:
    """Column labels of the index-column series from the neutral model (REC-018, ruling 18): joints in body order
    (prismatic m and N, revolute and the rest rad and N m), transmissions and payload bodies by name."""
    joints: list[str] = []
    positions: list[str] = []
    torques: list[str] = []
    for body in model.bodies:
        if body.joint is None:
            continue
        joints.append(body.joint.name)
        if body.joint.type == "prismatic":
            positions.append("m")
            torques.append("N")
        else:
            positions.append("rad")
            torques.append("N*m")
    columns = {
        JOINT_POSITIONS: Columns(tuple(joints), tuple(positions)),
        DRIVE_TORQUE: Columns(tuple(joints), tuple(torques)),
        DRIVE_DRIVEN: Columns(tuple(joints)),
    }
    transmissions = tuple(item.name for item in model.transmissions)
    if len(transmissions) > 0:
        for field in ("slip", "slipping", "shaft_load_torque", "force", "stretch", "power_flow"):
            columns[f"physics/transmissions/{field}"] = Columns(transmissions)
    if len(payloads) > 0:
        for field in ("body", "carrier", "attached", "force"):
            columns[f"physics/payloads/{field}"] = Columns(tuple(payloads))
    members = tuple(member.structural_member or member.name for member in model.lumped_members)
    if len(members) > 0:
        for path in MEMBER_SERIES:
            columns[path] = Columns(members)
    ropes = tuple(rope.name for rope in model.ropes)
    if len(ropes) > 0:
        for path in ROPE_SERIES:
            columns[path] = Columns(ropes)
    return columns


# ===== Archives =========================================================


def _pairs(pairs: tuple[tuple[str, str], ...] | None) -> list[list[str]] | None:
    if pairs is None:
        return None
    return [list(item) for item in pairs]


def _case_file(case_hash: str, candidates: Sequence[Path]) -> bytes:
    for path in candidates:
        if path.is_file() and blob_hash(path) == case_hash:
            return path.read_bytes()
    return b""


class RecordArchiver:
    """`Archiver` through `mechsim.record`: identity, end, rows, kinematics and run metadata in one HDF5 file. The
    design file, the case file and the design's own files beside it are the bytes the runner took when the run was made
    (`RunMetadata`, REC-030). A file on the disk is read only for metadata without them: the design's under the
    designs root, the case's among the files the run named (`for_run`), else under the cases root, by the blob hash the
    metadata has (FAC-013, REC-013)."""

    def __init__(
        self,
        designs_root: Path,
        cases_root: Path = CASES_ROOT,
        repository: Path = ROOT,
        case_files: Sequence[Path] | None = None,
    ) -> None:
        self._designs_root = designs_root
        self._cases_root = cases_root
        self._repository = repository
        self._case_files: tuple[Path, ...] | None = None
        if case_files is not None:
            self._case_files = tuple(case_files)

    def for_run(self, designs_root: Path, case_files: Sequence[Path]) -> RecordArchiver:
        """This archiver for a run over `designs_root` that ran one of `case_files`."""
        return RecordArchiver(designs_root, self._cases_root, self._repository, case_files)

    def _candidates(self) -> Sequence[Path]:
        if self._case_files is not None:
            return self._case_files
        return sorted(self._cases_root.rglob("*.yaml"))

    def design_files(self, path: Path) -> tuple[tuple[str, bytes], ...] | None:
        return archived_design_files(path)

    def write(self, path: Path, recording: Any, metadata: RunMetadata) -> str:
        if not isinstance(recording, RecordingView):
            raise DriverError("the record archiver writes recordings of the core driver")
        report = metadata.report
        design_path = self._designs_root / metadata.design_name / DESIGN_FILE
        design_file = metadata.design_file
        if len(design_file) == 0 and design_path.is_file():
            design_file = design_path.read_bytes()
        case_file = metadata.case_file
        if len(case_file) == 0:
            case_file = _case_file(metadata.case_hash, self._candidates())
        control_rate = recording.recording.base_rate
        if metadata.control_rate is not None:
            control_rate = metadata.control_rate
        identity = RunIdentity(
            design_name=metadata.design_name,
            design_version=metadata.design_version,
            design_source_hash=metadata.design_hash,
            test_case_id=metadata.case_id,
            test_case_hash=metadata.case_hash,
            seed=metadata.seed,
            controller_mode=metadata.controller_mode or "none",
            physics_rate=recording.recording.base_rate,
            control_rate=control_rate,
            repository_commit=repository_commit(self._repository),
            tool_version=tool_version(),
            design_file=design_file,
            test_case_file=case_file,
            physics_adapter=metadata.physics_adapter,
            physics_static_start=metadata.physics_static_start,
            signals_slow_path=metadata.signals_slow_path,
            physics_integrator=metadata.physics_integrator,
            physics_rho_inf=metadata.physics_rho_inf,
            cpu_math_features=cpu_math_features(),
            design_folder=metadata.design_folder,
        )
        fault: RunFault | None = None
        outcome = "end_condition_met"
        if report.errored:
            outcome = "run_error"
            fault = RunFault("run", report.end_tick, report.error or "")
        end = RunEnd(outcome, report.end_tick, report.end_tick, fault)
        extra = {
            "run_id": metadata.run_id,
            "end_reason": report.reason,
            "error": report.error or "",
            "sweep": json.dumps(metadata.sweep),
            "bindings": json.dumps([list(item) for item in metadata.bindings]),
            "kinematics": recording.kinematics.to_json(),
            "approximations": json.dumps(list(recording.approximations)),
            PLAIN_KEY: plain_json(recording.approximations),
            "labels": json.dumps(recording.labels, sort_keys=True),
            "actuators": json.dumps(recording.actuators, sort_keys=True),
            "states": json.dumps(recording.states, sort_keys=True),
            "sink_errors": json.dumps(list(report.sink_errors)),
            "hook_errors": json.dumps(list(report.hook_errors)),
            "members": members_json(metadata.members),
            **_notes_entry(report.notes),
            "variation": json.dumps(_pairs(metadata.variation)),
        }
        if metadata.material_overrides is not None:
            extra[MATERIAL_OVERRIDES_KEY] = metadata.material_overrides.text
            extra[f"{MATERIAL_OVERRIDES_KEY}_sha256"] = metadata.material_overrides.sha256
        if metadata.integrity is not None:
            extra["integrity"] = metadata.integrity.to_json()
        if len(recording.validity) > 0:
            extra[VALIDITY_KEY] = validity_json(recording.validity)
        write_record_archive(path, identity, end, recording.recording, extra)
        return hashlib.sha256(path.read_bytes()).hexdigest()


def _notes_entry(notes: tuple[str, ...]) -> dict[str, str]:
    """Archive key of the run's report notes, written only when there are any so other archives keep their bytes, and
    that of their plain texts, written only when one has such a text (SCO-013, REC-012)."""
    if len(notes) == 0:
        return {}
    entries = {"notes": json.dumps(list(notes))}
    if any(isinstance(note, Approximation) for note in notes):
        entries[NOTES_PLAIN_KEY] = plain_json(notes)
    return entries


def held_rope_lines(model: PhysicsModel, held: Sequence[float], start: float) -> tuple[Approximation, ...]:
    """One line per rope that a step begun before the evaluation start pulled with more than its breaking tension
    (INT-031, PHY-036, ruling 75): the engine held that snap back, so the rope did not snap then. `held` is the engine's
    held tension per rope, the largest such force (`held_tensions`)."""
    lines: list[Approximation] = []
    for rope, tension in zip(model.ropes, held, strict=True):
        if rope.breaking_tension is None or not tension > float(rope.breaking_tension):
            continue
        detail = (
            f"rope '{rope.name}': before the evaluation start {start:.6g} s a step pulled it with {tension:.6g} N, "
            f"above its breaking tension {float(rope.breaking_tension):.6g} N; the engine holds a snap back before the "
            "start, so the rope did not snap then (INT-031, PHY-036, ruling 75)"
        )
        text = (
            f"before {start:.6g} s, where nothing is judged, the pull reached {number_text(tension)} N, more than "
            f"the {number_text(float(rope.breaking_tension))} N the rope bears, and the rope was kept whole. If that "
            "pull is real, the rope is too weak."
        )
        lines.append(Approximation(detail, Plain(text, "Rope", ((str(rope.name), ""),))))
    return tuple(lines)


def _rope_snap_gate(
    model: PhysicsModel, integrity: IntegrityConfig | None
) -> tuple[PhysicsModel, tuple[Approximation, ...]]:
    """Rope snap is a tier 2 entry of `integrity.yaml` (INT-031, ruling 53): without it every rope's breaking tension
    is dropped from the run's model, with one report line per rope that stated one."""
    if integrity is not None and integrity.rope_snap():
        return model, ()
    stated = [rope for rope in model.ropes if rope.breaking_tension is not None]
    if len(stated) == 0:
        return model, ()
    ropes = tuple(rope.model_copy(update={"breaking_tension": None}) for rope in model.ropes)
    text = (
        "cannot break in this run, whatever the pull. To let a rope break at the breaking tension of the part, list "
        "`check: rope_snap` with `tier: 2` in `integrity.yaml`."
    )
    lines = tuple(
        Approximation(ROPE_SNAP_OFF.format(rope.name), Plain(text, "Rope", ((str(rope.name), ""),))) for rope in stated
    )
    return model.model_copy(update={"ropes": ropes}), lines


# ===== Services =========================================================
def slow_path_line(instances: Sequence[tuple[str, str, int]], layer_steps: int) -> str:
    """The report line of a run with slow-path components (LIB-009): each instance, its type and the calls into
    Python the layer makes on it per layer step (`python_calls`: the layer methods its class defines in Python), and
    their total over the run's layer steps."""
    names = ", ".join(f"{instance} ({kind}, {calls} per step)" for instance, kind, calls in instances)
    total = sum(calls for _, _, calls in instances) * layer_steps
    return (
        f"slow path: {len(instances)} component(s) on the Python tier: {names}; {total} calls into Python over "
        f"{layer_steps} layer steps"
    )


def core_builder(design: Design, adapter: str = DEFAULT_PHYSICS_ADAPTER, registry: Registry | None = None) -> CoreBuild:
    """The run's catalog (`design_registry(design, registry)`: LIB-016, DES-060) and the shipped chips, the shipped
    materials with the design's overrides (MAT-020); members flexible as the design states them. `adapter` is checked
    (TST-040: a retired adapter is refused by name) and otherwise does not shape the build."""
    refusal = adapter_refusal(adapter)
    if refusal is not None:
        raise DriverError(refusal)
    try:
        known = design_registry(design, registry)
    except DesignError as error:
        # Without its catalog nothing more of the design can be asked.
        raise DriverError(str(error)) from error
    try:
        return build(design, known, design_materials(design))
    except BuildError as error:
        cause: Exception = error
        failures = error.failures
    except (DesignError, MaterialError) as error:
        cause = error
        failures = [str(error)]
    lines = design_problems(design, known, core_wiring.ROOT, failures=failures, builds=True)
    raise DriverError("\n".join(lines)) from cause


def run_problems(design: Design, registry: Registry | None = None) -> list[str]:
    """What `mechsim validate` says no run of the design starts with (DES-058)."""
    return design_problems(design, design_registry(design, registry), core_wiring.ROOT, builds=True)


def core_services(designs_root: Path = DESIGNS_ROOT, registry: Registry | None = None) -> Services:
    """The runner's real services: a fresh `CoreDriver` per run, the builder, the record archiver, and integrity
    over the recording when the design has an `integrity.yaml` beside its design file (INT-022), and its build-time
    design rules before the run (INT-038). `registry` (default the shipped catalog), with the catalog folder the design
    names (DES-060), is the run's: overrides are checked and the design is built against it (LIB-016), and the integrity
    checks and rules look their parts up in it. The
    driver, integrity and the rules read the run's own design folder; `designs_root` is where the runner finds a case's
    design by name, and the archiver's root until a run names its files (`RecordArchiver.for_run`, FAC-013)."""
    builder: Builder = core_builder
    rules: Callable[[Any, Path], RulesReport | None] = rules_for_build
    if registry is not None:
        builder = partial(core_builder, registry=registry)
        rules = partial(rules_for_build, registry=registry)
    return Services(
        driver=partial(CoreDriver, designs_root=designs_root, registry=registry),
        builder=builder,
        registry=registry,
        archiver=RecordArchiver(designs_root),
        designs_root=designs_root,
        integrity=IntegrityService(designs_root, registry=registry),
        rules=rules,
        emulated=emulated_refusals,
        problems=partial(run_problems, registry=registry),
    )
