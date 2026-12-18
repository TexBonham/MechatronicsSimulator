"""The recording path against its old pure-Python form (REC-028, REC-022, invariant 4): the coupling digests and the
recorded rows of the C++ canonical text and the bulk row path are the ones the old code wrote, byte for byte.

The oracle below is the pre-M4-P2a implementation, verbatim: `_canonical`, `payload_digest`, `coupling_sample` and
`tick_record` as `mechsim/testing/core_driver.py` held them. Every comparison is exact (strings and bytes): the
canonical text is the digest's whole input, so equal texts give equal digests and any difference is a failure.
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from collections.abc import Mapping, Sequence
from fractions import Fraction
from typing import Any

import numpy as np
import pytest

from mechsim import _core as core
from mechsim.record import Recorder
from mechsim.record.layout import Recording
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
    RecordError,
    RopeTension,
    SeriesSample,
    TickRecord,
    TransmissionState,
    Wrench,
)
from mechsim.record.tick import RecordedEvent as RowEvent
from mechsim.testing.core_driver import (
    CoreDriver,
    CouplingDigests,
    core_builder,
    coupling_samples,
    payload_digest,
    row_block,
    tick_record,
)
from mechsim.testing.driver import EndSpec, RunConfig
from mechsim.testing.runner import prepare
from mechsim.testing.schema import ROOT

P1 = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
G3 = ROOT / "test_cases" / "gantry" / "G3.yaml"
WORLD = 2**64 - 1

# ===== Oracle: the old code path, verbatim ==================================


def _vec(values: Sequence[float]) -> tuple[float, float, float]:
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


def oracle_text(value: Any) -> str:
    return json.dumps(_canonical(value), sort_keys=True, separators=(",", ":"))


def oracle_digest(value: Any) -> str:
    text = json.dumps(_canonical(value), sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def oracle_coupling_sample(name: str, value: Any) -> CouplingSample:
    if value is None:
        return CouplingSample(name, "none")
    if isinstance(value, bool):
        return CouplingSample(name, "flag", float(value))
    if isinstance(value, int):
        return CouplingSample(name, "integer", float(value))
    if isinstance(value, float):
        return CouplingSample(name, "real", value)
    return CouplingSample(name, "payload", float("nan"), oracle_digest(value))


def _body_index(value: Any) -> int:
    index = int(value)
    if index >= 2**63:
        return WORLD_BODY
    return index


def oracle_tick_record(row: Any, events: Mapping[int, Sequence[RowEvent]] | None = None) -> TickRecord:
    data = row.to_dict()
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
    coupling = data["coupling"]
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
        coupling=tuple(oracle_coupling_sample(name, coupling[name]) for name in sorted(coupling)),
    )


# ===== Edge values ==========================================================

# Floats the canonical text must spell as Python's repr does: signed zeros, infinities, NaN, the subnormal range and
# its ends, the normal limits, both sides of each switch between positional and exponent notation (decimal exponent
# -4/-5 and 16/17), integers past 2^53, and values whose shortest form has 17 digits.
EDGE_FLOATS = (
    0.0,
    -0.0,
    math.inf,
    -math.inf,
    math.nan,
    -math.nan,
    5e-324,
    -5e-324,
    1e-310,
    2.225073858507201e-308,
    2.2250738585072014e-308,
    1.7976931348623157e308,
    -1.7976931348623157e308,
    1e-4,
    9.999999999999999e-5,
    1e-5,
    0.00012345,
    1e15,
    1e16,
    9999999999999998.0,
    1.2345678901234567e16,
    float(2**53),
    float(2**53 + 2),
    float(2**64),
    0.1,
    1 / 3,
    -2.5,
    123.456,
    1e22,
    1e23,
    5e-5,
    0.30000000000000004,
)
STRINGS = (
    "",
    "plain",
    "é",
    "日本語",
    "\U0001f600 rope",
    'quote " and \\ back',
    "line\nfeed\ttab\r\b\f",
    "\x01\x1f\x7f",
)


def _random_floats(count: int) -> list[float]:
    """Seeded: random bit patterns cover every exponent, sign and mantissa shape, the subnormals included."""
    bits = np.random.default_rng(20261208).integers(0, 2**64, size=count, dtype=np.uint64)
    return [struct.unpack("<d", struct.pack("<Q", int(value)))[0] for value in bits]


def _cycle(values: Sequence[Any], index: int) -> Any:
    return values[index % len(values)]


def _physics_outputs(seed: int) -> Any:
    out = core.PhysicsOutputs()
    out.steps = 2**62 + seed
    bodies = []
    for index in range(3):
        body = core.BodyState()
        body.position = [_cycle(EDGE_FLOATS, seed + index + k) for k in range(3)]
        body.orientation = [_cycle(EDGE_FLOATS, seed + 2 * index + k) for k in range(4)]
        body.angular_velocity = [_cycle(EDGE_FLOATS, seed + 3 * index + k) for k in range(3)]
        body.linear_velocity = [_cycle(EDGE_FLOATS, seed + 5 * index + k) for k in range(3)]
        bodies.append(body)
    out.bodies = bodies
    joint = core.JointForce()
    joint.generalized_force = [_cycle(EDGE_FLOATS, seed + k) for k in range(5)]
    reaction = core.Wrench()
    reaction.moment = [-0.0, math.inf, 1e-310]
    reaction.force = [math.nan, 1e16, -1e-5]
    joint.reaction = reaction
    out.joints = [joint, core.JointForce()]
    constraint = core.ConstraintForce()
    constraint.force = [1.5, -0.0]
    constraint.translational_error = 5e-324
    constraint.rotational_error = -math.inf
    out.constraints = [constraint, core.ConstraintForce()]
    contact = core.ContactForce()
    contact.body_a = WORLD
    contact.body_b = 2**53 + 1
    contact.point = [0.1, 0.2, 0.30000000000000004]
    contact.force = [1e23, -1e22, 0.0]
    out.contacts = [contact]
    member = core.MemberEndLoads()
    start = core.Wrench()
    start.force = [1.0, 2.0, 3.0]
    member.start = start
    out.members = [member]
    rope = core.RopeTension()
    rope.tension = 12.5
    rope.max_tension = 13.0
    rope.slack = True
    out.ropes = [rope]
    transmissions = []
    for flow in (core.PowerFlow.Static, core.PowerFlow.Forward, core.PowerFlow.Backward, core.PowerFlow.Locked):
        transmission = core.TransmissionState()
        transmission.slip = _cycle(EDGE_FLOATS, seed)
        transmission.slipping = flow == core.PowerFlow.Forward
        transmission.power_flow = flow
        transmissions.append(transmission)
    out.transmissions = transmissions
    out.joint_positions = [_cycle(EDGE_FLOATS, seed + k) for k in range(len(EDGE_FLOATS))]
    torque = core.JointDriveTorque()
    torque.joint = WORLD
    torque.torque = -0.0
    out.joint_drive_torques = [torque]
    payload = core.PayloadState()
    payload.carrier = WORLD
    payload.attached = True
    payload.force = [0.0, -9.81, 1e-300]
    out.payloads = [payload, core.PayloadState()]
    changes = []
    for kind, source in (
        (core.ModelChangeKind.SpringOffset, core.ModelChangeSource.Spring),
        (core.ModelChangeKind.ConstraintDisabled, core.ModelChangeSource.Constraint),
        (core.ModelChangeKind.RopeSnapped, core.ModelChangeSource.Rope),
        (core.ModelChangeKind.PayloadMass, core.ModelChangeSource.Payload),
        (core.ModelChangeKind.SpringStiffness, core.ModelChangeSource.Spring),
        (core.ModelChangeKind.LoadReleased, core.ModelChangeSource.Constraint),
        (core.ModelChangeKind.PayloadAttached, core.ModelChangeSource.Payload),
    ):
        change = core.ModelChangeEvent()
        change.kind = kind
        change.source = source
        change.index = -(2**63)
        change.value = _cycle(EDGE_FLOATS, seed + len(changes))
        changes.append(change)
    out.model_changes = changes
    return out


def _physics_inputs() -> Any:
    inputs = core.PhysicsInputs()
    inputs.generalized_forces = [-0.0, math.nan, 2.5]
    wrench = core.BodyWrench()
    wrench.body = WORLD
    inner = core.Wrench()
    inner.moment = [math.inf, -math.inf, 1e-320]
    wrench.wrench = inner
    inputs.body_wrenches = [wrench]
    inputs.joint_drives = [core.JointDrive(3, 0.25, 1e6, -0.0, True), core.JointDrive()]
    return inputs


def _pin_inputs() -> Any:
    pins = core.PinInputs()
    pins.digital_in = [index % 2 for index in range(32)]
    pins.counter_delta = [-(2**31), 2**31 - 1, 0, -1, 5, 6, 7, 8]
    pins.adc_sample = [65535 - index for index in range(16)]
    pins.uart_rx = [255 - index for index in range(64)]
    pins.uart_rx_count = 65535
    replies = []
    for index in range(8):
        reply = core.BusReply()
        reply.tag = 65535 - index
        reply.bus = index % 4
        reply.device = 127 - index
        reply.status = index % 4
        reply.read_count = 32 - index
        reply.read = [(index * 37 + byte) % 256 for byte in range(32)]
        replies.append(reply)
    pins.bus_reply = replies
    pins.bus_reply_count = 8
    pins.bus_refused_tag = [index * 8191 for index in range(8)]
    pins.bus_refused_count = 255
    pins.bus_refused_bus = [3 - index % 4 for index in range(8)]
    pins.bus_refused_device = [255 - index for index in range(8)]
    pins.frame_ready = [1, 0, 1, 0]
    pins.frame_value = [-(2**31), 2**31 - 1, -1, 8388607]
    pins.frame_read_done = [0, 1, 0, 1]
    images = []
    for index in range(4):
        image = core.BusImage()
        image.bus = 3 - index
        image.device = 127 - index
        image.nack = index % 2
        image.registers = [(index * 53 + byte) % 256 for byte in range(256)]
        images.append(image)
    pins.bus_image = images
    pins.bus_image_count = 4
    pins.frame_word = [8388607, -8388608, -1, 1]
    return pins


def _pin_outputs() -> Any:
    pins = core.PinOutputs()
    pins.step_count = [2**32 - 1, 0, 1, 2, 3, 4, 5, 6]
    pins.direction = [1, 0, 1, 0, 1, 0, 1, 0]
    pins.uart_tx = list(range(64))
    pins.uart_tx_count = 7
    pins.state_code = 255
    pins.fault_code = 3
    entries = []
    for index in range(16):
        entry = core.EventLogEntry()
        entry.code = index
        entry.arg = 65535 - index
        entries.append(entry)
    pins.event_log = entries
    pins.event_count = 16
    requests = []
    for index in range(8):
        request = core.BusRequest()
        request.bus = 3 - index % 4
        request.device = index
        request.write_count = 16 - index
        request.read_count = 32 - index
        request.write = [(index * 29 + byte) % 256 for byte in range(16)]
        request.tag = 65535 - index
        requests.append(request)
    pins.bus_request = requests
    pins.bus_request_count = 255
    pins.frame_read = [25, 26, 27, 0]
    pins.peripheral_epoch = 2**32 - 1
    pins.peripheral_reset_cause = core.PeripheralResetCause.brownout
    log = []
    for index in range(64):
        entry = core.BusLogEntry()
        entry.bus = index % 4
        entry.device = 127 - index
        entry.reg = 255 - index
        entry.read = index % 2
        entry.count = 28 - index % 28
        entry.data = [(index * 41 + byte) % 256 for byte in range(28)]
        log.append(entry)
    pins.bus_log = log
    pins.bus_log_count = 64
    return pins


def _operator_commands() -> Any:
    messages = [core.OperatorMessage(text, [_cycle(EDGE_FLOATS, index)]) for index, text in enumerate(STRINGS)]
    messages.append(core.OperatorMessage("empty", []))
    return core.OperatorCommands(-(2**63), messages)


def _model_requests() -> Any:
    return core.ModelChangeRequests(
        2**63 - 1,
        [
            core.ModelChangeRequest(core.ModelChangeKind.SpringOffset, WORLD, -0.0),
            core.ModelChangeRequest(core.ModelChangeKind.LoadReleased, 0, math.nan),
        ],
    )


def _objects() -> list[Any]:
    """Every payload type a run publishes, populated with the edge values and empty (default) as well."""
    return [
        _physics_outputs(0),
        _physics_outputs(7),
        core.PhysicsOutputs(),
        _physics_inputs(),
        core.PhysicsInputs(),
        _pin_inputs(),
        core.PinInputs(),
        _pin_outputs(),
        core.PinOutputs(),
        _operator_commands(),
        core.OperatorCommands(0, []),
        _model_requests(),
        core.ModelChangeRequests(0, []),
    ]


# ===== Tests ================================================================


@pytest.mark.req("REC-028")
def test_float_text_is_python_repr_on_edge_and_random_values() -> None:
    values = [*EDGE_FLOATS, *_random_floats(200_000)]
    mismatches = [
        (value, core.python_float_repr(value)) for value in values if core.python_float_repr(value) != repr(value)
    ]
    assert mismatches == []


@pytest.mark.req("REC-028")
def test_canonical_text_of_every_payload_type_is_the_old_text() -> None:
    for value in _objects():
        text = core.canonical_payload_text(value)
        assert text == oracle_text(value), type(value).__name__
        assert payload_digest(value) == oracle_digest(value)


# The pin payloads' fields in canonical (name) order, REC-028's stated order (M4-K3c, M4-R2d): the serial bus and
# frame channel traffic crosses the coupling in these, emulated mode's register images, conversion words and bus log
# included, so run-twice sees it only if each one reaches the digest.
PIN_INPUT_FIELDS = (
    "adc_sample",
    "bus_image",
    "bus_image_count",
    "bus_refused_bus",
    "bus_refused_count",
    "bus_refused_device",
    "bus_refused_tag",
    "bus_reply",
    "bus_reply_count",
    "counter_delta",
    "digital_in",
    "frame_read_done",
    "frame_ready",
    "frame_value",
    "frame_word",
    "uart_rx",
    "uart_rx_count",
)
PIN_OUTPUT_FIELDS = (
    "bus_log",
    "bus_log_count",
    "bus_request",
    "bus_request_count",
    "digital_out",
    "direction",
    "enable",
    "event_count",
    "event_log",
    "fault_code",
    "frame_read",
    "peripheral_epoch",
    "peripheral_reset_cause",
    "state_code",
    "step_count",
    "uart_tx",
    "uart_tx_count",
)
BUS_REPLY_FIELDS = ("bus", "device", "read", "read_count", "status", "tag")
BUS_REQUEST_FIELDS = ("bus", "device", "read_count", "tag", "write", "write_count")
BUS_IMAGE_FIELDS = ("bus", "device", "nack", "registers")
BUS_LOG_FIELDS = ("bus", "count", "data", "device", "read", "reg")


def _fields(value: Any) -> tuple[str, ...]:
    return tuple(sorted(name for name in dir(value) if not name.startswith("_") and not callable(getattr(value, name))))


def _changed(value: Any) -> Any:
    """A value of the same type and size that differs from `value` (every element of a list, by one step)."""
    if hasattr(type(value), "__members__"):
        members = list(type(value).__members__.values())
        return members[(members.index(value) + 1) % len(members)]
    if isinstance(value, bool):
        return not value
    if isinstance(value, int):
        if value > 0:
            return value - 1
        return value + 1
    if isinstance(value, list):
        return [_changed(item) for item in value]
    raise TypeError(type(value).__name__)


def _with(owner: Any, name: str, value: Any) -> Any:
    setattr(owner, name, value)
    return owner


@pytest.mark.req("REC-028")
@pytest.mark.parametrize(
    ("make", "fields"),
    [(_pin_inputs, PIN_INPUT_FIELDS), (core.PinInputs, PIN_INPUT_FIELDS)],
    ids=["inputs", "inputs-empty"],
)
def test_a_change_in_any_pin_input_field_changes_the_digest(make: Any, fields: tuple[str, ...]) -> None:
    base = make()
    assert _fields(base) == fields
    digest = payload_digest(base)
    for name in fields:
        value = make()
        current = getattr(value, name)
        if name in ("bus_reply", "bus_image"):
            item_fields: tuple[str, ...] = BUS_REPLY_FIELDS
            if name == "bus_image":
                item_fields = BUS_IMAGE_FIELDS
            for field in item_fields:
                for index in (0, len(current) - 1):
                    item = make()
                    entries = getattr(item, name)
                    assert _fields(entries[index]) == item_fields
                    entries[index] = _with(entries[index], field, _changed(getattr(entries[index], field)))
                    setattr(item, name, entries)
                    assert payload_digest(item) != digest, (name, index, field)
                    assert core.canonical_payload_text(item) == oracle_text(item)
            continue
        setattr(value, name, _changed(current))
        assert payload_digest(value) != digest, name
        assert core.canonical_payload_text(value) == oracle_text(value)


@pytest.mark.req("REC-028")
@pytest.mark.parametrize(
    ("make", "fields"),
    [(_pin_outputs, PIN_OUTPUT_FIELDS), (core.PinOutputs, PIN_OUTPUT_FIELDS)],
    ids=["outputs", "outputs-empty"],
)
def test_a_change_in_any_pin_output_field_changes_the_digest(make: Any, fields: tuple[str, ...]) -> None:
    base = make()
    assert _fields(base) == fields
    digest = payload_digest(base)
    for name in fields:
        if name in ("bus_request", "event_log", "bus_log"):
            for index in (0, len(getattr(base, name)) - 1):
                item_fields: tuple[str, ...] = BUS_REQUEST_FIELDS
                if name == "event_log":
                    item_fields = ("arg", "code")
                if name == "bus_log":
                    item_fields = BUS_LOG_FIELDS
                for field in item_fields:
                    value = make()
                    items = getattr(value, name)
                    assert _fields(items[index]) == item_fields
                    items[index] = _with(items[index], field, _changed(getattr(items[index], field)))
                    setattr(value, name, items)
                    assert payload_digest(value) != digest, (name, index, field)
                    assert core.canonical_payload_text(value) == oracle_text(value)
            continue
        value = make()
        setattr(value, name, _changed(getattr(value, name)))
        assert payload_digest(value) != digest, name
        assert core.canonical_payload_text(value) == oracle_text(value)


@pytest.mark.req("REC-028")
def test_plain_python_payloads_keep_the_python_form() -> None:
    """Lists, dicts and scalars inside them (the generic form) still go through `_canonical`."""
    values: list[Any] = [
        [],
        {},
        [[], {}, [[]]],
        {"b": [1.5, -0.0, math.inf], "a": {"x": [math.nan, 5e-324]}, "é": "日本"},
        [2**53 + 1, 2**64, -(2**70)],
        list(STRINGS),
        [True, False, None],
        np.array([[1.0, -0.0], [1e16, 1e-5]]),
        [core.PowerRail("rail \U0001f600", 24.0, True), core.PowerRail()],
        {"external": 1e-310, "other": -1e300},
    ]
    assert core.canonical_payload_text(values[0]) is None
    for value in values:
        assert payload_digest(value) == oracle_digest(value)


@pytest.mark.req("REC-028")
def test_row_coupling_samples_match_the_old_samples() -> None:
    """The row path (C++ text per coupling value) against the old samples of the same row's Python values: every
    kind a coupling writer takes, a payload repeated across rows (the reused digest) and changed in between."""
    row = core.TickRecord()
    entries: list[tuple[str, Any]] = [
        ("a.none", None),
        ("b.flag", True),
        ("c.flag", False),
        ("d.integer", 2**62 + 1),
        ("e.integer", -3),
        ("f.real", -0.0),
        ("g.real", math.nan),
        ("h.outputs", _physics_outputs(3)),
        ("i.inputs", _physics_inputs()),
        ("j.pins_in", _pin_inputs()),
        ("k.pins_out", _pin_outputs()),
        ("l.commands", _operator_commands()),
        ("m.external", {"é": -0.0, "a": 1e16, "z\U0001f600": math.inf}),
        ("n.rails", [core.PowerRail("main", 24.0, True), core.PowerRail("logic é", 3.3, False)]),
        ("o.empty_outputs", core.PhysicsOutputs()),
    ]
    digests = CouplingDigests()
    for changed in (False, True, False, False):
        if changed:
            entries[7] = ("h.outputs", _physics_outputs(4))
        else:
            entries[7] = ("h.outputs", _physics_outputs(3))
        row.set_coupling(entries)
        old = tuple(oracle_coupling_sample(name, value) for name, value in sorted(row.to_dict()["coupling"].items()))
        new = coupling_samples(row, digests)
        assert [_sample_key(sample) for sample in new] == [_sample_key(sample) for sample in old]


def _sample_key(sample: CouplingSample) -> tuple[str, str, bytes, str]:
    return (sample.name, sample.kind, struct.pack("<d", sample.value), sample.digest)


def _run(case: Any, config: RunConfig, ticks: int) -> tuple[CoreDriver, list[TickRecord]]:
    """Runs `ticks` rows; a sink subscriber turns each row into the old path's record as the run streams it."""
    prepared = prepare(case)
    oracle: list[TickRecord] = []
    driver = CoreDriver((lambda row: oracle.append(oracle_tick_record(row)),))
    driver.load(core_builder(prepared.design), prepared.case)
    driver.configure(config)
    driver.set_initial_state(prepared.case.initial_state)
    driver.run(EndSpec(max_tick=ticks, at_tick=ticks))
    return driver, oracle


def _assert_same_recording(new: Recording, rows: list[TickRecord], base_rate: Fraction) -> None:
    """Values, dtypes, axes and counts of every series, the named series, controller states, events and coupling
    kinds; the column names come from the driver's labels, which this change does not touch."""
    recorder = Recorder(base_rate)
    for row in rows:
        recorder.write_row(row)
    old = recorder.recording()
    assert list(new.series) == list(old.series)
    for path, series in old.series.items():
        mine = new.series[path]
        assert mine.values.dtype == series.values.dtype, path
        assert mine.values.shape == series.values.shape, path
        assert mine.values.tobytes() == series.values.tobytes(), path
        assert (mine.axis, mine.counts) == (series.axis, series.counts), path
    assert new.named == old.named
    assert new.controller_states == old.controller_states
    assert new.events == old.events
    assert new.coupling == old.coupling


@pytest.mark.req("REC-028")
@pytest.mark.req("REC-022")
def test_pendulum_rows_and_digests_are_the_old_ones() -> None:
    config = RunConfig(Fraction(1000), None, Fraction(1000), 0, (), None)
    driver, oracle = _run(P1, config, 2000)
    _assert_same_recording(driver.recording().recording, oracle, config.base_rate)


@pytest.mark.req("REC-028")
@pytest.mark.req("REC-022")
def test_gantry_rows_and_digests_are_the_old_ones() -> None:
    """G3's couplings: physics outputs and inputs, pins both ways, rails, operator commands and status, external
    inputs, over its first 1,500 rows (homing starts and the status messages flow)."""
    config = RunConfig(Fraction(1000), Fraction(1000), Fraction(1000), 3, (), "native")
    driver, oracle = _run(G3, config, 1500)
    recording = driver.recording().recording
    assert len(recording.coupling) >= 8
    assert {kind for _, kind in recording.coupling} >= {"payload"}
    _assert_same_recording(recording, oracle, config.base_rate)


# ===== Bulk intake ==========================================================


def _bound_row(
    tick: int, *, bodies: int = 2, contacts: int = 0, drives: Sequence[int] = (0,), state: str = "idle"
) -> Any:
    """A bound row with every series filled from `tick`, so rows differ; contacts are ragged (the world body on one
    side), drives land on the listed joint coordinates."""
    row = core.TickRecord()
    row.time = core.SimTime(tick)
    physics = core.PhysicsOutputs()
    physics.steps = tick
    body_list = []
    for index in range(bodies):
        body = core.BodyState()
        body.position = [tick + 0.1 * index, -0.0, 1e-310]
        body.orientation = [1.0, 0.0, 0.0, 0.1 * tick]
        body.angular_velocity = [0.5 * tick, 0.0, -1.0]
        body.linear_velocity = [1.0, 2.0, 3.0 + tick]
        body_list.append(body)
    physics.bodies = body_list
    joint = core.JointForce()
    joint.generalized_force = [1.0 * tick, 2.0]
    physics.joints = [joint, core.JointForce()]
    constraint = core.ConstraintForce()
    constraint.force = [0.5 * tick]
    constraint.translational_error = 1e-9 * tick
    physics.constraints = [constraint]
    contact_list = []
    for index in range(contacts):
        contact = core.ContactForce()
        contact.body_a = WORLD
        contact.body_b = index
        contact.point = [0.1, 0.2, 0.3 * tick]
        contact.force = [0.0, 0.0, 9.81]
        contact_list.append(contact)
    physics.contacts = contact_list
    physics.members = [core.MemberEndLoads()]
    rope = core.RopeTension()
    rope.tension = 2.0 * tick
    rope.max_tension = 3.0 * tick
    rope.slack = tick % 2 == 0
    physics.ropes = [rope]
    transmission = core.TransmissionState()
    transmission.slip = 0.01 * tick
    transmission.slipping = tick % 3 == 0
    transmission.power_flow = core.PowerFlow.Backward
    physics.transmissions = [transmission]
    physics.joint_positions = [0.1 * tick, -0.2]
    torques = []
    for joint_index in drives:
        torque = core.JointDriveTorque()
        torque.joint = joint_index
        torque.torque = 1.5 * tick
        torques.append(torque)
    physics.joint_drive_torques = torques
    payload = core.PayloadState()
    payload.body = 1
    payload.carrier = WORLD
    payload.force = [0.0, 0.0, -9.81 * tick]
    physics.payloads = [payload]
    row.physics = physics
    pin = core.SeriesSample()
    pin.name = "enc.a"
    pin.unit = "V"
    pin.value = 3.3 * (tick % 2)
    rail = core.SeriesSample()
    rail.name = "main"
    rail.unit = "V"
    rail.value = 24.0
    row.pin_signals = [pin]
    row.rails = [rail]
    row.controller_state = state
    event = core.RecordedEvent()
    event.time = core.SimTime(tick)
    event.source = "physics"
    event.kind = "model_change"
    event.detail = f"tick {tick} é"
    if tick % 2 == 1:
        row.events = [event]
    outputs = _physics_outputs(tick)
    level: Any = None
    if tick > 1:
        level = 0.5 * tick
    row.set_coupling([("z.payload", outputs), ("a.level", level), ("m.flag", tick % 2 == 0), ("n.count", tick)])
    return row


def _per_row(rows: Sequence[Any]) -> Recorder:
    recorder = Recorder(Fraction(1000))
    digests = CouplingDigests()
    for row in rows:
        recorder.write_row(_tick_record(row, digests))
    return recorder


def _tick_record(row: Any, digests: CouplingDigests) -> TickRecord:
    return tick_record(row, None, digests)


def _by_blocks(drains: Sequence[Sequence[Any]], recorder: Recorder | None = None) -> Recorder:
    if recorder is None:
        recorder = Recorder(Fraction(1000))
    digests = CouplingDigests()
    sink = core.InMemoryRecorderSink()
    for rows in drains:
        for row in rows:
            sink.write_row(row)
        for raw in sink.drain_blocks():
            recorder.write_block(row_block(raw, digests=digests))
    return recorder


def _error(write: Any) -> str:
    with pytest.raises(RecordError) as caught:
        write()
    return str(caught.value)


@pytest.mark.req("REC-019")
@pytest.mark.req("REC-028")
def test_blocks_store_what_rows_store() -> None:
    """Two drains (the second block continues the first's rows, contact rows, states and events), ragged contacts,
    a coupling unset before its first value, states that recur."""
    rows = [
        _bound_row(1, contacts=2, state="idle"),
        _bound_row(2, state="homing"),
        _bound_row(3, contacts=1, state="idle"),
        _bound_row(4, contacts=3, drives=(1,), state="ready"),
        _bound_row(5, state="homing"),
    ]
    old = _per_row(rows).recording()
    new = _by_blocks([rows[:2], rows[2:]]).recording()
    assert new.events == old.events
    assert new.controller_states == old.controller_states
    assert new.coupling == old.coupling
    assert list(new.series) == list(old.series)
    for path, series in old.series.items():
        assert new.series[path].values.dtype == series.values.dtype, path
        assert new.series[path].values.tobytes() == series.values.tobytes(), path


@pytest.mark.req("REC-019")
def test_a_block_refuses_what_a_row_refuses_with_the_same_message() -> None:
    cases: list[list[Any]] = [
        [_bound_row(1), _bound_row(1)],
        [_bound_row(1), _bound_row(2, bodies=3)],
        [_bound_row(1), _bound_row(2, drives=(0, 0))],
        [_bound_row(1), _bound_row(2, drives=(5,))],
        [_bound_row(1), _bound_row(2, state="bad\x00state")],
    ]
    for rows in cases:
        assert _error(lambda rows=rows: _by_blocks([rows])) == _error(lambda rows=rows: _per_row(rows))
    changed = _bound_row(3)
    changed.set_coupling([("z.payload", _physics_outputs(3)), ("a.level", True), ("m.flag", False), ("n.count", 3)])
    rows = [_bound_row(2), changed]
    assert "changed kind from real to flag" in _error(lambda: _by_blocks([rows]))
    assert _error(lambda: _by_blocks([rows])) == _error(lambda: _per_row(rows))


@pytest.mark.req("REC-019")
@pytest.mark.req("REC-020")
def test_a_recorder_with_subscribers_takes_rows_only() -> None:
    """Subscribers see each row through `write_row`, as before; a block would hand them none, so it is refused and
    nothing is stored."""
    recorder = Recorder(Fraction(1000))
    seen: list[TickRecord] = []
    recorder.subscribe(seen.append)
    with pytest.raises(RecordError, match="subscribers"):
        _by_blocks([[_bound_row(1)]], recorder)
    assert recorder.rows == 0
    recorder.write_row(_tick_record(_bound_row(1), CouplingDigests()))
    assert len(seen) == 1
    assert seen[0].time == 1


@pytest.mark.req("REC-019")
def test_an_empty_drain_stores_nothing() -> None:
    sink = core.InMemoryRecorderSink()
    assert sink.drain_blocks() == []
    assert _by_blocks([[]]).rows == 0
