"""Facade conformance suite (FAC-005, ADR 0007, ADR 0015 proposed): a client-independent suite that drives the
service over the protocol only. A fixture starts the WebSocket service in-process on a free port with a token; every
test speaks protocol messages through the `websockets` client and never calls the facade. The pendulum P1 run is
the suite's one simulated run (module fixture); FAC-015 adds the CLI's run of the same case to compare archives.
"""

from __future__ import annotations

import asyncio
import hashlib
import io
import json
import shutil
import threading
import uuid
from collections.abc import Iterator
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from websockets.exceptions import ConnectionClosed, InvalidStatus
from websockets.sync.client import ClientConnection, connect

from mechsim.facade.protocol import PROTOCOL_VERSION, TickBatchPayload

ROOT = Path(__file__).resolve().parents[2]
TOKEN = "conformance-token"
ANGLE = "joint:pivot.position"
RUN_ID = "P1-seed0"
POINTS = 60
P1_END = 24.4
MAX_FRAME = 2**24


@dataclass
class Exchange:
    """Every frame the service sent for one request, up to and including its `ok` or `error` answer."""

    messages: list[dict[str, Any]] = field(default_factory=list)
    batches: list[tuple[dict[str, Any], bytes]] = field(default_factory=list)

    @property
    def answer(self) -> dict[str, Any]:
        return self.messages[-1]

    def kinds(self) -> list[str]:
        return [message["kind"] for message in self.messages]


def send(ws: ClientConnection, kind: str, payload: dict[str, Any], version: int = PROTOCOL_VERSION) -> str:
    message_id = uuid.uuid4().hex
    ws.send(json.dumps({"version": version, "message_id": message_id, "kind": kind, "payload": payload}))
    return message_id


def receive(ws: ClientConnection, request_id: str | None, timeout: float = 120.0) -> Exchange:
    exchange = Exchange()
    while True:
        frame = ws.recv(timeout=timeout)
        assert isinstance(frame, str), "a binary frame must follow its tick_batch header"
        message = json.loads(frame)
        exchange.messages.append(message)
        if message["kind"] == "tick_batch":
            body = ws.recv(timeout=timeout)
            assert isinstance(body, bytes)
            exchange.batches.append((message["payload"], body))
            continue
        if message["kind"] in ("ok", "error") and message["payload"]["request_id"] == request_id:
            return exchange


def request(ws: ClientConnection, kind: str, payload: dict[str, Any], version: int = PROTOCOL_VERSION) -> Exchange:
    return receive(ws, send(ws, kind, payload, version))


def decode(header: dict[str, Any], body: bytes) -> np.ndarray:
    """(1 + series) x samples float64 little-endian, time column first (FAC-019)."""
    rows = 1 + len(header["series"])
    return np.frombuffer(body, dtype="<f8").reshape(rows, header["sample_count"])


def next_batch(ws: ClientConnection) -> tuple[dict[str, Any], bytes]:
    message = json.loads(ws.recv(timeout=30))
    assert message["kind"] == "tick_batch"
    body = ws.recv(timeout=30)
    assert isinstance(body, bytes)
    return message["payload"], body


class Service:
    """The service on its own event loop thread, as a separate process would run it."""

    def __init__(self, files_root: Path) -> None:
        from mechsim.facade.core_wiring import CoreLiveWiring
        from mechsim.facade.server import serve
        from mechsim.facade.service import Facade, FacadeServices
        from mechsim.testing.core_driver import RecordArchiver, RecordArchiveReader, core_services

        # The archive records the case file it finds under the cases root (REC-013); a service over its own files
        # root records its own cases, so the load case can read the case's evaluation start (FAC-013).
        archiver = RecordArchiver(files_root / "designs", files_root / "test_cases")
        services = FacadeServices(
            replace(core_services(files_root / "designs"), archiver=archiver),
            RecordArchiveReader(),
            files_root / "designs",
            CoreLiveWiring(),
            files_root,
        )
        self.facade = Facade(services, files_root / "runs")
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        self.server = asyncio.run_coroutine_threadsafe(serve(self.facade, port=0, token=TOKEN), self.loop).result(30)

    def url(self, token: str = TOKEN) -> str:
        return f"ws://127.0.0.1:{self.server.port}/?token={token}"

    def close(self) -> None:
        asyncio.run_coroutine_threadsafe(self.server.close(), self.loop).result(30)
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(30)


@dataclass
class Session:
    service: Service
    root: Path
    run: Exchange
    subscribed: Exchange
    missing: Exchange
    busy: dict[str, Any]


def _copy_inputs(root: Path) -> None:
    (root / "designs" / "pendulum").mkdir(parents=True)
    shutil.copy(ROOT / "designs" / "pendulum" / "design.yaml", root / "designs" / "pendulum" / "design.yaml")
    (root / "test_cases" / "pendulum").mkdir(parents=True)
    shutil.copy(ROOT / "test_cases" / "pendulum" / "P1_period.yaml", root / "test_cases" / "pendulum")


@pytest.fixture(scope="module")
def session(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Session]:
    root = tmp_path_factory.mktemp("conformance")
    _copy_inputs(root)
    service = Service(root)
    run_case = {
        "design": "designs/pendulum/design.yaml",
        "test_case": "test_cases/pendulum/P1_period.yaml",
        "seed": 0,
        "mode": "none",
    }
    with connect(service.url()) as ws:
        window = {"run_id": RUN_ID, "series": [ANGLE], "t_start": 0.0, "t_end": P1_END, "points": POINTS}
        subscribed = request(ws, "subscribe_series", window)
        missing = request(ws, "subscribe_series", {**window, "series": ["joint:nothing.position"]})
        # A second run_case while the first runs is refused with busy; both go out before any answer arrives.
        run_id = send(ws, "run_case", run_case)
        second_id = send(ws, "run_case", run_case)
        run = receive(ws, run_id)
    busy = [m for m in run.messages if m["kind"] == "error" and m["payload"]["request_id"] == second_id]
    run.messages = [m for m in run.messages if m not in busy]
    assert len(busy) == 1
    yield Session(service, root, run, subscribed, missing, busy[0])
    service.close()


@pytest.fixture
def ws(session: Session) -> Iterator[ClientConnection]:
    with connect(session.service.url(), max_size=MAX_FRAME) as client:
        yield client


def archive(session: Session) -> Path:
    return Path(session.run.answer["payload"]["result"]["archive"])


def open_replay(ws: ClientConnection, session: Session) -> dict[str, Any]:
    exchange = request(ws, "replay_open", {"archive": str(archive(session))})
    assert exchange.answer["kind"] == "ok"
    result: dict[str, Any] = exchange.answer["payload"]["result"]
    return result


def assert_error(exchange: Exchange, code: str, requirement: str | None) -> dict[str, Any]:
    """Every error carries a code, a message and, where one applies, the violated requirement (FAC-020)."""
    answer = exchange.answer
    assert answer["kind"] == "error"
    payload: dict[str, Any] = answer["payload"]
    assert (payload["code"], payload["requirement_id"]) == (code, requirement)
    assert payload["message"] != ""
    return payload


# ===== Connection and envelope (FAC-003, FAC-005, FAC-020) ==============


@pytest.mark.req("FAC-005")
def test_conformance_fac_005(session: Session, tmp_path: Path) -> None:
    """A client with only the URL and token is served; a missing or wrong token is refused at the handshake; shutdown
    closes every connection with 1001 going away."""
    for bad in ("", "wrong"):
        with pytest.raises(InvalidStatus) as raised, connect(session.service.url(bad)):
            pass
        assert raised.value.response.status_code == 401
    other = tmp_path / "other"
    _copy_inputs(other)
    service = Service(other)
    with connect(service.url()) as client:
        assert request(client, "list_designs", {}).answer["kind"] == "ok"
        service.close()
        with pytest.raises(ConnectionClosed) as closed:
            client.recv(timeout=10)
    assert closed.value.rcvd is not None
    assert closed.value.rcvd.code == 1001


@pytest.mark.req("FAC-003", "FAC-020")
def test_conformance_version_mismatch_names_both_versions(ws: ClientConnection) -> None:
    message_id = send(ws, "list_designs", {}, version=PROTOCOL_VERSION + 1)
    exchange = receive(ws, message_id)
    payload = assert_error(exchange, "unsupported_version", "FAC-003")
    assert payload["request_id"] == message_id
    assert f"version {PROTOCOL_VERSION + 1}" in payload["message"]
    assert f"version {PROTOCOL_VERSION}" in payload["message"]
    # Only the integer itself is the version: a boolean or a float equal to it is another version (FAC-003).
    for version in (True, 1.0, "1", None):
        frame = {"version": version, "message_id": "v", "kind": "list_designs", "payload": {}}
        ws.send(json.dumps(frame))
        assert assert_error(receive(ws, "v"), "unsupported_version", "FAC-003")["request_id"] == "v"


@pytest.mark.req("FAC-020")
def test_conformance_malformed_and_unknown_requests(ws: ClientConnection) -> None:
    ws.send("{not json")
    assert assert_error(receive(ws, None), "invalid_message", "FAC-002")["request_id"] is None
    ws.send(b"\x00\x01")
    assert assert_error(receive(ws, None), "invalid_message", "FAC-019")["request_id"] is None
    unknown = send(ws, "launch_rockets", {})
    assert assert_error(receive(ws, unknown), "unknown_kind", "FAC-020")["request_id"] == unknown
    service_kind = send(ws, "ok", {"request_id": "x", "result": {}})
    assert_error(receive(ws, service_kind), "unknown_kind", "FAC-020")
    window = {"run_id": RUN_ID, "series": [ANGLE, ANGLE], "t_start": 1.0, "t_end": 0.5, "points": 0}
    bad = send(ws, "subscribe_series", window)
    assert assert_error(receive(ws, bad), "invalid_message", "FAC-018")["request_id"] == bad


# ===== Operations (FAC-010) =============================================


@pytest.mark.req("FAC-010")
def test_conformance_fac_010(ws: ClientConnection, session: Session) -> None:
    """validate, run, suite and replay answer with ok or error responses."""
    listed = request(ws, "list_designs", {}).answer
    assert [d["name"] for d in listed["payload"]["result"]["designs"]] == ["pendulum"]
    valid = request(ws, "validate_design", {"design": "designs/pendulum/design.yaml"}).answer
    assert valid["kind"] == "ok"
    assert [(f["kind"], f["errors"]) for f in valid["payload"]["result"]["files"]] == [("design", [])]
    assert_error(request(ws, "validate_design", {"design": "designs/none/design.yaml"}), "not_found", "FAC-010")
    result = session.run.answer["payload"]["result"]
    assert session.run.answer["kind"] == "ok"
    assert (result["run_id"], result["status"], result["end_reason"], result["error"]) == (
        RUN_ID,
        "pass",
        "end_time",
        None,
    )
    assert open_replay(ws, session)["run_id"] == RUN_ID
    assert_error(request(ws, "replay_open", {"archive": "runs/none.h5"}), "not_found", "FAC-008")


# ===== Streaming (FAC-006, FAC-007, FAC-019) ============================


@pytest.mark.req("FAC-006")
def test_conformance_fac_006(session: Session) -> None:
    """A subscribed client receives progress and tick batches while the run goes, then run_ended, then ok."""
    assert session.subscribed.answer["payload"]["result"] == {"run_id": RUN_ID, "live": True, "sample_count": 0}
    kinds = session.run.kinds()
    assert kinds[-2:] == ["run_ended", "ok"]
    assert kinds.count("run_progress") >= 2
    assert kinds.index("tick_batch") < kinds.index("run_ended")
    progress = [m["payload"]["t"] for m in session.run.messages if m["kind"] == "run_progress"]
    assert progress == sorted(progress)
    # P1 ends at 24.4 s, the last 1 kHz sample; the last progress report is that sample's time.
    assert progress[-1] == pytest.approx(P1_END, abs=1e-9)
    ended = session.run.messages[-2]["payload"]
    assert (ended["run_id"], ended["reason"], ended["requirement_id"]) == (RUN_ID, "end_time", None)
    sequences = [header["sequence"] for header, _ in session.run.batches]
    assert sequences == list(range(len(sequences)))


@pytest.mark.req("FAC-006", "FAC-020")
def test_conformance_one_run_at_a_time_and_one_answer_per_request(session: Session) -> None:
    """A second run while one runs is refused with busy; a subscription that cannot be served is reported inside the
    run's single ok answer, never as an answer of its own."""
    assert (session.busy["payload"]["code"], session.busy["payload"]["requirement_id"]) == ("busy", "FAC-006")
    assert session.missing.answer["payload"]["result"]["live"] is True
    answers = [m for m in session.run.messages if m["kind"] in ("ok", "error")]
    assert [m["kind"] for m in answers] == ["ok"]
    assert answers[0]["payload"]["result"]["stream_errors"] == ["no series 'joint:nothing.position' in the recording"]


@pytest.mark.req("FAC-007", "FAC-018")
def test_conformance_fac_007(session: Session, ws: ClientConnection) -> None:
    """At most N points per series over the window, decimated in the service; the archive is untouched by replay
    subscriptions."""
    times = np.concatenate([decode(header, body)[0] for header, body in session.run.batches])
    # 24400 samples over [0.001, 24.4] in 60 buckets of 0.40667 s: every bucket holds samples, so exactly 60 arrive.
    assert len(times) == POINTS
    assert np.all(np.diff(times) > 0)
    width = P1_END / POINTS
    centres = (np.arange(POINTS) + 0.5) * width
    # Each kept sample is the recorded tick nearest its bucket centre: within half a 1 ms tick of it.
    assert np.max(np.abs(times - centres)) <= 0.0005 + 1e-9
    before = hashlib.sha256(archive(session).read_bytes()).hexdigest()
    open_replay(ws, session)
    window = {"run_id": RUN_ID, "series": [ANGLE], "t_start": 0.0, "t_end": P1_END, "points": 25}
    replayed = request(ws, "subscribe_series", window)
    assert replayed.answer["payload"]["result"]["sample_count"] == 25
    assert next_batch(ws)[0]["sample_count"] == 25
    assert hashlib.sha256(archive(session).read_bytes()).hexdigest() == before


@pytest.mark.req("FAC-019")
def test_conformance_tick_batch_byte_length(session: Session) -> None:
    """Each header is followed by one binary frame of exactly (1 + series) x samples x 8 bytes; a header whose byte
    length disagrees is rejected by the protocol model."""
    assert len(session.run.batches) >= 2
    for header, body in session.run.batches:
        TickBatchPayload.model_validate(header)
        assert header["byte_length"] == len(body) == (1 + len(header["series"])) * header["sample_count"] * 8
        assert (header["dtype"], header["byte_order"], header["series"]) == ("float64", "little", [ANGLE])
        columns = decode(header, body)
        assert (columns[0][0], columns[0][-1]) == (header["t_start"], header["t_end"])
    header = dict(session.run.batches[0][0])
    header["byte_length"] += 8
    with pytest.raises(ValueError, match="byte_length"):
        TickBatchPayload.model_validate(header)


# ===== Replay (FAC-008, FAC-011) ========================================


@pytest.mark.req("FAC-008")
def test_conformance_fac_008(ws: ClientConnection, session: Session) -> None:
    """Replay serves the archive's data: the handle, a decimated window, and the cursor (scrub, pause, step)."""
    handle = open_replay(ws, session)
    # One row per 1 ms tick after each step, t = 0.001 s to 24.4 s: 24400 samples.
    assert (handle["samples"], handle["t_first"], handle["end_reason"]) == (24400, 0.001, "end_time")
    assert handle["t_last"] == pytest.approx(P1_END, abs=1e-9)
    window = {"run_id": RUN_ID, "series": [ANGLE], "t_start": 1.0, "t_end": 2.0, "points": 10}
    assert request(ws, "subscribe_series", window).kinds() == ["ok"]
    header, body = next_batch(ws)
    assert header["sample_count"] == 10
    times = decode(header, body)[0]
    assert np.all((times >= 1.0) & (times <= 2.0))
    # One point over a window: one sample, so the header's t_start equals its t_end (FAC-019).
    one = {"run_id": RUN_ID, "series": [ANGLE], "t_start": 5.0, "t_end": 6.0, "points": 1}
    assert request(ws, "subscribe_series", one).answer["payload"]["result"]["sample_count"] == 1
    header, body = next_batch(ws)
    assert (header["sample_count"], header["byte_length"], len(body)) == (1, 16, 16)
    assert header["t_start"] == header["t_end"] == decode(header, body)[0][0]
    # Window [5, 6], one bucket with centre 5.5 s, which is a recorded 1 ms tick.
    assert header["t_start"] == pytest.approx(5.5, abs=1e-12)
    scrub = request(ws, "scrub", {"run_id": RUN_ID, "t": 12.0005}).answer["payload"]["result"]
    assert (scrub["index"], scrub["paused"]) == (11999, True)
    assert scrub["t"] == pytest.approx(12.0, abs=1e-12)
    stepped = request(ws, "step", {"run_id": RUN_ID, "direction": "backward"}).answer["payload"]["result"]
    assert stepped["index"] == 11998
    resumed = request(ws, "pause", {"run_id": RUN_ID, "paused": False}).answer["payload"]["result"]
    assert resumed["paused"] is False
    # Ruling 22: the client plays back with `advance`; 2 ms from the 1 ms tick at index 11998 (t = 11.999 s) is the
    # sample at 12.001 s, index 12000.
    advanced = request(ws, "advance", {"run_id": RUN_ID, "dt": 0.002}).answer["payload"]["result"]
    assert advanced["index"] == 12000
    assert advanced["t"] == pytest.approx(12.001, abs=1e-12)
    runs = request(ws, "list_runs", {}).answer["payload"]["result"]["runs"]
    assert [(entry["run_id"], entry["open"]) for entry in runs if entry["run_id"] == RUN_ID] == [(RUN_ID, True)]
    assert_error(request(ws, "advance", {"run_id": "nothing", "dt": 0.001}), "not_found", "FAC-008")
    assert_error(request(ws, "scrub", {"run_id": "nothing", "t": 0.0}), "not_found", "FAC-008")


@pytest.mark.req("FAC-011")
def test_conformance_fac_011(ws: ClientConnection, session: Session) -> None:
    """Recorded series, events, probes and the value of a body, joint or signal at a recorded time."""
    open_replay(ws, session)
    value = request(ws, "value_at", {"run_id": RUN_ID, "ref": ANGLE, "t": 0.0}).answer["payload"]["result"]
    # A time before the first recorded sample (t1 = 1 ms) reads that sample. The start 0.05 rad is placed exactly
    # (TST-038) at rest, so after one step the angle has moved by at most alpha dt^2 (semi-implicit Euler; the exact
    # motion is half that): alpha = m g d sin(0.05) / I = 1 * 9.81 * 0.25 * 0.04998 / (1/12) = 1.4710 rad/s^2,
    # dt = 1 ms, bound 1.471e-6 rad.
    assert (value["t"], value["unit"]) == (0.001, "rad")
    bound = 9.81 * 0.25 * np.sin(0.05) * 12.0 * 0.001**2
    assert abs(value["value"] - 0.05) <= bound
    # The link turns about world z, so its yaw from the reference configuration is the joint angle.
    pose = request(ws, "value_at", {"run_id": RUN_ID, "ref": "pose:link.yaw", "t": 0.0}).answer
    assert abs(pose["payload"]["result"]["value"] - 0.05) <= bound
    later = request(ws, "value_at", {"run_id": RUN_ID, "ref": ANGLE, "t": 0.0025}).answer["payload"]["result"]
    assert later["t"] == 0.002
    events = request(ws, "events", {"run_id": RUN_ID}).answer
    assert events["payload"]["result"] == {"run_id": RUN_ID, "events": []}
    joint = request(ws, "probe", {"run_id": RUN_ID, "probe": "joint", "name": "pivot"}).answer["payload"]["result"]
    assert [c["name"] for c in joint["columns"]][:2] == ["position", "velocity"]
    assert len(joint["times"]) == 24400
    body = request(ws, "probe", {"run_id": RUN_ID, "probe": "body", "name": "link"}).answer["payload"]["result"]
    assert [c["name"] for c in body["columns"]][:6] == ["x", "y", "z", "roll", "pitch", "yaw"]
    timeline = request(ws, "timeline", {"run_id": RUN_ID}).answer["payload"]["result"]
    assert timeline == {"run_id": RUN_ID, "entries": []}
    geometry = request(ws, "geometry", {"run_id": RUN_ID}).answer["payload"]["result"]
    assert [(b["body"], b["kind"]) for b in geometry["bodies"]] == [("link", "primitives")]
    assert geometry["bodies"][0]["shapes"][0]["sizes"] == {"radius": 0.01, "length": 0.5}
    missing = {"run_id": RUN_ID, "ref": "joint:nothing.position", "t": 0.0}
    assert_error(request(ws, "value_at", missing), "not_found", "FAC-011")


@pytest.mark.req("VIE-010", "VIE-011")
def test_conformance_overlays(ws: ClientConnection, session: Session) -> None:
    """Member stress and swing angle overlays as additive requests on an open replay: P1 is rigid with no structural
    members (an empty member list) and its link swings about the world origin; an unknown body is not_found."""
    open_replay(ws, session)
    stress = request(ws, "member_stress", {"run_id": RUN_ID}).answer["payload"]["result"]
    assert (stress["unit"], stress["members"], len(stress["times"])) == ("Pa", [], 24400)
    swing = request(ws, "swing_angle", {"run_id": RUN_ID, "load": "link", "attachment": "world"}).answer
    result = swing["payload"]["result"]
    assert (result["unit"], len(result["values"])) == ("rad", 24400)
    missing = {"run_id": RUN_ID, "load": "nothing", "attachment": "world"}
    assert_error(request(ws, "swing_angle", missing), "not_found", "VIE-011")


# ===== Reports, errors, files (FAC-012, FAC-014, FAC-015, FAC-017) ======

UNRUNNABLE = (ROOT / "test_cases" / "pendulum" / "P1_period.yaml").read_text(encoding="utf-8")
UNRUNNABLE = UNRUNNABLE.replace("version: 0.1.0", "version: 9.9.9")


@pytest.mark.req("FAC-012")
def test_conformance_fac_012(ws: ClientConnection, tmp_path: Path) -> None:
    """Pass/fail reports and regression diffs by suite id (the suite's one case stops before t = 0: no run)."""
    suite = tmp_path / "suite"
    suite.mkdir()
    (suite / "P1_period.yaml").write_text(UNRUNNABLE, encoding="utf-8")
    payload = {"design": "designs/pendulum/design.yaml", "suite": str(suite)}
    ran = request(ws, "run_suite", payload).answer["payload"]["result"]
    assert (ran["name"], ran["status"]) == ("suite", "error")
    report = request(ws, "report", {"suite_id": ran["suite_id"]}).answer["payload"]["result"]
    assert report["text"] == ran["report_text"]
    assert report["markdown"].startswith("#")
    diff = request(ws, "diff", {"suite_id": ran["suite_id"]}).answer["payload"]["result"]
    assert (diff["entries"], diff["text"]) == ([], None)
    assert_error(request(ws, "report", {"suite_id": "nothing"}), "not_found", "FAC-012")


@pytest.mark.req("FAC-014")
def test_conformance_fac_014(ws: ClientConnection, tmp_path: Path) -> None:
    """A run error reaches the client as a structured report: party, time, cause, requirement."""
    case = tmp_path / "P1_period.yaml"
    case.write_text(UNRUNNABLE, encoding="utf-8")
    payload = {"design": "designs/pendulum/design.yaml", "test_case": str(case), "seed": 0, "mode": "none"}
    exchange = request(ws, "run_case", payload)
    # A case stopped before t = 0 never started: no run_ended, and the one answer is a run_error.
    assert exchange.kinds() == ["error"]
    error = assert_error(exchange, "run_error", "INV-007")
    assert error["run_id"] is None
    report = error["report"]
    assert (report["party"], report["t"], report["requirement_id"]) == ("runner", 0.0, "INV-007")
    assert "9.9.9" in report["cause"]
    assert error["message"].startswith("run P1: runner at 0 s: ")


@pytest.mark.req("FAC-017")
def test_conformance_fac_017(ws: ClientConnection, session: Session) -> None:
    """Design and test case files are read and written through the protocol; an invalid write is refused and the
    file is left as it was."""
    path = "designs/pendulum/design.yaml"
    read = request(ws, "read_file", {"path": path}).answer["payload"]["result"]
    assert read["kind"] == "design"
    before = (session.root / path).read_bytes()
    assert read["text"].encode() == before
    invalid = {"path": path, "text": read["text"].replace("mass: 1 kg", "mass: -1 kg")}
    assert_error(request(ws, "write_file", invalid), "validation_failed", "FAC-017")
    assert (session.root / path).read_bytes() == before
    written = request(ws, "write_file", {"path": path, "text": read["text"]}).answer
    assert written["payload"]["result"] == {"path": path, "kind": "design"}
    assert (session.root / path).read_bytes() == before
    assert_error(request(ws, "read_file", {"path": "../escape.yaml"}), "validation_failed", "FAC-017")


@pytest.mark.req("FAC-015")
def test_conformance_fac_015(session: Session, tmp_path: Path) -> None:
    """The run started through the protocol archives the same bytes as the same run from the CLI."""
    from mechsim.cli import main
    from mechsim.record.compare import archives_identical

    case = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
    code = main(["run", str(case), "--out", str(tmp_path)], None, io.StringIO(), io.StringIO())
    assert code == 0
    report = archives_identical(archive(session), tmp_path / f"{RUN_ID}.h5")
    assert report.identical, report.first_difference


@pytest.mark.req("FAC-013", "INT-006", "INT-022")
def test_conformance_fac_013(ws: ClientConnection, session: Session) -> None:
    """A client reads integrity results and the load-case export through protocol requests: a native run of the
    cantilever reference (a flexible member, node-pose deflection) gives through the protocol exactly the table the
    integrity service computes directly on the archived recording, and the load case the export writes."""
    # The cantilever's files live in the session root only for this test (FAC-010 lists the root's designs).
    copied = (session.root / "designs" / "cantilever_beam", session.root / "test_cases" / "cantilever_beam")
    shutil.copytree(ROOT / "designs" / "cantilever_beam", copied[0])
    shutil.copytree(ROOT / "test_cases" / "cantilever_beam", copied[1])
    try:
        _integrity_through_the_protocol(ws, session)
    finally:
        for folder in copied:
            shutil.rmtree(folder)


def _integrity_through_the_protocol(ws: ClientConnection, session: Session) -> None:
    from mechsim.integrity.service import IntegrityService
    from mechsim.testing.core_driver import RecordArchiveReader, core_builder
    from mechsim.testing.runner import prepare

    case_path = "test_cases/cantilever_beam/B1_cantilever.yaml"
    payload = {"design": "designs/cantilever_beam/design.yaml", "test_case": case_path, "seed": 0, "mode": "none"}
    ran = request(ws, "run_case", payload).answer["payload"]["result"]
    run_id = ran["run_id"]
    replay = request(ws, "replay_open", {"archive": ran["archive"]}).answer
    assert replay["kind"] == "ok"
    table = request(ws, "integrity_results", {"run_id": run_id}).answer["payload"]["result"]
    metadata, view = RecordArchiveReader().open(Path(ran["archive"]))
    prepared = prepare(session.root / case_path, designs_root=session.root / "designs")
    direct = IntegrityService(session.root / "designs")(core_builder(prepared.design, "native"), prepared.case, view)
    assert direct is not None
    bar = direct.member("bar")
    assert bar.deflection > 0.0
    assert "deflection_not_evaluated" not in bar.flags
    assert table["run_id"] == run_id
    assert table["members"] == [
        {
            "member": entry.member,
            "peak_stress": entry.peak_stress,
            "peak_stress_evaluated": True,
            "peak_stress_time": entry.peak_stress_time,
            "deflection": entry.deflection,
            "deflection_evaluated": True,
            "deflection_time": entry.deflection_time,
            "safety_factor": entry.safety_factor,
            "safety_factor_evaluated": True,
            "safety_factor_time": entry.safety_factor_time,
            "flags": list(entry.flags),
            # No member is flagged in this run (ruling 69): the state is valid and carries no flag time.
            "state": "valid",
            "not_valid_from": None,
        }
        for entry in direct.members
    ]
    # The facade's load case is the file the run wrote beside its archive, byte for byte (FAC-013, INT-032, INT-033):
    # the same blob hash, evaluation start and design joints, so a client and the file never disagree.
    archived = Path(ran["archive"])
    texts: dict[str, str] = {}
    for file_format in ("json", "csv"):
        answer = request(ws, "load_case", {"run_id": run_id, "format": file_format}).answer["payload"]["result"]
        beside = archived.with_name(f"{archived.stem}.load_case.{file_format}")
        assert answer["text"].encode("utf-8") == beside.read_bytes()
        texts[file_format] = answer["text"]
    data = json.loads(texts["json"])
    assert data["design_blob"] == metadata.design_hash
    assert [joint["joint"] for joint in data["joints"]] == ["bar_mount"]
    assert data["notes"] == []
    _load_case_from_an_evaluation_start(ws, session)


def _load_case_from_an_evaluation_start(ws: ClientConnection, session: Session) -> None:
    """B1 again as B2 with `integrity.evaluate_from: 0.5137 s`: the report's first sample, and so the export's
    `evaluate_from`, is the first 1 ms sample at or after the start, 0.514 s (TST-044); the facade's text equals the
    files beside the archive byte for byte with that non-zero start."""
    folder = session.root / "test_cases" / "cantilever_beam"
    text = (folder / "B1_cantilever.yaml").read_text(encoding="utf-8").replace("id: B1", "id: B2", 1)
    (folder / "B2_cantilever.yaml").write_text(text + "integrity:\n  evaluate_from: 0.5137 s\n", encoding="utf-8")
    case = "test_cases/cantilever_beam/B2_cantilever.yaml"
    payload = {"design": "designs/cantilever_beam/design.yaml", "test_case": case, "seed": 0, "mode": "none"}
    ran = request(ws, "run_case", payload).answer["payload"]["result"]
    assert request(ws, "replay_open", {"archive": ran["archive"]}).answer["kind"] == "ok"
    archived = Path(ran["archive"])
    for file_format in ("json", "csv"):
        answer = request(ws, "load_case", {"run_id": ran["run_id"], "format": file_format}).answer
        beside = archived.with_name(f"{archived.stem}.load_case.{file_format}")
        assert answer["payload"]["result"]["text"].encode("utf-8") == beside.read_bytes()
    data = json.loads(archived.with_name(f"{archived.stem}.load_case.json").read_text(encoding="utf-8"))
    print(f"evaluate_from: expected the 0.514 s sample, exported {data['evaluate_from']!r} s")
    assert data["evaluate_from"] == pytest.approx(0.514, abs=1e-12)
    assert all(joint["force"]["time"] >= data["evaluate_from"] for joint in data["joints"])


# ===== Imports (FAC-021, FAC-022) ========================================

URDF_FIXTURE = ROOT / "tests" / "fixtures" / "urdf" / "pendulum.urdf"
URDF_MATERIAL = "aluminium_6063_t5_extrusion"


@pytest.mark.req("FAC-021", "DES-021", "FAC-020")
def test_conformance_import_urdf(ws: ClientConnection, session: Session) -> None:
    """A good URDF import writes the design file the module writes and answers its name, version and status; a
    refused one answers `validation_failed` naming the file and element and writes nothing; a path out of the files
    root is refused before anything is read."""
    from mechsim.design.urdf import import_urdf

    folder = session.root / "imports"
    folder.mkdir(exist_ok=True)
    shutil.copy(URDF_FIXTURE, folder / "pendulum.urdf")
    payload = {"urdf": "imports/pendulum.urdf", "out": "imports/pendulum.yaml", "material": URDF_MATERIAL}
    answer = request(ws, "import_urdf", {**payload, "process": "extrusion"}).answer
    assert answer["kind"] == "ok", answer
    result = answer["payload"]["result"]
    assert (result["path"], result["status"], result["design_version"]) == ("imports/pendulum.yaml", "release", "0.1.0")
    reference = folder / "reference.yaml"
    import_urdf(folder / "pendulum.urdf", reference, URDF_MATERIAL, "extrusion")
    assert (folder / "pendulum.yaml").read_bytes() == reference.read_bytes()
    (folder / "broken.urdf").write_text('<robot name="r"><link name="a"/><link name="b"/></robot>', encoding="utf-8")
    refused = assert_error(
        request(ws, "import_urdf", {**payload, "urdf": "imports/broken.urdf", "out": "imports/broken.yaml"}),
        "validation_failed",
        "DES-021",
    )
    assert "broken.urdf" in refused["message"]
    assert not (folder / "broken.yaml").exists()
    escape = assert_error(
        request(ws, "import_urdf", {**payload, "out": "../escaped.yaml"}), "validation_failed", "FAC-021"
    )
    assert "outside the files root" in escape["message"]
    assert not (session.root.parent / "escaped.yaml").exists()
    unknown = request(ws, "import_urdf", {**payload, "process": "cast"})
    assert_error(unknown, "invalid_message", "FAC-002")
    extra = request(ws, "import_urdf", {**payload, "colour": "red"})
    assert_error(extra, "invalid_message", "FAC-002")


@pytest.mark.req("FAC-022", "INT-034", "INT-035", "FAC-020")
def test_conformance_fea_import(ws: ClientConnection, session: Session) -> None:
    """A good FEA import writes the calibration the module writes; a result for another design version answers
    `validation_failed` citing INT-035 and leaves the design file's bytes unchanged; an escape is refused."""
    from mechsim.integrity.fea_import import import_results

    folder = session.root / "fea"
    folder.mkdir(exist_ok=True)
    text = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    text = text.replace("${bar_second_moment}", "8.333333333333334e-10 m**4")
    for name in ("design.yaml", "reference.yaml"):
        (folder / name).write_text(text, encoding="utf-8")
    member = "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"
    (folder / "result.yaml").write_text(f"schema_version: 1\ndesign_version: 1.0.0\nmembers:\n{member}", "utf-8")
    (folder / "other.yaml").write_text(f"schema_version: 1\ndesign_version: 2.0.0\nmembers:\n{member}", "utf-8")
    answer = request(ws, "fea_import", {"result": "fea/result.yaml", "design": "fea/design.yaml"}).answer
    assert answer["kind"] == "ok", answer
    result = answer["payload"]["result"]
    assert (result["design_name"], result["design_version"], result["members"]) == ("cantilever_beam", "1.0.0", ["bar"])
    import_results(folder / "result.yaml", folder / "reference.yaml")
    assert (folder / "design.yaml").read_bytes() == (folder / "reference.yaml").read_bytes()
    before = (folder / "design.yaml").read_bytes()
    mismatch = assert_error(
        request(ws, "fea_import", {"result": "fea/other.yaml", "design": "fea/design.yaml"}),
        "validation_failed",
        "INT-035",
    )
    assert "2.0.0" in mismatch["message"]
    assert "1.0.0" in mismatch["message"]
    assert (folder / "design.yaml").read_bytes() == before
    assert_error(
        request(ws, "fea_import", {"result": "fea/result.yaml", "design": "../design.yaml"}),
        "validation_failed",
        "FAC-022",
    )
    assert_error(
        request(ws, "fea_import", {"result": "fea/none.yaml", "design": "fea/design.yaml"}), "not_found", "FAC-022"
    )
    assert_error(request(ws, "fea_import", {"result": "fea/result.yaml"}), "invalid_message", "FAC-002")
