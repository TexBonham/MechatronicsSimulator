"""The browser client driven by a real Chromium against a real `mechsim serve` process (round 4 ruling 21, brief M4-W):
the manual checklist of `web/README.md` item for item on the pendulum's P1, plus the gantry's G1 for the two items P1
cannot show (it records no signal and marks no event). Every value the page shows comes from a facade message
(FAC-016), so the tests assert values read back through the page's DOM and its read-only `debug=1` hook against the
archive read by the test, never pixels.

Marker `browser`: without a browser the module skips with one reason; `MECHSIM_REQUIRE_BROWSER=1` turns that skip
into a failure. `MECHSIM_CHROMIUM` names the Chromium executable, else Playwright's own installed one."""

from __future__ import annotations

import bisect
import contextlib
import http.client
import json
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest
from playwright.sync_api import Browser, Page, Playwright, WebSocketRoute, expect, sync_playwright
from playwright.sync_api import Error as PlaywrightError
from websockets.exceptions import InvalidStatus
from websockets.sync.client import connect

from mechsim.facade.service import Facade, FacadeError, default_services

pytestmark = pytest.mark.browser

ROOT = Path(__file__).resolve().parents[2]
P1 = "P1-seed0"
P1_RUN = {"design": "designs/pendulum/design.yaml", "case": "test_cases/pendulum/P1_period.yaml", "seed": "0"}
G1 = "G1-seed1"
G1_RUN = {"design": "designs/gantry/design.yaml", "case": "test_cases/gantry/G1.yaml", "seed": "1"}
MODES = {P1: "none", G1: "native"}
RUN_TIMEOUT_MS = 120_000
STEP_TIMEOUT_MS = 30_000
URL_WAIT_S = 60.0
POSE = ("x", "y", "z", "roll", "pitch", "yaw")
# Poses reach the page as float64 columns of a binary tick batch and are set on the three.js group unchanged, so the
# drawn position and Euler angles equal the archive's values bit for bit (asserted with ==). The quaternion is
# three.js's ZYX composition of half-angle sines and cosines; the same closed form in Python differs only by the
# last-ulp rounding of sin and cos (|q| <= 1, a few ulp of 1 is ~1e-15), which the brief's 1e-12 bounds.
POSE_TOLERANCE = 1e-12
# Software WebGL without a GPU: ANGLE on SwiftShader; recent Chromium wants the second flag to allow it explicitly.
LAUNCH_FLAGS = ["--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
URL_LINE = re.compile(r"^http://127\.0\.0\.1:(\d+)/\?token=([A-Za-z0-9_\-]+)$")
READOUT = re.compile(r"^t = (\S+) s  sample (\d+) of (\d+)  (paused|playing)$")
PROBE_HEAD = re.compile(r"^(\S+) s$")
PROBE_CELL = re.compile(r"^(\S+) (.+)$")
VALUE_LINE = re.compile(r"^(\S+) = (\S+) (.+) at (\S+) s$")
REFUSED_SOCKET = re.compile(r"^WebSocket connection to 'ws://127\.0\.0\.1:\d+/ws\?token=[^']*' failed")
UNTRACKED = {".git", ".venv", "build", "__pycache__", ".pytest_cache", ".mypy_cache", ".ruff_cache"}
STATUS_LOG = """
window.__statusLog = [];
document.addEventListener("DOMContentLoaded", () => {
  const status = document.getElementById("status");
  window.__statusLog.push(status.textContent);
  new MutationObserver(() => window.__statusLog.push(status.textContent)).observe(status, {
    childList: true,
    characterData: true,
    subtree: true,
  });
});
"""


def _no_browser(reason: str) -> None:
    if os.environ.get("MECHSIM_REQUIRE_BROWSER") == "1":
        pytest.fail(f"MECHSIM_REQUIRE_BROWSER=1 and {reason}")
    pytest.skip(reason)


def _launch(playwright: Playwright) -> Browser:
    executable = os.environ.get("MECHSIM_CHROMIUM")
    try:
        if executable:
            return playwright.chromium.launch(executable_path=executable, args=LAUNCH_FLAGS)
        return playwright.chromium.launch(args=LAUNCH_FLAGS)
    except PlaywrightError as error:
        _no_browser(f"no Chromium could be launched ({str(error).splitlines()[0]})")
        raise


# ===== Served process =====================================================


@dataclass
class Served:
    process: subprocess.Popen[str]
    line: str
    port: int
    token: str
    runs: Path

    def origin(self, scheme: str) -> str:
        return f"{scheme}://127.0.0.1:{self.port}"

    def ask(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        """One request over the test's own socket; returns the `ok` result."""
        with connect(f"{self.origin('ws')}/ws?token={self.token}") as ws:
            ws.send(json.dumps({"version": 1, "message_id": "test", "kind": kind, "payload": payload}))
            while True:
                message = json.loads(ws.recv(timeout=30))
                if message["kind"] in ("ok", "error") and message["payload"]["request_id"] == "test":
                    assert message["kind"] == "ok", message
                    result: dict[str, Any] = message["payload"]["result"]
                    return result


def _first_line(stream: Any, lines: queue.Queue[str]) -> None:
    lines.put(stream.readline())


def _stop(process: subprocess.Popen[str]) -> None:
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=15)
    if process.stdout is not None:
        process.stdout.close()


# The served command with another designs folder, which it has no option for.
OF_FOLDER = (
    "import dataclasses, pathlib, sys; from mechsim.cli import default_services, main; "
    "main(sys.argv[2:], dataclasses.replace(default_services(), designs_root=pathlib.Path(sys.argv[1])))"
)


@contextlib.contextmanager
def _serve(runs: Path, errors: Path, designs: Path | None = None) -> Iterator[Served]:
    executable = shutil.which("mechsim", path=str(Path(sys.executable).parent))
    assert executable is not None, f"no mechsim entry point beside {sys.executable}"
    command = [executable]
    if designs is not None:
        command = [sys.executable, "-c", OF_FOLDER, str(designs)]
    command += ["serve", "--files-root", str(ROOT), "--runs", str(runs), "--port", "0"]
    with errors.open("w", encoding="utf-8") as stderr:
        process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=stderr, text=True)
        try:
            lines: queue.Queue[str] = queue.Queue()
            threading.Thread(target=_first_line, args=(process.stdout, lines), daemon=True).start()
            try:
                line = lines.get(timeout=URL_WAIT_S).rstrip("\n")
            except queue.Empty:
                pytest.fail(f"mechsim serve printed nothing in {URL_WAIT_S} s")
            matched = URL_LINE.match(line)
            assert matched is not None, f"not the served URL: {line!r}; stderr: {errors.read_text('utf-8')}"
            yield Served(process, line, int(matched.group(1)), matched.group(2), runs)
        finally:
            _stop(process)


# ===== Session ============================================================


@dataclass
class Watch:
    """Everything the session's pages asked for or complained about."""

    requests: list[str] = field(default_factory=list)
    sockets: list[str] = field(default_factory=list)
    console_errors: list[str] = field(default_factory=list)
    page_errors: list[str] = field(default_factory=list)

    def attach(self, page: Page) -> None:
        page.on("request", lambda request: self.requests.append(request.url))
        page.on("websocket", lambda socket: self.sockets.append(socket.url))
        page.on("pageerror", lambda error: self.page_errors.append(str(error)))
        page.on("console", lambda message: self._console(message.type, message.text))

    def _console(self, kind: str, text: str) -> None:
        if kind == "error":
            self.console_errors.append(text)


@dataclass
class Session:
    served: Served
    browser: Browser
    page: Page
    watch: Watch
    reader: Facade
    archives: dict[str, Path]
    times: dict[str, list[float]]
    posed: dict[str, list[str]]
    run_status: dict[str, str]

    def new_page(self) -> Page:
        page = self.browser.new_page()
        self.watch.attach(page)
        page.add_init_script(STATUS_LOG)
        return page


def _tree(root: Path) -> dict[str, tuple[int, int]]:
    found: dict[str, tuple[int, int]] = {}
    for directory, folders, files in os.walk(root):
        folders[:] = [name for name in folders if name not in UNTRACKED]
        for name in files:
            path = Path(directory) / name
            stat = path.stat()
            found[str(path.relative_to(root))] = (stat.st_size, stat.st_mtime_ns)
    return found


def _settle(page: Page) -> None:
    """Every request the page sent is answered and drawn: the client's open requests and batch waiters are zero."""
    page.wait_for_function("() => window.__mechsimDebug.pending() === 0", timeout=STEP_TIMEOUT_MS)


def _run_from_page(page: Page, run_id: str, inputs: dict[str, str]) -> str:
    page.fill("#run-design", inputs["design"])
    page.fill("#run-case", inputs["case"])
    page.fill("#run-seed", inputs["seed"])
    page.fill("#run-mode", MODES[run_id])
    page.click("#run")
    status = page.locator("#status")
    expect(status).to_have_text(re.compile(rf"^run {run_id}: (pass|fail)$"), timeout=RUN_TIMEOUT_MS)
    _settle(page)
    return status.inner_text().rsplit(" ", 1)[-1]


def _open(page: Page, run_id: str) -> None:
    """Opens a run's replay from the run list unless it is the one shown."""
    if page.locator("#run-title").inner_text().startswith(f"{run_id}:"):
        _settle(page)
        return
    page.locator("#runs button", has_text=re.compile(rf"^{re.escape(run_id)}( \(open\))?$")).click()
    expect(page.locator("#status")).to_have_text(f"opened {run_id}", timeout=STEP_TIMEOUT_MS)
    _settle(page)


@pytest.fixture(scope="module")
def session(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Session]:
    started = time.monotonic()
    work = tmp_path_factory.mktemp("browser")
    runs = work / "runs"
    runs.mkdir()
    before = _tree(ROOT)
    assert list(runs.iterdir()) == []
    watch = Watch()
    with sync_playwright() as playwright:
        browser = _launch(playwright)
        try:
            with _serve(runs, work / "serve.stderr") as served:
                page = browser.new_page()
                watch.attach(page)
                page.add_init_script(STATUS_LOG)
                page.goto(f"{served.line}&debug=1")
                expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
                _settle(page)
                run_status = {P1: _run_from_page(page, P1, P1_RUN), G1: _run_from_page(page, G1, G1_RUN)}
                archives = {run_id: runs / f"{run_id}.h5" for run_id in (P1, G1)}
                reader = Facade(default_services(), runs)
                times: dict[str, list[float]] = {}
                posed: dict[str, list[str]] = {}
                for run_id, archive in archives.items():
                    handle = reader.replay_open(archive)
                    posed[run_id] = _posed(reader, run_id)
                    first, last = handle.t_first, handle.t_last
                    times[run_id] = reader.series(
                        run_id, [f"pose:{posed[run_id][0]}.x"], first, last, handle.samples
                    ).times
                yield Session(served, browser, page, watch, reader, archives, times, posed, run_status)
                page.close()
        finally:
            browser.close()
    after = _tree(ROOT)
    elapsed = time.monotonic() - started
    print(f"\nbrowser session: {elapsed:.1f} s")
    origins = {url.split("/", 3)[0] + "//" + url.split("/", 3)[2] for url in watch.requests}
    assert origins <= {f"http://127.0.0.1:{served.port}"}, watch.requests
    assert all(url.startswith(f"ws://127.0.0.1:{served.port}/ws?token=") for url in watch.sockets), watch.sockets
    assert watch.console_errors == []
    assert watch.page_errors == []
    changed = sorted(name for name in before.keys() | after.keys() if before.get(name) != after.get(name))
    assert changed == []
    # A run writes its archive; a run whose design has structural members (G1's gantry) also writes its integrity
    # results and its load case beside it (FAC-013); the pendulum has none.
    assert sorted(path.name for path in runs.iterdir()) == [
        f"{G1}.h5",
        f"{G1}.integrity.json",
        f"{G1}.load_case.csv",
        f"{G1}.load_case.json",
        f"{P1}.h5",
    ]


def _posed(reader: Facade, run_id: str) -> list[str]:
    """The archive's bodies with drawable geometry and a recorded pose: the bodies the page must draw and pose. A
    window with as many points as samples holds every recorded time."""
    posed: list[str] = []
    for body in reader.geometry(run_id).bodies:
        if len(body["shapes"]) == 0:
            continue
        try:
            reader.value_at(run_id, f"pose:{body['body']}.x", 0.0)
        except FacadeError:
            continue
        posed.append(body["body"])
    assert posed != [], f"{run_id}: no body with a recorded pose"
    return posed


def _readout(page: Page) -> tuple[float, int, int, str]:
    text = page.locator("#cursor").text_content()
    assert text is not None
    matched = READOUT.match(text)
    assert matched is not None, text
    return float(matched.group(1)), int(matched.group(2)), int(matched.group(3)), matched.group(4)


def _sample_at(times: list[float], t: float) -> int:
    """The latest sample at or before t, the first when t precedes it (VIE-007)."""
    return max(bisect.bisect_right(times, t) - 1, 0)


def _quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """w, x, y, z of R = Rz(yaw) Ry(pitch) Rx(roll), the Z-Y-X order the page sets."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _drawn(page: Page) -> dict[str, Any]:
    drawn: dict[str, Any] = page.evaluate("() => window.__mechsimDebug.drawn()")
    return drawn


def _assert_pose(session: Session, page: Page, run_id: str, t: float) -> None:
    """Every body the archive records a pose for is drawn, at its `pose:` sample at t."""
    drawn = {body["body"]: body for body in _drawn(page)["bodies"]}
    assert set(session.posed[run_id]) <= set(drawn), f"undrawn: {set(session.posed[run_id]) - set(drawn)}"
    for name in session.posed[run_id]:
        body = drawn[name]
        values = [session.reader.value_at(run_id, f"pose:{name}.{field}", t) for field in POSE]
        assert {value.t for value in values} == {t}
        x, y, z, roll, pitch, yaw = (value.value for value in values)
        print(f"{body['body']} at t = {t}: archive {[x, y, z, roll, pitch, yaw]}, drawn {body}")
        assert body["order"] == "ZYX"
        assert body["position"] == [x, y, z]
        assert body["rotation"] == [roll, pitch, yaw]
        assert body["quaternion"] == pytest.approx(_quaternion(roll, pitch, yaw), abs=POSE_TOLERANCE, rel=0)


def _scrub(page: Page, t: float) -> None:
    """Sets the slider as a drag would and fires its input event; the slider must hold t exactly."""
    held = page.locator("#scrub").evaluate(
        "(slider, t) => { slider.value = String(t); const held = slider.value;"
        " slider.dispatchEvent(new Event('input')); return held; }",
        t,
    )
    assert float(held) == t
    _settle(page)


# ===== 1: URL, connection, design list ====================================


@pytest.mark.req("VIE-012")
def test_the_served_url_connects_and_lists_the_designs(session: Session) -> None:
    page = session.page
    served = session.served
    assert served.line == f"http://127.0.0.1:{served.port}/?token={served.token}"
    statuses = page.evaluate("() => window.__statusLog")
    assert "connected" in statuses
    shown = page.locator("#designs li button").evaluate_all("(buttons) => buttons.map((button) => button.title)")
    listed = served.ask("list_designs", {})["designs"]
    assert shown == [design["path"] for design in listed]
    assert str(ROOT / "designs" / "pendulum" / "design.yaml") in shown
    # The browser asks for /favicon.ico on its own (no page request event sees it); a 404 there was a console error
    # in every session, so the route answers it with an empty 204.
    connection = http.client.HTTPConnection("127.0.0.1", served.port, timeout=30)
    try:
        connection.request("GET", "/favicon.ico")
        answer = connection.getresponse()
        assert (answer.status, answer.read()) == (204, b"")
    finally:
        connection.close()


@pytest.mark.req("VIE-012", "DES-061", "FAC-010")
def test_the_list_of_designs_shows_what_is_wrong_and_what_is_likely_wrong(session: Session, tmp_path: Path) -> None:
    """One design three times: as it is, with the line it has on its shoulder's driver, with a value of the wrong
    unit, with two switches beyond the stops."""
    text = (ROOT / "designs" / "arm" / "design.yaml").read_text(encoding="utf-8")
    for name in ("arm", "refused", "warned"):
        (tmp_path / name).mkdir()
    assert text.count("tick_rate: 1 kHz") == text.count("position: -1.6 rad") == text.count("position: -2.4 rad") == 1
    likely = text.replace("position: -1.6 rad", "position: -1.8 rad").replace(
        "position: -2.4 rad", "position: -2.6 rad"
    )
    for name, content in {
        "arm": text,
        "refused": text.replace("tick_rate: 1 kHz", "tick_rate: 1 kg"),
        "warned": likely,
    }.items():
        (tmp_path / name / "design.yaml").write_text(content, encoding="utf-8")
    with _serve(tmp_path / "runs", tmp_path / "serve.stderr", tmp_path) as served:
        page = session.browser.new_page()
        try:
            page.goto(f"{served.line}&debug=1")
            expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
            _settle(page)
            rows = page.locator("#designs > li")
            assert rows.count() == 3
            as_it_is, refused, warned = (rows.nth(index) for index in range(3))
            for row, invalid, lines in ((as_it_is, 0, 1), (refused, 1, 0), (warned, 0, 3)):
                assert row.locator(".invalid").count() == invalid
                assert row.locator(".warned li").count() == lines
            told = served.ask("list_designs", {})["designs"][2]["warnings"]
            assert len(told) == 3
            assert warned.locator(".warned li").all_inner_texts() == [f"warning: {line}" for line in told]
        finally:
            page.close()


def _without_warnings(message: str | bytes) -> str | bytes:
    if isinstance(message, bytes):
        return message
    data = json.loads(message)
    for design in data["payload"].get("result", {}).get("designs", []):
        del design["warnings"]
    return json.dumps(data)


@pytest.mark.req("VIE-012", "FAC-010")
def test_an_answer_without_warnings_lists_the_designs_all_the_same(session: Session) -> None:
    """As a service of before the field gives it: the field is taken out on the way to the page."""

    def forward(socket: WebSocketRoute) -> None:
        server = socket.connect_to_server()
        server.on_message(lambda message: socket.send(_without_warnings(message)))

    page = session.browser.new_page()
    try:
        page.route_web_socket(re.compile(r"/ws\?"), forward)
        page.goto(f"{session.served.line}&debug=1")
        expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
        _settle(page)
        listed = session.served.ask("list_designs", {})["designs"]
        assert any(len(design["warnings"]) > 0 for design in listed)
        assert page.locator("#designs > li").count() == len(listed)
        assert page.locator("#designs .warned").count() == 0
    finally:
        page.close()


# ===== 2, 3: run P1, bodies drawn, run list ===============================


@pytest.mark.req("VIE-001")
@pytest.mark.req("VIE-012")
def test_a_run_from_the_page_finishes_and_its_bodies_draw(session: Session) -> None:
    page = session.page
    assert session.run_status == {P1: "pass", G1: "pass"}
    _open(page, P1)
    geometry = session.reader.geometry(P1).bodies
    drawn = _drawn(page)
    assert drawn["context"] is True
    assert drawn["frames"] > 0
    expected = {body["body"]: len(body["shapes"]) for body in geometry if len(body["shapes"]) > 0}
    assert {body["body"]: body["objects"] for body in drawn["bodies"]} == expected
    assert page.locator("#undrawn").inner_text() == ""
    times = session.times[P1]
    t, index, samples, mode = _readout(page)
    assert (t, index, samples, mode) == (times[0], 1, len(times), "paused")
    _assert_pose(session, page, P1, times[0])


@pytest.mark.req("VIE-012")
def test_the_run_list_holds_the_finished_run_marked_open(session: Session) -> None:
    page = session.page
    _open(page, P1)
    shown = page.locator("#runs button").all_inner_texts()
    listed = session.served.ask("list_runs", {})["runs"]
    expected = []
    for run in listed:
        label = run["run_id"]
        if run["open"]:
            label = f"{label} (open)"
        expected.append(label)
    assert shown == expected
    assert f"{P1} (open)" in shown
    assert {run["archive"] for run in listed} == {str(path) for path in session.archives.values()}


# ===== 4: scrub and step ==================================================


@pytest.mark.req("VIE-007")
@pytest.mark.req("VIE-009")
def test_scrub_moves_to_the_latest_sample_and_step_moves_one_sample(session: Session) -> None:
    page = session.page
    _open(page, P1)
    times = session.times[P1]
    middle = len(times) // 2
    targets = [
        times[middle],
        (times[middle] + times[middle + 1]) / 2,
        times[middle + 1] - (times[middle + 1] - times[middle]) / 1000,
        times[-1],
        times[0],
    ]
    for target in targets:
        _scrub(page, target)
        t, index, samples, mode = _readout(page)
        expected = _sample_at(times, target)
        assert (t, index, samples, mode) == (times[expected], expected + 1, len(times), "paused"), target
        _assert_pose(session, page, P1, t)

    _scrub(page, times[middle])
    page.click("#forward")
    _settle(page)
    assert _readout(page)[:2] == (times[middle + 1], middle + 2)
    _assert_pose(session, page, P1, times[middle + 1])
    page.click("#back")
    _settle(page)
    page.click("#back")
    _settle(page)
    assert _readout(page)[:2] == (times[middle - 1], middle)
    _assert_pose(session, page, P1, times[middle - 1])

    _scrub(page, times[-1])
    page.click("#forward")
    _settle(page)
    assert _readout(page)[:2] == (times[-1], len(times))
    _scrub(page, times[0])
    page.click("#back")
    _settle(page)
    assert _readout(page)[:2] == (times[0], 1)
    _assert_pose(session, page, P1, times[0])


# ===== 5: play at a rate ==================================================

FRAME_MS = 16
FRAMES = 63


@pytest.mark.req("VIE-008")
@pytest.mark.parametrize("rate", ["0.1", "0.5", "1", "2"])
def test_play_at_a_rate_follows_the_page_clock(session: Session, rate: str) -> None:
    """Wall time is the page's fake clock: it moves only when the test runs it, one animation frame at a time, and
    every frame's `advance` is answered before the next runs. The facade's play time then gains exactly the frame
    intervals times the rate, and the readout names the latest sample at or before it: |shown - (t0 + r T)| is under
    one sample period, and the shown sample never runs ahead of the play time."""
    page = session.new_page()
    try:
        page.clock.install(time=0)
        page.goto(f"{session.served.line}&debug=1")
        expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
        _settle(page)
        _open(page, P1)
        times = session.times[P1]
        period = times[1] - times[0]
        start = times[len(times) // 4]
        _scrub(page, start)
        page.select_option("#rate", rate)
        now = page.evaluate("() => performance.now()")
        page.clock.pause_at(FRAME_MS * (math.floor(now / FRAME_MS) + 10))
        page.click("#play")
        expect(page.locator("#play")).to_have_text("Pause")
        _settle(page)
        for _ in range(FRAMES):
            page.clock.run_for(FRAME_MS)
            _settle(page)
        page.click("#play")
        _settle(page)
        expect(page.locator("#play")).to_have_text("Play")
        t, index, _, mode = _readout(page)
        target = start + float(rate) * FRAMES * FRAME_MS / 1000
        print(f"rate {rate}: from {start} for {FRAMES * FRAME_MS} ms -> target {target}, shown {t}")
        assert mode == "paused"
        assert abs(t - target) < period
        assert t <= target + 1e-9
        assert times[index - 1] == t
        _assert_pose(session, page, P1, t)
    finally:
        page.close()


@pytest.mark.req("VIE-008")
def test_playback_stops_at_the_last_sample(session: Session) -> None:
    page = session.new_page()
    try:
        page.clock.install(time=0)
        page.goto(f"{session.served.line}&debug=1")
        expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
        _settle(page)
        _open(page, P1)
        times = session.times[P1]
        _scrub(page, times[-30])
        page.select_option("#rate", "2")
        page.click("#play")
        expect(page.locator("#play")).to_have_text("Pause")
        for _ in range(10):
            page.clock.run_for(FRAME_MS)
            _settle(page)
        expect(page.locator("#play")).to_have_text("Play")
        assert _readout(page) == (times[-1], len(times), len(times), "paused")
        _assert_pose(session, page, P1, times[-1])
    finally:
        page.close()


# ===== 6: timeline marks ==================================================


@pytest.mark.req("VIE-002")
@pytest.mark.parametrize("run_id", [P1, G1])
def test_the_timeline_marks_are_the_facade_entries_and_move_the_cursor(session: Session, run_id: str) -> None:
    page = session.page
    _open(page, run_id)
    entries = session.reader.timeline(run_id).entries
    marks = page.locator("#timeline-bar button.mark")
    titles = marks.evaluate_all("(buttons) => buttons.map((button) => button.title)")
    assert [float(title.split(" ", 1)[0]) for title in titles] == [entry.t for entry in entries]
    assert titles == [f"{_js(entry.t)} s  {entry.category}: {entry.label}" for entry in entries]
    if len(entries) == 0:
        assert page.locator("#timeline-list li").all_inner_texts() == ["no marked events"]
    times = session.times[run_id]
    for position, entry in enumerate(entries):
        away = times[0]
        if entry.t <= times[0]:
            away = times[-1]
        _scrub(page, away)
        # Marks closer than their own width overlap on the bar (G1's commands at 0 s and 0.002 s), so the mark's
        # own click handler is fired directly; the list row's time button is clicked as a person would.
        marks.nth(position).dispatch_event("click")
        _settle(page)
        assert _readout(page)[0] == times[_sample_at(times, entry.t)]
        _assert_pose(session, page, run_id, times[_sample_at(times, entry.t)])
        _scrub(page, away)
        page.locator("#timeline-list li button").nth(position).click()
        _settle(page)
        assert _readout(page)[0] == times[_sample_at(times, entry.t)]


def _js(value: float) -> str:
    """JavaScript's shortest round-trip text of a number, which drops Python's `.0` on whole values."""
    text = repr(value)
    if text.endswith(".0"):
        return text[:-2]
    return text


# ===== 7: probes ==========================================================

PROBES = [
    (P1, "joint", "pivot", "joint:pivot.", ("position", "velocity")),
    (P1, "body", "link", "pose:link.", POSE),
    (G1, "signal", "motor_power.voltage", "signal:motor_power.voltage", ()),
    (G1, "pin", "x_driver.enable", "signal:x_driver.enable", ()),
]


def _probe_rows(page: Page) -> tuple[float, dict[str, tuple[float, str]]]:
    rows = page.locator("#probe-table tr").evaluate_all(
        "(rows) => rows.map((row) => Array.from(row.cells, (cell) => cell.textContent))"
    )
    assert rows[0][0] == "t"
    head = PROBE_HEAD.match(rows[0][1])
    assert head is not None, rows[0]
    shown: dict[str, tuple[float, str]] = {}
    for name, text in rows[1:]:
        cell = PROBE_CELL.match(text)
        assert cell is not None, text
        shown[name] = (float(cell.group(1)), cell.group(2))
    return float(head.group(1)), shown


@pytest.mark.req("VIE-003")
@pytest.mark.req("VIE-004")
@pytest.mark.req("VIE-005")
@pytest.mark.req("VIE-006")
@pytest.mark.parametrize(("run_id", "kind", "name", "prefix", "fields"), PROBES)
def test_a_probe_shows_the_recorded_values_at_the_cursor(
    session: Session, run_id: str, kind: str, name: str, prefix: str, fields: tuple[str, ...]
) -> None:
    """Every column equals the archive's value at the cursor's sample: through `value_at` where the column is a
    series reference (pose, joint position and velocity, a signal), else the facade's own probe column at that sample
    (body velocities, joint generalized force)."""
    page = session.page
    _open(page, run_id)
    times = session.times[run_id]
    cursor = times[(2 * len(times)) // 3]
    _scrub(page, cursor)
    page.select_option("#probe-kind", kind)
    page.fill("#probe-name", name)
    page.click("#probe-open")
    _settle(page)
    expect(page.locator("#probe-caption")).to_have_text(f"{kind} {name}")
    t, shown = _probe_rows(page)
    assert t == cursor
    probe = session.reader.probe(run_id, kind, name)  # type: ignore[arg-type]
    index = probe.times.index(cursor)
    assert list(shown) == [column.name for column in probe.columns]
    references = {field: f"{prefix}{field}" for field in fields}
    if len(fields) == 0:
        references = {"value": prefix}
    for column in probe.columns:
        if column.name in references:
            value = session.reader.value_at(run_id, references[column.name], cursor)
            assert value.t == cursor
            assert shown[column.name] == (value.value, value.unit), column.name
        else:
            assert shown[column.name] == (column.values[index], column.unit), column.name
    assert set(references) <= set(shown)

    page.fill("#value-ref", references[next(iter(references))])
    page.click("#value-read")
    _settle(page)
    line = VALUE_LINE.match(page.locator("#value").inner_text())
    assert line is not None, page.locator("#value").inner_text()
    value = session.reader.value_at(run_id, line.group(1), cursor)
    assert (line.group(1), float(line.group(2)), line.group(3), float(line.group(4))) == (
        references[next(iter(references))],
        value.value,
        value.unit,
        cursor,
    )
    page.fill("#value-ref", "")


# ===== 8: wrong token =====================================================


def _keep_error(found: list[str], kind: str, text: str) -> None:
    if kind == "error":
        found.append(text)


@pytest.mark.req("VIE-012")
@pytest.mark.parametrize("token", ["wrong", ""])
def test_a_wrong_token_ends_in_the_error_state_and_the_socket_is_refused(session: Session, token: str) -> None:
    served = session.served
    page = session.browser.new_page()
    console: list[str] = []
    errors: list[str] = []
    sockets: list[str] = []
    requests: list[str] = []
    page.on("console", lambda message: _keep_error(console, message.type, message.text))
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.on("websocket", lambda socket: sockets.append(socket.url))
    page.on("request", lambda request: requests.append(request.url))
    page.add_init_script(STATUS_LOG)
    try:
        page.goto(f"{served.origin('http')}/?token={token}&debug=1")
        # The refused handshake fires the socket's error (the connect promise rejects: "error: ...") and then its
        # close, whose 1006 the client reports last.
        expect(page.locator("#status")).to_have_text("facade connection closed (1006)", timeout=STEP_TIMEOUT_MS)
        statuses = page.evaluate("() => window.__statusLog")
        assert statuses == ["connecting", "error: cannot reach the facade service", "facade connection closed (1006)"]
        assert page.locator("#designs li").count() == 0
        assert sockets == [f"{served.origin('ws')}/ws?token={token}"]
        assert all(url.startswith(served.origin("http") + "/") for url in requests)
        assert errors == []
        assert len(console) == 1
        assert REFUSED_SOCKET.match(console[0]) is not None, console
    finally:
        page.close()
    with pytest.raises(InvalidStatus) as refused, connect(f"{served.origin('ws')}/ws?token={token}"):
        pass
    assert refused.value.response.status_code == 401


# ===== The debug hook =====================================================


@pytest.mark.req("VIE-012")
@pytest.mark.parametrize("query", ["", "&debug=0"])
def test_the_debug_hook_exists_only_with_debug_1(session: Session, query: str) -> None:
    page = session.new_page()
    try:
        page.goto(f"{session.served.line}{query}")
        expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
        assert page.evaluate("() => window.__mechsimDebug === undefined") is True
    finally:
        page.close()


# ===== A late pause answer ================================================


@pytest.mark.req("VIE-008")
@pytest.mark.req("VIE-009")
def test_a_pause_answered_after_a_step_does_not_move_the_cursor(session: Session) -> None:
    """Stepping while playing sends pause, then step. The socket is routed through the test, which holds the pause
    answer until the step answer has reached the page: the readout must stay on the stepped sample, paused."""
    order: list[str] = []
    held: list[str | bytes] = []
    pauses: set[str] = set()
    holding = threading.Event()

    def route(socket: WebSocketRoute) -> None:
        server = socket.connect_to_server()

        def from_page(message: str | bytes) -> None:
            if isinstance(message, str):
                sent = json.loads(message)
                if sent["kind"] == "pause" and sent["payload"]["paused"] is True and holding.is_set():
                    pauses.add(sent["message_id"])
            server.send(message)

        def from_server(message: str | bytes) -> None:
            answered = None
            if isinstance(message, str):
                answered = json.loads(message)["payload"].get("request_id")
            if answered in pauses:
                order.append("pause held")
                held.append(message)
                return
            socket.send(message)
            if answered is not None and held != []:
                order.append("step delivered")
                for late in held:
                    socket.send(late)
                order.append("pause delivered")
                held.clear()

        socket.on_message(from_page)
        server.on_message(from_server)

    page = session.new_page()
    try:
        page.route_web_socket(re.compile(r"/ws\?token="), route)
        page.clock.install(time=0)
        page.goto(f"{session.served.line}&debug=1")
        expect(page.locator("#status")).to_have_text("connected", timeout=STEP_TIMEOUT_MS)
        _settle(page)
        _open(page, P1)
        times = session.times[P1]
        middle = len(times) // 2
        _scrub(page, times[middle])
        now = page.evaluate("() => performance.now()")
        page.clock.pause_at(FRAME_MS * (math.floor(now / FRAME_MS) + 10))
        page.click("#play")
        expect(page.locator("#play")).to_have_text("Pause")
        _settle(page)
        holding.set()
        page.click("#forward")
        _settle(page)
        assert order == ["pause held", "step delivered", "pause delivered"]
        assert _readout(page) == (times[middle + 1], middle + 2, len(times), "paused")
        _assert_pose(session, page, P1, times[middle + 1])
    finally:
        page.close()
