"""Rated load of a tool (INT-039): what the case payload pulls on an end effector, as the mass that would pull as hard
at rest, against the closed form m |a - g| / |g| for each way a payload is attached, and against the shipped tools'
capacities.

Two rigs. `lifted`: a carriage on a frictionless vertical slide of the native engine, pushed with the constant force
(M + m_t)(g + a), M the carriage and m_t all that hangs on it, so the whole accelerates at a: Newton's law on the sum,
whatever the attachment does inside. `Rated`: a user's case on a small design through the runner, at rest.

Attachments, and what the tool carries in each:
  fixed   the payload rigid on the tool's body: m.
  weld    a payload the run can release, held by a stiff spring and damper: m.
  rope    the payload, the rope and its end fitting: m + mu L + m_f.

Tolerance (INT-039), relative. The weld sets it. Its force is k times a difference of positions, k = m w^2 with
w = 2 pi 1000 1/s, so one unit of rounding of a coordinate y (2.2e-16 y) is a force of 2.2e-16 y w^2 / g = 9e-10 of the
weight at y = 1 m. A coordinate is the sum of a few rounded terms: with y up to 2 m and up to 4 units, 7e-9, below 1e-8.
A fixed joint's reaction is a Newton-Euler sum of a few products (1e-15); a rope's stiffness is smaller by orders.

What is read. A fixed payload is right from the first step. The weld starts unstretched and rings, critically damped at
w. The engine's backward Euler lets it die by 1 / (1 + w h) a step h, so the check leaves out the first
25 h / ln(1 + w h) of a hold, 12.6 ms at h = 1 ms: `ring` is then below the tolerance (tested over h). The closed forms
are read from SETTLED_WELD, 200 steps of 0.1 ms, 1e-42. The rope starts at its static stretch and a step to the
acceleration a makes it bounce; that is a real load and the check counts it, but it has no simple closed form, so the
settled part is compared: the payload's axial mode decays at (D / L) / (2 m_r), m_r = M m / (M + m) < m, faster than
50 / 0.3 / (2 x 2) = 41.7 1/s, and the start's departure is at most a / g + EXCESS / (m g) < 0.5
(test_rope_payload_start.py), so 1e-9 takes ln(5e8) / 41.7 = 0.48 s, read from SETTLED_ROPE.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import dataclass, replace
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import mechsim._core_ext as core
import numpy as np
import pytest

from mechsim.builder.payload import with_payload
from mechsim.design.schema import yaml_loader
from mechsim.integrity.checks.rating import FLAG, STANDARD_GRAVITY, Rating
from mechsim.integrity.config import parse_config
from mechsim.integrity.inputs import payload_loads, tool_loads
from mechsim.integrity.plugin import (
    WELD_DECAYS,
    WELD_FREQUENCY,
    CheckResult,
    CheckRow,
    IntegrityError,
    NoParameters,
    RunInputs,
    weld_settle,
)
from mechsim.integrity.service import IntegrityService
from mechsim.integrity.table import evaluate
from mechsim.library.registry import default_registry
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import PhysicsModel, Rope
from mechsim.record.archive import RunArchive
from mechsim.record.reader import Kinematics
from mechsim.run_lines import note_text
from mechsim.scoring.score import score_run
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder, core_services
from mechsim.testing.driver import RunReport
from mechsim.testing.runner import Services, run_case
from mechsim.testing.schema import Case
from tests.reference.screw_axis_support import value
from tests.reference.spec_tolerances import INT_039
from tests.reference.test_integrity_checks import inputs
from tests.reference.test_shipped_load_types import CASE, DESIGN
from tests.unit.test_runner_fakes import recording_from

ROOT = Path(__file__).resolve().parents[2]
ENDED = RunReport("end_time", 1, Fraction(1))
G = 9.81
STEP = 1e-3
CARRIAGE = 3.0
ROPE = {"length": 0.3, "stiffness": 5e5, "damping": 50.0, "density": 0.035, "fitting": 0.001}
# The adapter's carrier of a released payload, which the recorder writes as -1.
WORLD_BODY = 2**64 - 1
CARRIER = {WORLD_BODY: -1}
SETTLED_WELD = 0.02
SETTLED_ROPE = 0.6
SETTLED = {"fixed": 0.0, "weld": SETTLED_WELD, "rope": SETTLED_ROPE}


def hung(attachment: str, mass: float) -> float:
    """All the mass the attachment puts on the tool."""
    if attachment == "rope":
        return mass + ROPE["density"] * ROPE["length"] + ROPE["fitting"]
    return mass


@dataclass
class Series:
    values: Any
    names: tuple[str, ...] = ()


def lifted(
    attachment: str,
    mass: float,
    phases: Sequence[tuple[float, float]],
    capacity: float = 5.0,
    gravity: float = G,
    released: Sequence[int] = (),
    substeps: int = 10,
) -> RunInputs:
    """The carriage with a tool of `capacity`, pushed to each acceleration of `phases` (acceleration, seconds) in turn;
    the check's inputs, read from the recorded series the way a run's are. A weld is off in the steps `released`."""
    model = PhysicsModel.model_validate(
        {
            "schema_version": 1,
            "design": {"name": "lift", "version": "1.0.0", "blob": "0" * 40},
            "gravity": ["0 m/s**2", f"{-gravity!r} m/s**2", "0 m/s**2"],
            "bodies": [
                {
                    "name": "carriage",
                    "mass": f"{CARRIAGE!r} kg",
                    "com": ["0 m"] * 3,
                    "inertia": dict.fromkeys(("ixx", "iyy", "izz"), "1e-3 kg*m**2"),
                    "material": "steel",
                    "parent": "world",
                    "joint": {
                        "name": "slide",
                        "type": "prismatic",
                        "position": ["0 m", "0.5 m", "0 m"],
                        "axis": [0.0, 1.0, 0.0],
                        "linear": [{}],
                    },
                }
            ],
            "signals": {"drive_joints": ["slide"]},
        }
    )
    rope: Rope | None = None
    fitting: float | None = None
    if attachment == "rope":
        fitting = ROPE["fitting"]
        rope = Rope.model_validate(
            {
                "name": "line",
                "from_body": "carriage",
                "from_point": ["0 m", "-0.02 m", "0 m"],
                "to_body": "payload",
                "to_point": ["0 m", "0 m", "0 m"],
                "segments": 8,
                "axial_stiffness": f"{ROPE['stiffness']!r} N",
                "damping": f"{ROPE['damping']!r} N*s",
                "mass_per_length": f"{ROPE['density']!r} kg/m",
                "rest_length": f"{ROPE['length']!r} m",
            }
        )
    fixed = attachment != "weld"
    loaded = with_payload(model, "payload", "carriage", mass, fixed, rope, {}, fitting)
    welds: dict[str, str] = {}
    if attachment == "weld":
        welds["payload"] = "carriage"
    prepared = prepare_model(loaded, {}, STEP, welds, substeps)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    reactions: list[list[Any]] = []
    forces: list[list[Any]] = []
    carriers: list[list[int]] = []
    steps: list[int] = []
    held = [body.name for body in loaded.bodies].index("payload")
    others = 6 * sum(1 for body in loaded.bodies if body.joint is not None and body.joint.type == "free")
    for acceleration, seconds in phases:
        push = core.PhysicsInputs()
        push.generalized_forces = [
            (CARRIAGE + hung(attachment, mass)) * (gravity + acceleration),
            *([0.0] * others),
        ]
        for _ in range(round(seconds / STEP)):
            step = len(reactions)
            if step in released and step - 1 not in released:
                adapter.set_payload_attachment(held, WORLD_BODY)
            if step not in released and step - 1 in released:
                adapter.set_payload_attachment(held, 0)
            adapter.set_inputs(push)
            adapter.step()
            out = adapter.outputs()
            steps.append(int(out.steps))
            reactions.append([list(joint.reaction.force) for joint in out.joints])
            forces.append([list(item.force) for item in out.payloads])
            carriers.append([CARRIER.get(int(item.carrier), int(item.carrier)) for item in out.payloads])
    rows = len(reactions)
    series = {
        "physics/steps": Series(np.asarray(steps)),
        "physics/joints/reaction_force": Series(np.asarray(reactions)),
        "physics/payloads/force": Series(np.asarray(forces), tuple(welds)),
        "physics/payloads/carrier": Series(np.asarray(carriers), tuple(welds)),
    }
    tool = SimpleNamespace(
        name="tool",
        type="hook",
        part="hook_5kg_generic",
        overrides={"capacity": f"{capacity!r} kg"},
        mechanical=[SimpleNamespace(mount="attach", body="carriage")],
    )
    build = SimpleNamespace(physics=model, design=SimpleNamespace(components=[tool]))
    view = SimpleNamespace(kinematics=Kinematics.of(loaded))
    times = (np.arange(rows, dtype=np.float64) + 1.0) * STEP
    payload = payload_loads(build, view, series, times)  # type: ignore[arg-type]
    found = inputs([], rows, gravity=gravity, tools=tool_loads(build, payload), payload_carriers=tuple(payload))
    return replace(found, times=times)


def judged(given: RunInputs) -> CheckRow:
    result = Rating().evaluate(given, NoParameters(), 1)
    (row,) = result.rows
    return row


# ===== The load, in closed form =============================================


@pytest.mark.req("INT-004", "INT-039")
@pytest.mark.parametrize("acceleration", [0.0, 3.0, -4.0])
@pytest.mark.parametrize("attachment", ["fixed", "weld", "rope"])
def test_a_payload_pulls_as_the_mass_m_g_plus_a_over_g(attachment: str, acceleration: float) -> None:
    # Lifted off (a > 0) it pulls harder than its weight, let down (a < 0) less.
    mass = 2.0
    run = lifted(attachment, mass, [(acceleration, SETTLED[attachment] + 0.05)])
    row = judged(run.windowed(SETTLED[attachment]))
    target = hung(attachment, mass) * (G + acceleration) / G
    print(
        f"{attachment}, a = {acceleration} m/s^2: {row.value!r} kg, closed form {target!r} kg "
        f"({row.value / target - 1.0:+.2e}); from the start {judged(run).value!r} kg"
    )
    assert row.value == pytest.approx(target, rel=INT_039, abs=0.0)
    assert dict(row.detail)["peak_force"] == pytest.approx(target * G, rel=INT_039, abs=0.0)


@pytest.mark.req("INT-039")
@pytest.mark.parametrize("attachment", ["fixed", "weld", "rope"])
def test_a_load_over_the_capacity_only_while_it_is_lifted_off_is_flagged_there(attachment: str) -> None:
    # 4.5 kg on a 5 kg tool: at 3 m/s^2 it pulls like 4.5 x 12.81 / 9.81 = 5.88 kg, then at a steady speed like 4.5 kg.
    # The rope and its fitting add 0.0115 kg. Its bounce after the push ends is up to the step it follows, so its
    # steady part is read once settled.
    mass, push = 4.5, SETTLED[attachment] + 0.05
    settle = {"fixed": 0.0, "weld": SETTLED_WELD, "rope": 2.0 * SETTLED_ROPE}[attachment]
    run = lifted(attachment, mass, [(3.0, push), (0.0, settle + 0.05)])
    whole = judged(run)
    print(f"{attachment}: {whole.value!r} kg at {whole.time} s, capacity {whole.limit} kg, then {settle}")
    assert whole.flags == (FLAG,)
    assert whole.value >= hung(attachment, mass) * (G + 3.0) / G * (1.0 - INT_039)
    assert whole.time <= push + STEP / 2.0
    steady = judged(run.windowed(push + settle + 1.5 * STEP))
    assert steady.flags == ()
    assert steady.value == pytest.approx(hung(attachment, mass), rel=INT_039, abs=0.0)


@pytest.mark.req("INT-039")
def test_without_gravity_the_standard_one_is_used_and_the_row_says_so() -> None:
    row = judged(lifted("fixed", 2.0, [(3.0, 0.01)], gravity=0.0))
    assert STANDARD_GRAVITY == 9.80665
    assert row.value == pytest.approx(2.0 * 3.0 / 9.80665, rel=INT_039, abs=0.0)
    assert dict(row.labels)["gravity"] == "standard, 9.80665 m/s^2: the design states none"
    assert "gravity" not in dict(judged(lifted("fixed", 2.0, [(3.0, 0.01)])).labels)


@pytest.mark.req("INT-039")
def test_the_settle_time_starts_again_when_a_payload_is_picked_up_again() -> None:
    # 4.9 kg on a 5 kg tool at rest, let go for two steps (20, 21) and held again from step 22 on, one step a tick.
    # The payload fell and the carriage, freed of it, rose, so they part at v = 2 h g (1 + m / M) = 0.052 m/s.
    #
    # The second hold's first step, by backward Euler. The weld (k = m w^2, d = 2 m w) starts without an offset. With r
    # the payload's rate up relative to the carriage, r_0 = -v, it applies W = -(d + h k) r_1, up on the payload and
    # down on the carriage. The push is (m + M) g, so the payload gains h (W - m g) and the carriage h (m g - W):
    #   r_1 = -v - h g (1 + m / M) + h W / mu,  mu = m M / (m + M),
    #   W = mu (v / h + g (1 + m / M)) c / (1 + c),  c = h (d + h k) / mu = h m w (w h + 2) / mu,
    # which is 14.6 kg. The weld's law at the step's start is d v, 324 kg; it never acted.
    #
    # Two samples are over the capacity. The excess E_n = W_n - m g goes by (1 + c) E_(n+1) = E_n - h k r_n, for
    # r_(n+1) = r_n + h E_(n+1) / mu. After the first step r_1 = -W / (d + h k) is still closing, so E_2 is above 0,
    # 0.15 kg over the 4.9 where the capacity leaves 0.1; r_2 = r_1 + h E_2 / mu has turned round, so E_3 is below 0.
    #
    # The samples in the 12.6 ms after the start of the second hold are not counted, as those of the first are not, so
    # these two raise no flag.
    mass = 4.9
    run = lifted("weld", mass, [(0.0, 0.06)], released=(20, 21), substeps=1)
    (tool,) = run.tools
    assert tool.payload is not None
    assert np.flatnonzero(tool.payload.settling).tolist() == [*range(12), *range(22, 34)]
    assert np.flatnonzero(~tool.payload.held).tolist() == [20, 21]
    pulls = np.linalg.norm(tool.payload.force, axis=1) / G
    row = judged(run)
    w = 2.0 * math.pi * WELD_FREQUENCY
    reduced = mass * CARRIAGE / (mass + CARRIAGE)
    parted = 2.0 * STEP * G * (1.0 + mass / CARRIAGE)
    c = STEP * mass * w * (w * STEP + 2.0) / reduced
    first = reduced * (parted / STEP + G * (1.0 + mass / CARRIAGE)) * c / (1.0 + c) / G
    print(f"start {pulls[:4]!r} kg, second hold {pulls[20:28]!r} kg, row {row.value!r} kg at {row.time} s")
    print(f"first step {float(pulls[22])!r} kg, closed form {first!r} kg ({pulls[22] / first - 1.0:+.2e})")
    assert pulls[22] == pytest.approx(first, rel=INT_039, abs=0.0)
    assert min(pulls[22:24]) > 5.0
    assert row.flags == ()
    assert "weld" in dict(row.labels)


@pytest.mark.req("INT-039")
def test_a_welded_load_above_the_capacity_after_the_settle_time_is_flagged() -> None:
    # 4.5 kg at rest, then lifted at 3 m/s^2 from 20 ms on: 5.88 kg.
    row = judged(lifted("weld", 4.5, [(0.0, 0.02), (3.0, 0.02)]))
    print(f"{row.value!r} kg at {row.time} s")
    assert row.flags == (FLAG,)
    assert row.time > 0.02
    assert row.value >= 4.5 * (G + 3.0) / G * (1.0 - INT_039)


# ===== Through a user's case ================================================

ALLOWANCE = 0.15
STRUCTURAL = """structural:
  design_load: {rated_load: 4 kg, allowance: 15 percent, note: test}
  accuracy_target: 1 cm
  deflection_target: static
"""
RATING = "schema_version: 1\nchecks:\n  - {check: rating, severity: @severity@}\n"
RELEASED = "faults:\n  - {kind: payload_change, start: 0.05 s, target: arm, mass: 0 kg}\n"
LINE_PART = "rope_3mm_steel_generic"
LINE = f"""ropes:
  - name: line
    part: {LINE_PART}
    segments: 8
    from: {{body: arm, point: [0 m, -0.06 m, 0 m]}}
    to: {{payload: payload}}
"""


def tooled(kind: str, part: str, overrides: dict[str, str] | None = None) -> str:
    return (
        f"components:\n  - name: tool\n    type: {kind}\n    part: {part}\n"
        f"    overrides: {json.dumps(overrides or {})}\n"
        "    mechanical:\n      - {mount: attach, body: arm}\n"
    )


class Rated:
    """One case at rest on the light arm of test_shipped_load_types.py, its integrity configuration the rating check."""

    def __init__(
        self,
        folder: Path,
        extra: str,
        mass: float,
        end: float = 0.01,
        case: str = "",
        severity: str = "fail",
        substeps: int = 10,
        config: str = RATING,
    ) -> None:
        home = folder / "designs" / "loaded_arm"
        home.mkdir(parents=True)
        (home / "design.yaml").write_text(DESIGN + extra, encoding="utf-8")
        (home / "integrity.yaml").write_text(config.replace("@severity@", severity), encoding="utf-8")
        path = folder / "L1.yaml"
        text = CASE.replace("@joints@", "").replace("@mass@", repr(mass)).replace("@end@", repr(end))
        text = text.replace("substeps: 10", f"substeps: {substeps}")
        path.write_text(text + case, encoding="utf-8")
        designs = folder / "designs"
        services = Services(
            lambda: CoreDriver(designs_root=designs),
            core_builder,
            RecordArchiver(designs),
            designs,
            integrity=IntegrityService(designs),
        )
        done: Any = run_case(path, services, None, folder / "runs")
        if done.report is None or done.report.errored:
            raise RuntimeError(f"the case did not run: {done.score.error}")
        self.status = str(done.score.status)
        self.criteria = {item.name: item for item in done.score.criteria}
        self.notes = [note for note in done.score.notes if "INT-039" in note]
        self.checks = done.metadata.integrity.checks
        (written,) = (folder / "runs").glob("*.integrity.json")
        self.written = json.loads(written.read_text(encoding="utf-8"))

    @property
    def row(self) -> CheckRow:
        check: CheckResult
        (check,) = [item for item in self.checks if item.check == "rating"]
        (row,) = check.rows
        return row


@pytest.mark.req("INT-039", "LIB-021", "LIB-031")
@pytest.mark.parametrize(("kind", "part"), [("end_effector", "hook_generic"), ("hook", "hook_5kg_generic")])
def test_a_shipped_tool_is_judged_against_its_parts_capacity(tmp_path: Path, kind: str, part: str) -> None:
    """LIB-021: `end_effector`, `hook`."""
    # The part's capacity, 5 kg, read off the catalog here so that an edit of it does not move the reference with it.
    # A millionth either side of it is a hundred times the tolerance. At exactly the capacity the tool is within it.
    # The mount's own weight is not in the load: the shipped hook's 0.05 kg would be 1 %.
    capacity = 5.0
    for name, load, flags in (
        ("under", capacity * (1.0 - 1e-6), ()),
        ("at", capacity, ()),
        ("over", capacity * (1.0 + 1e-6), (FLAG,)),
    ):
        run = Rated(tmp_path / name, tooled(kind, part), load)
        print(f"{part} {name}: {run.row.value!r} kg, closed form {load!r} kg, capacity {run.row.limit!r}, {run.notes}")
        assert run.row.subject == "tool"
        assert run.row.value == pytest.approx(load, rel=INT_039, abs=0.0)
        assert run.row.limit == pytest.approx(capacity, rel=1e-15)
        assert run.row.margin is not None
        assert run.row.margin.typ == pytest.approx(capacity / load, rel=INT_039, abs=0.0)
        assert run.row.flags == flags
        (line,) = run.notes
        assert ("FLAGGED" in line, "within the capacity of 5 kg" in line) == (len(flags) == 1, len(flags) == 0)
        labels = dict(run.row.labels)
        assert labels == {"part": part, "severity": "fail", "capacity": "placeholder value of the part"}


@pytest.mark.req("INT-039", "TST-044")
@pytest.mark.parametrize("attachment", ["weld", "rope"])
def test_a_released_and_a_hanging_payload_load_the_tool_through_a_case(tmp_path: Path, attachment: str) -> None:
    # A case that takes the payload off holds it by a weld until then: the peak is the weight before the release, not
    # the 0 after it. Both are read from the evaluation start on (`evaluate_from`), settled as above; this rope's mode
    # decays at 42 1/s or faster (test_shipped_load_types.py).
    mass = 2.0
    start, end, extra, faults = SETTLED_WELD, 0.08, "", RELEASED
    target = mass
    if attachment == "rope":
        start, end, extra, faults = SETTLED_ROPE, SETTLED_ROPE + 0.05, LINE, ""
        target += value(LINE_PART, "mass_per_length") * value(LINE_PART, "rest_length")
        target += value(LINE_PART, "end_fitting_mass")
    case = f"{faults}integrity: {{evaluate_from: {start} s}}\n"
    run = Rated(tmp_path, extra + tooled("hook", "hook_5kg_generic"), mass, end, case)
    print(f"{attachment}: {run.row.value!r} kg at {run.row.time} s, closed form {target!r} kg")
    assert run.row.value == pytest.approx(target, rel=INT_039, abs=0.0)
    assert start <= run.row.time <= end
    if attachment == "weld":
        assert run.row.time <= 0.05 + 2.0 * STEP


def ring(steps: int, h: float) -> float:
    """How far a weld's force is off the weight, over the weight, `steps` engine steps after it takes hold of a payload
    at rest: backward Euler on x'' = g - w^2 x - 2 w x' from x = 0 (ENG-035), force w^2 x + 2 w x'."""
    w = 2.0 * math.pi * 1000.0
    x = v = 0.0
    for _ in range(steps):
        v = (v + h * (1.0 - w * w * x)) / (1.0 + 2.0 * w * h + w * w * h * h)
        x += h * v
    return w * w * x + 2.0 * w * v - 1.0


@pytest.mark.req("INT-039")
def test_a_weld_has_died_to_the_tolerance_when_its_settle_time_ends() -> None:
    # After n steps the ring is at most (1 + n) (1 + w h)^-n of the weight, and the recorded force is the one the last
    # step began with, a step behind. At the first sample past the settle time n - 1 >= 25 / ln(1 + w h) - 1, so the
    # ring is at most n e^-25 (1 + w h): 1.3e-9 at 1 ms (n = 13), 6.2e-9 at 10 ms (n = 7), within 1e-8. Engine steps
    # shorter than the physics step only add steps.
    w = 2.0 * math.pi * WELD_FREQUENCY
    for step in (1e-4, 2.5e-4, 1e-3, 2e-3, 5e-3, 1e-2):
        for substeps in (1, 2, 10):
            count = math.ceil(weld_settle(step) / step)
            left = ring(count * substeps - 1, step / substeps)
            print(f"h = {step} s, {substeps} engine steps in it: {weld_settle(step) * 1e3:.4g} ms, ring {left:.2e}")
            assert abs(left) <= count * math.exp(-WELD_DECAYS) * (1.0 + w * step)
            assert abs(left) < INT_039


@pytest.mark.req("INT-039")
@pytest.mark.parametrize("substeps", [1, 10])
def test_a_released_payload_of_exactly_the_capacity_is_not_flagged_and_one_a_percent_above_it_is(
    tmp_path: Path, substeps: int
) -> None:
    # At rest, no evaluation start; the arm is fixed to the world, so the weld alone moves. 25 / w, the continuous
    # weld's 4 ms, would not do: the ring there is 4.1e-3 at one engine step a tick, the default, and 7.8e-8 at ten.
    hook = tooled("hook", "hook_5kg_generic")
    even = Rated(tmp_path / "even", hook, 5.0, 0.08, RELEASED, substeps=substeps)
    over = Rated(tmp_path / "over", hook, 5.05, 0.08, RELEASED, substeps=substeps)
    early = ring(4 * substeps - 1, STEP / substeps)
    print(f"{substeps} steps a tick: {even.row.value!r} kg, {over.row.value!r} kg; ring at 4 ms {early:.2e}")
    assert early > INT_039
    assert even.row.value == pytest.approx(5.0, rel=INT_039, abs=0.0)
    assert even.row.flags == ()
    (line,) = even.notes
    assert "at most 5 kg, at " in line
    assert "within the capacity of 5 kg" in line
    assert dict(even.row.labels)["weld"] == "the first 12.6 ms of each hold not counted, a real peak in them not seen"
    assert over.row.value == pytest.approx(5.05, rel=INT_039, abs=0.0)
    assert over.row.flags == (FLAG,)


@pytest.mark.req("INT-039", "TST-044")
def test_a_tool_that_holds_its_payload_in_no_counted_sample_gives_a_note_and_no_row(tmp_path: Path) -> None:
    # Let go at 3 ms, the weld has held it for three samples, all within its settle time. Let go at 50 ms and judged
    # from 60 ms on, nothing hangs on the tool any more.
    hook = tooled("hook", "hook_5kg_generic")
    short = Rated(tmp_path / "short", hook, 2.0, 0.08, RELEASED.replace("0.05 s", "0.003 s"))
    later = Rated(tmp_path / "later", hook, 2.0, 0.08, RELEASED + "integrity: {evaluate_from: 0.06 s}\n")
    head = "rated load of 'tool' (INT-039): not judged, no sample is left in which it holds the payload"
    assert short.notes == [f"{head} longer than the 12.6 ms in which its weld settles"]
    assert later.notes == [head]
    for run in (short, later):
        assert [item.rows for item in run.checks if item.check == "rating"] == [()]


@pytest.mark.req("INT-039", "ENG-034")
def test_a_rope_whose_snatch_the_step_does_not_resolve_is_named_on_the_row_and_in_the_line(tmp_path: Path) -> None:
    # omega_s h = sqrt(EA / (L m)) h of this rope with 2 kg is 0.913 at one engine step a tick, above the engine's 0.2,
    # and 0.0913 at ten. The run says the first of them in its approximation lines, which the check reads.
    extra = LINE + tooled("hook", "hook_5kg_generic", {"capacity": "1 kg"})
    root = math.sqrt(value(LINE_PART, "axial_stiffness") / (value(LINE_PART, "rest_length") * 2.0))
    clause = (
        "; the first peak of a snatch of its rope reads about 15 % low at this step between stiff ends and far lower "
        "where they give, so the pull may be more"
    )
    for substeps, said in ((1, True), (10, False)):
        assert (root * STEP / substeps > 0.2) == said
        run = Rated(tmp_path / str(substeps), extra, 2.0, substeps=substeps)
        (line,) = run.notes
        assert ("snatch" in dict(run.row.labels)) == said
        assert line.endswith(clause) == said
        printed = note_text(line)
        assert "15 %" not in printed
        assert ("the first pull after that reads too low: the rope's line says what to do. " in printed) == said
        flagged = run.row.flags == (FLAG,)
        assert ("The case fails for it where a criterion asks for `rated_load:tool`." in printed) == flagged


@pytest.mark.req("INT-039")
def test_a_design_that_does_not_list_the_check_never_reads_its_tools(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def unreadable(*_: Any) -> Any:
        raise IntegrityError("no capacity")

    monkeypatch.setattr("mechsim.integrity.inputs.tool_loads", unreadable)
    monkeypatch.setattr("mechsim.integrity.inputs.payload_loads", unreadable)
    hook = tooled("hook", "hook_5kg_generic")
    other = Rated(tmp_path / "other", hook, 2.0, config="schema_version: 1\nchecks:\n  - {check: buckling}\n")
    assert other.status == "pass"
    assert other.notes == []
    with pytest.raises(RuntimeError, match="no capacity"):
        Rated(tmp_path / "listed", hook, 2.0)


@pytest.mark.req("INT-039", "INT-019", "TST-043")
def test_the_design_load_factor_counts_once_and_not_when_the_case_carries_it(tmp_path: Path) -> None:
    # The factor 1 + 15 % on 4 kg is 4.6 kg; counted twice it would be 5.29 kg, over the capacity.
    extra = STRUCTURAL + tooled("hook", "hook_5kg_generic")
    factored = Rated(tmp_path / "factored", extra, 4.0)
    assert factored.row.value == pytest.approx(4.0 * (1.0 + ALLOWANCE), rel=INT_039, abs=0.0)
    assert dict(factored.row.detail)["load_factor"] == pytest.approx(1.0 + ALLOWANCE, rel=1e-15)
    assert factored.row.flags == ()
    carried = Rated(tmp_path / "carried", extra, 4.6, case="integrity: {design_load_carried: true}\n")
    assert carried.row.value == pytest.approx(4.6, rel=INT_039, abs=0.0)
    assert dict(carried.row.detail)["load_factor"] == 1.0
    for name, case, limit in (
        ("a", "", 5.0 / (1.0 + ALLOWANCE)),
        ("b", "integrity: {design_load_carried: true}\n", 5.0),
    ):
        for side, flags in ((1.0 - 1e-6, ()), (1.0 + 1e-6, (FLAG,))):
            run = Rated(tmp_path / f"{name}{len(flags)}", extra, limit * side, case=case)
            print(f"{limit * side!r} kg x {dict(run.row.detail)['load_factor']}: {run.row.value!r} kg {run.row.flags}")
            assert run.row.flags == flags


@pytest.mark.req("INT-039")
def test_a_flagged_tool_is_a_report_line_and_a_row_and_leaves_the_case_as_every_checks_flag_does(
    tmp_path: Path,
) -> None:
    # The capacity a design states itself is not the part's placeholder. No post-run check's flagged row fails a case
    # (only a tier 1 crossing or a criterion does), at either severity.
    extra = tooled("hook", "hook_5kg_generic", {"capacity": "3 kg"})
    for severity in ("fail", "warn"):
        run = Rated(tmp_path / severity, extra, 4.0, severity=severity)
        assert run.status == "pass"
        assert run.notes == [
            f"rated load of 'tool' (INT-039): FLAGGED ({severity}): at 0.001 s the payload pulls as hard as 4 kg at "
            "rest (39.24 N, load factor 1), above the capacity of 3 kg (part hook_5kg_generic)"
        ]
        (written,) = [item for item in run.written["checks"] if item["check"] == "rating"]
        (row,) = written["rows"]
        assert row["labels"] == {"part": "hook_5kg_generic", "severity": severity}
        assert row["flags"] == [FLAG]


# ===== A criterion on it (SCO-014) ============================================
#
# The criterion reads the row's number, so its closed form is the row's: m |a - g| / |g|, plus the rope's m_f + mu L.


def bounded(tool: str, limit: str, name: str = "rated") -> str:
    return (
        f'  - {{name: {name}, check: value, quantity: "rated_load:{tool}", statistic: maximum, comparison: at_most, '
        f"limit: {limit}}}\n"
    )


@pytest.mark.req("INT-004", "INT-039", "SCO-014")
@pytest.mark.parametrize("attachment", ["fixed", "weld", "rope"])
def test_a_criterion_reads_what_a_payload_that_is_lifted_off_pulls(attachment: str) -> None:
    mass, acceleration = 2.0, 3.0
    phases = [(acceleration, 1.0)]
    given = lifted(attachment, mass, phases).windowed(SETTLED[attachment] + 0.5 * STEP)
    config = parse_config({"schema_version": 1, "checks": [{"check": "rating"}]}, "integrity.yaml")
    report = evaluate(config, given)
    target = hung(attachment, mass) * (G + acceleration) / G
    seen = {}
    for name, limit in (("over", target * (1.0 - 1e-6)), ("under", target * (1.0 + 1e-6))):
        case = Case.model_validate(
            {
                "id": "L1",
                "title": "A payload lifted off",
                "design": {"name": "lift", "version": "1.0.0"},
                "seed": 0,
                "initial_state": {},
                "end": {"at": "1 s", "max_duration": "1 s"},
                "criteria": yaml_loader().load(bounded("tool", f"{limit!r} kg", name)),
            }
        )
        recording = recording_from([float(time) for time in given.times], {}, "")
        (seen[name],) = score_run(case, recording, ENDED, integrity=report).criteria
    (row,) = report.checks[-1].rows
    print(f"{attachment}: closed form {target!r} kg, criterion {seen['over'].measured!r} kg, row {row.value!r} kg")
    assert seen["over"].measured == row.value == seen["under"].measured
    assert row.value == pytest.approx(target, rel=INT_039, abs=0.0)
    assert (seen["over"].status, seen["under"].status) == ("fail", "pass")


@pytest.mark.req("INT-039", "SCO-014")
@pytest.mark.parametrize("severity", ["fail", "warn"])
def test_the_flag_fails_no_case_and_the_criterion_does_at_either_severity(tmp_path: Path, severity: str) -> None:
    # 4 kg at rest on a tool of 3 kg; the criteria are the case's own limits, the capacity or not.
    extra = tooled("hook", "hook_5kg_generic", {"capacity": "3 kg"})
    case = bounded("tool", "3 kg", "capacity") + bounded("tool", "4.5 kg", "own")
    run = Rated(tmp_path, extra, 4.0, severity=severity, case=case)
    assert run.row.flags == (FLAG,)
    assert run.status == "fail"
    assert {name: item.status for name, item in run.criteria.items()} == {
        "reported": "pass",
        "capacity": "fail",
        "own": "pass",
    }
    (written,) = [item["rows"][0] for item in run.written["checks"] if item["check"] == "rating"]
    for name in ("capacity", "own"):
        found = run.criteria[name]
        assert (found.measured, found.unit, found.worst_time) == (written["value"], "kg", written["time"])


@pytest.mark.req("INT-039", "SCO-014")
@pytest.mark.parametrize("attachment", ["fixed", "weld"])
def test_the_flag_the_line_and_the_criterion_agree_on_a_load_of_exactly_the_capacity(
    tmp_path: Path, attachment: str
) -> None:
    # 5 kg at rest on 5 kg, whatever holds it: a joint reads 5 kg, a weld a few 1e-10 of it more. A part in 1e6 above
    # the capacity is over it for all three.
    extra = tooled("hook", "hook_5kg_generic")
    case, end = bounded("tool", "5 kg"), 0.01
    if attachment == "weld":
        case, end = f"{case}{RELEASED}integrity: {{evaluate_from: {SETTLED_WELD} s}}\n", 0.08
    for name, mass, flags, status, said in (
        ("at", 5.0, (), "pass", "at most 5 kg"),
        ("over", 5.0 * (1.0 + 1e-6), (FLAG,), "fail", "FLAGGED (fail)"),
    ):
        run = Rated(tmp_path / name, extra, mass, end, case)
        found = run.criteria["rated"]
        print(f"{attachment}, {mass!r} kg: {found.measured!r} kg, {found.status}, {run.row.flags}")
        assert (run.row.flags, found.status, run.status) == (flags, status, status)
        assert f"rated load of 'tool' (INT-039): {said}" in run.notes[0]


@pytest.mark.req("INT-039", "SCO-014")
def test_a_criterion_reads_each_tool_and_a_payload_on_a_rope(tmp_path: Path) -> None:
    # Two tools on the payload's body are each judged with all of it, the rope's fitting and mass included; settled as
    # in test_a_released_and_a_hanging_payload_load_the_tool_through_a_case.
    second = tooled("end_effector", "hook_generic").partition("components:\n")[2].replace("name: tool", "name: spare")
    extra = tooled("hook", "hook_5kg_generic") + second + LINE
    case = bounded("tool", "5 kg", "tool") + bounded("spare", "1 kg", "spare")
    case += f"integrity: {{evaluate_from: {SETTLED_ROPE} s}}\n"
    run = Rated(tmp_path, extra, 2.0, SETTLED_ROPE + 0.05, case)
    target = 2.0 + value(LINE_PART, "mass_per_length") * value(LINE_PART, "rest_length")
    target += value(LINE_PART, "end_fitting_mass")
    print(f"closed form {target!r} kg, criterion {run.criteria['tool'].measured!r} kg")
    assert (run.criteria["tool"].status, run.criteria["spare"].status) == ("pass", "fail")
    for found in run.criteria["tool"], run.criteria["spare"]:
        assert found.measured == pytest.approx(target, rel=INT_039, abs=0.0)


@pytest.mark.req("INT-039", "SCO-014", "TST-044")
def test_a_criterion_on_a_tool_that_was_not_judged_is_an_error_with_the_checks_reason(tmp_path: Path) -> None:
    case = f"{bounded('tool', '5 kg')}integrity: {{evaluate_from: 0.08 s}}\n{RELEASED}"
    run = Rated(tmp_path, tooled("hook", "hook_5kg_generic"), 2.0, end=0.1, case=case)
    assert run.status == "error"
    note = "rated_load:tool: not judged, no sample is left in which it holds the payload"
    assert (run.criteria["rated"].status, run.criteria["rated"].note) == ("error", note)


@pytest.mark.req("INT-039", "SCO-014", "TST-001")
def test_a_run_refuses_a_criterion_whose_design_does_not_list_the_rating_check(tmp_path: Path) -> None:
    config = "schema_version: 1\nchecks: [{check: strength}]\n"
    with pytest.raises(RuntimeError, match=r"needs `checks: \[\{check: rating\}\]` in integrity.yaml"):
        Rated(tmp_path, tooled("hook", "hook_5kg_generic"), 2.0, case=bounded("tool", "5 kg"), config=config)


@pytest.mark.req("INT-039", "SCO-014")
def test_a_criterion_on_the_gantrys_hook_reads_the_design_load_on_its_rope(tmp_path: Path) -> None:
    """G6 without its commands: the rated 4.536 kg, the rope and its fitting, at rest from the static start, times
    1.15, over the 5 kg of the placeholder hook, which is at `warn`."""
    case = yaml_loader().load((ROOT / "test_cases" / "gantry" / "G6.yaml").read_text(encoding="utf-8"))
    del case["baseline"]
    case |= {"commands": [], "faults": [], "open_parameters": [], "end": {"at": "20 ms", "max_duration": "20 ms"}}
    case["criteria"] = yaml_loader().load(bounded("hook_effector", "5 kg", "a") + bounded("hook_effector", "6 kg", "b"))
    path = tmp_path / "G6.yaml"
    with path.open("w", encoding="utf-8") as handle:
        yaml_loader().dump(case, handle)
    done: Any = run_case(path, core_services(), None, tmp_path / "runs")
    assert done.score.error is None
    over, under = done.score.criteria
    (check,) = [item for item in done.metadata.integrity.checks if item.check == "rating"]
    (row,) = check.rows
    rope = "rope_1_16in_7x19_304"
    hanging = 4.536 + value(rope, "mass_per_length") * value(rope, "rest_length") + value(rope, "end_fitting_mass")
    print(f"closed form {hanging * 1.15!r} kg, criterion {over.measured!r} kg at {over.worst_time} s")
    assert (over.status, under.status, done.score.status) == ("fail", "pass", "fail")
    assert over.measured == under.measured == row.value
    assert over.measured == pytest.approx(hanging * 1.15, rel=INT_039, abs=0.0)


@pytest.mark.req("INT-039")
def test_a_tool_within_its_rating_is_a_report_line_that_neither_the_archive_nor_the_integrity_file_holds(
    tmp_path: Path,
) -> None:
    run = Rated(tmp_path, tooled("hook", "hook_5kg_generic", {"capacity": "4.5 kg"}), 4.0)
    (line,) = run.notes
    head, _, rest = line.partition(", at ")
    assert head == "rated load of 'tool' (INT-039): at most 4 kg"
    assert rest.endswith(" s, within the capacity of 4.5 kg (part hook_5kg_generic)")
    assert not any("INT-039" in note for note in run.written["notes"])
    (archive,) = (tmp_path / "runs").glob("*.h5")
    assert b"within the capacity" not in archive.read_bytes()
    with RunArchive(archive) as opened:
        assert "INT-039" not in opened.extra.get("notes", "")
    (written,) = [item for item in run.written["checks"] if item["check"] == "rating"]
    assert [row["flags"] for row in written["rows"]] == [[]]


@pytest.mark.req("INT-039")
def test_the_shipped_tools_capacity_is_a_placeholder_until_a_design_states_one() -> None:
    for part in ("hook_generic", "hook_5kg_generic"):
        assert "capacity" in default_registry().part(part).placeholders
