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

What is read. A fixed payload is right from the first step. The weld starts unstretched and rings: critically damped
at w, it is within 1e-9 after 25 / w = 4 ms, read from SETTLED_WELD. The rope starts at its static stretch and a step
to the acceleration a makes it bounce; that is a real load and the check counts it, but it has no simple closed form,
so the settled part is compared: the payload's axial mode decays at (D / L) / (2 m_r), m_r = M m / (M + m) < m, faster
than 50 / 0.3 / (2 x 2) = 41.7 1/s, and the start's departure is at most a / g + EXCESS / (m g) < 0.5
(test_rope_payload_start.py), so 1e-9 takes ln(5e8) / 41.7 = 0.48 s, read from SETTLED_ROPE.
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import mechsim._core_ext as core
import numpy as np
import pytest

from mechsim.builder.payload import with_payload
from mechsim.integrity.checks.rating import FLAG, STANDARD_GRAVITY, Rating
from mechsim.integrity.inputs import payload_loads, tool_loads
from mechsim.integrity.plugin import CheckResult, CheckRow, NoParameters, RunInputs
from mechsim.integrity.service import IntegrityService
from mechsim.library.registry import default_registry
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import PhysicsModel, Rope
from mechsim.record.reader import Kinematics
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case
from tests.reference.screw_axis_support import value
from tests.reference.spec_tolerances import INT_039
from tests.reference.test_integrity_checks import inputs
from tests.reference.test_shipped_load_types import CASE, DESIGN

G = 9.81
STEP = 1e-3
CARRIAGE = 3.0
ROPE = {"length": 0.3, "stiffness": 5e5, "damping": 50.0, "density": 0.035, "fitting": 0.001}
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
    attachment: str, mass: float, phases: Sequence[tuple[float, float]], capacity: float = 5.0, gravity: float = G
) -> RunInputs:
    """The carriage with a tool of `capacity`, pushed to each acceleration of `phases` (acceleration, seconds) in turn;
    the check's inputs, read from the recorded series the way a run's are."""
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
    prepared = prepare_model(loaded, {}, STEP, welds, 10)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    reactions: list[list[Any]] = []
    forces: list[list[Any]] = []
    carriers: list[list[int]] = []
    others = 6 * sum(1 for body in loaded.bodies if body.joint is not None and body.joint.type == "free")
    for acceleration, seconds in phases:
        push = core.PhysicsInputs()
        push.generalized_forces = [
            (CARRIAGE + hung(attachment, mass)) * (gravity + acceleration),
            *([0.0] * others),
        ]
        for _ in range(round(seconds / STEP)):
            adapter.set_inputs(push)
            adapter.step()
            out = adapter.outputs()
            reactions.append([list(joint.reaction.force) for joint in out.joints])
            forces.append([list(item.force) for item in out.payloads])
            carriers.append([int(item.carrier) for item in out.payloads])
    rows = len(reactions)
    series = {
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
    payload = payload_loads(build, view, series, rows)  # type: ignore[arg-type]
    found = inputs([], rows, gravity=gravity, tools=tool_loads(build, payload), payload_carriers=tuple(payload))
    return replace(found, times=(np.arange(rows, dtype=np.float64) + 1.0) * STEP)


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


# ===== Through a user's case ================================================

ALLOWANCE = 0.15
STRUCTURAL = """structural:
  design_load: {rated_load: 4 kg, allowance: 15 percent, note: test}
  accuracy_target: 1 cm
  deflection_target: static
"""
RATING = "schema_version: 1\nchecks:\n  - {check: rating, severity: %s}\n"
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
        self, folder: Path, extra: str, mass: float, end: float = 0.01, case: str = "", severity: str = "fail"
    ) -> None:
        home = folder / "designs" / "loaded_arm"
        home.mkdir(parents=True)
        (home / "design.yaml").write_text(DESIGN + extra, encoding="utf-8")
        (home / "integrity.yaml").write_text(RATING % severity, encoding="utf-8")
        path = folder / "L1.yaml"
        text = CASE.replace("@joints@", "").replace("@mass@", repr(mass)).replace("@end@", repr(end))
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
        self.notes = [note for note in done.score.notes if "INT-039" in note]
        (self.check,) = [item for item in done.metadata.integrity.checks if item.check == "rating"]
        (written,) = (folder / "runs").glob("*.integrity.json")
        self.written = json.loads(written.read_text(encoding="utf-8"))

    @property
    def row(self) -> CheckRow:
        check: CheckResult = self.check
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
        assert len(run.notes) == len(flags)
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


@pytest.mark.req("INT-039")
def test_the_shipped_tools_capacity_is_a_placeholder_until_a_design_states_one() -> None:
    for part in ("hook_generic", "hook_5kg_generic"):
        assert "capacity" in default_registry().part(part).placeholders
