"""The rated load check (INT-039): its rows, notes, severity and inputs.

Closed forms: tests/reference/test_rated_load.py."""

from __future__ import annotations

import math
import re
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.checks.rating import FLAG, ROUND_OFF, Rating
from mechsim.integrity.config import load_config, parse_config
from mechsim.integrity.inputs import payload_loads, tool_loads
from mechsim.integrity.plugin import (
    WELD_DECAYS,
    WELD_FREQUENCY,
    CheckRow,
    IntegrityError,
    NoParameters,
    PayloadLoad,
    RunInputs,
    ToolLoad,
    weld_settle,
)
from mechsim.physics.native import translate
from mechsim.run_lines import note_text
from tests.reference.spec_tolerances import INT_039
from tests.reference.test_integrity_checks import inputs
from traceability import split_row

ROOT = Path(__file__).resolve().parents[2]
G = 10.0


def held(force: Any) -> PayloadLoad:
    """A payload held all run long by something that needs no time to settle."""
    rows = len(force)
    return PayloadLoad(force, np.ones(rows, dtype=np.bool_), np.zeros(rows, dtype=np.bool_))


def tool(name: str = "tool", body: str | None = "hook", capacity: float | None = 5.0, *loads: float) -> ToolLoad:
    payload = None
    if len(loads) > 0:
        payload = held(np.array([[0.0, load, 0.0] for load in loads]))
    return ToolLoad(name, "a_part", body, capacity, False, payload)


def run(*tools: ToolLoad, carriers: tuple[str, ...] = ("hook",), rows: int = 3, **extra: Any) -> RunInputs:
    return inputs([], rows, gravity=G, tools=tools, payload_carriers=carriers, **extra)


def judge(given: RunInputs) -> tuple[tuple[CheckRow, ...], tuple[str, ...]]:
    result = Rating().evaluate(given, NoParameters(), 1)
    return result.rows, result.notes


# ===== Rows and notes =======================================================


@pytest.mark.req("INT-039")
def test_a_tool_within_its_rating_has_a_line_that_nothing_stores() -> None:
    """The value is the row's rounded up, so that "at most" is so, and never written above the capacity it is within;
    what the reader of a flagged line is told is told here. The notes, which the run's archive holds, stay empty."""
    loads: list[tuple[float, float, str]] = [
        (7.940462835767385, 1.0, "0.795 kg, at 0.001 s, within the capacity of 1 kg"),
        (10.0, 1.0, "1 kg, at 0.001 s, within the capacity of 1 kg"),
        (10.0 * (1.0 + 0.9 * ROUND_OFF), 1.0, "1 kg, at 0.001 s, within the capacity of 1 kg"),
        (52.159, 5.216, "5.216 kg, at 0.001 s, within the capacity of 5.216 kg"),
        (7.996, 0.7999, "0.7996 kg, at 0.001 s, within the capacity of 0.7999 kg"),
        (9.9996, 1.0, "1 kg, at 0.001 s, within the capacity of 1 kg"),
        (40.00000002, 4.5, "4 kg, at 0.001 s, within the capacity of 4.5 kg"),
        (12341.0, 1500.0, "1240 kg, at 0.001 s, within the capacity of 1500 kg"),
        (0.0, 1.0, "0 kg, at 0 s, within the capacity of 1 kg"),
    ]
    for load, capacity, said in loads:
        result = Rating().evaluate(run(tool("tool", "hook", capacity, 0.0, load, 0.0)), NoParameters(), 1)
        assert result.remarks == (f"rated load of 'tool' (INT-039): at most {said} (part a_part)",)
        assert note_text(result.remarks[0]) == f"rated load of 'tool': at most {said} (part a_part)."
        assert result.notes == ()
        assert result.rows[0].flags == ()
    over = Rating().evaluate(run(tool("tool", "hook", 1.0, 0.0, 10.1, 0.0)), NoParameters(), 1)
    assert (len(over.notes), over.remarks) == (1, ())
    placeholder = ToolLoad("tool", "a_part", "hook", 5.0, True, held(np.array([[0.0, 20.0, 0.0]] * 3)))
    result = Rating().evaluate(run(placeholder, load_factor=1.15), NoParameters(), 1)
    assert result.remarks == (
        "rated load of 'tool' (INT-039): at most 2.3 kg with the load factor 1.15, at 0 s, within the capacity of 5 kg "
        "(part a_part, a placeholder value)",
    )


@pytest.mark.req("INT-039")
def test_the_row_holds_the_first_peak_of_the_forces_size_times_the_load_factor() -> None:
    # Force (3, 4, 0) has size 5 and is the peak, twice; first at 1 ms. 5 N x 1.2 / 10 m/s^2 = 0.6 kg on 0.5 kg.
    force = np.array([[1.0, 0.0, 0.0], [3.0, 4.0, 0.0], [-3.0, 0.0, -4.0], [0.0, 0.0, 0.0]])
    rows, notes = judge(run(ToolLoad("tool", "a_part", "hook", 0.5, True, held(force)), rows=4, load_factor=1.2))
    (row,) = rows
    assert (row.subject, row.quantity, row.time, row.tier, row.limit) == ("tool", "rated_load", 1e-3, 1, 0.5)
    assert row.value == pytest.approx(0.6, rel=1e-15)
    assert row.margin is not None
    assert row.margin.typ == pytest.approx(0.5 / 0.6, rel=1e-15)
    assert row.flags == (FLAG,)
    assert dict(row.detail) == {"gravity": 10.0, "load_factor": 1.2, "peak_force": 5.0}
    assert row.to_dict()["labels"] == {
        "part": "a_part",
        "severity": "fail",
        "capacity": "placeholder value of the part",
    }
    assert notes == (
        "rated load of 'tool' (INT-039): FLAGGED (fail): at 0.001 s the payload pulls as hard as 0.6 kg at rest (5 N, "
        "load factor 1.2), above the capacity of 0.5 kg (part a_part, a placeholder value)",
    )
    assert note_text(notes[0]) == (
        "rated load of 'tool': FLAGGED: at 0.001 s the payload pulls as hard as 0.6 kg at rest (5 N, load factor 1.2), "
        "above the capacity of 0.5 kg (part a_part, a placeholder value). The case fails for it where a criterion asks "
        "for `rated_load:tool`."
    )


@pytest.mark.req("INT-039")
def test_a_payload_in_free_fall_all_run_long_reads_zero_with_no_end_to_the_margin() -> None:
    ((row,), notes) = judge(run(tool("tool", "hook", 5.0, 0.0, 0.0, 0.0)))
    assert (row.value, row.flags, notes) == (0.0, (), ())
    assert row.margin is not None
    assert math.isinf(row.margin.typ)


@pytest.mark.req("INT-039")
def test_what_is_not_judged_gives_one_note_and_no_row() -> None:
    assert judge(run()) == ((), ("rated load (INT-039): the design has no end effector",))
    assert judge(run(tool(), tool("other"), carriers=())) == (
        (),
        ("rated load (INT-039): the run has no payload on any body, so no end effector is judged",),
    )
    assert judge(run(tool("loose", None, 5.0), tool("tool", "hook", 5.0, 1.0, 1.0, 1.0)))[1] == (
        "rated load of 'loose' (INT-039): not judged, no mount of it is bound to a body",
    )
    assert judge(run(tool("open", "hook", None, 1.0, 1.0, 1.0))) == (
        (),
        ("rated load of 'open' (INT-039): not judged, the design holds its capacity open",),
    )
    assert judge(run(tool("tool", "wrist"))) == (
        (),
        ("rated load (INT-039): not judged, the payload is on body 'hook', which has no end effector",),
    )


@pytest.mark.req("INT-039")
def test_two_tools_on_the_payloads_body_are_each_judged_with_all_of_it() -> None:
    rows, notes = judge(run(tool("a", "hook", 5.0, 60.0, 0.0, 0.0), tool("b", "hook", 7.0, 60.0, 0.0, 0.0)))
    assert [(row.subject, row.value, row.flags) for row in rows] == [("a", 6.0, (FLAG,)), ("b", 6.0, ())]
    assert len(notes) == 1


@pytest.mark.req("INT-039")
def test_a_force_that_is_no_number_is_an_error_and_so_is_an_unknown_tier() -> None:
    for bad in (math.nan, math.inf):
        with pytest.raises(IntegrityError, match="end effector 'tool': non-finite payload force"):
            judge(run(tool("tool", "hook", 5.0, 1.0, bad, 1.0)))
    with pytest.raises(IntegrityError):
        Rating().evaluate(run(), NoParameters(), 2)


@pytest.mark.req("INT-039", "TST-044")
def test_the_samples_before_the_evaluation_start_do_not_count() -> None:
    ((row,), _) = judge(run(tool("tool", "hook", 5.0, 90.0, 20.0, 30.0)).windowed(1e-3))
    assert (row.value, row.time) == (3.0, 2e-3)


@pytest.mark.req("INT-039")
def test_a_load_is_over_the_capacity_only_past_the_rows_tolerance() -> None:
    # The flag's margin is the round-off the Tolerance cell allows. With |g| and the factor 1 the value is the force
    # itself (the root of a square is exact), so the last number within the margin and the next one tell them apart.
    assert ROUND_OFF == INT_039
    edge = 5.0 * (1.0 + INT_039)
    for load, flags in ((edge, ()), (math.nextafter(edge, math.inf), (FLAG,))):
        given = inputs([], 1, gravity=1.0, tools=(tool("tool", "hook", 5.0, load),), payload_carriers=("hook",))
        ((row,), _) = judge(given)
        assert (row.value, row.flags) == (load, flags)


@pytest.mark.req("INT-039")
def test_the_welds_settle_time_is_the_rows() -> None:
    text = (ROOT / "docs" / "spec" / "int.md").read_text(encoding="utf-8").splitlines()
    (row,) = [line for line in text if line.startswith("| INT-039 |")]
    cell = split_row(row)[-1]
    assert [float(number) for number in re.findall(r"within (\d+) h / ln\(1 \+ w h\) of", cell)] == [WELD_DECAYS]
    assert [float(number) for number in re.findall(r"w = 2 pi (\d+) 1/s", cell)] == [WELD_FREQUENCY]
    assert WELD_FREQUENCY == translate.WELD_FREQUENCY
    w = 2.0 * math.pi * WELD_FREQUENCY
    for step in (1e-4, 1e-3, 1e-2):
        expected = WELD_DECAYS * step / math.log(1.0 + w * step)
        assert weld_settle(step) == pytest.approx(expected, rel=1e-14, abs=0.0)
    # ln(1 + x) >= x - x^2 / 2: 25 / w from above as the step goes to 0.
    assert 1.0 <= weld_settle(1e-9) * w / WELD_DECAYS <= 1.0 + w * 1e-9


@pytest.mark.req("INT-039")
def test_without_a_sample_to_judge_there_is_a_note_and_no_row() -> None:
    head = "rated load of 'tool' (INT-039): not judged, no sample is left in which it holds the payload"
    given = run(tool("tool", "hook", 5.0, 90.0, 90.0, 90.0))
    assert judge(given.until(-1.0)) == ((), (head,))
    empty = inputs([], 0, gravity=G, tools=(tool("tool", "hook", 5.0, 90.0),), payload_carriers=("hook",))
    assert judge(empty.until(-1.0)) == ((), (head,))
    always, never = np.ones(3, dtype=np.bool_), np.zeros(3, dtype=np.bool_)
    force = np.full((3, 3), 90.0)
    for load, note in (
        (PayloadLoad(force, always, always, settle=0.0051), f"{head} longer than the 5.1 ms in which its weld settles"),
        (PayloadLoad(force, never, never), head),
    ):
        assert judge(run(ToolLoad("tool", "a_part", "hook", 5.0, False, load))) == ((), (note,))


@pytest.mark.req("INT-039")
def test_a_welds_settling_samples_do_not_count_and_the_row_says_so() -> None:
    force = np.array([[0.0, 90.0, 0.0], [0.0, 20.0, 0.0], [0.0, 30.0, 0.0]])
    settling = np.array([True, False, False])
    load = PayloadLoad(force, np.ones(3, dtype=np.bool_), settling, settle=0.0126)
    ((row,), notes) = judge(run(ToolLoad("tool", "a_part", "hook", 5.0, False, load)))
    assert (row.value, row.time, row.flags, notes) == (3.0, 2e-3, (), ())
    said = "the first 12.6 ms of each hold not counted, a real peak in them not seen"
    assert dict(row.labels)["weld"] == said
    ((later,), _) = judge(run(ToolLoad("tool", "a_part", "hook", 5.0, False, load)).windowed(1e-3))
    assert "weld" not in dict(later.labels)


# ===== Severity =============================================================


@pytest.mark.req("INT-002", "INT-039")
def test_severity_is_the_entrys_default_fail_and_only_this_checks() -> None:
    found = {}
    for given in (None, "fail", "warn"):
        entry = {"check": "rating"}
        if given is not None:
            entry["severity"] = given
        ((check, tier, _),) = parse_config({"schema_version": 1, "checks": [entry]}, "x").entries()[-1:]
        assert (check.name, tier) == ("rating", 1)
        found[given] = check.severity
    assert found == {None: "fail", "fail": "fail", "warn": "warn"}
    assert Rating.severity == "fail"
    for bad in ({"check": "rating", "severity": "note"}, {"check": "buckling", "severity": "warn"}):
        with pytest.raises(IntegrityError):
            parse_config({"schema_version": 1, "checks": [bad]}, "x")


@pytest.mark.req("INT-039")
def test_the_gantry_lists_the_check_at_warn() -> None:
    config = load_config(ROOT / "designs" / "gantry" / "integrity.yaml")
    assert [check.severity for check, _, _ in config.entries() if check.name == "rating"] == ["warn"]


@pytest.mark.req("INT-039")
def test_a_row_without_labels_is_written_as_before() -> None:
    assert "labels" not in CheckRow("rail", "stress", 1.0, 0.0, 1, 2.0, None).to_dict()


# ===== Inputs ===============================================================


def joint(kind: str, parent: int | None, child: int) -> Any:
    return SimpleNamespace(kind=kind, parent=parent, child=child)


def recorded(bodies: list[str], joints: list[Any]) -> Any:
    return SimpleNamespace(kinematics=SimpleNamespace(bodies=tuple(bodies), joints=tuple(joints)))


BUILD = SimpleNamespace(physics=SimpleNamespace(bodies=[SimpleNamespace(name="base"), SimpleNamespace(name="hook")]))


def stored(values: Any, *names: str) -> Any:
    return SimpleNamespace(values=np.asarray(values), names=names)


@pytest.mark.req("INT-039", "BLD-036")
def test_the_payloads_force_is_its_carriers_and_two_on_one_body_add_as_vectors() -> None:
    # Bodies base 0, hook 1, then the run's own: `held` fixed to hook, `welded` welded to hook for one sample and to
    # base for the next, then let go (carrier -1). The other weld is a breakable fastening of the build's own body.
    view = recorded(
        ["base", "hook", "held", "welded"],
        [joint("fixed", None, 0), joint("prismatic", 0, 1), joint("fixed", 1, 2), joint("free", None, 3)],
    )
    reaction = np.zeros((3, 4, 3))
    reaction[:, 1] = (99.0, 0.0, 0.0)
    reaction[:, 2] = (0.0, 4.0, 0.0)
    force = np.zeros((3, 2, 3))
    force[:, 0] = (77.0, 0.0, 0.0)
    force[:, 1] = (3.0, 0.0, 0.0)
    series = {
        "physics/joints/reaction_force": stored(reaction),
        "physics/payloads/force": stored(force, "hook", "welded"),
        "physics/steps": stored(np.array([1, 2, 3])),
        "physics/payloads/carrier": stored([[0, 1], [0, 0], [0, -1]], "hook", "welded"),
    }
    found = payload_loads(BUILD, view, series, np.array([0.01, 0.02, 0.03]))
    assert set(found) == {"base", "hook"}
    np.testing.assert_array_equal(found["hook"].force, [[3.0, 4.0, 0.0], [0.0, 4.0, 0.0], [0.0, 4.0, 0.0]])
    np.testing.assert_array_equal(found["base"].force, [[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
    assert found["hook"].held.tolist() == [True, True, True]
    assert found["base"].held.tolist() == [False, True, False]


def welded(carriers: Any, steps: Any = None) -> dict[str, Any]:
    """The series of a payload that a weld holds at the bodies `carriers`, a row each, pulling with 1 N an axis."""
    rows = len(carriers)
    series = {
        "physics/payloads/force": stored(np.ones((rows, 1, 3)), "payload"),
        "physics/payloads/carrier": stored(np.asarray(carriers).reshape(rows, 1), "payload"),
    }
    if steps is not None:
        series["physics/steps"] = stored(np.asarray(steps))
    return series


FREE = recorded(["base", "hook", "payload"], [joint("fixed", None, 0), joint("fixed", 0, 1), joint("free", None, 2)])


@pytest.mark.req("INT-039")
def test_a_weld_settles_anew_after_each_start_of_its_hold() -> None:
    # Held from the run's start, let go at 15 ms, held again from 18 ms on: the second hold starts at the sample before
    # it, 17 ms. At 1 ms a step a sample is left out while it is less than 25 / ln(7.283) = 12.6 ms from the start; at
    # 0.1 ms a step, 5.13 ms.
    carriers = [1] * 14 + [-1] * 3 + [1] * 14
    times = np.arange(1, 32) * 1e-3
    for per_tick, last in ((1, 12), (10, 5)):
        steps = np.arange(1, 32) * per_tick
        (load,) = payload_loads(BUILD, FREE, welded(carriers, steps), times).values()
        assert np.flatnonzero(load.settling).tolist() == [*range(last), *range(17, 17 + last)]
        assert np.flatnonzero(load.counted).tolist() == [*range(last, 14), *range(17 + last, 31)]
        assert load.settle == weld_settle(float(times[-1]) / int(steps[-1]))
        np.testing.assert_array_equal(load.force[14:17], np.zeros((3, 3)))


@pytest.mark.req("INT-039")
def test_a_weld_without_the_runs_steps_is_an_error() -> None:
    times = np.array([1e-3])
    with pytest.raises(IntegrityError, match="no physics steps"):
        payload_loads(BUILD, FREE, welded([1]), times)
    with pytest.raises(IntegrityError, match=r"0 physics steps at 0\.001 s"):
        payload_loads(BUILD, FREE, welded([1], [0]), times)


@pytest.mark.req("INT-039")
def test_a_released_payloads_missing_weld_series_is_an_error_not_a_run_without_a_payload() -> None:
    view = recorded(
        ["base", "hook", "payload"], [joint("fixed", None, 0), joint("fixed", 0, 1), joint("free", None, 2)]
    )
    force = stored(np.ones((1, 1, 3)), "payload")
    carrier = stored([[1]], "payload")
    other = stored(np.ones((1, 1, 3)), "hook")
    for series in (
        {},
        {"physics/payloads/force": force},
        {"physics/payloads/carrier": carrier},
        {"physics/payloads/force": other, "physics/payloads/carrier": stored([[0]], "hook")},
    ):
        with pytest.raises(IntegrityError, match="no weld force and carrier for the case payload 'payload'"):
            payload_loads(BUILD, view, series, np.array([1e-3]))
    let_go = {"physics/payloads/force": force, "physics/payloads/carrier": stored([[-1]], "payload")}
    assert payload_loads(BUILD, view, let_go, np.array([1e-3])) == {}


@pytest.mark.req("INT-039")
def test_only_the_payloads_own_rope_brings_its_unresolved_snatch() -> None:
    view = recorded(
        ["base", "hook", "payload_shackle", "payload"],
        [joint("fixed", None, 0), joint("fixed", 0, 1), joint("fixed", 1, 2), joint("free", None, 3)],
    )
    series = {"physics/joints/reaction_force": stored(np.ones((1, 4, 3)))}
    ropes = [SimpleNamespace(name="line", to_body="payload"), SimpleNamespace(name="stay", to_body="ballast")]
    build = SimpleNamespace(physics=BUILD.physics, payload_ropes=ropes)
    low = "snatch omega_s h = 0.913 above 0.2: the first snatch peak reads about 15 percent low (ruling 22)"
    for lines, snatch in (
        ((f"rope 'line': {low}",), True),
        ((f"rope 'stay': {low}",), False),
        ((f"rope 'line_2': {low}",), False),
        (("rope 'line': lumped chain of 8 segments",), False),
        ((), False),
    ):
        view.approximations = lines
        (load,) = payload_loads(build, view, series, np.array([1e-3])).values()
        assert load.snatch == snatch, lines


@pytest.mark.req("INT-039")
def test_a_recording_that_cannot_show_the_payloads_force_is_an_error_and_one_without_a_payload_is_none() -> None:
    joints = [joint("fixed", None, 0), joint("fixed", 0, 1), joint("fixed", 1, 2)]
    held = recorded(["base", "hook", "payload"], joints)
    with pytest.raises(IntegrityError, match="no joint reactions"):
        payload_loads(BUILD, held, {}, np.array([1e-3]))
    with pytest.raises(IntegrityError, match="2 joint reactions per sample, its model 3 joints"):
        payload_loads(BUILD, held, {"physics/joints/reaction_force": stored(np.zeros((1, 2, 3)))}, np.array([1e-3]))
    assert payload_loads(BUILD, recorded(["base", "hook"], joints[:2]), {}, np.array([1e-3])) == {}
    assert payload_loads(SimpleNamespace(physics=None), held, {}, np.array([1e-3])) == {}
    assert payload_loads(BUILD, SimpleNamespace(), {}, np.array([1e-3])) == {}


def bound(*mounts: tuple[str, str | None]) -> list[Any]:
    return [SimpleNamespace(mount=mount, body=body) for mount, body in mounts]


def placed(mechanical: list[Any], overrides: dict[str, str] | None = None, part: str = "hook_5kg_generic") -> Any:
    item = SimpleNamespace(name="tool", type="hook", part=part, overrides=overrides or {}, mechanical=mechanical)
    motor = SimpleNamespace(
        name="m",
        type="stepper_behavioral",
        part="nema17_class_generic",
        overrides={},
        mechanical=bound(("attach", "hook")),
    )
    return SimpleNamespace(design=SimpleNamespace(components=[motor, item]))


@pytest.mark.req("INT-039", "LIB-031")
def test_a_tool_is_on_the_body_of_its_attach_mount_with_its_capacity_after_overrides() -> None:
    force = held(np.ones((1, 3)))
    (found,) = tool_loads(placed(bound(("rope", "base"), ("attach", "hook"))), {"hook": force})
    assert (found.name, found.part, found.body, found.capacity, found.placeholder) == (
        "tool",
        "hook_5kg_generic",
        "hook",
        5.0,
        True,
    )
    assert found.payload is force
    (other,) = tool_loads(placed(bound(("attach", None), ("rope", "base")), {"capacity": "2 kg"}), {"hook": force})
    assert (other.body, other.capacity, other.placeholder, other.payload) == ("base", 2.0, False, None)
    assert tool_loads(placed(bound(("attach", None))), {})[0].body is None
    (open_one,) = tool_loads(placed(bound(("attach", "hook")), {"capacity": "${hook_capacity}"}), {})
    assert (open_one.capacity, open_one.placeholder) == (None, False)


@pytest.mark.req("INT-039")
def test_a_tool_whose_part_or_capacity_cannot_be_read_is_an_error() -> None:
    with pytest.raises(IntegrityError, match="end effector 'tool'"):
        tool_loads(placed(bound(("attach", "hook")), part="no_such_part"), {})
    for capacity in ("0 kg", "-1 kg"):
        with pytest.raises(IntegrityError, match="end effector 'tool'"):
            tool_loads(placed(bound(("attach", "hook")), {"capacity": capacity}), {})
