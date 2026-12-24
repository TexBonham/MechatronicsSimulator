"""The rated load check (INT-039): its rows, notes, severity and inputs.

Closed forms: tests/reference/test_rated_load.py."""

from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.checks.rating import FLAG, Rating
from mechsim.integrity.config import load_config, parse_config
from mechsim.integrity.inputs import payload_loads, tool_loads
from mechsim.integrity.plugin import CheckRow, IntegrityError, NoParameters, RunInputs, ToolLoad
from tests.reference.test_integrity_checks import inputs

ROOT = Path(__file__).resolve().parents[2]
G = 10.0


def tool(name: str = "tool", body: str | None = "hook", capacity: float | None = 5.0, *loads: float) -> ToolLoad:
    force = None
    if len(loads) > 0:
        force = np.array([[0.0, load, 0.0] for load in loads])
    return ToolLoad(name, "a_part", body, capacity, False, force)


def run(*tools: ToolLoad, carriers: tuple[str, ...] = ("hook",), rows: int = 3, **extra: Any) -> RunInputs:
    return inputs([], rows, gravity=G, tools=tools, payload_carriers=carriers, **extra)


def judge(given: RunInputs) -> tuple[tuple[CheckRow, ...], tuple[str, ...]]:
    result = Rating().evaluate(given, NoParameters(), 1)
    return result.rows, result.notes


# ===== Rows and notes =======================================================


@pytest.mark.req("INT-039")
def test_the_row_holds_the_first_peak_of_the_forces_size_times_the_load_factor() -> None:
    # Force (3, 4, 0) has size 5 and is the peak, twice; first at 1 ms. 5 N x 1.2 / 10 m/s^2 = 0.6 kg on 0.5 kg.
    force = np.array([[1.0, 0.0, 0.0], [3.0, 4.0, 0.0], [-3.0, 0.0, -4.0], [0.0, 0.0, 0.0]])
    rows, notes = judge(run(ToolLoad("tool", "a_part", "hook", 0.5, True, force), rows=4, load_factor=1.2))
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


@pytest.mark.req("INT-039")
def test_a_payload_let_go_all_run_long_reads_zero_with_no_end_to_the_margin() -> None:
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
        "physics/payloads/carrier": stored([[0, 1], [0, 0], [0, -1]], "hook", "welded"),
    }
    found = payload_loads(BUILD, view, series, 3)
    assert set(found) == {"base", "hook"}
    np.testing.assert_array_equal(found["hook"], [[3.0, 4.0, 0.0], [0.0, 4.0, 0.0], [0.0, 4.0, 0.0]])
    np.testing.assert_array_equal(found["base"], [[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 0.0, 0.0]])


@pytest.mark.req("INT-039")
def test_a_recording_that_cannot_show_the_payloads_force_is_an_error_and_one_without_a_payload_is_none() -> None:
    joints = [joint("fixed", None, 0), joint("fixed", 0, 1), joint("fixed", 1, 2)]
    held = recorded(["base", "hook", "payload"], joints)
    with pytest.raises(IntegrityError, match="no joint reactions"):
        payload_loads(BUILD, held, {}, 1)
    with pytest.raises(IntegrityError, match="2 joint reactions per sample, its model 3 joints"):
        payload_loads(BUILD, held, {"physics/joints/reaction_force": stored(np.zeros((1, 2, 3)))}, 1)
    assert payload_loads(BUILD, recorded(["base", "hook"], joints[:2]), {}, 1) == {}
    assert payload_loads(SimpleNamespace(physics=None), held, {}, 1) == {}
    assert payload_loads(BUILD, SimpleNamespace(), {}, 1) == {}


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
    force = np.ones((1, 3))
    (found,) = tool_loads(placed(bound(("rope", "base"), ("attach", "hook"))), {"hook": force})
    assert (found.name, found.part, found.body, found.capacity, found.placeholder) == (
        "tool",
        "hook_5kg_generic",
        "hook",
        5.0,
        True,
    )
    assert found.force is force
    (other,) = tool_loads(placed(bound(("attach", None), ("rope", "base")), {"capacity": "2 kg"}), {"hook": force})
    assert (other.body, other.capacity, other.placeholder, other.force) == ("base", 2.0, False, None)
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
