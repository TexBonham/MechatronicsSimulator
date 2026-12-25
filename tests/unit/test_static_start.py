"""Static start (TST-048, PHY-038, ENG-054): `physics.static_start` in the run configuration asks the native adapter to
start the run from the static equilibrium of its start pose; the request reaches the engine document, the run's
report states the solve in one line, and the run identity and the archive record it. The engine's own oracles are in
`core/engine/tests/test_static_start.cpp` and `test_reference_static_start.cpp`."""

from __future__ import annotations

import dataclasses
import hashlib
import json
import re
from fractions import Fraction
from pathlib import Path

import h5py
import pytest

from mechsim import _core as core
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import static_start_lines, translate
from mechsim.physics.neutral import PhysicsModel, from_yaml
from mechsim.record import Recorder, RunArchive
from mechsim.run_lines import number_text
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.driver import EndSpec, RunConfig, RunReport
from mechsim.testing.runner import RunnerError, case_files, prepare, run_config
from mechsim.testing.schema import DESIGNS_ROOT, ROOT, STATIC_START_SETTING
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_native_run_lines import _driven_model, _slider
from tests.unit.test_record_support import BASE_RATE, finished, identity, synthetic_rows

P1 = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
PENDULUM = ROOT / "schemas" / "examples" / "physics_model.pendulum.yaml"
TICKS = 5


def _case_with(tmp_path: Path, physics: str) -> Path:
    text = P1.read_text(encoding="utf-8")
    path = tmp_path / "P1_period.yaml"
    path.write_text(f"{text.rstrip()}\n{physics}\n", encoding="utf-8")
    return path


def _short_run(static_start: bool) -> RunReport:
    prepared = prepare(P1)
    driver = CoreDriver()
    driver.load(core_builder(prepared.design), prepared.case)
    driver.configure(RunConfig(Fraction(1000), None, Fraction(1000), 0, (), None, physics_static_start=static_start))
    driver.set_initial_state(prepared.case.initial_state)
    return driver.run(EndSpec(max_tick=TICKS, at_tick=TICKS))


@pytest.mark.req("TST-048")
def test_the_default_is_no_static_start_and_the_case_field_sets_it(tmp_path: Path) -> None:
    prepared = prepare(P1)
    assert prepared.case.physics.static_start is False
    build = core_builder(prepared.design)
    assert run_config(prepared.case, prepared.design, build).physics_static_start is False
    written = _case_with(
        tmp_path, "physics:\n  adapter: native\n  static_start: true\nintegrity:\n  evaluate_from: 2 ms"
    )
    loaded = prepare(written, designs_root=DESIGNS_ROOT)
    assert run_config(loaded.case, loaded.design, build).physics_static_start is True


@pytest.mark.req("TST-048")
@pytest.mark.parametrize("integrity", ["", "integrity:\n  evaluate_from: 1.999 ms"])
def test_a_static_start_judged_before_two_steps_is_a_validation_error_naming_both_fields(
    tmp_path: Path, integrity: str
) -> None:
    written = _case_with(tmp_path, f"physics:\n  static_start: true\n{integrity}")
    loaded = prepare(written, designs_root=DESIGNS_ROOT)
    with pytest.raises(RunnerError) as raised:
        run_config(loaded.case, loaded.design, core_builder(loaded.design))
    assert "physics.static_start" in str(raised.value)
    assert "integrity.evaluate_from" in str(raised.value)


@pytest.mark.req("TST-048")
@pytest.mark.parametrize("value", ["1", "0", "'true'", "yes", "null", "[true]"])
def test_a_static_start_that_is_not_a_boolean_is_a_validation_error_naming_the_field(
    tmp_path: Path, value: str
) -> None:
    written = _case_with(tmp_path, f"physics:\n  adapter: native\n  static_start: {value}")
    with pytest.raises(RunnerError) as raised:
        prepare(written, designs_root=DESIGNS_ROOT)
    assert "physics.static_start" in str(raised.value)


@pytest.mark.req("TST-048")
def test_set_overrides_the_case_with_true_or_false_only(tmp_path: Path) -> None:
    assert prepare(P1, {STATIC_START_SETTING: "true"}).case.physics.static_start is True
    written = _case_with(tmp_path, "physics:\n  static_start: true")
    assert prepare(written, {STATIC_START_SETTING: "false"}).case.physics.static_start is False
    for text in ("True", "1", "yes", ""):
        with pytest.raises(RunnerError) as raised:
            prepare(P1, {STATIC_START_SETTING: text})
        assert STATIC_START_SETTING in str(raised.value)


@pytest.mark.req("PHY-038")
def test_the_document_carries_the_key_only_when_requested() -> None:
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    assert "static_start" not in json.loads(translate(model).text)
    assert "static_start" not in json.loads(translate(model, static_start=False).text)
    assert json.loads(translate(model, static_start=True).text)["static_start"] is True


@pytest.mark.req("PHY-038")
@pytest.mark.req("TST-048")
def test_an_unrequested_document_is_the_requested_one_without_the_key_byte_for_byte() -> None:
    """Oracle 7's structural half: the identity with the behaviour before the option rests on the `hold` and the
    solve being unreachable with the option off (the adapter steps only when the key is true) and on the document
    keeping its bytes. Second code path: the requested document parsed, the key removed and serialised with the
    translation's own settings must hash equal to the unrequested document (absent and false)."""
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    requested = json.loads(translate(model, static_start=True).text)
    del requested["static_start"]
    rebuilt = json.dumps(requested, sort_keys=True, separators=(",", ":"), allow_nan=False)
    expected = hashlib.sha256(rebuilt.encode("utf-8")).hexdigest()
    for document in (translate(model).text, translate(model, static_start=False).text):
        assert hashlib.sha256(document.encode("utf-8")).hexdigest() == expected


@pytest.mark.req("PHY-038")
def test_the_report_line_states_the_solve() -> None:
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    assert static_start_lines((False, False, 0, 0.0, "", 0.0, ()), model) == ()
    assert static_start_lines((True, False, 0, 0.0, "", 0.0, ()), model) == ()
    (line,) = static_start_lines((True, True, 7, 0.0125, "body 0 (link) dof 0 (velocity index 0)", 2.5e-14, ()), model)
    assert "static start (ENG-054)" in line
    assert "7 solves" in line
    assert "0.0125 m or rad (body 0 (link) dof 0 (velocity index 0))" in line
    assert "had no drive" not in line
    (still,) = static_start_lines((True, True, 0, 0.0, "", 0.0, ("lift_shaft", "x_shaft")), model)
    assert "no coordinate moved" in still
    assert "static start: lift_shaft had no drive: solved free; static start: x_shaft had no drive" in still
    (many,) = static_start_lines((True, True, 0, 0.0, "", 0.0, ("a_shaft", "b_shaft", "c_shaft")), model)
    (unknown,) = static_start_lines((True, True, 1, 0.5, "velocity index 7", 0.0, ()), model)
    printed = []
    for note in (line, still, many, unknown):
        assert_plain(note)
        printed.append(
            note.plain.printed().removeprefix("As `static_start` asks, the machine is at rest from the start")
        )
    assert printed == [
        f": for that '{model.bodies[0].name}' moved most from where the case puts it, by 0.0125 rad. If an encoder "
        "reads that, it counts it at once: let your firmware allow for it.",
        ", which is where the case puts it; no motor or brake held 'lift_shaft', 'x_shaft' yet. Nothing to do.",
        ", which is where the case puts it; no motor or brake held 'a_shaft' and 2 more yet. Nothing to do.",
        ". Nothing to do.",
    ]


def _gantry(**changed: dict[str, str]) -> PhysicsModel:
    """The gantry with its rope, a member's section changed by name."""
    loaded = prepare(ROOT / "test_cases" / "gantry" / "G7.yaml", designs_root=DESIGNS_ROOT)
    model = core_builder(loaded.design).physics
    assert model is not None
    data = model.model_dump(mode="json")
    for member in data["lumped_members"]:
        member["section"].update(changed.get(member["structural_member"], {}))
    return PhysicsModel.model_validate(data)


@pytest.mark.req("PHY-038", "SCO-013")
@pytest.mark.parametrize(("stiff", "bends"), [("rail_x", "rail_y"), ("rail_y", "rail_x")])
def test_the_note_names_the_rail_that_moved_most_as_the_design_does(stiff: str, bends: str) -> None:
    """The engine calls a piece of either rail "beam segment k": which rail it is only the order of the bodies tells.
    With one rail a million times as stiff the other bends the more."""
    model = _gantry(**{stiff: {"elastic_modulus": "7e16 Pa"}})
    values = _start_values(model)
    print(values)
    assert "(beam " in values[4]
    (note,) = static_start_lines(values, model)
    assert_plain(note)
    assert f": for that a piece of '{bends}' moved most from where the case puts it, by " in note.plain.printed()
    assert f"by {number_text(values[3])} rad" in note.plain.printed()


@pytest.mark.req("PHY-038", "SCO-013")
def test_the_note_gives_each_coordinate_its_own_name_and_unit() -> None:
    model = _gantry()
    first = len(model.bodies)
    slide = next(i for i, body in enumerate(model.bodies) if body.joint is not None and body.joint.type == "prismatic")
    # rail_x is clamped at both ends (16 segments and a roller), rail_y pinned (a pin, 8 segments and a roller).
    assert [(item.root, item.end, item.segments) for item in model.lumped_members] == [
        ("clamped", "clamped", 16),
        ("pinned", "roller", 8),
    ]
    named = {
        f"body {slide} (x) dof 0 (velocity index 9)": (f"'{model.bodies[slide].name}'", "m"),
        f"body {first} (beam segment 0) dof 0 (velocity index 9)": ("a piece of 'rail_x'", "rad"),
        f"body {first + 15} (beam segment 15) dof 0 (velocity index 9)": ("a piece of 'rail_x'", "rad"),
        f"body {first + 16} (beam roller) dof 0 (velocity index 9)": ("the far end of 'rail_x'", "m"),
        f"body {first + 17} (beam pin segment) dof 0 (velocity index 9)": ("a piece of 'rail_y'", "rad"),
        f"body {first + 25} (beam segment 7) dof 0 (velocity index 9)": ("a piece of 'rail_y'", "rad"),
        f"body {first + 26} (beam roller) dof 0 (velocity index 9)": ("the far end of 'rail_y'", "m"),
    }
    for label, (part, unit) in named.items():
        assert _said_of(label, model) == (part, unit)
    hung = case_files(ROOT / "test_cases" / "rope_spring")[0]
    model = core_builder(prepare(hung, designs_root=DESIGNS_ROOT).design).physics
    assert model is not None
    label = f"body {len(model.bodies) + 4} (rope 0 node 4) dof 2 (velocity index 20)"
    assert _said_of(label, model) == (f"a piece of rope '{model.ropes[0].name}'", "m")
    # A free body's coordinates are the engine's: three angles, then three lengths.
    data = _driven_model(None, (1.0, 0.0, 0.0)).model_dump(mode="json")
    place = _slider("load", (1.0, 0.0, 0.0))["joint"]["position"]
    load = {**_slider("load", (1.0, 0.0, 0.0)), "joint": {"name": "load_free", "type": "free", "position": place}}
    model = PhysicsModel.model_validate({**data, "bodies": [*data["bodies"], load]})
    last = len(model.bodies) - 1
    for dof, unit in enumerate(["rad"] * 3 + ["m"] * 3):
        assert _said_of(f"body {last} (load) dof {dof} (velocity index 9)", model) == ("'load'", unit)


def _start_values(model: PhysicsModel) -> tuple[bool, bool, int, float, str, float, tuple[str, ...]]:
    prepared = prepare_model(model, None, 1e-3, static_start=True)
    adapter = core.NativeAdapter()
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    for _ in range(2):
        adapter.step()
    values: tuple[bool, bool, int, float, str, float, tuple[str, ...]] = adapter.static_start_record().values()
    return values


def _said_of(label: str, model: PhysicsModel) -> tuple[str, str]:
    (note,) = static_start_lines((True, True, 9, 0.01, label, 0.0, ()), model)
    assert_plain(note)
    assert f"m or rad ({label})" in note
    found = re.search(r": for that (.+) moved most from where the case puts it, by 0.01 (\w+)\. ", note.plain.printed())
    assert found is not None
    return found[1], found[2]


@pytest.mark.req("PHY-038")
@pytest.mark.req("ENG-054")
def test_a_requested_run_reports_one_static_start_line_and_an_unrequested_none() -> None:
    requested = [line for line in _short_run(True).notes if line.startswith("static start")]
    assert len(requested) == 1, requested
    assert "solves" in requested[0]
    assert not [line for line in _short_run(False).notes if line.startswith("static start")]


@pytest.mark.req("PHY-038")
@pytest.mark.req("TST-048")
def test_the_archive_records_a_static_start_and_reads_false_without_it(tmp_path: Path) -> None:
    rows = synthetic_rows(3, 10)
    for requested in (False, True):
        recorder = Recorder(BASE_RATE)
        for row in rows:
            recorder.write_row(row)
        path = tmp_path / f"run-{requested}.h5"
        recorder.flush(path, dataclasses.replace(identity(), physics_static_start=requested), finished(len(rows)))
        with h5py.File(path, "r") as h5:
            assert ("physics_static_start" in h5.attrs) is requested
        with RunArchive(path) as archive:
            assert archive.identity.physics_static_start is requested
