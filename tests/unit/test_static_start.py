"""Static start (TST-048, PHY-038, ENG-054): `physics.static_start` in the run configuration asks the native adapter to
start the run from the static equilibrium of its start pose; the request reaches the engine document, the run's
report states the solve in one line, and the run identity and the archive record it. The engine's own oracles are in
`core/engine/tests/test_static_start.cpp` and `test_reference_static_start.cpp`."""

from __future__ import annotations

import dataclasses
import hashlib
import json
from fractions import Fraction
from pathlib import Path

import h5py
import pytest

from mechsim.physics.native.translate import static_start_lines, translate
from mechsim.physics.neutral import from_yaml
from mechsim.record import Recorder, RunArchive
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.driver import EndSpec, RunConfig, RunReport
from mechsim.testing.runner import RunnerError, prepare, run_config
from mechsim.testing.schema import DESIGNS_ROOT, ROOT, STATIC_START_SETTING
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
    assert static_start_lines((False, False, 0, 0.0, "", 0.0, ())) == ()
    assert static_start_lines((True, False, 0, 0.0, "", 0.0, ())) == ()
    (line,) = static_start_lines((True, True, 7, 0.0125, "body 0 (link) dof 0 (velocity index 0)", 2.5e-14, ()))
    assert "static start (ENG-054)" in line
    assert "7 solves" in line
    assert "0.0125 m or rad (body 0 (link) dof 0 (velocity index 0))" in line
    assert "had no drive" not in line
    (still,) = static_start_lines((True, True, 0, 0.0, "", 0.0, ("lift_shaft", "x_shaft")))
    assert "no coordinate moved" in still
    assert "static start: lift_shaft had no drive: solved free; static start: x_shaft had no drive" in still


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
