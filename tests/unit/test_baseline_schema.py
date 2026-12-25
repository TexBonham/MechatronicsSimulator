"""Unit tier: regression baseline file schema, deterministic writer and diff (SCO, ADR 0012 D4)."""

from __future__ import annotations

import copy
import functools
import hashlib
import io
import json
from pathlib import Path
from typing import Any

import pytest
from jsonschema import Draft202012Validator
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.design.schema import yaml_loader
from mechsim.record.archive import design_files_hash
from mechsim.testing.baseline import (
    MOVED,
    NAMED_FILES,
    Baseline,
    BaselineError,
    Change,
    baseline_text,
    check_against_cases,
    diff_baselines,
    file_digests,
    load_baseline,
    validate_baseline_file,
)
from mechsim.testing.schema import load_suite_file, load_test_case

ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = ROOT / "test_cases" / "gantry" / "baseline.yaml"
FILES_EXAMPLE = ROOT / "schemas" / "examples" / "baseline.yaml"
SCHEMA = ROOT / "schemas" / "baseline.json"
G3 = ROOT / "test_cases" / "gantry" / "G3.yaml"
RUN = {"run_id": "run-1", "archive_sha256": "a" * 64, "design_hash": "b" * 40, "case_hash": "c" * 40}


@functools.cache
def _raw() -> Any:
    return YAML(typ="safe").load(EXAMPLE.read_text(encoding="utf-8"))


def example() -> dict[str, Any]:
    return copy.deepcopy(_raw())


def g3_entries() -> dict[str, Any]:
    data = example()
    data["entries"] = [item for item in data["entries"] if item["case"] == "G3"]
    return data


def entry(case: str, criterion: str, status: str = "not_run", **fields: Any) -> dict[str, Any]:
    item: dict[str, Any] = {"case": case, "criterion": criterion, "status": status, "limit": "peak < 1 m"}
    if status in ("pass", "fail"):
        item.update(measured="0.5 m", worst_time="1.5 s", run=copy.deepcopy(RUN))
    if status == "error":
        item["run"] = copy.deepcopy(RUN)
    item.update(fields)
    return item


def baseline(*entries: dict[str, Any], suite: str = "gantry") -> dict[str, Any]:
    return {"design": {"name": "gantry", "version": "0.1.0"}, "suite": suite, "entries": list(entries)}


def rejected(data: Any, *fragments: str) -> None:
    with pytest.raises(ValidationError) as caught:
        Baseline.model_validate(data)
    text = str(caught.value)
    for fragment in fragments:
        assert fragment in text, text


def accepted(data: Any) -> Baseline:
    return Baseline.model_validate(data)


# ===== Shipped example =================================================


@pytest.mark.req("SCO-009")
def test_example_baseline_validates_and_matches_g3() -> None:
    assert validate_baseline_file(EXAMPLE) == []
    loaded = load_baseline(EXAMPLE)
    assert loaded.note is not None
    assert loaded.note.startswith("placeholder-geometry")
    suite = load_suite_file(G3.parent / "suite.yaml")
    cases = [load_test_case(G3.parent / name) for name in suite.cases]
    assert [case.id for case in cases] == [Path(name).stem for name in suite.cases]
    assert len(cases) == len({case.id for case in cases})
    assert {item.case for item in loaded.entries} == {case.id for case in cases}
    assert check_against_cases(loaded, cases) == []
    assert len(loaded.entries) == sum(len(case.criteria) for case in cases)
    milestone_1 = {item.status for item in loaded.entries if item.case in ("G1", "G2", "G3", "G4")}
    assert milestone_1 == {"pass"}


@pytest.mark.req("SCO-009")
def test_example_round_trips_and_writer_is_byte_identical() -> None:
    text = EXAMPLE.read_text(encoding="utf-8")
    loader = yaml_loader()
    stream = io.StringIO()
    loader.dump(loader.load(text), stream)
    assert stream.getvalue() == text
    assert baseline_text(load_baseline(EXAMPLE)) == text


@pytest.mark.req("SCO-011")
@pytest.mark.parametrize("worst_time", ["1.5 s", "250 ms", "0.1 s", "0 s", None])
def test_baseline_text_round_trips_through_load_baseline(tmp_path: Path, worst_time: str | None) -> None:
    item = entry("G3", "final_x", "pass", worst_time=worst_time)
    if worst_time is None:
        item.pop("worst_time")
    original = accepted(baseline(item, entry("G3", "final_y", "error"), entry("G4", "a")))
    path = tmp_path / "baseline.yaml"
    path.write_text(baseline_text(original), encoding="utf-8")
    assert load_baseline(path) == original


@pytest.mark.req("SCO-009")
def test_writer_sorts_entries_naturally_and_is_deterministic() -> None:
    data = baseline(entry("G3", "b"), entry("G10", "a"), entry("G3", "a"), entry("G2", "z"))
    rejected(data, "must be sorted")
    ordered = Baseline.model_construct(
        design=accepted(baseline(entry("G3", "a"))).design,
        suite="gantry",
        entries=[accepted(baseline(item)).entries[0] for item in data["entries"]],
    )
    text = baseline_text(ordered)
    reloaded = accepted(YAML(typ="safe").load(text))
    assert [(item.case, item.criterion) for item in reloaded.entries] == [
        ("G2", "z"),
        ("G3", "a"),
        ("G3", "b"),
        ("G10", "a"),
    ]
    assert baseline_text(reloaded) == text


# ===== The digest of the design's own files ============================


def _with_digest(value: Any) -> dict[str, Any]:
    return baseline(entry("G3", "a", "pass", run={**RUN, "design_files_hash": value}))


@pytest.mark.req("SCO-011")
def test_the_example_with_the_digest_of_the_designs_files_validates_and_is_written_as_it_stands() -> None:
    text = FILES_EXAMPLE.read_text(encoding="utf-8")
    assert validate_baseline_file(FILES_EXAMPLE) == []
    loaded = load_baseline(FILES_EXAMPLE)
    assert text == text[: text.index("design:")] + baseline_text(loaded)
    held = [item.run.design_files_hash for item in loaded.entries if item.run is not None]
    assert len(set(held)) == 2
    assert "unset" in held
    assert any(item.run is None for item in loaded.entries)


@pytest.mark.req("SCO-011", "INV-003")
@pytest.mark.parametrize("value", ["0123456789abcdef" * 4, "unset", None])
def test_the_digest_is_a_sha256_or_unset_and_may_be_left_out(value: str | None) -> None:
    validator = Draft202012Validator(json.loads(SCHEMA.read_text(encoding="utf-8")))
    loaded = accepted(_with_digest(value))
    assert loaded.entries[0].run is not None
    assert loaded.entries[0].run.design_files_hash == value
    assert validator.is_valid(_with_digest(value))
    text = baseline_text(loaded)
    assert ("design_files_hash" in text) == (value is not None)
    assert accepted(YAML(typ="safe").load(text)) == loaded
    before = accepted(baseline(entry("G3", "a", "pass")))
    assert before.entries[0].run is not None
    assert before.entries[0].run.design_files_hash is None


@pytest.mark.req("SCO-011", "INV-003")
@pytest.mark.parametrize(
    "value", ["a" * 63, "a" * 65, "A" * 64, "g" * 64, "", "Unset", "unset ", "a" * 40, 1, True, []]
)
def test_another_digest_is_refused_by_the_model_and_the_schema(value: Any) -> None:
    validator = Draft202012Validator(json.loads(SCHEMA.read_text(encoding="utf-8")))
    rejected(_with_digest(value), "design_files_hash")
    assert not validator.is_valid(_with_digest(value))
    unknown = _with_digest("unset")
    unknown["entries"][0]["run"]["design_file_hash"] = "unset"
    rejected(unknown, "design_file_hash")
    assert not validator.is_valid(unknown)


# ===== Fields ==========================================================


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize("field", ["design", "suite", "entries"])
def test_required_root_field_missing_rejected(field: str) -> None:
    data = example()
    del data[field]
    rejected(data, field, "Field required")


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize("field", ["case", "criterion", "status", "limit"])
def test_required_entry_field_missing_rejected(field: str) -> None:
    data = example()
    del data["entries"][0][field]
    rejected(data, field, "Field required")


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize("field", ["run_id", "archive_sha256", "design_hash", "case_hash"])
def test_required_run_field_missing_rejected(field: str) -> None:
    item = entry("G3", "a", "pass")
    del item["run"][field]
    rejected(baseline(item), field, "Field required")


@pytest.mark.req("SCO-009")
def test_empty_entries_rejected() -> None:
    rejected(baseline(), "entries", "at least 1")


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize("where", ["root", "design", "entry", "run"])
def test_unknown_key_rejected(where: str) -> None:
    data = baseline(entry("G3", "a", "pass"))
    targets = {"root": data, "design": data["design"], "entry": data["entries"][0], "run": data["entries"][0]["run"]}
    targets[where]["archive"] = "run.h5"
    rejected(data, "archive", "no such field; here")


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize("status", ["pass", "fail", "not_run", "error"])
def test_each_status_accepted(status: str) -> None:
    assert accepted(baseline(entry("G3", "a", status))).entries[0].status == status


@pytest.mark.req("SCO-009")
@pytest.mark.parametrize(
    ("item", "fragment"),
    [
        (entry("G3", "a", "passed"), "status"),
        (entry("G3", "a", "pass", measured=None), "needs measured and run"),
        (entry("G3", "a", "fail", run=None), "needs measured and run"),
        (entry("G3", "a", "not_run", measured="1 m"), "takes no measured or worst_time"),
        (entry("G3", "a", "not_run", worst_time="1 s"), "takes no measured or worst_time"),
        (entry("G3", "a", "not_run", run=RUN), "takes no run"),
        (entry("G3", "a", "error", measured="1 m"), "takes no measured or worst_time"),
        (entry("G3", "a", "error", run=None), "needs the run that errored"),
        (entry("G3", "a", "pass", worst_time="-1 s"), "must not be negative"),
        (entry("G3", "a", "pass", worst_time="1 m"), "expected [time]"),
        (entry("G3", "a", "pass", worst_time=1.0), "worst_time"),
        (entry("G3", "a", "pass", measured=0.5), "must be a string with a unit"),
        (entry("G3", "a", "pass", measured="m"), "must start with a number"),
        (entry("g3", "a"), "case"),
        (entry("G3", "A"), "criterion"),
        (entry("G3", "a", limit=""), "at least 1 character"),
        (entry("G3", "a", "pass", run={**RUN, "archive_sha256": "a" * 63}), "archive_sha256"),
        (entry("G3", "a", "pass", run={**RUN, "design_hash": "B" * 40}), "design_hash"),
        (entry("G3", "a", "pass", run={**RUN, "case_hash": "c" * 41}), "case_hash"),
        (entry("G3", "a", "pass", run={**RUN, "run_id": ""}), "run_id"),
    ],
)
def test_bad_entry_rejected(item: dict[str, Any], fragment: str) -> None:
    rejected(baseline(item), fragment)


@pytest.mark.req("SCO-009")
def test_pass_entry_values_parsed_to_si() -> None:
    parsed = accepted(baseline(entry("G3", "a", "pass", worst_time="1500 ms"))).entries[0]
    assert parsed.measured is not None
    assert parsed.measured.value == pytest.approx(0.5)
    assert parsed.worst_time == pytest.approx(1.5)
    assert parsed.run is not None
    assert parsed.run.run_id == "run-1"


@pytest.mark.req("SCO-009")
def test_pass_entry_without_worst_time_accepted() -> None:
    assert accepted(baseline(entry("G3", "a", "pass", worst_time=None))).entries[0].worst_time is None


@pytest.mark.req("SCO-009")
def test_duplicate_entry_rejected() -> None:
    rejected(baseline(entry("G3", "a"), entry("G3", "a", "fail")), "duplicate entry G3/a")


@pytest.mark.req("SCO-009")
def test_check_against_cases_reports_unknown_entries() -> None:
    case = load_test_case(G3)
    data = g3_entries()
    data["entries"].append(entry("G4", "a"))
    errors = check_against_cases(accepted(data), [case])
    assert errors == ["entries[9].case: no case 'G4' in the suite"]
    data = g3_entries()
    data["entries"][0]["criterion"] = "final_w"
    data["entries"].sort(key=lambda item: item["criterion"])
    assert any("has no criterion 'final_w'" in error for error in check_against_cases(accepted(data), [case]))
    data = g3_entries()
    data["entries"][0]["limit"] = "final within 2 cm of ${target_x}"
    assert any("differs from the case's" in error for error in check_against_cases(accepted(data), [case]))
    data = g3_entries()
    data["design"]["version"] = "0.2.0"
    assert any("another design version" in error for error in check_against_cases(accepted(data), [case]))


@pytest.mark.req("SCO-009")
def test_file_errors_name_the_file(tmp_path: Path) -> None:
    path = tmp_path / "baseline.yaml"
    path.write_text("suite: gantry\n", encoding="utf-8")
    errors = validate_baseline_file(path)
    assert any(error.startswith(f"{path}: design:") for error in errors)
    with pytest.raises(BaselineError, match="entries"):
        load_baseline(path)
    path.write_text("suite: [", encoding="utf-8")
    assert "YAML parse error" in validate_baseline_file(path)[0]


# ===== Diff ============================================================


def diff_of(old: list[dict[str, Any]], new: list[dict[str, Any]]) -> Any:
    return diff_baselines(accepted(baseline(*old)), accepted(baseline(*new)))


@pytest.mark.req("SCO-009", "SCO-010")
@pytest.mark.parametrize("before", ["fail", "error", "not_run"])
def test_diff_newly_passing(before: str) -> None:
    result = diff_of([entry("G3", "a", before)], [entry("G3", "a", "pass")])
    assert result.newly_passing == (Change("G3", "a", before, "pass"),)
    assert result.newly_failing == result.unchanged == result.missing == result.added == ()


@pytest.mark.req("SCO-009", "SCO-010")
@pytest.mark.parametrize("after", ["fail", "error", "not_run"])
def test_diff_newly_failing(after: str) -> None:
    result = diff_of([entry("G3", "a", "pass")], [entry("G3", "a", after)])
    assert result.newly_failing == (Change("G3", "a", "pass", after),)
    assert result.newly_passing == result.unchanged == result.missing == result.added == ()


@pytest.mark.req("SCO-009", "SCO-010")
@pytest.mark.parametrize(
    ("before", "after"),
    [("pass", "pass"), ("fail", "fail"), ("fail", "error"), ("not_run", "fail"), ("error", "not_run")],
)
def test_diff_unchanged(before: str, after: str) -> None:
    result = diff_of([entry("G3", "a", before)], [entry("G3", "a", after)])
    assert result.unchanged == (Change("G3", "a", before, after),)
    assert result.newly_passing == result.newly_failing == result.missing == result.added == ()


@pytest.mark.req("SCO-009", "SCO-010")
def test_diff_missing_and_added() -> None:
    result = diff_of([entry("G3", "a", "pass"), entry("G3", "b", "fail")], [entry("G3", "b", "fail"), entry("G4", "a")])
    assert result.missing == (Change("G3", "a", "pass", None),)
    assert result.added == (Change("G4", "a", None, "not_run"),)
    assert result.unchanged == (Change("G3", "b", "fail", "fail"),)


@pytest.mark.req("SCO-009", "SCO-010")
def test_diff_is_sorted_naturally_and_identical_for_identical_input() -> None:
    old = [entry("G2", "a", "fail"), entry("G3", "a", "fail"), entry("G10", "a", "fail")]
    new = [entry("G2", "a", "pass"), entry("G3", "a", "pass"), entry("G10", "a", "pass")]
    result = diff_of(old, new)
    assert [change.case for change in result.newly_passing] == ["G2", "G3", "G10"]
    assert diff_of(old, new) == result


@pytest.mark.req("SCO-009")
def test_diff_of_different_suites_rejected() -> None:
    with pytest.raises(ValueError, match="cannot diff suite 'other'"):
        diff_baselines(accepted(baseline(entry("G3", "a"))), accepted(baseline(entry("G3", "a"), suite="other")))


# ===== The design's own files in the diff ==============================


def _files(**files: bytes) -> dict[str, tuple[str, str]]:
    return file_digests([(name.replace("__", "/") + ".yaml", content) for name, content in files.items()])


def _named(old: dict[str, bytes], new: dict[str, bytes]) -> str | None:
    """The line of a case whose run had `old` when the baseline was made and has `new` now."""
    held = {"1" * 64: _files(**old), "2" * 64: _files(**new)}
    return _line("1" * 64, "2" * 64, held)


def _line(old: str | None, new: str | None, held: Any = None) -> str | None:
    before = accepted(baseline(entry("G3", "a", "pass", run={**RUN, "design_files_hash": old})))
    after = accepted(baseline(entry("G3", "a", "pass", run={**RUN, "design_files_hash": new})))
    ((change,),) = [group for group in [diff_baselines(before, after, held).unchanged] if len(group) > 0]
    line: str | None = change.files
    return line


@pytest.mark.req("SCO-011", "TST-027")
@pytest.mark.parametrize(
    ("old", "new", "said"),
    [
        ({"parts__mine": b"a"}, {"parts__mine": b"b"}, "parts/mine.yaml"),
        ({"a": b"1", "b": b"1", "c": b"1"}, {"a": b"2", "b": b"1", "c": b"2"}, "a.yaml, c.yaml"),
        ({"a": b"1"}, {"a": b"1", "integrity": b""}, "integrity.yaml (added)"),
        ({"a": b"1", "integrity": b""}, {"a": b"1"}, "integrity.yaml (gone)"),
        ({"a": b"1\n2\n"}, {"a": b"1\r\n2\r\n"}, "a.yaml (line endings alone)"),
        ({"a": b"1\r2\n"}, {"a": b"1\n2\n"}, "a.yaml (line endings alone)"),
        ({"a": b"1\n2\n"}, {"a": b"1\r\n3\r\n"}, "a.yaml"),
        ({"a": b"1"}, {"b": b"1"}, "a.yaml (gone), b.yaml (added)"),
    ],
)
def test_the_files_that_changed_are_named(old: dict[str, bytes], new: dict[str, bytes], said: str) -> None:
    assert _named(old, new) == f"the design's files changed since the baseline: {said}"


@pytest.mark.req("SCO-011")
@pytest.mark.parametrize("more", [0, 1, 3])
def test_a_line_names_so_many_files_and_counts_the_rest(more: int) -> None:
    count = NAMED_FILES + more
    line = _named({f"f{index:02}": b"1" for index in range(count)}, {f"f{index:02}": b"2" for index in range(count)})
    assert line is not None
    assert line.count(".yaml") == NAMED_FILES
    assert line.endswith(f"f{NAMED_FILES - 1:02}.yaml" + (f", {more} more" * min(more, 1)))


@pytest.mark.req("SCO-011", "TST-027")
def test_a_digest_that_differs_without_the_files_of_both_is_told_without_a_name() -> None:
    one, two = "1" * 64, "2" * 64
    for held in (None, {}, {one: _files(a=b"1")}, {two: _files(a=b"1")}, {"3" * 64: _files(a=b"1")}):
        line = _line(one, two, held)
        assert line is not None
        assert "which of them is not known" in line
        assert "(design_files_hash 111111111111 then, 222222222222 now)" in line
        assert ".yaml (" not in line
    # A design with none needs no archive to say so.
    added = _line("unset", two, {two: _files(a=b"1")})
    assert added == "the design's files changed since the baseline: a.yaml (added)"
    gone = _line(one, "unset", {one: _files(a=b"1")})
    assert gone == "the design's files changed since the baseline: a.yaml (gone)"
    unknown = _line(one, "unset")
    assert unknown is not None
    assert unknown.endswith("(design_files_hash 111111111111 then, unset now)")


def _mapped(files: dict[str, bytes], digest: str) -> dict[str, Any]:
    """The run of a baseline that names its files."""
    run: dict[str, Any] = {**RUN, "design_files_hash": digest}
    if len(files) > 0:
        run["design_files"] = {name: whole for name, (whole, _) in _files(**files).items()}
    return run


@pytest.mark.req("SCO-011", "TST-027")
@pytest.mark.parametrize(
    ("old", "new", "said"),
    [
        ({"parts__mine": b"a", "b": b"1"}, {"parts__mine": b"b", "b": b"1"}, "parts/mine.yaml"),
        ({"a": b"1"}, {"a": b"1", "integrity": b""}, "integrity.yaml (added)"),
        ({"a": b"1", "b": b"1"}, {"a": b"1"}, "b.yaml (gone)"),
        ({"a": b"1\n"}, {"a": b"1\r\n"}, "a.yaml (line endings alone)"),
        # A digest of the bytes alone does not say what the lines of a file with other endings were.
        ({"a": b"1\r\n"}, {"a": b"1\n"}, "a.yaml"),
    ],
)
def test_the_files_are_named_from_the_baseline_when_its_archive_is_gone(
    old: dict[str, bytes], new: dict[str, bytes], said: str
) -> None:
    one, two = "1" * 64, "2" * 64
    before = accepted(baseline(entry("G3", "a", "pass", run=_mapped(old, one))))
    after = accepted(baseline(entry("G3", "a", "pass", run=_mapped(new, two))))
    (change,) = diff_baselines(before, after, {two: _files(**new)}).unchanged
    assert change.files == f"the design's files changed since the baseline: {said}"
    assert load_text(baseline_text(before)) == before
    # A baseline from before the map says what it said.
    old_one = accepted(baseline(entry("G3", "a", "pass", run={**RUN, "design_files_hash": one})))
    (change,) = diff_baselines(old_one, after, {two: _files(**new)}).unchanged
    assert change.files is not None
    assert "which of them is not known" in change.files


def load_text(text: str) -> Baseline:
    return accepted(YAML(typ="safe").load(text))


@pytest.mark.req("SCO-011")
@pytest.mark.parametrize("files", [{}, {"a.yaml": "1" * 63}, {"a.yaml": 1}, ["a.yaml"]])
def test_a_map_of_files_that_is_none_is_refused(files: Any) -> None:
    run = {**RUN, "design_files_hash": "1" * 64, "design_files": files}
    rejected(baseline(entry("G3", "a", "pass", run=run)), "design_files")


@pytest.mark.req("SCO-011")
@pytest.mark.parametrize("joint", ["unset", None])
def test_files_named_beside_a_digest_that_says_there_are_none_are_refused(joint: str | None) -> None:
    run: dict[str, Any] = {**RUN, "design_files": {"integrity.yaml": "1" * 64}}
    if joint is not None:
        run["design_files_hash"] = joint
    rejected(baseline(entry("G3", "a", "pass", run=run)), "design_files names files")


@pytest.mark.req("SCO-011")
def test_a_stored_baseline_holds_the_digest_of_each_file_whose_joint_digest_is_todays() -> None:
    """The gantry's own file is `integrity.yaml`; the arm has none, which `unset` says."""
    for name, files in (("gantry", ["integrity.yaml"]), ("arm", [])):
        folder = ROOT / "designs" / name
        held = [(file, (folder / file).read_bytes()) for file in files]
        digests: dict[str, str] | None = None
        if len(held) > 0:
            digests = {file: whole for file, (whole, _) in file_digests(held).items()}
        stored = load_baseline(ROOT / "test_cases" / name / "baseline.yaml")
        for item in stored.entries:
            assert item.run is not None
            assert item.run.design_files_hash == design_files_hash(held)
            assert item.run.design_files == digests


@pytest.mark.req("SCO-010")
@pytest.mark.parametrize(
    ("old", "new", "said"),
    [
        ("0.609315884254 N m", "0.555761 N m", "0.609 -> 0.556 N m"),
        # A difference of 6.4e-6 of the value is told apart by the seventh digit.
        ("0.78618687289 rad", "0.786191872 rad", "0.7861869 -> 0.7861919 rad"),
        ("0.609 N m", "-0.05 N m", "0.609 -> -0.05 N m"),
        ("0 m", "1e-09 m", "0 -> 1e-09 m"),
        ("3.21681139501e-05 m", "3.3e-05 m", "3.22e-05 -> 3.3e-05 m"),
        ("11.6564456542", "11.4", "11.7 -> 11.4"),
        ("100 count", "101 count", "100 -> 101 count"),
        ("0 1", "1 1", "0 -> 1"),
        ("1234567 count", "1234577 count", "1234567 -> 1234577 count"),
        # Of another unit both are written as they are, where the value itself moved.
        ("20 mm", "0.021 m", "20 mm -> 0.021 m"),
        ("0.5 m", "500 mm", None),
        ("180 deg", "3.14159265359 rad", None),
        # The share that counts as moved is a millionth of the larger.
        ("1.000001 m", "1 m", None),
        ("1.0000011 m", "1 m", "1.000001 -> 1 m"),
        ("0.5 m", "0.5 m", None),
        ("0 m", "0 m", None),
        ("0.609315884254 N m", "0.609315884253 N m", None),
    ],
)
def test_a_value_that_moved_under_a_verdict_that_stayed_is_shown_with_the_old_one(
    old: str, new: str, said: str | None
) -> None:
    for status in ("pass", "fail"):
        before = accepted(baseline(entry("G3", "a", status, measured=old)))
        after = accepted(baseline(entry("G3", "a", status, measured=new)))
        (change,) = diff_baselines(before, after).unchanged
        assert change == Change("G3", "a", status, status, values=said)


@pytest.mark.req("SCO-010")
def test_a_line_whose_verdict_moved_or_that_has_no_two_values_has_none() -> None:
    old = [entry("G3", "a", "pass"), entry("G3", "b", "fail"), entry("G3", "c"), entry("G3", "d", "error")]
    new = [entry("G3", "a", "fail", measured="9 m"), entry("G3", "b", "pass", measured="9 m"), entry("G3", "c", "fail")]
    new.append(entry("G3", "d", "error"))
    result = diff_baselines(accepted(baseline(*old)), accepted(baseline(*new)))
    changes = [*result.newly_passing, *result.newly_failing, *result.unchanged]
    assert [(change.criterion, change.values) for change in changes] == [(name, None) for name in "bacd"]
    assert MOVED == 1e-6


@pytest.mark.req("SCO-011", "TST-027")
@pytest.mark.parametrize(
    ("old", "new"), [("1" * 64, "1" * 64), ("unset", "unset"), (None, "1" * 64), ("1" * 64, None), (None, None)]
)
def test_the_same_files_or_a_run_that_does_not_say_make_no_line(old: str | None, new: str | None) -> None:
    held = {"1" * 64: _files(a=b"1")}
    assert _line(old, new, held) is None


@pytest.mark.req("SCO-010", "SCO-011")
def test_the_line_stands_once_under_a_cases_changes_in_each_group() -> None:
    """And under no other case; one that did not run, then or now, has no files to compare."""
    one, two = {**RUN, "design_files_hash": "1" * 64}, {**RUN, "design_files_hash": "2" * 64}
    old = [
        entry("G3", "a", "pass", run=one),
        entry("G3", "b", "pass", run=one),
        entry("G3", "c", "fail", run=one),
        entry("G4", "a", "pass", run=one),
        entry("G5", "a", "pass", run=one),
        entry("G6", "a"),
        entry("G7", "a", "pass", run=one),
    ]
    new = [
        entry("G3", "a", "fail", run=two),
        entry("G3", "b", "error", run=two),
        entry("G3", "c", "fail", run=two),
        entry("G3", "d", "pass", run=two),
        entry("G4", "a", "fail", run=one),
        entry("G5", "a"),
        entry("G6", "a", "pass", run=two),
    ]
    held = {"1" * 64: _files(a=b"1"), "2" * 64: _files(a=b"2")}
    result = diff_baselines(accepted(baseline(*old)), accepted(baseline(*new)), held)
    line = "the design's files changed since the baseline: a.yaml"
    assert result.newly_failing == (
        Change("G3", "a", "pass", "fail"),
        Change("G3", "b", "pass", "error", line),
        Change("G4", "a", "pass", "fail"),
        Change("G5", "a", "pass", "not_run"),
    )
    assert result.unchanged == (Change("G3", "c", "fail", "fail", line),)
    assert result.added == (Change("G3", "d", None, "pass", line),)
    assert result.newly_passing == (Change("G6", "a", "not_run", "pass"),)
    assert result.missing == (Change("G7", "a", "pass", None),)


@pytest.mark.req("SCO-011")
def test_the_digests_of_a_file_are_of_its_bytes_and_of_its_lines() -> None:
    ((name, (whole, lines)),) = file_digests([("a", b"1\r\n")]).items()
    assert (name, whole) == ("a", hashlib.sha256(b"1\r\n").hexdigest())
    assert lines == hashlib.sha256(b"1\n").hexdigest()
    assert file_digests([]) == {}
