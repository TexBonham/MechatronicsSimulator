"""Unit tier: the suite's `--write-baseline` writer keeps the target file's note (TST-027)."""

from __future__ import annotations

import io
import re
from pathlib import Path
from typing import Any

import pytest

from mechsim.cli import EXIT_ERROR, CliServices, main
from mechsim.testing.baseline import Baseline, BaselineError, baseline_text, load_baseline, write_baseline
from mechsim.testing.runner import Services
from tests.unit.test_baseline_schema import baseline, entry
from tests.unit.test_cli import ANGLE
from tests.unit.test_runner_fakes import (
    MACHINE_CASE,
    FakeArchiver,
    FakeArchiveReader,
    FakeBuilder,
    InMemoryFakeDriver,
    Row,
    write_case,
    write_designs,
)

LONG_NOTE = (
    "placeholder-geometry: a note long enough that the writer folds it over more than one line of the file, "
    "with a colon: a quote ' and a double quote \", and enough words after them to wrap a second time at the "
    "writer's line width of about one hundred and twenty characters"
)


def _new() -> Baseline:
    return Baseline.model_validate(baseline(entry("G1", "a", "pass"), entry("G3", "b", "pass")))


def _old(note: str | None) -> Baseline:
    data: dict[str, Any] = baseline(entry("G2", "old", "not_run"))
    if note is not None:
        data["note"] = note
    return Baseline.model_validate(data)


def _note_block(text: str) -> str:
    start = text.index("\nnote:")
    return text[start : text.index("\nentries:")]


@pytest.mark.req("TST-027")
def test_an_absent_file_is_written_without_a_note(tmp_path: Path) -> None:
    target = tmp_path / "baseline.yaml"
    write_baseline(target, _new())
    assert target.read_text(encoding="utf-8") == baseline_text(_new())
    assert load_baseline(target).note is None
    assert "note:" not in target.read_text(encoding="utf-8")


@pytest.mark.req("TST-027")
def test_a_file_without_a_note_is_rewritten_without_one(tmp_path: Path) -> None:
    target = tmp_path / "baseline.yaml"
    target.write_text(baseline_text(_old(None)), encoding="utf-8")
    write_baseline(target, _new())
    assert target.read_text(encoding="utf-8") == baseline_text(_new())
    assert load_baseline(target).note is None


@pytest.mark.req("TST-027")
def test_the_writer_never_carries_a_note_of_its_own(tmp_path: Path) -> None:
    target = tmp_path / "baseline.yaml"
    noted = _new().model_copy(update={"note": "from the run"})
    target.write_text(baseline_text(_old(None)), encoding="utf-8")
    write_baseline(target, noted)
    assert load_baseline(target).note is None
    absent = tmp_path / "absent.yaml"
    write_baseline(absent, noted)
    assert load_baseline(absent).note is None


@pytest.mark.req("TST-027")
@pytest.mark.parametrize("note", ["placeholder-geometry", LONG_NOTE])
def test_a_file_with_a_note_keeps_it_byte_for_byte(tmp_path: Path, note: str) -> None:
    target = tmp_path / "baseline.yaml"
    before = baseline_text(_old(note))
    target.write_text(before, encoding="utf-8")
    write_baseline(target, _new())
    after = target.read_text(encoding="utf-8")
    assert load_baseline(target).note == note
    assert _note_block(after) == _note_block(before)
    assert [item.case for item in load_baseline(target).entries] == ["G1", "G3"]
    if note == LONG_NOTE:
        assert _note_block(after).count("\n") > 1


@pytest.mark.req("TST-027")
def test_a_hand_written_multi_line_note_keeps_its_text(tmp_path: Path) -> None:
    target = tmp_path / "baseline.yaml"
    block = "note: |\n  first line\n    indented second\n\n  last\nentries:"
    old = baseline_text(_old(None)).replace("entries:", block)
    target.write_text(old, encoding="utf-8")
    note = load_baseline(target).note
    assert note == "first line\n  indented second\n\nlast\n"
    write_baseline(target, _new())
    assert load_baseline(target).note == note
    assert target.read_text(encoding="utf-8") == baseline_text(_new().model_copy(update={"note": note}))


@pytest.mark.req("TST-027")
def test_a_quoted_note_with_a_comment_keeps_its_text_in_the_writer_style(tmp_path: Path) -> None:
    target = tmp_path / "baseline.yaml"
    block = "note: 'kept: text'  # a comment the writer drops\nentries:"
    target.write_text(baseline_text(_old(None)).replace("entries:", block), encoding="utf-8")
    write_baseline(target, _new())
    after = target.read_text(encoding="utf-8")
    assert load_baseline(target).note == "kept: text"
    assert "# a comment" not in after
    assert after == baseline_text(_new().model_copy(update={"note": "kept: text"}))


def _counting_services(tmp_path: Path) -> tuple[CliServices, list[int]]:
    designs = write_designs(tmp_path)
    started: list[int] = []

    def driver() -> InMemoryFakeDriver:
        started.append(1)
        return InMemoryFakeDriver(lambda n, t: Row({ANGLE: 0.05}), {ANGLE: "rad"}, {"homed": False})

    runner = Services(driver, FakeBuilder(), FakeArchiver(), designs)
    return CliServices(runner, FakeArchiveReader(), designs), started


@pytest.mark.req("TST-027")
def test_the_suite_refuses_an_invalid_baseline_target_before_any_case_runs(tmp_path: Path) -> None:
    services, started = _counting_services(tmp_path)
    suite = tmp_path / "demo"
    write_case(suite, MACHINE_CASE)
    target = tmp_path / "next.yaml"
    target.write_text("- not a baseline\n", encoding="utf-8")
    out = io.StringIO()
    err = io.StringIO()
    argv = ["suite", str(suite), "--set", "link_mass=1 kg", "--out", str(tmp_path / "runs")]
    code = main([*argv, "--write-baseline", str(target)], services, out, err)
    assert code == EXIT_ERROR
    assert started == []
    assert err.getvalue().startswith(f"error: --write-baseline: {target}")
    assert "Traceback" not in err.getvalue()
    assert target.read_text(encoding="utf-8") == "- not a baseline\n"
    nowhere = tmp_path / "absent" / "next.yaml"
    err = io.StringIO()
    assert main([*argv, "--write-baseline", str(nowhere)], services, out, err) == EXIT_ERROR
    assert started == []
    assert err.getvalue() == f"error: --write-baseline: {nowhere}: no such folder: {nowhere.parent}\n"
    assert not nowhere.parent.exists()
    assert main([*argv, "--write-baseline", str(tmp_path / "fresh.yaml")], services, out, err) == 0
    assert len(started) > 0


@pytest.mark.req("TST-027")
@pytest.mark.parametrize(
    "content",
    ["", "not: [a baseline\n", "design: {name: gantry, version: 0.1.0}\nsuite: gantry\nentries: []\n", "- a list\n"],
)
def test_an_existing_file_that_is_not_a_baseline_is_an_error_not_an_overwrite(tmp_path: Path, content: str) -> None:
    target = tmp_path / "baseline.yaml"
    target.write_text(content, encoding="utf-8")
    with pytest.raises(BaselineError, match=re.escape(str(target))):
        write_baseline(target, _new())
    assert target.read_text(encoding="utf-8") == content
