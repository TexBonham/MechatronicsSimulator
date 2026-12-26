"""What lies beside a design file (REC-030, SCO-011, TST-027): a run's archive holds all of it as the run read it, so
that its files alone repeat the run, and two runs of one design file with other files beside it are told apart. The
lever of `test_design_catalog.py` with one of everything: a STEP body with a hull, a materials override, an
`integrity.yaml` whose rating flags the hook, parts of its own and firmware of its own."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any

import h5py
import pytest

from mechsim.record.archive import RunArchive, archived_design_files, design_files_hash
from mechsim.record.compare import archives_identical
from mechsim.scoring.score import report_markdown, suite_baseline
from mechsim.testing import core_wiring, runner
from mechsim.testing.baseline import Baseline, baseline_text, load_baseline, write_baseline
from mechsim.testing.core_driver import CoreDriver, RecordArchiveReader, core_services
from mechsim.testing.runner import FILE_CHANGED as CHANGED
from mechsim.testing.runner import RunResult, Services, SuiteRun, _path_within, run_case, run_suite
from tests.unit.test_design_catalog import OWN, PARTS, _files, _parts, machine
from tests.unit.test_preflight import own_builds

STEP, HULL, MATERIALS, INTEGRITY = "cad/base.step", "cad/base_hull_0.obj", "materials.yaml", "integrity.yaml"
SOURCE, HEADER = "firmware/lever.c", "firmware/channels.h"
EVERY = tuple(sorted((STEP, HULL, MATERIALS, INTEGRITY, SOURCE, HEADER, PARTS)))
TETRAHEDRON = """# mechsim hull, unit: m
v 0.0 0.0 -0.2
v 0.1 0.0 -0.2
v 0.0 0.1 -0.2
v 0.0 0.0 -0.1
f 1 3 2
f 1 2 4
f 1 4 3
f 2 3 4
"""
OVERRIDE = """description: A heavier alloy.
material_overrides:
  aluminium_6063_t5_extrusion:
    density: {source: weighed, value: 3000 kg/m**3}
"""
SINCE = "the design's files changed since the baseline: "


@pytest.fixture(scope="module", autouse=True)
def builds() -> Iterator[Path]:
    with own_builds():
        yield core_wiring.NATIVE_BUILD_DIR


def whole(folder: Path, overrides: str = MATERIALS) -> tuple[Path, Path]:
    design, case = machine(folder)
    home = design.parent
    (home / "cad").mkdir()
    (home / STEP).write_bytes(b"ISO-10303-21;\nEND-ISO-10303-21;\n")
    (home / HULL).write_bytes(TETRAHEDRON.encode())
    (home / overrides).write_bytes(OVERRIDE.encode())
    data = json.loads(design.read_text(encoding="utf-8"))
    data["materials"] = {"overrides": overrides}
    (base,) = [body for body in data["bodies"] if body["name"] == "base"]
    base["geometry"] = {
        "kind": "step",
        "file": STEP,
        "mass_check_tolerance": "1 percent",
        "hulls": [{"file": HULL, "sha256": hashlib.sha256((home / HULL).read_bytes()).hexdigest()}],
        "seed": 7,
        "threshold": 0.05,
        "sha256": hashlib.sha256((home / STEP).read_bytes()).hexdigest(),
    }
    inertia = {"ixx": "0.001 kg*m**2", "iyy": "0.001 kg*m**2", "izz": "0.001 kg*m**2"}
    base["mass_properties"] = {"mass": "0.5 kg", "com": ["0 m", "0 m", "-30 mm"], "inertia": inertia}
    design.write_text(json.dumps(data), encoding="utf-8")
    return design, case


def held(home: Path, names: tuple[str, ...] = EVERY) -> tuple[tuple[str, bytes], ...]:
    return tuple((name, (home / name).read_bytes()) for name in names)


def ran(result: RunResult) -> Path:
    assert result.score.error is None, result.score.error
    assert result.archive is not None
    return result.archive


# ===== The archive repeats the run ======================================


@pytest.mark.req("REC-030", "REC-024")
def test_an_archives_own_files_in_an_empty_folder_give_the_same_run_bit_for_bit(tmp_path: Path) -> None:
    design, case = whole(tmp_path)
    result = run_case(case, core_services(tmp_path), None, tmp_path / "runs")
    archive = ran(result)
    files = held(design.parent)
    with RunArchive(archive) as run:
        identity = run.identity
    assert identity.design_folder == files
    assert result.score.run is not None
    assert result.score.run.design_files_hash == identity.design_files_hash == design_files_hash(files)
    # The result of a run keeps no copy of what its archive holds.
    assert result.metadata is not None
    assert result.metadata.design_folder == ()

    again = tmp_path / "again"
    for name, content in (("design.yaml", identity.design_file), *identity.design_folder):
        path = again / "lever" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    (again / "L2.yaml").write_bytes(identity.test_case_file)
    shutil.rmtree(design.parent)
    second = ran(run_case(again / "L2.yaml", core_services(again), None, again / "runs"))
    assert archives_identical(archive, second).identical
    for suffix in (".integrity.json", ".load_case.json", ".load_case.csv"):
        assert second.with_suffix(suffix).read_bytes() == archive.with_suffix(suffix).read_bytes(), suffix
    checks = json.loads(archive.with_suffix(".integrity.json").read_text(encoding="utf-8"))["checks"]
    (rating,) = [check["rows"] for check in checks if check["check"] == "rating"]
    assert [row["flags"] for row in rating] == [["load_above_capacity"]]

    # Each of the files is one the run needs: the override moves the recording, the rest its report or its start.
    (again / "lever" / MATERIALS).write_bytes(OVERRIDE.replace("3000", "2700").encode())
    lighter = ran(run_case(again / "L2.yaml", core_services(again), None, again / "lighter"))
    assert not archives_identical(archive, lighter).content_identical


# ===== A file that changes meanwhile ====================================


class _Editing:
    """The services of a run that has `edit` done once the model is built ("build"), as the driver starts ("run") or
    when it has ended, before the integrity results ("end"); `undo` once the driver has ended."""

    def __init__(self, root: Path, edit: Callable[[], None], when: str, undo: Callable[[], None] | None = None) -> None:
        services = core_services(root)
        build = services.builder

        def builder(design: Any, adapter: str = "native") -> Any:
            made = build(design, adapter)
            if when == "build":
                edit()
            return made

        class Driver(CoreDriver):
            def run(self, end: Any) -> Any:
                if when == "run":
                    edit()
                report = super().run(end)
                if when == "end":
                    edit()
                if undo is not None:
                    undo()
                return report

        self.services: Services = replace(services, builder=builder, driver=lambda: Driver(designs_root=root))


def _edited(path: Path) -> Callable[[], None]:
    def edit() -> None:
        path.write_bytes(path.read_bytes() + b"\n")

    return edit


@pytest.mark.req("REC-030")
def test_each_file_edited_during_the_run_is_archived_as_it_ran_or_ends_the_run(tmp_path: Path) -> None:
    """What a run reads once or not after its start is archived as it ran: the firmware as edited, since it is built as
    the run starts, all else as it was. `integrity.yaml` and the override are read once more for the integrity results,
    so with one of them edited there is no archive; nor with any the run opens by name edited before its start. A
    comment or an empty line is an edit: what it means is not asked."""
    design, case = whole(tmp_path)
    home = design.parent
    files, shown = held(home), design.read_bytes()
    outcomes: dict[tuple[str, str], str] = {}
    for name in (*EVERY, "design.yaml"):
        for when in ("build", "run", "end"):
            if when == "end" and name not in (INTEGRITY, MATERIALS):
                continue
            before = (home / name).read_bytes()
            out = tmp_path / f"{name.replace('/', '_')}-{when}"
            result = run_case(case, _Editing(tmp_path, _edited(home / name), when).services, None, out)
            after = (home / name).read_bytes()
            assert after != before
            (home / name).write_bytes(before)
            if result.archive is not None:
                expected = dict(files)
                if name in (SOURCE, HEADER):
                    expected[name] = after
                with RunArchive(result.archive) as run:
                    assert run.identity.design_folder == tuple(expected.items()), (name, when)
                    assert run.identity.design_file == shown, (name, when)
                outcomes[name, when] = "archived"
            else:
                assert result.score.error is not None
                assert f"{home / name}: {CHANGED}" in result.score.error
                assert result.score.ran is False
                assert not out.exists()
                outcomes[name, when] = "ended"
            shutil.rmtree(out, ignore_errors=True)
    by_name = (STEP, HULL, MATERIALS, INTEGRITY)
    ended = {(name, "build") for name in by_name}
    ended |= {(name, when) for name in (MATERIALS, INTEGRITY) for when in ("run", "end")}
    assert {key for key, outcome in outcomes.items() if outcome == "ended"} == ended
    assert len(outcomes) == 2 * len(EVERY) + 2 + 2


@pytest.mark.req("REC-030")
def test_a_file_changed_and_changed_back_or_new_during_the_run_ends_it(tmp_path: Path) -> None:
    """The bytes at the end are those at the start, and yet the run may have read others."""
    design, case = whole(tmp_path)
    path = design.parent / INTEGRITY
    kept = path.read_bytes()

    def restore() -> None:
        path.write_bytes(kept)

    result = run_case(case, _Editing(tmp_path, _edited(path), "run", restore).services, None, tmp_path / "back")
    assert path.read_bytes() == kept
    assert f"{path}: {CHANGED}" in str(result.score.error)
    assert result.archive is None
    path.unlink()
    without = ran(run_case(case, core_services(tmp_path), None, tmp_path / "without"))
    assert archived_design_files(without) == held(design.parent, tuple(name for name in EVERY if name != INTEGRITY))
    result = run_case(case, _Editing(tmp_path, restore, "run").services, None, tmp_path / "new")
    assert f"{path}: {CHANGED}" in str(result.score.error)
    assert result.archive is None


@pytest.mark.req("REC-030")
def test_a_file_saved_unchanged_ends_the_run_where_its_time_is_asked_alone(tmp_path: Path) -> None:
    """The build holds a STEP file and a hull to the SHA-256 the design records, so of these the bytes say all.
    `integrity.yaml` and the override are opened by their names until the integrity results: of them the time counts."""
    design, case = whole(tmp_path)
    home = design.parent
    for name in (STEP, HULL, INTEGRITY, MATERIALS):
        path, before = home / name, (home / name).stat().st_mtime_ns

        def saved(path: Path = path) -> None:
            path.write_bytes(path.read_bytes())

        out = tmp_path / name.replace("/", "_")
        result = run_case(case, _Editing(tmp_path, saved, "build").services, None, out)
        assert path.stat().st_mtime_ns != before
        if name in (STEP, HULL):
            assert archived_design_files(ran(result)) == held(home)
        else:
            assert result.archive is None
            assert f"{path}: {CHANGED}" in str(result.score.error)


@pytest.mark.req("REC-030")
@pytest.mark.parametrize("when", ["run", "end"])
@pytest.mark.parametrize("name", [MATERIALS, INTEGRITY])
def test_a_file_that_its_reader_refuses_once_the_steps_run_is_the_cases_error(
    tmp_path: Path, name: str, when: str
) -> None:
    """The override is taken away, `integrity.yaml` broken: the reader's words, and that the file is not the run's."""
    design, case = whole(tmp_path)
    path = design.parent / name

    def edit() -> None:
        path.unlink()
        if name == INTEGRITY:
            path.write_bytes(b"checks: [")

    result = run_case(case, _Editing(tmp_path, edit, when).services, None, tmp_path / "runs")
    assert (result.score.status, result.score.ran, result.archive) == ("error", False, None)
    lines = str(result.score.error).splitlines()
    assert lines[0].startswith("run error: ")
    assert f"{path}: " in lines[0]
    assert lines[-1] == f"{path}: {CHANGED}"
    assert not (tmp_path / "runs").exists()


@pytest.mark.req("REC-030")
def test_a_run_that_fails_and_whose_file_changed_tells_both(tmp_path: Path) -> None:
    design, case = whole(tmp_path)
    path = design.parent / INTEGRITY
    services = _Editing(tmp_path, _edited(path), "run").services
    driver = services.driver

    def failing() -> Any:
        made = driver()
        run = made.run

        def errored(end: Any) -> Any:
            return replace(run(end), reason="run_error", error="the solver gave up")

        made.run = errored  # type: ignore[method-assign]
        return made

    result = run_case(case, replace(services, driver=failing), None, tmp_path / "runs")
    assert result.score.error is not None
    assert f"the solver gave up\n{path}: {CHANGED}" in result.score.error


@pytest.mark.req("REC-030", "BLD-044")
@pytest.mark.parametrize("name", [STEP, HULL, MATERIALS])
def test_a_file_that_is_missing_is_told_by_its_reader(tmp_path: Path, name: str) -> None:
    """In the words `validate` and the build have for it, before anything runs."""
    design, case = whole(tmp_path)
    (design.parent / name).unlink()
    result = run_case(case, core_services(tmp_path), None, tmp_path / "runs")
    assert result.score.ran is False
    assert Path(name).name in str(result.score.error)
    assert CHANGED not in str(result.score.error)
    assert not (tmp_path / "runs").exists()


# ===== What the report says of them =====================================


@pytest.mark.req("REC-030")
def test_files_of_more_than_fifty_megabytes_are_archived_and_the_report_says_so(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert runner.LARGE_DESIGN_FILES == 50_000_000
    design, case = whole(tmp_path)
    files = held(design.parent)
    size = sum(len(content) for _, content in files)
    largest = max(files, key=lambda item: len(item[1]))
    for limit, told in ((size, False), (size - 1, True)):
        monkeypatch.setattr(runner, "LARGE_DESIGN_FILES", limit)
        archive = ran(run_case(case, core_services(tmp_path), None, tmp_path / "runs"))
        assert archived_design_files(archive) == files
        notes = [line for line in RecordArchiveReader().open(archive)[0].report.notes if "own files" in line]
        assert len(notes) == int(told)
    assert notes[0].startswith(f"the design's own files, which every archive of a run holds, are {size / 1e6:.1f} MB;")
    assert f"the largest is {largest[0]}, " in notes[0]


def _told(archive: Path) -> tuple[list[str], str]:
    """The report's notes on the files, and all else the archive says in words but for the design file's own text."""
    said: list[str] = []
    with h5py.File(archive, "r") as h5:

        def visit(name: str, item: Any) -> None:
            said.extend([name, *(f"{key}={value!r}" for key, value in item.attrs.items())])
            if isinstance(item, h5py.Dataset) and item.dtype.kind in "OSu" and name != "inputs/design_file":
                said.append(repr(item[()].tobytes()))

        visit("", h5)
        h5.visititems(visit)
    metadata, _ = RecordArchiveReader().open(archive)
    assert metadata.material_overrides is not None
    assert metadata.material_overrides.text == OVERRIDE
    return [line for line in metadata.report.notes if "(REC-030)" in line], "\n".join(said)


@pytest.mark.req("REC-030", "MAT-016")
@pytest.mark.parametrize("absolute", [False, True])
def test_an_override_file_outside_the_designs_folder_is_in_the_metadata_alone(tmp_path: Path, absolute: bool) -> None:
    """The path would lead out of a folder the files are written to; the report says where the text is."""
    name = "../shared.yaml"
    if absolute:
        name = str(tmp_path / "shared.yaml")
    design, case = whole(tmp_path, name)
    archive = ran(run_case(case, core_services(tmp_path), None, tmp_path / "runs"))
    assert archived_design_files(archive) == held(design.parent, tuple(name for name in EVERY if name != MATERIALS))
    notes, said = _told(archive)
    assert notes == [
        "materials.overrides names a file that is not in the design's folder: the archive holds its text among the "
        "run's metadata, not with the design's files (REC-030)"
    ]
    assert str(tmp_path) not in said
    edit = _Editing(tmp_path, _edited(tmp_path / "shared.yaml"), "run").services
    assert CHANGED in str(run_case(case, edit, None, tmp_path / "edited").score.error)


@pytest.mark.req("REC-030", "SCO-011")
@pytest.mark.parametrize("way", ["absolute", "firmware/../materials.yaml", "../lever/materials.yaml"])
def test_an_override_file_in_the_designs_folder_is_held_however_it_is_named(tmp_path: Path, way: str) -> None:
    name = way
    if way == "absolute":
        name = str(tmp_path / "lever" / MATERIALS)
    design, case = whole(tmp_path, name)
    result = run_case(case, core_services(tmp_path), None, tmp_path / "runs")
    files = held(design.parent)
    assert archived_design_files(ran(result)) == files
    assert result.score.run is not None
    assert result.score.run.design_files_hash == design_files_hash(files)
    notes, said = _told(ran(result))
    assert notes == []
    assert str(tmp_path) not in said


UNHELD = "no file of a name with a backslash or a colon, which may lead out of a folder on another system"


@pytest.mark.skipif(os.name == "nt", reason="Windows has no file of such a name in a folder")
@pytest.mark.req("REC-030", "SCO-011")
@pytest.mark.parametrize("name", ["C:mat.yaml", "D:/mat.yaml", "x:stream", "mat.yaml:stream", "cad\\mat.yaml"])
def test_an_override_of_a_name_the_archive_cannot_hold_is_told_as_that(tmp_path: Path, name: str) -> None:
    """The run is as good as another, and two that differ in that file alone have one digest."""
    (tmp_path / "lever" / name).parent.mkdir(parents=True)
    design, case = whole(tmp_path, name)
    result = run_case(case, core_services(tmp_path), None, tmp_path / "runs")
    files = held(design.parent, tuple(held for held in EVERY if held != MATERIALS))
    assert archived_design_files(ran(result)) == files
    assert result.score.run is not None
    assert result.score.run.design_files_hash == design_files_hash(files)
    notes, _ = _told(ran(result))
    assert notes == [f"'{name}': the archive holds {UNHELD}; its text is among the run's metadata (REC-030)"]


@pytest.mark.skipif(os.name == "nt", reason="Windows has no file of such a name in a folder")
@pytest.mark.req("REC-030")
def test_a_source_or_a_part_of_such_a_name_is_left_out_and_told(tmp_path: Path) -> None:
    """The rule is for every entry, and none of them may end a run whose steps are done."""
    design, case = whole(tmp_path)
    (design.parent / "firmware/a:b.txt").write_bytes(b"of the compiler's no concern\n")
    (design.parent / PARTS).rename(design.parent / "parts/c:d.yaml")
    archive = ran(run_case(case, core_services(tmp_path), None, tmp_path / "runs"))
    assert archived_design_files(archive) == held(design.parent, tuple(name for name in EVERY if name != PARTS))
    notes, _ = _told(archive)
    assert notes == [
        f"'{name}': the archive holds {UNHELD}: from the archive alone the run does not repeat, if it is made of this "
        "file (REC-030)"
        for name in ("firmware/a:b.txt", "parts/c:d.yaml")
    ]


@pytest.mark.req("REC-030")
@pytest.mark.parametrize(
    ("name", "path"),
    [
        ("materials.yaml", "materials.yaml"),
        ("./cad/a.step", "cad/a.step"),
        ("cad/./a.step", "cad/a.step"),
        ("cad//a.step", "cad/a.step"),
        ("cad/../a.yaml", "a.yaml"),
        ("../lever/a.yaml", "a.yaml"),
        ("../a.yaml", None),
        ("../lever_two/a.yaml", None),
        ("cad/../../a.yaml", None),
        ("/a.yaml", None),
    ],
)
def test_a_name_is_archived_as_a_path_below_the_folder_or_not_at_all(
    tmp_path: Path, name: str, path: str | None
) -> None:
    (tmp_path / "lever" / "cad").mkdir(parents=True)
    assert _path_within(tmp_path / "lever", name) == path


@pytest.mark.skipif(os.name == "nt", reason="a link needs a privilege on Windows")
@pytest.mark.req("REC-030")
def test_a_link_is_the_file_of_its_place_and_a_step_back_out_of_one_leads_where_the_system_goes(tmp_path: Path) -> None:
    home, other = tmp_path / "lever", tmp_path / "other" / "deep"
    for folder in (home, other):
        folder.mkdir(parents=True)
    (home / "linked").symlink_to(other, target_is_directory=True)
    (home / "a.yaml").symlink_to(other / "a.yaml")
    (tmp_path / "way").symlink_to(home, target_is_directory=True)
    assert _path_within(home, "a.yaml") == "a.yaml"
    assert _path_within(home, "linked/a.yaml") == "linked/a.yaml"
    assert _path_within(home, "linked/../a.yaml") is None
    assert _path_within(home, str(home / "linked" / "a.yaml")) == "linked/a.yaml"
    assert _path_within(home, str(tmp_path / "way" / "a.yaml")) == "a.yaml"
    assert _path_within(tmp_path / "way", str(home / "a.yaml")) == "a.yaml"


# ===== Two runs of one design file ======================================


def _suite(tmp_path: Path, out: str = "runs") -> SuiteRun:
    run = run_suite(tmp_path / "cases", core_services(tmp_path), None, tmp_path / out)
    assert run.errors == ()
    assert [case.error for case in run.score.cases] == [None]
    return run


def _line(run: SuiteRun) -> str | None:
    """The line under the one criterion of the suite's one case."""
    assert run.diff is not None
    ((change,),) = [group for group in (run.diff.unchanged, run.diff.newly_failing) if len(group) > 0]
    line: str | None = change.files
    return line


@pytest.mark.req("SCO-011", "TST-027", "REC-030")
def test_the_diff_names_the_files_that_are_not_those_of_the_baselines_run(tmp_path: Path) -> None:
    """One design file throughout: its hash is the baseline's in every run."""
    design, _ = whole(tmp_path)
    home, target = design.parent, tmp_path / "cases" / "baseline.yaml"
    first = _suite(tmp_path)
    (archive,) = (tmp_path / "runs").glob("*.h5")
    kept = shutil.copy(archive, tmp_path / "kept.h5")
    write_baseline(target, suite_baseline(first.score))
    committed = target.read_bytes()
    baseline = load_baseline(target)
    assert baseline.entries[0].run is not None
    assert baseline.entries[0].run.design_files_hash == design_files_hash(held(home))

    def with_archive() -> SuiteRun:
        shutil.copy(kept, archive)
        run = _suite(tmp_path)
        assert run.baseline is not None
        now, then = run.baseline.entries[0].run, baseline.entries[0].run
        assert now is not None
        assert then is not None
        assert (now.run_id, now.design_hash, now.case_hash) == (then.run_id, then.design_hash, then.case_hash)
        return run

    assert _line(with_archive()) is None
    originals = held(home)
    for name in (SOURCE, INTEGRITY, MATERIALS):
        (home / name).write_bytes((home / name).read_bytes() + b"\n")
        assert _line(with_archive()) == SINCE + name
        (home / name).write_bytes(dict(originals)[name])

    _parts(home, {**OWN, "ratio": 400.0})
    run = with_archive()
    assert run.diff is not None
    assert len(run.diff.newly_failing) == 1
    assert _line(run) == SINCE + PARTS
    markdown = report_markdown(run.score, run.diff)
    assert f"- L2 / angle: pass -> fail\n  - L2: {SINCE}{PARTS}\n" in markdown
    # The archive of the baseline's run is gone now, this run's in its place: the baseline names the file itself.
    assert _line(_suite(tmp_path)) == SINCE + PARTS
    assert _line(_suite(tmp_path, "elsewhere")) == SINCE + PARTS
    # One from before it did says that the files differ and not which.
    _without_map(target, baseline)
    line = _line(_suite(tmp_path))
    assert line is not None
    assert "which of them is not known" in line
    assert PARTS not in line
    target.write_bytes(committed)

    _without_digest(target, baseline)
    assert _line(with_archive()) is None
    target.write_bytes(committed)
    (home / PARTS).write_bytes(dict(originals)[PARTS])
    assert _line(with_archive()) is None


@pytest.mark.req("SCO-011", "TST-027", "REC-030")
def test_a_suite_goes_on_over_a_damaged_archive_in_its_runs_folder(tmp_path: Path) -> None:
    """It is read to name the files that changed alone, for a baseline that does not, and the run's own takes its
    place."""
    design, _ = machine(tmp_path)
    target = tmp_path / "cases" / "baseline.yaml"
    write_baseline(target, suite_baseline(_suite(tmp_path).score))
    _without_map(target, load_baseline(target))
    (archive,) = (tmp_path / "runs").glob("*.h5")
    sound = archive.read_bytes()
    with h5py.File(archive, "r") as h5:
        address = h5py.h5o.get_info(h5["inputs/design_folder"].id).addr
    with h5py.File(archive, "r+") as h5:
        del h5["inputs/design_folder"]
    without = archive.read_bytes()
    damaged = bytearray(sound)
    damaged[address + 6 : address + 22] = bytes(16)
    _edited(design.parent / INTEGRITY)()
    for content in (sound[: len(sound) // 2], b"a text\n" * 1000, without, bytes(damaged)):
        archive.write_bytes(content)
        line = _line(_suite(tmp_path))
        assert line is not None
        assert "which of them is not known" in line
        assert archived_design_files(archive) == _files(design)
    archive.write_bytes(sound)
    assert _line(_suite(tmp_path)) == SINCE + INTEGRITY


def _without_digest(target: Path, baseline: Baseline) -> None:
    """The baseline as it was written before the digest was."""
    _with_runs(target, baseline, design_files_hash=None, design_files=None)


def _without_map(target: Path, baseline: Baseline) -> None:
    """The baseline as it was written before each file's own digest was."""
    _with_runs(target, baseline, design_files=None)


def _with_runs(target: Path, baseline: Baseline, **changes: None) -> None:
    entries = []
    for entry in baseline.entries:
        assert entry.run is not None
        entries.append(entry.model_copy(update={"run": entry.run.model_copy(update=changes)}))
    text = baseline_text(baseline.model_copy(update={"entries": entries}))
    assert all(f"{name}:" not in text for name in changes)
    target.write_text(text, encoding="utf-8", newline="\n")


@pytest.mark.req("SCO-011", "TST-027", "INV-021")
def test_a_crlf_copy_of_a_designs_folder_has_another_digest_and_is_told_as_one(tmp_path: Path) -> None:
    """The digest is of the bytes, as the design file's own hash is; the line says that the endings alone differ. The
    hull keeps its own, or its SHA-256 in the design refuses the run (BLD-044)."""
    design, _ = machine(tmp_path)
    home, target = design.parent, tmp_path / "cases" / "baseline.yaml"
    names = tuple(name for name in EVERY if (home / name).is_file())
    assert names == (HEADER, SOURCE, INTEGRITY, PARTS)
    for name in (INTEGRITY, PARTS):
        lines = json.dumps(json.loads((home / name).read_text(encoding="utf-8")), indent=1)
        (home / name).write_bytes(lines.encode())
    write_baseline(target, suite_baseline(_suite(tmp_path).score))
    for name in names:
        (home / name).write_bytes((home / name).read_bytes().replace(b"\n", b"\r\n"))
    assert _line(_suite(tmp_path)) == SINCE + ", ".join(f"{name} (line endings alone)" for name in names)
