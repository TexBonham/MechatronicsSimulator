"""The parts a user states beside the design (DES-060) and the files of the design's own in the archive (REC-030). A
lever with a motor, a gearbox and a hook of its own, each with one value that is not the shipped part's, is run every
way there is to run it: what each records is compared with what the user's values give by hand. A wrong value taken in
silence is what these tests are for: a shipped part's value would miss every one of those numbers."""

from __future__ import annotations

import copy
import io
import json
import shutil
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import h5py
import numpy as np
import pytest

from mechsim.cli import EXIT_ERROR, EXIT_PASS, main
from mechsim.design.schema import (
    DesignError,
    blob_hash,
    blob_hash_of,
    catalog_beside,
    design_catalog_files,
    design_registry,
    load_design,
    validate_design_file,
    yaml_loader,
)
from mechsim.design.step import StepError
from mechsim.design.step.document import _part
from mechsim.facade.files import Entry, told_once
from mechsim.facade.live import Batch, Subscription
from mechsim.facade.service import Facade, FacadeError, default_services
from mechsim.integrity.fea_import import import_results
from mechsim.library.registry import Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR
from mechsim.record.archive import RunArchive
from mechsim.record.compare import archives_identical
from mechsim.record.tick import RecordError
from mechsim.testing import core_driver, core_wiring
from mechsim.testing.core_driver import CoreDriver, core_builder, core_services
from mechsim.testing.runner import RunnerError, _design_folder, run_case
from tests.unit.firmware_support import require_cross_compiler
from tests.unit.test_design_guide import DESIGN, FILES, SOURCE
from tests.unit.test_fea_handoff import _closed_form_member, _result
from tests.unit.test_firmware_application import BACKWARDS, _changed, _link, _own_arm, _snapshot, numbers
from tests.unit.test_library_user_parts import user_part, write
from tests.unit.test_preflight import own_builds

ROOT = Path(__file__).resolve().parents[2]
MOTOR, GEAR, HOOK = "nema17_class_generic", "gear_pair_generic_20to1", "hook_generic"
SHIPPED = {"inertia": 54e-7, "ratio": 20.0, "capacity": 5.0}
OWN = {"inertia": 540e-7, "ratio": 40.0, "capacity": 0.5}
PARTS = "parts/mine.yaml"


@pytest.fixture(scope="module", autouse=True)
def builds() -> Iterator[Path]:
    with own_builds():
        yield core_wiring.NATIVE_BUILD_DIR


def _call(*argv: object) -> tuple[int, str, str]:
    out, err = io.StringIO(), io.StringIO()
    code = main([str(word) for word in argv], None, out, err)
    return code, out.getvalue(), err.getvalue()


def _parts(folder: Path, values: dict[str, float] = OWN) -> Path:
    """The user's motor, gearbox, hook and bolt: the shipped ones but for one value each, the bolt's all shipped."""
    return write(
        folder / PARTS,
        [],
        [
            user_part(MOTOR, rotor_inertia=f"{values['inertia']!r} kg*m**2"),
            user_part(GEAR, ratio=repr(values["ratio"])),
            user_part(HOOK, capacity=f"{values['capacity']!r} kg"),
            {**user_part("iso898_8_8_m5"), "name": "iso898_9_9_m5"},
        ],
    )


def machine(folder: Path, own: bool = True, integrity: bool = True) -> tuple[Path, Path]:
    """The guide's lever with a hook that carries 1 kg, in `folder`: its design file and a case of half a second."""
    design = yaml_loader().load(FILES[DESIGN])
    mounts = [{"mount": "attach", "body": "lever"}]
    design["components"].append({"name": "hook", "type": "end_effector", "part": HOOK, "mechanical": mounts})
    home, grade = folder / "lever", "8.8"
    if own:
        grade = "9.9"
        design["catalog"] = "parts"
        _parts(home)
        for item in design["components"]:
            if item["part"] in (MOTOR, GEAR, HOOK):
                item["part"] = f"user_{item['part']}"
    (home / "firmware").mkdir(parents=True)
    (folder / SOURCE).write_text(FILES[SOURCE], encoding="utf-8", newline="\n")
    path, case = home / "design.yaml", folder / "cases" / "L2.yaml"
    path.write_text(json.dumps(design), encoding="utf-8")
    if integrity:
        grades = {"base_mount": {"grade": grade, "size": "M5"}}
        checks = [{"check": "rating"}, {"check": "fastener", "parameters": {"grades": grades}}]
        (home / "integrity.yaml").write_text(json.dumps({"schema_version": 1, "checks": checks}), encoding="utf-8")
    start = {"joint": "lever_joint", "position": "0 rad", "velocity": "0 rad/s"}
    angle = {"check": "value", "quantity": "joint:lever_joint.position", "statistic": "final"}
    data = {
        "id": "L2",
        "title": "Half a second of a turn",
        "design": {"name": "lever", "version": "0.1.0"},
        "controller_mode": "native",
        "seed": 1,
        "initial_state": {
            "joints": [start],
            "controller": {"state": "turning"},
            "payload": {"attached": True, "body": "lever", "mass": "1 kg"},
        },
        "end": {"at": "0.5 s", "max_duration": "0.5 s"},
        "criteria": [{"name": "angle", **angle, "comparison": "at_least", "limit": "0.1 rad"}],
    }
    case.parent.mkdir(exist_ok=True)
    case.write_text(json.dumps(data), encoding="utf-8")
    assert _call("channels", path)[0] == EXIT_PASS
    return path, case


def _run(design: Path, case: Path, out: Path) -> Path:
    code, said, err = _call("run", case, "--design", design, "--out", out)
    assert (code, err) == (EXIT_PASS, ""), said
    return out / "L2-seed1.h5"


def by_hand(archive: Path, values: dict[str, float]) -> None:
    """The run is the one of a machine with these `values`.

    Ratio n: the gearbox is a spring of K = 2000 N m/rad at its output, so the lever is where the motor puts it,
    q_m / n, but for the wind-up, at most max |f| / K, f the coupling's torque at the output.

    Rotor inertia J: the motor's shaft has the part's and no other (BLD-034), and in each step of h = 1 ms the drive's
    torque d less what the gearbox takes, l, turns it (PHY-033): d - l = J a, with backward Euler's
    a = (q_k - 2 q_(k-1) + q_(k-2)) / h^2. The recorded l has the gearbox's loss at the step's end, the engine takes the
    loss at its start (ENG-056): a loss is at most (1 / eta - 1) |f| / n, so the two are no further apart than
    (1 / eta - 1) |f_k - f_(k-1)| / n. Round-off, q of 10 rad at 2^-53 through 4 / h^2 and J, is below 1e-12 N m; 1e-9
    is given.

    Capacity: 1 kg at rest on the lever's axis pulls m g, so the rated load is 1 kg (INT-039, 1e-8), flagged when that
    is above the capacity of the part."""
    with h5py.File(archive, "r") as h5:
        names = list(h5["physics/joint_positions"].attrs["names"])
        motor, lever = names.index("motor_spin"), names.index("lever_joint")
        q = h5["physics/joint_positions"][...]
        drive = h5["physics/joint_drive_torques/torque"][:, motor]
        load = h5["physics/transmissions/shaft_load_torque"][:, 0]
        force = h5["physics/transmissions/force"][:, 0]
    assert abs(q[-1, motor]) > 7.0
    assert np.max(np.abs(q[:, motor] / values["ratio"] - q[:, lever])) <= np.max(np.abs(force)) / 2000.0 + 1e-9
    turned = values["inertia"] * np.diff(q[:, motor], 2) / 1e-6
    loss = (1.0 / 0.9 - 1.0) * np.abs(np.diff(force)) / values["ratio"]
    assert np.max(np.abs(turned)) > 1e-3
    assert np.all(np.abs((drive - load)[2:] - turned) <= loss[1:] + 1e-9)
    table = json.loads(archive.with_suffix(".integrity.json").read_text(encoding="utf-8"))
    ((row,),) = [check["rows"] for check in table["checks"] if check["check"] == "rating"]
    assert row["value"] == pytest.approx(1.0, rel=1e-8)
    assert row["limit"] == values["capacity"]
    assert row["flags"] == ["load_above_capacity"] * (values["capacity"] < 1.0)


# ===== The field ========================================================


@pytest.mark.req("DES-060", "LIB-007")
def test_a_design_carries_the_catalog_its_folder_makes(tmp_path: Path) -> None:
    path, _ = machine(tmp_path)
    design = load_design(path)
    registry = design_registry(design)
    assert registry.part(f"user_{GEAR}").values["ratio"] == 40.0
    assert set(registry.part_names()) - set(default_registry().part_names()) == {
        f"user_{MOTOR}",
        f"user_{GEAR}",
        f"user_{HOOK}",
        "iso898_9_9_m5",
    }
    assert set(default_registry().part_names()) <= set(registry.part_names())
    assert design_catalog_files(design) == ((PARTS, (path.parent / PARTS).read_bytes()),)
    assert not default_registry().has_part(f"user_{GEAR}")
    assert design_registry(copy.deepcopy(design)) is registry


@pytest.mark.req("DES-060")
def test_a_build_and_all_that_reads_it_keep_the_designs_own_catalog(tmp_path: Path) -> None:
    """The build holds the design as a field of a model of its own, for which pydantic validates the loaded design
    again: that must not take the folder's files from it, and with them the word that the shipped catalog alone is not
    the run's."""
    design = load_design(machine(tmp_path)[0])
    registry, files = design_registry(design), design_catalog_files(design)
    for given in (None, default_registry(), registry):
        build = core_builder(design, registry=given)
        assert design_registry(build.design) is registry
        assert design_registry(build.design, default_registry()) is registry
        assert design_catalog_files(build.design) == files
    other = load_registry(CATALOG_DIR)
    with pytest.raises(DesignError, match="was loaded beside another catalog than the one given here"):
        design_registry(design, other)
    with pytest.raises(core_driver.DriverError, match="was loaded beside another catalog"):
        core_builder(design, registry=other)


@pytest.mark.req("DES-060")
def test_the_folder_joins_the_registry_a_caller_gives(tmp_path: Path) -> None:
    path, _ = machine(tmp_path)
    write(tmp_path / "more" / "more.yaml", [], [{**user_part(MOTOR), "name": "callers"}])
    given = load_registry(CATALOG_DIR, tmp_path / "more")
    design = load_design(path, given)
    assert design_registry(design, given).has_part("callers")
    assert design_registry(design, given).has_part(f"user_{MOTOR}")
    assert not design_registry(load_design(path)).has_part("callers")


@pytest.mark.req("DES-060")
@pytest.mark.parametrize("name", ["arm", "gantry", "pendulum"])
def test_a_design_without_the_field_reads_what_it_is_given(name: str) -> None:
    design = load_design(ROOT / "designs" / name / "design.yaml")
    other = load_registry(CATALOG_DIR)
    assert design.catalog is None
    assert design_catalog_files(design) == ()
    assert design_registry(design) is default_registry()
    assert design_registry(design, other) is other
    assert "catalog" not in design.model_dump()


@pytest.mark.req("DES-060")
def test_a_design_with_no_folder_is_checked_against_what_it_is_given(tmp_path: Path) -> None:
    path, _ = machine(tmp_path)
    data = json.loads(path.read_text(encoding="utf-8"))
    joined = load_registry(CATALOG_DIR, path.parent / "parts")
    kind = type(load_design(path))
    assert design_registry(kind.model_validate(data, context={"registry": joined})) is joined
    with pytest.raises(ValueError, match=f"unknown catalog part 'user_{MOTOR}'"):
        kind.model_validate(data)


def _moved(folder: Path) -> None:
    (folder / "parts").rename(folder / "elsewhere")


def _emptied(folder: Path) -> None:
    (folder / "parts" / "below").mkdir()
    (folder / PARTS).rename(folder / "parts" / "below" / "mine.yaml")


def _linked_out(folder: Path) -> None:
    (folder / "parts").rename(folder.parent / "away")
    _link(folder / "parts", folder.parent / "away")


def _file_linked_out(folder: Path) -> None:
    (folder / PARTS).rename(folder.parent / "away.yaml")
    _link(folder / PARTS, folder.parent / "away.yaml")


def _shipped_name(folder: Path) -> None:
    write(folder / PARTS, [], [{**user_part(MOTOR), "name": MOTOR}])


def _twice(folder: Path) -> None:
    shutil.copy(folder / PARTS, folder / "parts" / "again.yaml")


def _broken(folder: Path) -> None:
    (folder / PARTS).write_text("types: [\n", encoding="utf-8")


def _unknown_type(folder: Path) -> None:
    write(folder / PARTS, [], [{**user_part(MOTOR), "type": "no_such_type"}])


@pytest.mark.req("DES-060", "LIB-007")
@pytest.mark.parametrize(
    ("change", "words"),
    [
        (_moved, "catalog: 'parts' is no folder in {root}, the design's own: make it, with the parts' files in it"),
        (_emptied, "catalog: 'parts': no catalog file (*.yaml) in {folder}: put the parts' files there"),
        (_linked_out, "catalog: 'parts' leads out of the design's folder, to {away}: put the parts' files in the"),
        (
            _file_linked_out,
            "catalog: 'parts': 'mine.yaml' leads out of the design's folder, to {away}.yaml: put the file",
        ),
        (_shipped_name, f"catalog: duplicate catalog part '{MOTOR}' in "),
        (_twice, f"catalog: duplicate catalog part 'user_{MOTOR}' in "),
        (_broken, "mine.yaml"),
        (_unknown_type, "no_such_type"),
    ],
)
def test_a_folder_that_does_not_load_ends_every_command(
    tmp_path: Path, change: Callable[[Path], None], words: str
) -> None:
    """By the loader's own words, and by them alone: the parts it holds are not told of as unknown on top."""
    path, case = machine(tmp_path)
    change(path.parent)
    root, away = path.parent.resolve(), (tmp_path / "away").resolve()
    words = words.format(root=root, folder=path.parent / "parts", away=away)
    errors = validate_design_file(path)
    assert any(words in error for error in errors), errors
    assert all(error.startswith(f"{path}: catalog: ") for error in errors), errors
    assert not any("unknown catalog part" in error for error in errors)
    for command in ("validate", "run", "suite", "channels"):
        argv: list[object] = [command, path]
        if command in ("run", "suite"):
            argv = [command, case, "--design", path, "--out", tmp_path / "runs"]
        if command == "suite":
            argv[1] = case.parent
        code, out, err = _call(*argv)
        assert code != EXIT_PASS, command
        assert words in out + err, command
    assert not (tmp_path / "runs" / "L2-seed1.h5").exists()


@pytest.mark.req("DES-060")
@pytest.mark.parametrize(
    ("name", "other"), [("extra.yml", "extra.yaml"), ("my extra.YAML", "my extra.yaml"), ("a.b.Yml", "a.b.yaml")]
)
def test_a_file_that_only_looks_like_a_catalog_file_is_refused_with_the_name_to_give_it(
    tmp_path: Path, name: str, other: str
) -> None:
    """A broken one beside a good file passed without a word. Any other file, and a folder of such a name, is let be."""
    path, _ = machine(tmp_path)
    folder = path.parent / "parts"
    (folder / "notes.txt").write_text("types: [", encoding="utf-8")
    (folder / "old.yml").mkdir()
    assert validate_design_file(path) == []
    (folder / name).write_text("types: [", encoding="utf-8")
    said = f"catalog: 'parts': {name!r} would not be read: rename it {other!r}, or take it out of the folder"
    assert validate_design_file(path) == [f"{path}: {said}"]
    (folder / PARTS.split("/")[1]).unlink()
    assert validate_design_file(path) == [f"{path}: {said}"]


def _gantry(folder: Path, edit: Callable[[dict[str, Any]], None], catalog: bool) -> list[str]:
    """The errors of the shipped gantry with this edit, with a catalog folder of its own or without."""
    folder.mkdir()
    text = (ROOT / "designs" / "gantry" / "design.yaml").read_text(encoding="utf-8")
    data = json.loads(json.dumps(yaml_loader().load(text)))
    edit(data)
    if catalog:
        data["catalog"] = "parts"
        _parts(folder)
    (folder / "design.yaml").write_text(json.dumps(data), encoding="utf-8")
    return validate_design_file(folder / "design.yaml")


def _bearing(data: dict[str, Any]) -> None:
    joint = next(item for item in data["joints"] if len(item.get("bearings", [])) > 0)
    joint["bearings"][0]["part"] = "mine"


@pytest.mark.req("DES-060", "DES-016")
@pytest.mark.parametrize(
    ("edit", "words"),
    [
        (lambda data: data["components"][0].update(part="mine"), "components[0].part: unknown catalog part 'mine'"),
        (lambda data: data["components"][0].update(type="mine"), "components[0].type: unknown component type 'mine'"),
        (lambda data: data["ropes"][0].update(part="mine"), "ropes[0].part: unknown catalog part 'mine'"),
        (_bearing, ".part: unknown catalog part 'mine'"),
        (
            lambda data: data["bodies"][0].update(catalog_part={"type": "mine", "part": "mine"}),
            "bodies[0].catalog_part.type: unknown component type 'mine'",
        ),
        (
            lambda data: data["bodies"][0].update(catalog_part={"type": "flexible_beam", "part": "mine"}),
            "bodies[0].catalog_part.part: unknown catalog part 'mine'",
        ),
    ],
)
def test_an_unknown_part_is_told_where_ones_own_are_named(
    tmp_path: Path, edit: Callable[[dict[str, Any]], None], words: str
) -> None:
    """In a design that names no folder; one that does has said where."""
    without = [line for line in _gantry(tmp_path / "without", edit, False) if words in line]
    assert len(without) == 1
    assert without[0].endswith(f"{words} (your own parts and types: `catalog: <folder>`, DES-060)")
    (line,) = [line for line in _gantry(tmp_path / "with", edit, True) if words in line]
    assert line.endswith(words)


@pytest.mark.req("DES-060")
@pytest.mark.parametrize("value", [".", "..", "../parts", "/parts", "C:/parts", "parts\\mine", ""])
def test_the_field_is_a_folder_below_the_designs(tmp_path: Path, value: str) -> None:
    path, _ = machine(tmp_path)
    data = json.loads(path.read_text(encoding="utf-8"))
    path.write_text(json.dumps({**data, "catalog": value}), encoding="utf-8")
    errors = validate_design_file(path)
    assert len(errors) == 1
    assert errors[0].startswith(f"{path}: catalog: ")


@pytest.mark.req("DES-060", "REC-030")
def test_a_file_that_changes_while_it_is_read_is_an_error(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path, _ = machine(tmp_path)
    joined = Registry.joined

    def edited(self: Registry, *arguments: Any, **named: Any) -> Registry:
        made = joined(self, *arguments, **named)
        _parts(path.parent, SHIPPED)
        return made

    monkeypatch.setattr(Registry, "joined", edited)
    with pytest.raises(DesignError, match=r"catalog: 'parts': the files in .* changed while they were read: run again"):
        load_design(path)


# ===== Every way to run it ==============================================


class _Listener:
    def __init__(self) -> None:
        self.batches: list[Batch] = []

    def progress(self, t: float) -> None:
        pass

    def batch(self, batch: Batch) -> None:
        self.batches.append(batch)

    def failed(self, message: str) -> None:
        raise AssertionError(message)


@pytest.mark.req("DES-060", "REC-030", "INT-039", "FAC-006")
def test_every_way_to_run_it_takes_the_users_values_and_makes_one_recording(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    made = [_run(design, case, tmp_path / "run")]
    code, said, err = _call("suite", case.parent, "--design", design, "--out", tmp_path / "suite")
    assert (code, err) == (EXIT_PASS, ""), said
    made.append(tmp_path / "suite" / "L2-seed1.h5")
    listener = _Listener()
    watched = [Subscription(("joint:lever_joint.position",), 0.0, 0.5, 50)]
    live = Facade(default_services()).run_case(
        case, design, out_dir=tmp_path / "live", listener=listener, subscriptions=watched
    )
    assert live.error is None
    assert len(listener.batches) > 0
    made.append(tmp_path / "live" / "L2-seed1.h5")
    for name, given in (("hand", None), ("shipped", default_registry())):
        services = core_services(tmp_path, given)
        archiver: Any = services.archiver
        services = replace(services, archiver=archiver.for_run(tmp_path, [case]))
        done = run_case(case, services, None, tmp_path / name)
        assert done.score.error is None
        made.append(tmp_path / name / "L2-seed1.h5")
    for archive in made:
        by_hand(archive, OWN)
        assert archives_identical(made[0], archive).identical, archive


@pytest.mark.req("DES-060", "INT-039")
def test_the_shipped_parts_of_the_same_machine_give_the_shipped_values(tmp_path: Path) -> None:
    """The other side of `by_hand`: it tells the two machines apart by each of the three values."""
    archive = _run(*machine(tmp_path, own=False), tmp_path / "runs")
    by_hand(archive, SHIPPED)
    for name in SHIPPED:
        with pytest.raises(AssertionError):
            by_hand(archive, {**SHIPPED, name: OWN[name]})


def _own_parts(path: Path) -> list[str]:
    """Every part the design at `path` names restated under a user's name in a file beside it; the parts' names."""
    data = json.loads(json.dumps(yaml_loader().load(path.read_text(encoding="utf-8"))))
    named = [item for item in [*data["components"], *data.get("ropes", [])] if item.get("part") is not None]
    parts = sorted({item["part"] for item in named})
    write(path.parent / PARTS, [], [user_part(part) for part in parts])
    for item in named:
        item["part"] = f"user_{item['part']}"
    path.write_text(json.dumps({**data, "catalog": "parts"}), encoding="utf-8")
    return parts


def _arm_both(case: Path, tmp_path: Path) -> None:
    before = _snapshot()
    own = _own_arm(tmp_path)
    assert len(_own_parts(own)) > 5
    found = []
    for name, extra in (("shipped", []), ("own", ["--design", own])):
        code, out, err = _call("run", case, "--out", tmp_path / name, *extra)
        assert (code, err) == (EXIT_PASS, ""), out
        (archive,) = (tmp_path / name).glob("*.h5")
        found.append(numbers(archive))
        with RunArchive(archive) as run:
            assert (PARTS in dict(run.identity.design_folder)) == (name == "own")
    shipped, ours = found
    assert _snapshot() == before
    assert len(shipped) > 10
    assert ours.keys() == shipped.keys()
    assert [name for name in shipped if ours[name] != shipped[name]] == []


@pytest.mark.req("DES-060", "DES-059")
def test_the_arm_with_every_part_restated_beside_it_records_the_same_bit_for_bit(tmp_path: Path) -> None:
    _arm_both(ROOT / "test_cases" / "arm" / "A2.yaml", tmp_path)


@pytest.mark.renode
@pytest.mark.req("DES-060", "DES-059", "CTL-008")
def test_the_arm_with_every_part_restated_beside_it_records_the_same_on_the_chip(tmp_path: Path) -> None:
    require_cross_compiler()
    text = (ROOT / "test_cases" / "arm" / "A2.yaml").read_text(encoding="utf-8")
    text = _changed("controller_mode: native", "controller_mode: emulated")(text[: text.index("criteria:\n")])
    text = _changed("  at: 13 s\n  max_duration: 13 s\n", "  at: 0.3 s\n  max_duration: 0.3 s\n")(text)
    text += (
        "criteria:\n  - {name: homing, check: value, quantity: 'joint:shoulder.position', statistic: final, "
        "comparison: at_most, limit: 10 rad}\n"
    )
    case = tmp_path / "A2.yaml"
    case.write_text(text, encoding="utf-8")
    _arm_both(case, tmp_path)


# ===== What else reads a design =========================================


@pytest.mark.req("DES-060", "FAC-010")
def test_validate_and_the_list_of_designs_know_the_users_parts(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    facade = Facade(default_services())
    kinds = {}
    for item in facade.validate(tmp_path / "lever", design).files:
        assert item.errors == [], item.path
        kinds[Path(item.path).name] = item.kind
    assert kinds == {"design.yaml": "design", "integrity.yaml": "integrity", "mine.yaml": "catalog"}
    assert [item.errors for item in facade.validate(case, design).files] == [[]]
    (listed,) = facade.list_designs(tmp_path).designs
    assert listed.name == "lever"
    assert "errors" not in listed.model_dump() or listed.model_dump()["errors"] == []


def _wrong_unit(folder: Path) -> None:
    write(folder / PARTS, [], [user_part(MOTOR, rotor_inertia="1 furlong")])


def _out_of_bounds(folder: Path) -> None:
    write(folder / PARTS, [], [user_part(GEAR, efficiency="1.5")])


def _empty(folder: Path) -> None:
    (folder / PARTS).write_text("", encoding="utf-8")


def _no_types(folder: Path) -> None:
    (folder / PARTS).write_text("parts: []\n", encoding="utf-8")


def _told(*paths: Path, design: Path | None = None) -> list[str]:
    """The lines of `mechsim validate` on these paths about what is wrong."""
    argv: list[object] = ["validate", *paths]
    if design is not None:
        argv += ["--design", design]
    code, _, err = _call(*argv)
    assert code != EXIT_PASS
    return err.splitlines()


@pytest.mark.req("DES-060", "FAC-010")
@pytest.mark.parametrize("change", [_shipped_name, _broken, _wrong_unit, _out_of_bounds, _empty, _no_types])
def test_what_is_wrong_with_a_parts_file_is_told_in_its_entry_alone(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, change: Callable[[Path], None]
) -> None:
    """For a folder and for paths given one by one, in any order and spelling: the file's own lines once and whole, and
    one line for each of the others, which begins with its own path. The design alone says all of it itself."""
    design, case = machine(tmp_path)
    change(design.parent)
    parts, integrity = design.parent / PARTS, design.parent / "integrity.yaml"
    own = _told(parts)
    assert own[0].startswith(f"{parts}: ") or own[0].startswith("duplicate ")
    says = "does not load, as said of the file itself"
    cut = {
        case: f"{case}: design: {design} {says}",
        design: f"{design}: catalog: {parts} {says}",
        integrity: f"{integrity}: {design}: catalog: {parts} {says}",
    }
    assert _told(tmp_path, design=design) == [*cut.values(), *own]
    assert _told(design, case, parts, design=design) == [cut[design], cut[case], *own]
    assert _told(parts, integrity) == [*own, cut[integrity]]
    alone = _told(design)
    assert [line.removeprefix(f"{design}: catalog: ") for line in alone] == own
    whole = f"{case}: design: the design does not load: {design}: catalog: "
    assert _told(case, parts, design=design) == [f"{whole}{parts} {says}", *own]
    assert _told(case, design=design)[0] == f"{whole}{own[0]}"
    monkeypatch.chdir(design.parent)
    assert _told(Path("design.yaml"), parts) == [f"design.yaml: catalog: {parts} {says}", *own]


@pytest.mark.req("FAC-010", "DES-058")
def test_what_a_run_refuses_of_a_design_is_told_in_its_entry_and_not_again_in_its_cases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A design that loads and that no case can run: its lines once, for its file, and for each case the file's name.
    A case alone tells them all, a line its own value causes stays with it, and so does everything of a design file
    that the command does not name."""
    design, case = machine(tmp_path)
    second = case.with_name("L3.yaml")
    second.write_text(case.read_text(encoding="utf-8").replace('"L2"', '"L3"'), encoding="utf-8")
    data = json.loads(design.read_text(encoding="utf-8"))
    data["firmware"] = {**data.get("firmware", {}), "path": "no_such_tree"}
    data["firmware"].pop("state_codes", None)
    design.write_text(json.dumps(data), encoding="utf-8")
    own = _told(design)
    assert len(own) >= 2
    lines = [line.removeprefix(f"{design}: ") for line in own]
    name = data["name"]
    assert _told(case, design=design) == [f"{case}: design '{name}': {line}" for line in lines]
    says = f"design: {design} is refused by a run, as said of the file itself"
    assert _told(case, design, second, design=design) == [f"{case}: {says}", *own, f"{second}: {says}"]
    monkeypatch.chdir(design.parent)
    brief = "design: design.yaml is refused by a run, as said of the file itself"
    assert _told(case, Path("design.yaml"), design=design)[0] == f"{case}: {brief}"
    entries: list[Entry] = [
        (design, "design", own),
        (
            case,
            "case",
            [f"{case}: design '{name}': {lines[0]}", f"{case}: design '{name}': another", f"{case}: end: x"],
        ),
        (second, "case", [f"{second}: design 'else': {lines[0]}"]),
    ]
    assert told_once(entries, [design.parent])[1:] == [
        [f"{case}: {says}", f"{case}: design '{name}': another", f"{case}: end: x"],
        [f"{second}: design 'else': {lines[0]}"],
    ]


@pytest.mark.req("FAC-010")
def test_what_is_wrong_with_a_design_is_told_in_its_entry_and_not_again_in_its_cases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """In any order, spelling and number of cases, for a design's own two errors and for one that is no YAML; what else
    is wrong with the case stays, a case alone tells all, and a design file that is not known for one is not said to
    tell what it does not."""
    design, case = machine(tmp_path)
    good = design.read_text(encoding="utf-8")
    second = case.with_name("other.yaml")
    second.write_text(case.read_text(encoding="utf-8"), encoding="utf-8")
    data = json.loads(good)
    design.write_text(json.dumps({**data, "colour": 1, "status": "done"}), encoding="utf-8")
    own = _told(design)
    assert len(own) == 2
    head = "design: the design does not load: "
    assert _told(case, design=design) == [f"{case}: {head}{own[0]}", own[1]]
    facade = Facade(default_services())
    (alone,) = facade.validate(case, design).files
    assert alone.errors == [f"{case}: {head}{own[0]}", own[1]]
    (listed,) = facade.list_designs(tmp_path).designs
    assert listed.errors == own
    for item in facade.validate(tmp_path, design).files:
        assert not any("\n" in line for line in item.errors), item.path
    says = f"design: {design} does not load, as said of the file itself"
    name = f"{second}: id: file name {second.name!r} must be "
    told = _told(case, design, second, design=design)
    assert told[:3] == [f"{case}: {says}", *own]
    assert told[3].startswith(name)
    assert told[4:] == [f"{second}: {says}"]
    monkeypatch.chdir(design.parent)
    brief = "design: design.yaml does not load, as said of the file itself"
    assert _told(case, Path("design.yaml"), design=design)[0] == f"{case}: {brief}"
    design.write_text(good + "}", encoding="utf-8")
    assert _told(case, design, design=design)[0] == f"{case}: {says}"
    del data["joints"]
    design.write_text(json.dumps(data), encoding="utf-8")
    assert f"{case}: {head}{design}: joints: Field required" in _told(case, design, design=design)


@pytest.mark.req("DES-060", "FAC-010")
def test_another_error_beside_a_wrong_parts_file_stays(tmp_path: Path) -> None:
    """Two files of the folder, each with an error of its own, and one of the design's that is not the folder's."""
    design, _ = machine(tmp_path)
    _wrong_unit(design.parent)
    second = design.parent / "parts" / "other.yaml"
    write(second, [], [{**user_part(GEAR, efficiency="1.5"), "name": "other_gear"}])
    data = json.loads(design.read_text(encoding="utf-8"))
    design.write_text(json.dumps({**data, "materials": {"overrides": "none.yaml"}}), encoding="utf-8")
    ((only,),) = [[line for line in validate_design_file(design) if ": materials.overrides: " in line]]
    told = _told(design.parent)
    parts = design.parent / PARTS
    assert only in told
    assert f"{design}: catalog: {parts} does not load, as said of the file itself" in told
    for file, words in ((parts, "'1 furlong' has dimension"), (second, "value 1.5 above maximum")):
        assert sum(words in line for line in told) == 1, told
        assert sum(line.startswith(f"{file}: ") for line in told) == 1
    entries = {Path(item.path).name: item.errors for item in Facade(default_services()).validate(design.parent).files}
    assert "'1 furlong' has dimension" in "\n".join(entries["mine.yaml"])
    assert "value 1.5 above maximum" in "\n".join(entries["other.yaml"])


@pytest.mark.req("DES-060", "INT-034")
def test_the_fea_import_takes_a_beam_of_the_users(tmp_path: Path) -> None:
    path = tmp_path / "design.yaml"
    text = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    supply = "components:\n  - {name: supply, type: power_supply, part: psu_24v_10a_generic}\n"
    path.write_text(text + supply, encoding="utf-8")
    _own_parts(path)
    assert import_results(_result(tmp_path, _closed_form_member()), path) == ("bar",)
    assert load_design(path).catalog == "parts"


@pytest.mark.req("DES-060")
def test_a_file_beside_a_design_is_read_with_the_designs_parts(tmp_path: Path) -> None:
    """An integrity file and a STEP import, which have the folder and not the design."""
    design, _ = machine(tmp_path)
    assert _part(f"user_{MOTOR}", design.parent, None) == ("stepper_behavioral", f"user_{MOTOR}")
    with pytest.raises(StepError, match=f"user_{MOTOR}"):
        _part(f"user_{MOTOR}", tmp_path, None)
    assert catalog_beside(tmp_path) is default_registry()
    _broken(design.parent)
    with pytest.raises(StepError, match=r"design\.yaml: catalog: "):
        _part(f"user_{MOTOR}", design.parent, None)


@pytest.mark.req("DES-060")
@pytest.mark.parametrize(
    ("text", "words"),
    [
        ("catalog: [", "YAML parse error: "),
        ("- catalog\n", "not a design file: it states no fields"),
        ("", "not a design file: it states no fields"),
        ("catalog: ../lever/parts\n", "catalog: "),
        ("catalog: .\n", "catalog: path '.' is the design file's own folder: "),
        ("catalog: 3\n", "catalog: "),
    ],
)
def test_a_design_file_that_cannot_say_its_catalog_is_the_error(tmp_path: Path, text: str, words: str) -> None:
    """What stands beside it is not read with the shipped catalog alone instead: that said `no fastener grade '9.9'`."""
    design, _ = machine(tmp_path)
    integrity = design.parent / "integrity.yaml"
    design.write_text(text, encoding="utf-8")
    with pytest.raises(DesignError) as raised:
        catalog_beside(design.parent)
    assert str(raised.value).startswith(f"{design}: {words}")
    told = _told(integrity)
    assert told[0].startswith(f"{integrity}: {design}: {words}")
    assert "9.9" not in "".join(told)
    with pytest.raises(StepError, match="design"):
        _part(MOTOR, design.parent, None)


@pytest.mark.req("DES-060")
def test_a_design_file_that_cannot_be_opened_is_not_told_as_a_parse_error(tmp_path: Path) -> None:
    (tmp_path / "design.yaml").mkdir()
    with pytest.raises(DesignError) as raised:
        catalog_beside(tmp_path)
    assert str(raised.value).startswith(f"{tmp_path / 'design.yaml'}: cannot be read: ")


@pytest.mark.req("DES-060")
@pytest.mark.parametrize("text", [None, "name: lever\n", "catalog: null\n"])
def test_a_file_beside_no_design_or_one_without_the_field_reads_what_it_is_given(
    tmp_path: Path, text: str | None
) -> None:
    if text is not None:
        (tmp_path / "design.yaml").write_text(text, encoding="utf-8")
    other = load_registry(CATALOG_DIR)
    assert catalog_beside(tmp_path) is default_registry()
    assert catalog_beside(tmp_path, other) is other


# ===== The archive ======================================================


def _files(design: Path) -> tuple[tuple[str, bytes], ...]:
    names = ("firmware/channels.h", "firmware/lever.c", "integrity.yaml", PARTS)
    return tuple((name, (design.parent / name).read_bytes()) for name in names)


def _shown(archive: Path) -> dict[str, str]:
    """What the replay of an archive shows, its export included; a refusal by its words."""
    facade = Facade(default_services())
    run = facade.replay_open(archive).run_id
    calls: dict[str, Callable[[], Any]] = {
        "geometry": lambda: facade.geometry(run),
        "events": lambda: facade.events(run),
        "timeline": lambda: facade.timeline(run),
        "body": lambda: facade.probe(run, "body", "lever"),
        "joint": lambda: facade.probe(run, "joint", "motor_spin"),
        "signal": lambda: facade.probe(run, "signal", "lever_driver.enable"),
        "pin": lambda: facade.probe(run, "pin", "lever_driver.dir"),
        "stress": lambda: facade.member_stress(run),
        "integrity": lambda: facade.integrity_results(run),
        "csv": lambda: facade.load_case(run, "csv"),
        "json": lambda: facade.load_case(run, "json"),
    }
    shown = {}
    for name, call in calls.items():
        try:
            shown[name] = call().model_dump_json()
        except FacadeError as error:
            shown[name] = f"refused: {error}"
    return shown


@pytest.mark.req("REC-030", "REC-024", "VIE-015")
def test_an_archive_shows_the_same_whatever_becomes_of_the_users_files(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    archive = _run(design, case, tmp_path / "runs")
    files, before = _files(design), _shown(archive)
    for name in ("geometry", "body", "joint", "signal", "pin", "timeline"):
        assert not before[name].startswith("refused"), before[name]
    _broken(design.parent)
    assert _shown(archive) == before
    shutil.rmtree(design.parent)
    assert _shown(archive) == before
    with RunArchive(archive) as run:
        assert run.identity.design_folder == files


@pytest.mark.req("REC-030", "DES-060")
def test_a_file_edited_between_two_runs_is_the_second_runs(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    archives = [_run(design, case, tmp_path / "one")]
    held = [_files(design)]
    kept = archives[0].read_bytes()
    edited = {"inertia": 27e-6, "ratio": 10.0, "capacity": 3.0}
    _parts(design.parent, edited)
    archives.append(_run(design, case, tmp_path / "two"))
    held.append(_files(design))
    assert held[0] != held[1]
    for archive, values, files in zip(archives, (OWN, edited), held, strict=True):
        by_hand(archive, values)
        with RunArchive(archive) as run:
            assert run.identity.design_folder == files
    assert archives[0].read_bytes() == kept
    assert not archives_identical(*archives).identical


@pytest.mark.req("REC-030")
def test_the_archives_own_files_in_a_new_folder_give_the_same_recording(tmp_path: Path) -> None:
    """For a design with every kind of file: `test_design_files.py`."""
    archive = _run(*machine(tmp_path, integrity=False), tmp_path / "runs")
    home = tmp_path / "again" / "lever"
    home.mkdir(parents=True)
    with RunArchive(archive) as run:
        for name, content in (("design.yaml", run.identity.design_file), *run.identity.design_folder):
            (home / name).parent.mkdir(parents=True, exist_ok=True)
            (home / name).write_bytes(content)
        (tmp_path / "again" / "L2.yaml").write_bytes(run.identity.test_case_file)
    shutil.rmtree(tmp_path / "lever")
    again = _run(home / "design.yaml", tmp_path / "again" / "L2.yaml", tmp_path / "again" / "runs")
    assert archives_identical(archive, again).identical


@pytest.mark.req("REC-030", "TST-045")
def test_a_file_edited_while_the_run_goes_is_archived_as_it_ran(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    files, shown, ran = _files(design), design.read_bytes(), case.read_bytes()
    built = [item for item in files if item[0] != "integrity.yaml"]

    class Edited(CoreDriver):
        def run(self, end: Any) -> Any:
            report = super().run(end)
            case.write_bytes(ran + b"\n")
            for name, content in (("design.yaml", shown), *built):
                (design.parent / name).write_bytes(content + b"\n")
            return report

    services = core_services(tmp_path)
    done = run_case(case, replace(services, driver=lambda: Edited(designs_root=tmp_path)), None, tmp_path / "runs")
    assert done.score.error is None
    with RunArchive(tmp_path / "runs" / "L2-seed1.h5") as run:
        assert run.identity.design_folder == files
        assert run.identity.design_file == shown
        assert run.identity.design_source_hash == blob_hash_of(shown) != blob_hash(design)
        assert run.identity.test_case_file == ran
        assert run.identity.test_case_hash == blob_hash_of(ran) != blob_hash(case)
    by_hand(tmp_path / "runs" / "L2-seed1.h5", OWN)


@pytest.mark.req("REC-030", "TST-045")
def test_firmware_edited_while_it_is_built_ends_the_run(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    design, case = machine(tmp_path)
    make = core_wiring.core.build_host_firmware

    def edited(request: Any) -> Any:
        made = make(request)
        with (tmp_path / SOURCE).open("a", encoding="utf-8") as file:
            file.write("/* later */\n")
        return made

    monkeypatch.setattr(core_wiring.core, "build_host_firmware", edited)
    code, out, err = _call("run", case, "--design", design, "--out", tmp_path / "runs")
    assert code == EXIT_ERROR
    assert "firmware load failed: its files changed while they were built: run again" in out + err
    assert not (tmp_path / "runs" / "L2-seed1.h5").exists()


def _built_again(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, case: Path, design: Path, chip: bool) -> None:
    """A run after whose controller is loaded the folder is edited, to turn the other way, and built again in its place,
    as another process may: it is the run of the files as they were, and its archive holds those."""
    files = _files(design)
    party = core_wiring.controller_party

    def then_built(build: Any, rate: Any, *others: Any) -> Any:
        made = party(build, rate, *others)
        text = (tmp_path / SOURCE).read_text(encoding="utf-8")
        (tmp_path / SOURCE).write_text(BACKWARDS(text), encoding="utf-8", newline="\n")
        if chip:
            core_wiring._target_image(build, int(rate))
        else:
            core_wiring.power_on_state(build, rate, core_wiring.work_directory())
        return made

    monkeypatch.setattr(core_driver, "controller_party", then_built)
    archive = _run(design, case, tmp_path / "runs")
    assert _files(design) != files
    with RunArchive(archive) as run:
        assert run.identity.design_folder == files
    with h5py.File(archive, "r") as h5:
        names = list(h5["physics/joint_positions"].attrs["names"])
        assert h5["physics/joint_positions"][-1, names.index("lever_joint")] > 0.0


@pytest.mark.req("REC-030", "TST-045")
def test_firmware_built_again_by_another_after_the_load_is_not_the_runs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    design, case = machine(tmp_path)
    _built_again(tmp_path, monkeypatch, case, design, chip=False)


@pytest.mark.req("TST-045")
def test_a_runs_copy_of_its_firmware_that_was_cut_is_made_again(tmp_path: Path) -> None:
    design, case = machine(tmp_path)
    first = _run(design, case, tmp_path / "first")
    kept = sorted((core_wiring.work_directory() / "kept").glob("*/*"))
    assert len(kept) > 0
    for path in kept:
        path.write_bytes(path.read_bytes()[:1000])
    assert archives_identical(first, _run(design, case, tmp_path / "second")).identical


@pytest.mark.renode
@pytest.mark.req("REC-030", "TST-045", "CTL-008")
def test_a_chips_image_built_again_by_another_after_the_load_is_not_the_runs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    require_cross_compiler()
    design, case = machine(tmp_path)
    data = json.loads(case.read_text(encoding="utf-8"))
    data |= {"controller_mode": "emulated", "end": {"at": "0.1 s", "max_duration": "0.1 s"}}
    data["criteria"][0]["limit"] = "-10 rad"
    case.write_text(json.dumps(data), encoding="utf-8")
    _built_again(tmp_path, monkeypatch, case, design, chip=True)


@pytest.mark.req("REC-030")
def test_a_file_read_for_both_uses_must_be_the_same(tmp_path: Path) -> None:
    design = load_design(machine(tmp_path)[0])
    ((name, content),) = design_catalog_files(design)
    same: Any = SimpleNamespace(firmware_files=((name, content), ("firmware/a.c", b"a")))
    assert _design_folder(design, same, {}) == (("firmware/a.c", b"a"), (name, content))
    named = {"cad/a.step": b"s", "firmware/a.c": b"a"}
    assert _design_folder(design, same, named) == (("cad/a.step", b"s"), ("firmware/a.c", b"a"), (name, content))
    with pytest.raises(RunnerError, match=r"^firmware/a\.c: changed between"):
        _design_folder(design, same, {"firmware/a.c": b"b"})
    other: Any = SimpleNamespace(firmware_files=((name, content + b"#"),))
    with pytest.raises(RunnerError, match=f"^{PARTS}: changed between"):
        _design_folder(design, other, {})


@pytest.mark.req("REC-030")
def test_the_group_is_there_for_a_design_with_files_of_its_own_alone(tmp_path: Path) -> None:
    """And no entry of it holds a path or a name of the machine it ran on."""
    design, case = machine(tmp_path)
    archive = _run(design, case, tmp_path / "runs")
    with h5py.File(archive, "r") as h5:
        assert sorted(h5["inputs"]) == ["design_file", "design_folder", "test_case_file"]
        said: list[str] = []

        def visit(name: str, item: Any) -> None:
            said.extend([name, *(f"{key}={value!r}" for key, value in item.attrs.items())])
            if isinstance(item, h5py.Dataset) and item.dtype.kind in "OSu":
                said.append(repr(item[()].tobytes()))

        h5["inputs/design_folder"].visititems(visit)
        visit("", h5["inputs/design_folder"])
    assert not any(str(tmp_path) in text or Path.home().name in text for text in said if text != "")
    code, out, err = _call("run", ROOT / "test_cases" / "pendulum" / "P1_period.yaml", "--out", tmp_path / "shipped")
    assert (code, err) == (EXIT_PASS, ""), out
    (shipped,) = (tmp_path / "shipped").glob("*.h5")
    with h5py.File(shipped, "r") as h5:
        assert sorted(h5["inputs"]) == ["design_file", "test_case_file"]
    with RunArchive(shipped) as run:
        assert run.identity.design_folder == ()


@pytest.mark.req("REC-030")
@pytest.mark.parametrize(
    "names",
    [
        *(["../a"], ["/a"], ["a//b"], ["a/./b"], ["a\\b"], [""], ["."], ["b", "a"], ["a", "a"], ["a\0b"]),
        *(["C:x"], ["D:/x"], ["x:stream"], ["a/x.yaml:stream"]),
    ],
)
def test_the_archive_takes_paths_below_the_folder_alone(tmp_path: Path, names: list[str]) -> None:
    """Below it on every system: Windows takes what is before a colon for a drive, and after it for a file's stream."""
    archive = _run(*machine(tmp_path, own=False, integrity=False), tmp_path / "runs")
    with RunArchive(archive) as run:
        identity = run.identity
    assert replace(identity, design_folder=(("a/b c.h", b""),)).design_folder == (("a/b c.h", b""),)
    with pytest.raises(RecordError):
        replace(identity, design_folder=tuple((name, b"") for name in names))
