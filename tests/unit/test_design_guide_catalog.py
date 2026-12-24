"""The section "Parts and types of your own" of `designs/GUIDE.md` taken at its word (LIB-007, LIB-008, DES-058): its
two catalog files, as the page prints them, checked by the command it gives and run in the page's own lever, which names
their folder as the page says (DES-060)."""

from __future__ import annotations

import io
import re
import shutil
from dataclasses import replace
from pathlib import Path
from typing import cast, get_args

import pytest
from ruamel.yaml import YAML

from mechsim.builder.result import BuildResult as CoreBuild
from mechsim.cli import EXIT_FAIL, EXIT_PASS, main
from mechsim.design.schema import Design, load_design
from mechsim.library.registry import FORMS
from mechsim.library.schema import SenseField, SenseTarget, TransmissionForm
from mechsim.physics.neutral import GearPair, PhysicsModel
from mechsim.record.reader import DriverError
from mechsim.scoring.score import CaseScore
from mechsim.testing.core_driver import core_builder, core_services
from mechsim.testing.driver import Builder, BuildResult
from mechsim.testing.runner import run_case
from tests.unit.test_design_guide import CASE, DESIGN, FENCED, GUIDE, machine

__all__ = ["machine"]

SECTION = GUIDE.split("## Parts and types of your own")[1].split("\n## ")[0]
BLOCKS = [text for kind, text in FENCED.findall(SECTION) if kind == "yaml"]


@pytest.fixture
def folder(tmp_path: Path) -> Path:
    catalog = tmp_path / "catalog"
    catalog.mkdir()
    for name, text in zip(("motors.yaml", "gears.yaml"), BLOCKS, strict=True):
        (catalog / name).write_text(text, encoding="utf-8")
    return catalog


def _written(machine: Path, folder: Path, kinds: dict[str, tuple[str, str]]) -> Path:
    """A designs folder with the page's lever, its firmware and the page's catalog files beside it, these components of
    these types and parts."""
    design = YAML(typ="safe").load((machine / DESIGN).read_text(encoding="utf-8"))
    for item in design["components"]:
        if item["name"] in kinds:
            item["type"], item["part"] = kinds[item["name"]]
    (named,) = re.findall(r"A top-level line of `design.yaml` names it, `catalog: (\w+)`", SECTION)
    assert f"`lever/{named}/`" in SECTION
    design["catalog"] = named
    home = folder.parent / f"designs{len(kinds)}"
    shutil.copytree(folder, home / "lever" / named)
    shutil.copytree(machine / "lever" / "firmware", home / "lever" / "firmware")
    with (home / "lever" / "design.yaml").open("w", encoding="utf-8") as handle:
        YAML(typ="safe").dump(design, handle)
    return home


def _lever(machine: Path, folder: Path, kinds: dict[str, tuple[str, str]]) -> Design:
    path = _written(machine, folder, kinds) / "lever" / "design.yaml"
    return load_design(path)


def _run(machine: Path, folder: Path, kinds: dict[str, tuple[str, str]]) -> tuple[CaseScore, PhysicsModel]:
    """The lever's case with these components: its score and the model it ran."""
    services = core_services(_written(machine, folder, kinds))
    models: list[PhysicsModel | None] = []

    def build(loaded: Design, adapter: str = "native") -> BuildResult:
        built = services.builder(loaded, adapter)
        models.append(cast(CoreBuild, built).physics)
        return built

    score = run_case(machine / CASE, replace(services, builder=cast(Builder, build)), None, None).score
    assert models[-1] is not None
    return score, models[-1]


@pytest.mark.req("LIB-007", "LIB-008", "DES-058")
def test_the_guides_files_are_valid_by_the_command_it_gives(folder: Path) -> None:
    assert "`uv run mechsim validate <file>`" in SECTION
    for path in sorted(folder.iterdir()):
        out, err = io.StringIO(), io.StringIO()
        assert main(["validate", str(path)], None, out, err) == EXIT_PASS, out.getvalue() + err.getvalue()
    path = folder / "gears.yaml"
    path.write_text(path.read_text(encoding="utf-8").replace("stiffness: 1500 N*m/rad", "backlash: 0 rad"), "utf-8")
    out, err = io.StringIO(), io.StringIO()
    assert main(["validate", str(path)], None, out, err) == EXIT_FAIL
    assert "stiffness" in out.getvalue() + err.getvalue()


@pytest.mark.req("LIB-007", "LIB-008")
def test_the_guides_part_and_type_run_in_the_guides_lever(machine: Path, folder: Path) -> None:
    """The motor alone, then the gearbox too: each passes the page's case, on the values the page gives."""
    (name,) = re.findall(r"`type: stepper_behavioral`, `part: (\w+)`", SECTION)
    motor = {"lever_motor": ("stepper_behavioral", name)}
    both = {**motor, "lever_gear": ("planetary_gearbox", "planetary_20to1")}
    for kinds, efficiency, stiffness in ((motor, 0.9, 2000.0), (both, 0.8, 1500.0)):
        score, model = _run(machine, folder, kinds)
        assert score.error is None, score.error
        assert score.status == "pass"
        (gear,) = model.transmissions
        assert isinstance(gear, GearPair)
        assert (gear.ratio, gear.efficiency, gear.stiffness) == (20.0, efficiency, stiffness)


@pytest.mark.req("LIB-007", "LIB-008", "DES-060", "FAC-010")
def test_the_guides_part_and_type_run_from_the_command_line(machine: Path, folder: Path) -> None:
    """Every command the page gives, on a lever whose motor and gearbox are the page's own."""
    both = {"lever_motor": ("stepper_behavioral", "my_nema17"), "lever_gear": ("planetary_gearbox", "planetary_20to1")}
    home = _written(machine, folder, both)
    design, runs = home / "lever" / "design.yaml", home / "runs"
    for words in (
        ["channels", design],
        ["validate", home / "lever"],
        ["validate", machine / CASE, "--design", design],
        ["run", machine / CASE, "--design", design, "--out", runs],
        ["suite", machine / "lever" / "cases", "--design", design, "--out", runs],
    ):
        out, err = io.StringIO(), io.StringIO()
        code = main([str(word) for word in words], None, out, err)
        assert (code, err.getvalue()) == (EXIT_PASS, ""), out.getvalue()


@pytest.mark.req("LIB-008")
def test_a_transmissions_plugin_takes_the_word_the_guide_says(folder: Path) -> None:
    assert "it is a label no run reads: write the same word as under `transmission`" in " ".join(SECTION.split())
    path = folder / "gears.yaml"
    text = path.read_text(encoding="utf-8")
    assert "transmission: gear_pair\n    plugin: {cpp: gear_pair}\n" in text
    path.write_text(text.replace("{cpp: gear_pair}", "{cpp: brake}"), encoding="utf-8")
    out, err = io.StringIO(), io.StringIO()
    assert main(["validate", str(path)], None, out, err) == EXIT_FAIL
    said = "its 'plugin.cpp' names the C++ built-in 'brake': write 'gear_pair' there"
    assert said in " ".join((out.getvalue() + err.getvalue()).split())


@pytest.mark.req("LIB-008", "BLD-005", "BLD-045")
def test_a_self_locking_gear_is_refused_as_the_guide_says(machine: Path, folder: Path) -> None:
    assert "a gear, such as a worm, or a belt with `self_locking: true` is refused" in SECTION
    path = folder / "gears.yaml"
    path.write_text(path.read_text(encoding="utf-8").replace("default: false", "default: true"), encoding="utf-8")
    with pytest.raises(DriverError, match="part 'planetary_20to1' is self-locking, which a gear pair cannot be"):
        core_builder(
            _lever(machine, folder, {"lever_gear": ("planetary_gearbox", "planetary_20to1")}),
            "native",
        )


@pytest.mark.req("LIB-008", "DES-043")
def test_the_guide_names_every_word_a_declaration_takes() -> None:
    told = set(re.findall(r"`(\w+)`", SECTION[SECTION.index("Nothing goes by a type's name") :]))
    for words in (SenseTarget, SenseField, TransmissionForm):
        assert set(get_args(words)) <= told
    assert set(FORMS) <= told
    assert {"senses", "transmission", "targets", "required", "optional"} <= told
    assert "**`acts_on: joint`**" in SECTION
    assert "**`plugin.cpp`**" in SECTION
