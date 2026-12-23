"""The two first designs ship as data and build, run and score with the shipped library through the command line
(DES-025, DES-026). That no shipped code names them is INV-002's test (`tests/invariant/`); here the folders themselves
hold no code and every component is a shipped type."""

from __future__ import annotations

import io
import json
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.builder.build import build
from mechsim.cli import main
from mechsim.design.schema import Design, load_design, shipped_materials
from mechsim.library.registry import default_registry
from mechsim.record.archive import RunArchive
from mechsim.testing.runner import case_files
from mechsim.testing.schema import ROOT

DATA = (".yaml", ".md")


def command(*arguments: str) -> tuple[int, str]:
    out = io.StringIO()
    err = io.StringIO()
    return main(arguments, None, out, err), out.getvalue() + err.getvalue()


def not_data(*folders: Path) -> list[str]:
    files = [path for folder in folders for path in sorted(folder.rglob("*")) if path.is_file()]
    assert len(files) > 0
    return [path.as_posix() for path in files if path.suffix not in DATA]


def not_shipped(design: Design) -> list[str]:
    """The design's components whose type or part is not the shipped catalog's, or whose plugin is not the package's."""
    registry = default_registry()
    found: list[str] = []
    for component in design.components:
        if not registry.has_type(component.type) or not registry.has_part(component.part):
            found.append(f"{component.name}: {component.type} {component.part}")
            continue
        plugin = registry.component_type(component.type).plugin
        if plugin.python is not None and not plugin.python.startswith("mechsim."):
            found.append(f"{component.name}: {plugin.python}")
    return found


def flexible_links(design: Design) -> list[str]:
    model = build(design, default_registry(), shipped_materials()).physics
    assert model is not None
    assert len(model.bodies) == len(design.bodies)
    return [body.name for body in design.bodies if body.flexible is not None] + [
        member.name for member in model.lumped_members
    ]


@pytest.mark.req("DES-025")
def test_des_025(tmp_path: Path) -> None:
    """The gantry shall ship as `designs/gantry/` with its test cases under `test_cases/gantry/` and shall build, run
    and score with the library as shipped and no code outside those folders and `firmware/`. Every case of the folder
    builds (a dry run); G1 runs and scores. The scores of G2 to G16 are the ACC rows'."""
    folder = ROOT / "designs" / "gantry"
    design = load_design(folder / "design.yaml")
    assert not_data(folder, ROOT / "test_cases" / "gantry") == []
    assert len(design.components) > 0
    assert not_shipped(design) == []
    assert design.firmware is not None
    assert ROOT / str(design.firmware.path) == ROOT / "firmware"
    cases = case_files(ROOT / "test_cases" / "gantry")
    assert {f"G{number}" for number in range(1, 17)} <= {path.stem for path in cases}
    for path in cases:
        code, text = command("run", "--dry", str(path), "--out", str(tmp_path))
        assert code == 0, f"{path.name}: {text}"
        assert text.startswith("dry run "), text
    code, text = command("run", str(ROOT / "test_cases" / "gantry" / "G1.yaml"), "--out", str(tmp_path))
    assert code == 0, text
    assert "Case G1: PASS" in text
    (archive,) = tmp_path.glob("*.h5")
    with RunArchive(archive) as run:
        assert run.identity.design_name == "gantry"


@pytest.mark.req("DES-026")
def test_des_026(tmp_path: Path) -> None:
    """The pendulum shall ship as `designs/pendulum/` with a rigid link and shall build, run and score with the library
    as shipped and no design-specific code. Its whole test case folder runs and scores."""
    folder = ROOT / "designs" / "pendulum"
    design = load_design(folder / "design.yaml")
    assert not_data(folder, ROOT / "test_cases" / "pendulum") == []
    assert not_shipped(design) == []
    assert design.firmware is None
    assert [body.name for body in design.bodies] == ["link"]
    assert flexible_links(design) == []
    cases = case_files(ROOT / "test_cases" / "pendulum")
    assert len(cases) > 0
    code, text = command("suite", str(ROOT / "test_cases" / "pendulum"), "--out", str(tmp_path))
    assert code == 0, text
    archives = sorted(tmp_path.glob("*.h5"))
    assert len(archives) >= len(cases)
    scored = [line for line in text.splitlines() if line.startswith("Case ")]
    assert len(scored) == len(archives)
    assert all(line.endswith(": PASS") for line in scored), scored
    for path in archives:
        with RunArchive(path) as run:
            assert run.identity.design_name == "pendulum"


# ===== What the checks refuse ===============================================


def _copy(tmp_path: Path, name: str) -> tuple[Path, dict[str, Any]]:
    data: dict[str, Any] = YAML(typ="safe").load((ROOT / "designs" / name / "design.yaml").read_text(encoding="utf-8"))
    path = tmp_path / "designs" / name / "design.yaml"
    path.parent.mkdir(parents=True)
    return path, data


@pytest.mark.req("DES-025")
def test_a_gantry_needing_a_type_the_library_does_not_ship_does_not_run(tmp_path: Path) -> None:
    path, data = _copy(tmp_path, "gantry")
    data["components"][0]["type"] = "gantry_motor"
    path.write_text(json.dumps(data), encoding="utf-8")
    case = ROOT / "test_cases" / "gantry" / "G1.yaml"
    code, text = command("run", str(case), "--design", str(path), "--out", str(tmp_path))
    assert code != 0
    assert "gantry_motor" in text
    assert list(tmp_path.glob("*.h5")) == []


@pytest.mark.req("DES-025", "DES-026")
def test_a_design_with_a_component_of_another_library_or_code_beside_it_is_found(tmp_path: Path) -> None:
    design = load_design(ROOT / "designs" / "gantry" / "design.yaml")
    first, *others = design.components
    other = design.model_copy(update={"components": [first.model_copy(update={"type": "gantry_motor"}), *others]})
    assert not_shipped(other) == [f"{first.name}: gantry_motor {first.part}"]
    (tmp_path / "design.yaml").write_text("{}", encoding="utf-8")
    assert not_data(tmp_path) == []
    (tmp_path / "controller.py").write_text("", encoding="utf-8")
    assert not_data(tmp_path) == [(tmp_path / "controller.py").as_posix()]


@pytest.mark.req("DES-026")
def test_a_flexible_link_is_found() -> None:
    design = load_design(ROOT / "designs" / "cantilever_beam" / "design.yaml")
    assert len(flexible_links(design)) > 0
