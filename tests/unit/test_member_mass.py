"""What a body with `flexible` weighs (BLD-048): the line of each kind of support against the closed form and against
the reaction its joint has at rest in a run."""

from __future__ import annotations

import copy
import re
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest
from ruamel.yaml import YAML

from mechsim.builder import build
from mechsim.builder.run_damping import member_mass_lines
from mechsim.design.schema import design_materials, design_registry, load_design
from mechsim.facade.service import Facade, default_services
from mechsim.library.registry import default_registry
from mechsim.run_lines import Approximation
from mechsim.testing.foreign_lines import known
from mechsim.testing.runner import prepare

ROOT = Path(__file__).resolve().parents[2]
G = 9.81
CASE = """id: W1
title: at rest
design: {name: cantilever_beam, version: 1.0.0}
seed: 0
physics: {static_start: true}
integrity: {evaluate_from: 2 ms}
initial_state: {joints: []}
rates: {physics_step: 1 ms}
end: {at: 20 ms, max_duration: 20 ms}
criteria:
  - {name: rests, check: value, quantity: "deflection:bar", statistic: maximum, comparison: at_most, limit: 1 m}
"""
LINE = re.compile(
    r"flexible body 'bar': weighs (\S+) kg in all, (\S+) kg of it its section's and (\S+) kg the body's own, from its "
    r"mass_properties or its shapes: .* \(BLD-048\)"
)


def _written(folder: Path, supports: list[str], segments: int) -> Path:
    data: Any = YAML(typ="safe").load((ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text("utf-8"))
    data = copy.deepcopy(data)
    data["bodies"][0]["flexible"].update(supports=supports, segments=segments)
    path = folder / "cantilever_beam" / "design.yaml"
    path.parent.mkdir()
    with path.open("w", encoding="utf-8") as handle:
        YAML(typ="safe").dump(data, handle)
    (path.parent / "integrity.yaml").write_text("schema_version: 1\nchecks: [{check: deflection}]\n", "utf-8")
    return path


@pytest.mark.req("BLD-048", "SCO-013")
@pytest.mark.parametrize(
    ("supports", "segments"),
    [(["clamped", "free"], 8), (["clamped", "free"], 1), (["pinned", "roller"], 8), (["clamped", "clamped"], 16)],
    ids=["cantilever", "one segment", "pinned and roller", "clamped at both ends"],
)
def test_the_line_says_the_weight_the_joint_carries(tmp_path: Path, supports: list[str], segments: int) -> None:
    """The section's share: rho A L of the whole, less rho A L / (2 N) at a clamped root, plus the roller's 0.001 rho A
    L at a far end that is held. The reaction at rest over g is that and the body's own mass: the static start leaves a
    residual below 1e-9 of the weight, and the line states six digits, half a unit of which is 5e-6 of a number that
    opens with 1."""
    path = _written(tmp_path, supports, segments)
    design = load_design(path)
    built = build(design, design_registry(design), design_materials(design)).physics
    assert built is not None
    (line,) = member_mass_lines(built)
    found = LINE.fullmatch(line)
    assert found is not None, line
    whole, section, own = (float(text) for text in found.groups())
    constants = built.lumped_members[0].section
    bar = float(constants.density) * float(constants.area) * float(constants.length)
    expected = bar
    if supports[0] == "clamped":
        expected -= bar / (2.0 * segments)
    if supports[1] != "free":
        expected += 0.001 * bar
    assert section == pytest.approx(expected, rel=5e-6)
    assert own == pytest.approx(float(built.bodies[0].mass), rel=5e-6)
    assert whole == pytest.approx(expected + float(built.bodies[0].mass), rel=5e-6)
    case = tmp_path / "W1.yaml"
    case.write_text(CASE, encoding="utf-8")
    result = Facade(default_services()).run_case(case, path, out_dir=tmp_path / "runs")
    assert result.archive is not None, result.report_text
    with h5py.File(result.archive) as archive:
        force = np.linalg.norm(archive["physics/joints/reaction_force"][-1, 0])
    print(f"weight stated {whole!r} kg, reaction at rest over g {force / G!r} kg")
    assert whole == pytest.approx(force / G, rel=6e-6)
    printed = f"Flexible body 'bar' ({_four(whole)} kg: {_four(section)} and {_four(own)}): in brackets the weight: "
    assert f"  approximation: {printed}" in result.report_text


def _four(value: float) -> str:
    return f"{float(f'{value:.4g}'):.15g}"


@pytest.mark.req("BLD-048", "BLD-033")
def test_a_rigid_build_and_one_without_a_flexible_body_have_no_line(tmp_path: Path) -> None:
    design = load_design(_written(tmp_path, ["clamped", "free"], 8))
    built = build(design, design_registry(design), design_materials(design), rigid_members=True).physics
    assert built is not None
    assert member_mass_lines(built) == ()


@pytest.mark.req("BLD-048", "BLD-019")
def test_the_gantrys_rails_weigh_their_section_beside_the_mass_they_state() -> None:
    """0.383729 kg stated for each; the calibrated density moves the section's share by less than 2 percent."""
    design = prepare(ROOT / "test_cases" / "gantry" / "G1.yaml").design
    built = build(design, default_registry(), design_materials(design)).physics
    assert built is not None
    lines = member_mass_lines(built)
    assert [line.split(", from its")[0] for line in lines] == [
        "flexible body 'rail_x': weighs 0.754512 kg in all, 0.370783 kg of it its section's and 0.383729 kg the body's "
        "own",
        "flexible body 'rail_y': weighs 0.761827 kg in all, 0.378098 kg of it its section's and 0.383729 kg the body's "
        "own",
    ]
    for line in lines:
        assert isinstance(known(line), Approximation)
