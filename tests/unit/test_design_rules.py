"""Build-time design rules (INT-014, INT-015, INT-017, INT-018, INT-038; brief M4-B2)."""

from __future__ import annotations

import dataclasses
import hashlib
import io
import math
import shutil
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError

from mechsim.cli import EXIT_ERROR, EXIT_FAIL, EXIT_PASS, default_services, main
from mechsim.facade.files import design_rule_errors, validate_file
from mechsim.integrity.config import RULES, parse_config
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.cantilever_ratio import CantileverRatio, CantileverRatioParameters
from mechsim.integrity.rules.misalignment import Misalignment, MisalignmentParameters
from mechsim.integrity.rules.plugin import RuleInputs, body_poses, rule_inputs, world_point
from mechsim.integrity.rules.service import evaluate_rules, rules_for_build
from mechsim.integrity.rules.support_spacing import SupportSpacing, SupportSpacingParameters
from mechsim.integrity.rules.tip_over import TipOver, TipOverParameters, sampled_configurations
from mechsim.physics.neutral import Body, StructuralMember
from mechsim.testing.core_driver import RecordArchiveReader, core_builder, core_services
from mechsim.testing.runner import prepare, run_case, run_suite
from mechsim.testing.schema import ROOT

P1 = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
G3 = ROOT / "test_cases" / "gantry" / "G3.yaml"


def _q(value: float, unit: str) -> str:
    return f"{value!r} {unit}"


def _v(values: Sequence[float], unit: str) -> list[str]:
    return [_q(float(value), unit) for value in values]


def _joint(
    name: str,
    kind: str,
    position: Sequence[float] = (0.0, 0.0, 0.0),
    orientation: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
    axis: Sequence[float] = (1.0, 0.0, 0.0),
    limits: tuple[float, float] | None = None,
) -> dict[str, Any]:
    entry: dict[str, Any] = {
        "name": name,
        "type": kind,
        "position": _v(position, "m"),
        "orientation": list(orientation),
    }
    if kind in ("prismatic", "revolute"):
        entry["axis"] = list(axis)
    if kind == "prismatic":
        dof: dict[str, Any] = {}
        if limits is not None:
            dof = {"lower": _q(limits[0], "m"), "upper": _q(limits[1], "m")}
        entry["linear"] = [dof]
    if kind == "revolute":
        entry["angular"] = [{}]
    return entry


def _body(
    name: str, mass: float, joint: dict[str, Any], parent: str = "world", com: Sequence[float] = (0.0, 0.0, 0.0)
) -> Body:
    return Body.model_validate(
        {
            "name": name,
            "mass": _q(mass, "kg"),
            "com": _v(com, "m"),
            "inertia": {"ixx": "1e-3 kg*m**2", "iyy": "1e-3 kg*m**2", "izz": "1e-3 kg*m**2"},
            "material": "aluminium_6063_t5_extrusion",
            "parent": parent,
            "joint": joint,
        }
    )


def _member(name: str, length: float, fibre: float | None, supports: Sequence[tuple[float, str]]) -> StructuralMember:
    section: dict[str, Any] = {
        "elastic_modulus": "7e10 Pa",
        "second_moment_of_area": "1e-8 m**4",
        "density": "2700 kg/m**3",
        "area": "1e-4 m**2",
        "length": _q(length, "m"),
    }
    if fibre is not None:
        section["fibre_y"] = _q(fibre, "m")
    return StructuralMember.model_validate(
        {
            "name": name,
            "section": section,
            "material": "aluminium_6063_t5_extrusion",
            "supports": [{"at": _q(at, "m"), "condition": condition} for at, condition in supports],
            "fasteners": [],
        }
    )


def _inputs(
    bodies: Sequence[Body] = (),
    members: Sequence[StructuralMember] = (),
    gravity: tuple[float, float, float] = (0.0, 0.0, -9.81),
    load: float | None = None,
) -> RuleInputs:
    return RuleInputs(gravity, tuple(bodies), tuple(members), load)


# ===== Ratios (INT-014, INT-015) ========================================
# Oracle: L / h with h = 2 fibre_y. Dyadic values keep every quotient exact: fibre 0.03125 m gives h = 0.0625 m = 1/16,
# so L = 1.25 m reads exactly 20 and L = 0.5 m exactly 8; nextafter(L, 2) reads L * 16 exactly, 16 ulp(L) above the
# limit (scaling by a power of two is exact), the smallest representable step past it. Equal to the limit passes.

FIBRE = 0.03125


@pytest.mark.req("INT-014")
def test_support_spacing_limit_is_inclusive_and_one_step_above_flags() -> None:
    rule = SupportSpacing()
    parameters = SupportSpacingParameters(max_span_to_depth=20.0)
    at_limit = _member("at", 1.25, FIBRE, [(0.0, "pinned"), (1.25, "roller")])
    above_length = math.nextafter(1.25, 2.0)
    above = _member("above", above_length, FIBRE, [(0.0, "pinned"), (above_length, "roller")])
    below = _member("below", 0.5, FIBRE, [(0.0, "clamped"), (0.5, "clamped")])
    rows = rule.evaluate(_inputs(members=[at_limit, above, below]), parameters)
    assert (rows[0].subject, rows[0].value, rows[0].limit, rows[0].flagged) == ("at", 20.0, 20.0, False)
    assert rows[0].detail == (("span", 1.25), ("depth", 0.0625))
    assert "overstates the depth of an asymmetric section" in rows[0].note
    assert rows[1].value == above_length * 16.0
    assert rows[1].value > 20.0
    assert rows[1].flagged
    assert rows[2].value == 8.0
    assert not rows[2].flagged


@pytest.mark.req("INT-014")
@pytest.mark.req("INT-015")
def test_a_cantilever_is_judged_by_the_cantilever_rule_only() -> None:
    cantilever = _member("arm", 0.5, FIBRE, [(0.0, "clamped")])
    inputs = _inputs(members=[cantilever])
    assert SupportSpacing().evaluate(inputs, SupportSpacingParameters()) == ()
    rows = CantileverRatio().evaluate(inputs, CantileverRatioParameters(max_cantilever_to_depth=8.0))
    assert [(row.subject, row.quantity, row.value, row.flagged) for row in rows] == [
        ("arm", "cantilever_to_depth", 8.0, False)
    ]
    assert rows[0].detail == (("overhang", 0.5), ("depth", 0.0625))


@pytest.mark.req("INT-014")
@pytest.mark.req("INT-015")
def test_a_pinned_roller_member_is_judged_by_the_support_spacing_rule_only() -> None:
    beam = _member("beam", 0.5, FIBRE, [(0.0, "pinned"), (0.5, "roller")])
    inputs = _inputs(members=[beam])
    assert CantileverRatio().evaluate(inputs, CantileverRatioParameters()) == ()
    assert len(SupportSpacing().evaluate(inputs, SupportSpacingParameters())) == 1


@pytest.mark.req("INT-015")
def test_cantilever_ratio_limit_is_inclusive_and_one_step_above_flags() -> None:
    parameters = CantileverRatioParameters(max_cantilever_to_depth=8.0)
    above_length = math.nextafter(0.5, 1.0)
    rows = CantileverRatio().evaluate(
        _inputs(
            members=[
                _member("at", 0.5, FIBRE, [(0.0, "clamped")]),
                _member("above", above_length, FIBRE, [(0.0, "clamped")]),
                _member("short", 0.125, FIBRE, [(0.0, "clamped")]),
            ]
        ),
        parameters,
    )
    assert [row.flagged for row in rows] == [False, True, False]
    assert rows[1].value == above_length * 16.0
    assert rows[2].value == 2.0


@pytest.mark.req("INT-014")
@pytest.mark.req("INT-015")
def test_a_member_without_a_fibre_distance_is_an_error_naming_it() -> None:
    bare = _member("bare", 0.5, None, [(0.0, "clamped")])
    with pytest.raises(IntegrityError, match="member 'bare' has no extreme fibre distance"):
        CantileverRatio().evaluate(_inputs(members=[bare]), CantileverRatioParameters())
    with pytest.raises(IntegrityError, match="member 'bare'"):
        SupportSpacing().evaluate(
            _inputs(members=[_member("bare", 0.5, None, [(0.0, "pinned"), (0.5, "roller")])]),
            SupportSpacingParameters(),
        )


@pytest.mark.req("INT-014")
def test_support_spacing_reads_the_largest_gap_between_supports() -> None:
    member = _member("long", 1.0, FIBRE, [(0.0, "pinned"), (0.25, "roller"), (1.0, "roller")])
    (row,) = SupportSpacing().evaluate(_inputs(members=[member]), SupportSpacingParameters())
    assert row.value == 0.75 * 16.0


# ===== Misalignment (INT-017) ===========================================
# Oracle: the second guide's frame is turned 1 mrad about z (quaternion (cos 5e-4, 0, 0, sin 5e-4)), both axes along
# frame x, so the world axes are 1 mrad apart; atan2(abs(a x b), abs(a . b)) reads the angle to a few ulp
# (well conditioned, unlike acos near 1), so 1e-12 rad holds with margin. Antiparallel axes: cross 0, dot -1, reading 0.
# Run-out over travel 0.5 m: 0.5 tan(1e-3) = 5.0000017e-4 m (5.000002e-4 to seven digits).

TURN = (math.cos(5e-4), 0.0, 0.0, math.sin(5e-4))


def _guides(second_kind: str = "prismatic", axis: Sequence[float] = (1.0, 0.0, 0.0)) -> list[Body]:
    return [
        _body("left", 1.0, _joint("left_guide", "prismatic")),
        _body("right", 1.0, _joint("right_guide", second_kind, (0.0, 0.2, 0.0), TURN, axis)),
    ]


@pytest.mark.req("INT-017")
def test_misalignment_reads_the_built_angle_and_the_run_out() -> None:
    parameters = MisalignmentParameters.model_validate(
        {
            "max_misalignment": "2 mrad",
            "pairs": [{"first": "left_guide", "second": "right_guide", "travel": "0.5 m", "clearance": "0.1 mm"}],
        }
    )
    angle, runout = Misalignment().evaluate(_inputs(bodies=_guides()), parameters)
    assert abs(angle.value - 1e-3) <= 1e-12
    assert angle.limit == pytest.approx(2e-3, rel=1e-15)
    assert not angle.flagged
    assert abs(runout.value - 0.5 * math.tan(1e-3)) <= 1e-15
    assert round(runout.value, 10) == 5.000002e-4
    assert runout.flagged
    tight = MisalignmentParameters.model_validate(
        {"max_misalignment": "0.5 mrad", "pairs": [{"first": "left_guide", "second": "right_guide"}]}
    )
    (only,) = Misalignment().evaluate(_inputs(bodies=_guides()), tight)
    assert only.flagged


@pytest.mark.req("INV-003", "INT-017")
@pytest.mark.parametrize("written", ["0.002", "0.2 percent", "2 mm"])
def test_a_misalignment_limit_states_its_angle_unit(written: str) -> None:
    pairs = [{"first": "left_guide", "second": "right_guide"}]
    with pytest.raises(ValidationError, match="expected an angle \\(rad, deg or turn\\)"):
        MisalignmentParameters.model_validate({"max_misalignment": written, "pairs": pairs})


@pytest.mark.req("INT-017")
def test_antiparallel_axes_read_zero() -> None:
    bodies = [
        _body("left", 1.0, _joint("left_guide", "prismatic")),
        _body("right", 1.0, _joint("right_guide", "prismatic", axis=(-1.0, 0.0, 0.0))),
    ]
    parameters = MisalignmentParameters.model_validate({"pairs": [{"first": "left_guide", "second": "right_guide"}]})
    (row,) = Misalignment().evaluate(_inputs(bodies=bodies), parameters)
    assert row.value == 0.0
    assert not row.flagged


@pytest.mark.req("INT-017")
def test_misalignment_errors_name_what_is_wrong() -> None:
    pair = {"first": "left_guide", "second": "right_guide"}
    mixed = MisalignmentParameters.model_validate({"pairs": [pair]})
    with pytest.raises(IntegrityError, match="different kinds"):
        Misalignment().evaluate(_inputs(bodies=_guides("revolute", (0.0, 0.0, 1.0))), mixed)
    missing = MisalignmentParameters.model_validate({"pairs": [{"first": "left_guide", "second": "nowhere"}]})
    with pytest.raises(IntegrityError, match="no joint 'nowhere'"):
        Misalignment().evaluate(_inputs(bodies=_guides()), missing)
    half = MisalignmentParameters.model_validate({"pairs": [{**pair, "travel": "0.5 m"}]})
    with pytest.raises(IntegrityError, match="both travel and clearance"):
        Misalignment().evaluate(_inputs(bodies=_guides()), half)
    shafts = MisalignmentParameters.model_validate({"pairs": [{**pair, "travel": "0.5 m", "clearance": "1 mm"}]})
    revolute = [
        _body("left", 1.0, _joint("left_guide", "revolute")),
        _body("right", 1.0, _joint("right_guide", "revolute")),
    ]
    with pytest.raises(IntegrityError, match="for a prismatic pair"):
        Misalignment().evaluate(_inputs(bodies=revolute), shafts)
    fixed = [_body("left", 1.0, _joint("left_guide", "fixed")), _body("right", 1.0, _joint("right_guide", "fixed"))]
    with pytest.raises(IntegrityError, match="not a prismatic guide or a revolute shaft"):
        Misalignment().evaluate(_inputs(bodies=fixed), mixed)


# ===== Tip-over (INT-018) ===============================================
# Oracle: a 1 m x 1 m footprint centred under a base of mass M = 3 kg (centre of mass at the origin), the design load
# m = 1 kg on an arm at horizontal distance x along the a direction: the combined centre of mass is m x / (M + m) =
# x / 4 from the centre and the margin a / 2 - m x / (M + m). At x = 1 m it is exactly 0.25 m (dyadic, no rounding),
# so `margin` 0.25 m sits exactly on the limit and passes; x = 1 -+ 1e-6 m moves it 2.5e-7 m inside or outside.

SQUARE = [[_q(x, "m"), _q(y, "m"), "0 m"] for x in (-0.5, 0.5) for y in (-0.5, 0.5)]


def _tip(payload: Sequence[float], margin: str = "0.25 m", **extra: Any) -> TipOverParameters:
    return TipOverParameters.model_validate(
        {
            "base": "base",
            "footprint": SQUARE,
            "payload_body": "base",
            "payload_point": _v(payload, "m"),
            "margin": margin,
            **extra,
        }
    )


def _base(mass: float = 3.0, com: Sequence[float] = (0.0, 0.0, 0.0)) -> Body:
    return _body("base", mass, _joint("base_mount", "fixed"), com=com)


@pytest.mark.req("INT-018")
@pytest.mark.parametrize(("x", "flagged"), [(1.0 - 1e-6, False), (1.0, False), (1.0 + 1e-6, True)])
def test_tip_over_margin_against_the_closed_form(x: float, flagged: bool) -> None:
    (row,) = TipOver().evaluate(_inputs(bodies=[_base()], load=1.0), _tip((x, 0.0, 0.3)))
    expected = 0.5 - 1.0 * x / (3.0 + 1.0)
    print(f"tip-over x {x!r}: closed form {expected!r} m, measured {row.value!r} m")
    assert abs(row.value - expected) <= 1e-15
    assert row.flagged is flagged
    if x == 1.0:
        assert row.value == 0.25


@pytest.mark.req("INT-018")
def test_a_moving_carriage_flags_at_its_extreme_only() -> None:
    # Base 2 kg at the centre, a 1 kg carriage on a slide along x carrying the 1 kg load: centre of mass (1 q + 1 q) / 4
    # = q / 2, margin 0.5 - q / 2: at q = 1.2 m -0.1 m (outside), at the reference q = 0 0.5 m, at q = 0.8 m 0.1 m.
    def bodies(upper: float) -> list[Body]:
        return [_base(2.0), _body("carriage", 1.0, _joint("slide", "prismatic", limits=(0.0, upper)), "base")]

    parameters = TipOverParameters.model_validate({"base": "base", "footprint": SQUARE, "payload_body": "carriage"})
    (inside,) = TipOver().evaluate(_inputs(bodies=bodies(0.8), load=1.0), parameters)
    assert inside.value == pytest.approx(0.1, abs=1e-15)
    assert not inside.flagged
    (outside,) = TipOver().evaluate(_inputs(bodies=bodies(1.2), load=1.0), parameters)
    assert outside.value == pytest.approx(-0.1, abs=1e-15)
    assert outside.flagged
    assert outside.detail == (("slide", 1.2), ("sampled_margin", outside.value), ("between_samples_bound", 0.0))
    at_reference = parameters.model_copy(update={"configurations": [{"slide": "0 m"}]})
    (reference,) = TipOver().evaluate(_inputs(bodies=bodies(1.2), load=1.0), at_reference)
    assert reference.value == 0.5
    assert not reference.flagged


@pytest.mark.req("INT-018")
def test_tip_over_projects_along_gravity_not_along_z() -> None:
    # Gravity at 45 degrees in the x-z plane, (-g, 0, -g): a centre of mass h = 0.2 m above the centre projects onto
    # z = 0 at x = -h, so the margin is 0.5 - 0.2 = 0.3 m (along z it would read 0.5 m).
    base = _base(1.0, (0.0, 0.0, 0.2))
    tilted = _inputs(bodies=[base], gravity=(-9.81, 0.0, -9.81), load=1.0)
    (row,) = TipOver().evaluate(tilted, _tip((0.0, 0.0, 0.2), "0 m"))
    assert abs(row.value - 0.3) <= 1e-12


@pytest.mark.req("INT-018")
def test_tip_over_errors_name_what_is_missing() -> None:
    with pytest.raises(IntegrityError, match="no design-load rule"):
        TipOver().evaluate(_inputs(bodies=[_base()]), _tip((0.0, 0.0, 0.0)))
    with pytest.raises(IntegrityError, match="base 'nowhere'"):
        TipOver().evaluate(
            _inputs(bodies=[_base()], load=1.0), _tip((0.0, 0.0, 0.0)).model_copy(update={"base": "nowhere"})
        )
    line = TipOverParameters.model_validate(
        {
            "base": "base",
            "footprint": [["0 m", "0 m", "0 m"], ["1 m", "0 m", "0 m"], ["2 m", "0 m", "0 m"]],
            "payload_body": "base",
        }
    )
    with pytest.raises(IntegrityError, match="collinear"):
        TipOver().evaluate(_inputs(bodies=[_base()], load=1.0), line)
    with pytest.raises(IntegrityError, match="gravity lies in the support plane"):
        TipOver().evaluate(_inputs(bodies=[_base()], gravity=(9.81, 0.0, 0.0), load=1.0), _tip((0.0, 0.0, 0.0)))
    many = [_base()] + [
        _body(f"slider_{index}", 1.0, _joint(f"slide_{index}", "prismatic", limits=(0.0, 0.1)), "base")
        for index in range(9)
    ]
    # Nine sliders over (0, 0.1) m sample their two limits each: 2^9 = 512 configurations, counted as configurations
    # (brief M4-B3 minor 1): the cap at 512 passes, one below is the error.
    TipOver().evaluate(_inputs(bodies=many, load=1.0), _tip((0.0, 0.0, 0.0), "0 m", max_configurations=512))
    with pytest.raises(IntegrityError, match="512 sampled configurations, more than max_configurations 511"):
        TipOver().evaluate(_inputs(bodies=many, load=1.0), _tip((0.0, 0.0, 0.0), max_configurations=511))
    explicit = _tip((0.0, 0.0, 0.0), "0 m", configurations=[{"slide_0": "0.05 m"}])
    (row,) = TipOver().evaluate(_inputs(bodies=many, load=1.0), explicit)
    assert row.detail[0] == ("slide_0", 0.05)
    assert row.note == "explicit configurations, judged as given with no bound between them"
    with pytest.raises(IntegrityError, match="'slide_0'"):
        TipOver().evaluate(_inputs(bodies=many, load=1.0), _tip((0.0, 0.0, 0.0), configurations=[{"slide_0": "1 rad"}]))


# ===== Frame and hook (INT-038) =========================================


@pytest.mark.req("INT-038")
def test_rules_are_configured_with_a_severity_defaulting_to_fail() -> None:
    assert sorted(RULES) == ["cantilever_ratio", "clearance", "misalignment", "support_spacing", "tip_over"]
    config = parse_config({"schema_version": 1, "rules": [{"rule": "support_spacing"}]}, "test")
    ((rule, severity, parameters),) = config.rule_entries()
    assert (rule.name, severity) == ("support_spacing", "fail")
    assert isinstance(parameters, SupportSpacingParameters)
    assert parse_config({"schema_version": 1}, "test").rules == []
    with pytest.raises(IntegrityError, match="listed more than once"):
        parse_config({"schema_version": 1, "rules": [{"rule": "support_spacing"}, {"rule": "support_spacing"}]}, "test")
    with pytest.raises(IntegrityError, match="severity"):
        parse_config({"schema_version": 1, "rules": [{"rule": "support_spacing", "severity": "maybe"}]}, "test")


def _pendulum(root: Path, severity: str | None, offset: float = 0.3) -> Path:
    # A stand (1 g at the pivot, world frame, a 1 cm box 0.5 m above it, clear of the link) fixed to the world carries
    # the footprint: a tip-over base must be fixed to the world (brief M4-B3 minor 5). Gravity is -y, the support plane
    # y = -0.5 m; the footprint spans world x from offset - 0.1 to offset + 0.1 and z -0.1 to 0.1. The link (turned -90
    # degrees about z: link x is world -y) has its centre of mass and the load at link x 0.25 m, world (0, -0.25, 0),
    # and the stand its own at the origin: all project to world x 0, outside the footprint by offset - 0.1 when
    # offset > 0.1.
    folder = root / "pendulum"
    shutil.copytree(ROOT / "designs" / "pendulum", folder)
    design = folder / "design.yaml"
    stand = (
        "bodies:\n  - name: stand\n    material: aluminium_6063_t5_extrusion\n    process:\n      kind: extrusion\n"
        "    geometry:\n      kind: primitives\n      shapes:\n        - shape: box\n"
        "          position: [0 m, 0.5 m, 0 m]\n"
        "          size: [0.01 m, 0.01 m, 0.01 m]\n    mass_properties:\n      mass: 1 g\n"
        "      com: [0 m, 0 m, 0 m]\n      inertia:\n        ixx: 1e-9 kg*m**2\n        iyy: 1e-9 kg*m**2\n"
        "        izz: 1e-9 kg*m**2\n"
    )
    stand_joint = (
        "joints:\n  - name: stand_mount\n    type: fixed\n    parent: world\n    child: stand\n    placement:\n"
        "      position: [0 m, 0 m, 0 m]\n"
    )
    text = design.read_text(encoding="utf-8").replace("bodies:\n", stand, 1).replace("joints:\n", stand_joint, 1)
    design.write_text(
        text
        + "structural:\n  design_load:\n    rated_load: 1 kg\n    allowance: 0 percent\n"
        + "  accuracy_target: 1 cm\n  deflection_target: static\n",
        encoding="utf-8",
    )
    if severity is not None:
        corners = "\n".join(
            f"        - [{offset + side!r} m, -0.5 m, {depth!r} m]" for side in (-0.1, 0.1) for depth in (-0.1, 0.1)
        )
        (folder / "integrity.yaml").write_text(
            "schema_version: 1\nrules:\n  - rule: tip_over\n"
            f"    severity: {severity}\n    parameters:\n      base: stand\n      footprint:\n{corners}\n"
            "      payload_body: link\n      payload_point: [0.25 m, 0 m, 0 m]\n",
            encoding="utf-8",
        )
    return design


def _run(design: Path, out: Path) -> tuple[int, str]:
    stdout = io.StringIO()
    stderr = io.StringIO()
    code = main(["run", str(P1), "--design", str(design), "--out", str(out)], default_services(), stdout, stderr)
    return code, stdout.getvalue() + stderr.getvalue()


@pytest.mark.req("INT-038")
def test_a_failing_rule_ends_the_run_before_any_simulation(tmp_path: Path) -> None:
    design = _pendulum(tmp_path / "designs", "fail")
    code, text = _run(design, tmp_path / "runs")
    assert code == EXIT_ERROR
    assert "design rule tip_over (INT-018): design tip_over_margin -0.2" in text
    assert "the design fails before any simulation (INT-038)" in text
    assert not (tmp_path / "runs" / "P1-seed0.h5").exists()


@pytest.mark.req("INT-038")
def test_the_same_rule_at_warn_runs_and_reports(tmp_path: Path) -> None:
    design = _pendulum(tmp_path / "designs", "warn")
    code, _ = _run(design, tmp_path / "runs")
    assert code == EXIT_PASS
    assert (tmp_path / "runs" / "P1-seed0.h5").exists()
    built = core_builder(prepare(P1, designs_root=tmp_path / "designs").design)
    report = rules_for_build(built, tmp_path / "designs")
    assert report is not None
    (line,) = report.lines()
    assert "FLAGGED (warn)" in line
    assert report.failures() == ()
    metadata, _ = RecordArchiveReader().open(tmp_path / "runs" / "P1-seed0.h5")
    assert metadata.report is not None
    assert line in metadata.report.notes


@pytest.mark.req("INT-038")
def test_a_design_without_rules_is_untouched(tmp_path: Path) -> None:
    root = tmp_path / "designs"
    _pendulum(root, None)
    built = core_builder(prepare(P1, designs_root=root).design)
    assert rules_for_build(built, root) is None
    (root / "pendulum" / "integrity.yaml").write_text("schema_version: 1\n", encoding="utf-8")
    assert rules_for_build(built, root) is None
    assert evaluate_rules(parse_config({"schema_version": 1}, "test"), built) is None


@pytest.mark.req("INT-038")
def test_validate_runs_the_rules_on_a_case(tmp_path: Path) -> None:
    root = tmp_path / "designs"
    _pendulum(root, "fail")
    kind, errors = validate_file(P1, root)
    assert kind == "case"
    assert len(errors) == 1
    assert "design rule tip_over (INT-018)" in errors[0]
    passing = tmp_path / "passing"
    _pendulum(passing, "fail", 0.0)
    assert design_rule_errors(P1, passing) == []
    (tmp_path / "designs" / "pendulum" / "design.yaml").write_text("name: pendulum\n", encoding="utf-8")
    (broken,) = design_rule_errors(P1, root)
    assert "design rules not evaluated, the case does not prepare" in broken


@pytest.mark.req("INT-014")
@pytest.mark.req("INT-018")
@pytest.mark.req("INT-038")
def test_the_gantry_passes_its_fail_rules() -> None:
    assert design_rule_errors(G3, ROOT / "designs") == []
    built = core_builder(prepare(G3).design)
    report = rules_for_build(built, ROOT / "designs")
    assert report is not None
    rows = {(result.rule, result.row.subject): result for result in report.results}
    assert rows[("support_spacing", "rail_x")].row.value == 12.5
    assert rows[("support_spacing", "rail_y")].row.value == 12.5
    assert dict(rows[("support_spacing", "rail_x")].row.detail)["other_plane_ratio"] == 25.0
    assert rows[("tip_over", "design")].severity == "warn"


# ===== Fix round (stage review) =========================================


@pytest.mark.req("INT-018")
def test_the_gantry_tip_over_value_from_the_design_numbers() -> None:
    # The worst configuration puts y_axis at its upper limit; the footprint edge is y = 0.05 m and the combined centre
    # of mass lies inside the posts' x span, so the margin is 0.05 - sum(m y) / sum(m), masses read from the build
    # (reviewer's hand figure: (0.684 + 3.130) / 37.387 = 0.1020 m, margin -0.0520 m, with the payload hung under the
    # trolley's centre; brief M4-X1a hangs the lift 0.03 m further in +y, which moves the lift carriage, the hook and
    # the design load by 0.03 m: margin -0.0520 - 0.03 m_s / 37.387, m_s those masses).
    built = core_builder(prepare(G3).design)
    inputs = rule_inputs(built)
    assert inputs.design_load is not None
    poses = body_poses(inputs.bodies, {"x_axis": 0.0, "y_axis": 0.5, "lift_axis": 0.0})
    total = inputs.design_load + sum(float(body.mass) for body in inputs.bodies)
    moment = inputs.design_load * world_point(poses["hook"], (0.0, 0.0, -0.02))[1]
    for body in inputs.bodies:
        moment += float(body.mass) * world_point(poses[body.name], body.com)[1]
    expected = 0.05 - moment / total
    report = rules_for_build(built, ROOT / "designs")
    assert report is not None
    (row,) = [result.row for result in report.results if result.rule == "tip_over"]
    print(f"gantry tip-over: hand {expected!r} m, measured {row.value!r} m, total mass {total!r} kg")
    assert abs(row.value - expected) <= 1e-12
    assert abs(total - 37.387) <= 5e-4
    lifted = inputs.design_load + sum(
        float(body.mass) for body in inputs.bodies if body.name in ("lift_carriage", "hook")
    )
    assert abs(row.value - (-0.0520 - 0.03 * lifted / 37.387)) <= 5e-5
    assert dict(row.detail)["y_axis"] == 0.5


def _arm(kind: str, limits: tuple[float, float]) -> list[Body]:
    joint: dict[str, Any] = {"name": "turn", "type": kind, "position": _v((0.0, 0.0, 0.0), "m")}
    if kind == "revolute":
        joint["axis"] = [0.0, 0.0, 1.0]
        joint["angular"] = [{"lower": _q(limits[0], "rad"), "upper": _q(limits[1], "rad")}]
    else:
        joint["angular"] = [{"lower": _q(limits[0], "rad"), "upper": _q(limits[1], "rad")} for _ in range(3)]
    return [_base(1.0), _body("arm", 1.0, joint, "base", (0.3, 0.0, 0.0))]


ARM = {"base": "base", "footprint": SQUARE, "payload_body": "arm", "payload_point": ["0.3 m", "0 m", "0 m"]}


@pytest.mark.req("INT-018")
def test_a_revolute_joint_whose_worst_margin_is_mid_range_is_never_read_high() -> None:
    # Base 1 kg at the centre, an arm of 1 kg turning about z with the 1 kg load both at 0.3 m: combined centre of mass
    # 0.2 (cos t, sin t), margin 0.5 - 0.2 max(abs(cos t), abs(sin t)). Over [1, 2] rad the worst is 0.3 m at
    # t = pi / 2, strictly inside and on no sample (brief M4-B3 minor 2: a range holding 0 samples its worst). With 2
    # samples (the limits) the sampled margins are 0.5 - 0.2 sin 1 = 0.332 m and 0.5 - 0.2 sin 2 = 0.318 m, both above
    # the true 0.3 m; delta = 1 rad, the bound (m_s / M) r delta / 2 = (2 / 3) 0.3 0.5 = 0.1 m, so the value is
    # 0.5 - 0.2 sin 2 - 0.1 = 0.218 m: below the true worst and within the bound of it. With 9 samples (spacing
    # 0.125 rad: 1.5 and 1.625 straddle pi / 2) the bound is (2 / 3) 0.3 0.0625 = 0.0125 m.
    true_worst = 0.3
    two = TipOverParameters.model_validate({**ARM, "samples_per_rotary_joint": 2})
    (row,) = TipOver().evaluate(_inputs(bodies=_arm("revolute", (1.0, 2.0)), load=1.0), two)
    detail = dict(row.detail)
    print(f"arm over [1, 2] rad, 2 samples: true {true_worst!r} m, value {row.value!r} m")
    assert detail["sampled_margin"] > true_worst
    assert abs(detail["between_samples_bound"] - 0.1) <= 1e-15
    assert abs(detail["sampled_margin"] - (0.5 - 0.2 * math.sin(2.0))) <= 1e-15
    assert abs(row.value - (0.5 - 0.2 * math.sin(2.0) - 0.1)) <= 1e-15
    assert row.value <= true_worst
    assert row.value >= true_worst - 0.1
    assert "delta / 2" in row.note
    (fine,) = TipOver().evaluate(
        _inputs(bodies=_arm("revolute", (1.0, 2.0)), load=1.0), TipOverParameters.model_validate(ARM)
    )
    fine_bound = 2.0 / 3.0 * 0.3 * 0.125 / 2.0
    assert abs(dict(fine.detail)["between_samples_bound"] - fine_bound) <= 1e-15
    assert true_worst - fine_bound <= fine.value <= true_worst
    assert fine.value > row.value


@pytest.mark.req("INT-018")
def test_a_base_that_is_not_fixed_to_the_world_is_an_error_naming_it() -> None:
    # Brief M4-B3 minor 5: a base on a moving joint carries its footprint between samples, which no bound covers.
    turning = TipOverParameters.model_validate({**ARM, "base": "arm"})
    with pytest.raises(
        IntegrityError, match="base 'arm' is not fixed to the world through fixed joints \\(joint 'turn'"
    ):
        TipOver().evaluate(_inputs(bodies=_arm("revolute", (1.0, 2.0)), load=1.0), turning)
    stacked = [*_arm("revolute", (1.0, 2.0)), _body("plate", 1.0, _joint("plate_mount", "fixed"), "arm")]
    on_arm = TipOverParameters.model_validate({**ARM, "base": "plate"})
    with pytest.raises(IntegrityError, match="base 'plate' is not fixed to the world"):
        TipOver().evaluate(_inputs(bodies=stacked, load=1.0), on_arm)


@pytest.mark.req("INT-018")
def test_the_reference_is_sampled_only_inside_the_limits() -> None:
    def slide(limits: tuple[float, float]) -> list[Body]:
        return [_base(), _body("carriage", 1.0, _joint("slide", "prismatic", limits=limits), "base")]

    assert sampled_configurations(slide((0.2, 0.8)), 9)[0] == [{"slide": 0.2}, {"slide": 0.8}]
    assert sampled_configurations(slide((-0.2, 0.8)), 9)[0] == [{"slide": -0.2}, {"slide": 0.8}, {"slide": 0.0}]


@pytest.mark.req("INT-018")
def test_a_limited_spherical_joint_is_refused_by_the_model_so_none_reaches_the_rule() -> None:
    # The neutral model takes no limits on a spherical joint, so tip-over never meets one to sample; an unlimited
    # spherical joint stays at its reference, as every unlimited joint does.
    with pytest.raises(ValueError, match="takes no limits"):
        _arm("spherical", (-0.1, 0.1))


@pytest.mark.req("INT-018")
def test_a_footprint_off_one_plane_is_an_error_not_projected() -> None:
    bent = TipOverParameters.model_validate(
        {
            "base": "base",
            "footprint": [*SQUARE[:3], ["0.5 m", "0.5 m", "0.01 m"]],
            "payload_body": "base",
        }
    )
    with pytest.raises(IntegrityError, match="do not lie in one plane"):
        TipOver().evaluate(_inputs(bodies=[_base()], load=1.0), bent)


@pytest.mark.req("INT-017")
def test_misalignment_exactly_at_its_limit_passes() -> None:
    parameters = MisalignmentParameters.model_validate({"pairs": [{"first": "left_guide", "second": "right_guide"}]})
    (row,) = Misalignment().evaluate(_inputs(bodies=_guides()), parameters)
    at_limit = parameters.model_copy(update={"max_misalignment": row.value})
    (again,) = Misalignment().evaluate(_inputs(bodies=_guides()), at_limit)
    assert again.value == again.limit
    assert not again.flagged


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.mark.req("INT-038")
def test_the_pendulum_archive_is_byte_equal_with_and_without_the_rules_hook(tmp_path: Path) -> None:
    services = core_services()
    with_hook = run_case(P1, services, out_dir=tmp_path / "with")
    without = run_case(P1, dataclasses.replace(services, rules=None), out_dir=tmp_path / "without")
    assert with_hook.archive is not None
    assert without.archive is not None
    assert _sha(with_hook.archive) == _sha(without.archive)


def _gantry(root: Path) -> None:
    shutil.copytree(ROOT / "designs" / "gantry", root / "gantry")
    config = root / "gantry" / "integrity.yaml"
    config.write_text(config.read_text(encoding="utf-8").replace("severity: warn", "severity: fail"), encoding="utf-8")


@pytest.mark.req("INT-038")
def test_a_failing_rule_ends_run_and_suite_before_the_firmware_build(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    started: list[str] = []

    def no_build(*args: Any, **kwargs: Any) -> Any:
        started.append("controller_party")
        raise AssertionError("the firmware host build started")

    monkeypatch.setattr("mechsim.testing.core_driver.controller_party", no_build)
    root = tmp_path / "designs"
    _gantry(root)
    services = core_services(root)

    def driver() -> Any:
        started.append("driver")
        return services.driver()

    spied = dataclasses.replace(services, driver=driver)
    result = run_case(G3, spied, out_dir=tmp_path / "runs")
    assert result.score.status == "error"
    assert not result.score.ran
    assert result.score.error is not None
    assert "design rule tip_over (INT-018): design tip_over_margin" in result.score.error
    assert "FLAGGED (fail)" in result.score.error
    _pendulum(root, "fail")
    suite = run_suite(ROOT / "test_cases" / "pendulum", spied, out_dir=tmp_path / "suite")
    assert len(suite.score.cases) > 0
    for case in suite.score.cases:
        assert case.status == "error"
        assert not case.ran
    assert started == []


@pytest.mark.req("INT-038", "BLD-019")
def test_validate_without_the_compiled_core_reports_the_rules_unchecked() -> None:
    """With the extension unimportable (`mechsim._core` raises `CoreNotBuiltError`), G1's design rules need a build
    that solves the gantry's lumped chains in the core: `validate` reports them as not evaluated, naming the build
    step, and fails, never passing silently and never a traceback. A pendulum case, whose design has no rules, still
    validates."""
    import subprocess
    import sys

    from mechsim.testing.schema import ROOT

    script = """
import sys

class Block:
    def find_spec(self, name, path=None, target=None):
        if name == "mechsim._core_ext":
            raise ImportError("extension blocked: " + name, name=name)
        return None

sys.meta_path.insert(0, Block())
from mechsim.cli import main
raise SystemExit(main(["validate", *sys.argv[1:]]))
"""
    gantry = "test_cases/gantry/G1.yaml"
    pendulum = "test_cases/pendulum/P1_period.yaml"
    runs = {
        case: subprocess.run(
            [sys.executable, "-c", script, case], cwd=ROOT, capture_output=True, text=True, check=False
        )
        for case in (gantry, pendulum)
    }
    failed = runs[gantry]
    text = failed.stdout + failed.stderr
    assert failed.returncode == EXIT_FAIL, text
    assert "Traceback" not in text
    assert f"{Path(gantry)}: design rules not evaluated, the compiled core is not built" in text
    assert "uv sync" in text
    passed = runs[pendulum]
    assert passed.returncode == EXIT_PASS, passed.stdout + passed.stderr
    assert "Traceback" not in passed.stdout + passed.stderr
