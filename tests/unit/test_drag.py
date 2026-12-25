"""Air drag data: design (DES-048, DES-049), builder (BLD-042), library rope diameter (LIB-020), neutral model and
native translation (ENG-053). The engine's law and oracles are the Catch2 tests in core/engine/tests/test_drag.cpp
and test_reference_drag.cpp."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError
from ruamel.yaml import YAML

from mechsim.builder import BuildError, BuildResult, build
from mechsim.builder import drag as drag_build
from mechsim.builder.payload import PAYLOAD_EDGE, with_payload
from mechsim.design.schema import Design, Rope, shipped_materials
from mechsim.library.registry import default_registry
from mechsim.physics.native.translate import element_kinds, translate
from mechsim.physics.neutral import PhysicsModel
from mechsim.testing.core_driver import CoreDriver, core_builder
from mechsim.testing.runner import Services, run_case
from mechsim.testing.schema import Payload as CasePayload
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_builder_support import PENDULUM, filled_gantry, gantry_data

NU = 1.5e-5


def _pendulum_data(**environment: Any) -> dict[str, Any]:
    data: dict[str, Any] = YAML(typ="safe", pure=True).load(PENDULUM.read_text(encoding="utf-8"))
    data["environment"].update(environment)
    return data


def _build(data: dict[str, Any]) -> BuildResult:
    return build(Design.model_validate(data), default_registry(), shipped_materials())


def _physics(data: dict[str, Any]) -> tuple[PhysicsModel, tuple[str, ...]]:
    result = _build(data)
    assert result.physics is not None
    return result.physics, tuple(result.notes)


def _failures(data: dict[str, Any]) -> list[str]:
    with pytest.raises(BuildError) as raised:
        _build(data)
    return raised.value.failures


def _with_link_drag(drag: dict[str, Any], **environment: Any) -> dict[str, Any]:
    data = _pendulum_data(**environment)
    data["bodies"][0]["drag"] = drag
    return data


def _drag_notes(notes: tuple[str, ...]) -> list[str]:
    return [note for note in notes if "drag coefficient" in note]


# ===== Design (DES-048, DES-049) =========================================


@pytest.mark.req("DES-048")
def test_des_048() -> None:
    """The environment states the air density for drag; absent, no drag is modelled.

    Oracle: the quantity converts to SI (1.2 kg/m**3 and 0.0012 g/cm**3 are both 1.2 kg/m^3), the wind to m/s; a
    non-positive density or a wrong dimension is refused; absent, the built model and its native document carry no
    air density and no drag key (the document of an existing design is the one it was, invariant 6)."""
    design = Design.model_validate(_pendulum_data(air_density="0.0012 g/cm**3", wind=["3 m/s", "0 m/s", "-36 km/hr"]))
    assert design.environment.air_density == pytest.approx(1.2, rel=1e-12)
    assert design.environment.wind == pytest.approx([3.0, 0.0, -10.0], rel=1e-12)
    for bad in ("0 kg/m**3", "-1.2 kg/m**3", "1.2 kg/m**2"):
        with pytest.raises(ValidationError):
            Design.model_validate(_pendulum_data(air_density=bad))
    with pytest.raises(ValidationError):
        Design.model_validate(_pendulum_data(air_density="1.2 kg/m**3", wind=["1 m/s", "0 m/s"]))

    still, _ = _physics(_pendulum_data())
    assert still.air_density is None
    assert still.wind == (0.0, 0.0, 0.0)
    document = json.loads(translate(still).text)
    assert "air_density" not in document
    assert "wind" not in document
    assert "drag" not in document["bodies"][0]
    assert "drag" not in element_kinds(still)

    windy, _ = _physics(_pendulum_data(air_density="1.2 kg/m**3", wind=["3 m/s", "0 m/s", "0 m/s"]))
    assert windy.air_density == pytest.approx(1.2, rel=1e-15)
    assert windy.wind == (3.0, 0.0, 0.0)
    document = json.loads(translate(windy).text)
    assert document["air_density"] == pytest.approx(1.2, rel=1e-15)
    assert document["wind"] == [3.0, 0.0, 0.0]
    assert "drag" not in document["bodies"][0]
    calm, _ = _physics(_pendulum_data(air_density="1.2 kg/m**3"))
    assert calm.wind == (0.0, 0.0, 0.0)


@pytest.mark.req("DES-049")
def test_des_049() -> None:
    """A body or a rope may declare drag data or a shape to derive it from; absent, no drag acts on it.

    Oracle: the declarations parse (coefficient dimensionless, area in m^2, both positive); drag data without the
    environment's air density is a build failure naming each owner; a body without drag data builds without it."""
    data = _with_link_drag({"drag_coefficient": "0.9", "reference_area": "50 cm**2"})
    design = Design.model_validate(data)
    declared = design.bodies[0].drag
    assert declared is not None
    assert declared.drag_coefficient == 0.9
    assert declared.reference_area == pytest.approx(5e-3, rel=1e-12)
    for bad in ({"drag_coefficient": "0"}, {"reference_area": "-1 m**2"}, {"reference_area": "1 m"}, {"shape": "x"}):
        with pytest.raises(ValidationError):
            Design.model_validate(_with_link_drag(bad))
    assert Design.model_validate(_with_link_drag({})).bodies[0].drag is not None

    failures = _failures(_with_link_drag({}))
    assert failures == ["body 'link' declares drag but the environment states no air_density (DES-048)"]

    rope_data = gantry_data()
    rope_data["ropes"] = [
        {
            "name": "test_rope",
            "part": "rope_1_16in_7x19_304",
            "from": {"body": "hook"},
            "to": {"body": "world"},
            "drag": {},
        }
    ]
    del rope_data["environment"]["air_density"]
    with pytest.raises(BuildError) as raised:
        build(filled_gantry(rope_data), default_registry(), shipped_materials())
    assert "rope 'test_rope' declares drag but the environment states no air_density (DES-048)" in (
        raised.value.failures
    )
    rope_data["ropes"][0]["drag"] = {"drag_coefficient": "-1"}
    with pytest.raises(ValidationError):
        filled_gantry(rope_data)

    plain, _ = _physics(_pendulum_data(air_density="1.2 kg/m**3"))
    assert plain.bodies[0].drag is None


# ===== Builder (BLD-042) =================================================


@pytest.mark.req("BLD-042")
def test_bld_042() -> None:
    """The builder derives drag coefficient and reference area from a body's shape and for each rope segment.

    Oracle: the pendulum's link is one cylinder of radius 0.01 m and length 0.5 m turned onto the body x axis: drag
    cylinder of diameter 0.02 m and length 0.5 m in the shape's frame (the shape's orientation), default C_d 1.2 with
    a note of the speed range Re nu / d = 1e3 x 1.5e-5 / 0.02 = 0.75 m/s to 2e5 x 1.5e-5 / 0.02 = 150 m/s; an explicit
    coefficient wins (no note); an explicit reference area gives a scalar area."""
    model, notes = _physics(_with_link_drag({}, air_density="1.2 kg/m**3"))
    drag = model.bodies[0].drag
    assert drag is not None
    assert (drag.shape, drag.coefficient) == ("cylinder", 1.2)
    assert drag.diameter == pytest.approx(0.02, rel=1e-15)
    assert drag.length == pytest.approx(0.5, rel=1e-15)
    assert drag.orientation == (0.7071067811865476, 0.0, 0.7071067811865476, 0.0)
    assert (drag.area, drag.radius, drag.face_areas) == (None, None, None)
    assert drag_build.speed_range("cylinder", 0.02) == pytest.approx((1e3 * NU / 0.02, 2e5 * NU / 0.02), rel=1e-15)
    assert _drag_notes(notes) == [
        "body 'link': drag coefficient 1.2 (cylinder, BLD-042; placeholder, not sourced) holds for Reynolds number "
        "1e+03 to 2e+05: 0.75 to 150 m/s relative to the air at size 0.02 m (nu = 1.5e-05 m^2/s; the range and nu "
        "placeholder, not sourced); a run outside that range reads a different coefficient; the drag acts at the "
        "centre of mass (no aerodynamic torque)"
    ]
    assert "drag" in element_kinds(model)

    explicit, notes = _physics(_with_link_drag({"drag_coefficient": "0.8"}, air_density="1.2 kg/m**3"))
    assert explicit.bodies[0].drag is not None
    assert explicit.bodies[0].drag.coefficient == 0.8
    assert _drag_notes(notes) == []

    scalar, notes = _physics(_with_link_drag({"reference_area": "0.01 m**2"}, air_density="1.2 kg/m**3"))
    drag = scalar.bodies[0].drag
    assert drag is not None
    assert (drag.shape, drag.coefficient, drag.area) == ("area", 1.2, 0.01)
    assert drag.diameter is None
    assert len(_drag_notes(notes)) == 1
    assert "at size 0.1 m" in _drag_notes(notes)[0]


def _shaped(shapes: list[dict[str, Any]], drag: dict[str, Any] | None = None) -> dict[str, Any]:
    data = _with_link_drag(drag or {}, air_density="1.2 kg/m**3")
    data["bodies"][0]["geometry"]["shapes"] = shapes
    return data


@pytest.mark.req("BLD-042")
def test_bld_042_sphere_and_box_shapes() -> None:
    """Sphere: radius kept (A = pi r^2), C_d 0.47, size the diameter. Box 1 x 2 x 3 m: face areas (b c, a c, a b) =
    (6, 3, 2) m^2 normal to its x, y, z, C_d 1.05, size the longest edge 3 m (Re 1e4 to 1e6: 1e4 x 1.5e-5 / 3 = 0.05
    to 5 m/s)."""
    sphere, notes = _physics(_shaped([{"shape": "sphere", "position": ["0 m"] * 3, "radius": "5 cm"}]))
    drag = sphere.bodies[0].drag
    assert drag is not None
    assert (drag.shape, drag.coefficient) == ("sphere", 0.47)
    assert drag.radius == pytest.approx(0.05, rel=1e-15)
    assert "at size 0.1 m" in _drag_notes(notes)[0]
    box, notes = _physics(_shaped([{"shape": "box", "position": ["0 m"] * 3, "size": ["1 m", "2 m", "3 m"]}]))
    drag = box.bodies[0].drag
    assert drag is not None
    assert (drag.shape, drag.coefficient, drag.face_areas) == ("box", 1.05, (6.0, 3.0, 2.0))
    assert drag.orientation == (1.0, 0.0, 0.0, 0.0)
    assert "Reynolds number 1e+04 to 1e+06: 0.05 to 5 m/s" in _drag_notes(notes)[0]


@pytest.mark.req("BLD-042")
def test_bld_042_shapes_outside_the_table_fail() -> None:
    capsule = {"shape": "capsule", "position": ["0 m"] * 3, "radius": "1 cm", "length": "0.5 m"}
    assert _failures(_shaped([capsule])) == [
        "body 'link': drag shape 'capsule' is not in the table (one sphere, box or cylinder primitive, BLD-042); "
        "declare a reference_area and a drag_coefficient"
    ]
    sphere = {"shape": "sphere", "position": ["0 m"] * 3, "radius": "5 cm"}
    assert "drag shape '2 primitives' is not in the table" in _failures(_shaped([sphere, sphere]))[0]
    assert _failures(_shaped([capsule], {"reference_area": "0.01 m**2"})) == [
        "body 'link': drag with a reference_area needs a drag_coefficient: its capsule gives no default (BLD-042: "
        "sphere, box, cylinder)"
    ]
    model, _ = _physics(_shaped([capsule], {"reference_area": "0.01 m**2", "drag_coefficient": "0.6"}))
    assert model.bodies[0].drag is not None
    assert (model.bodies[0].drag.shape, model.bodies[0].drag.coefficient) == ("area", 0.6)


def _rope_data(drag: dict[str, Any], part: str = "rope_1_16in_7x19_304", to: dict[str, Any] | None = None) -> Design:
    data = gantry_data()
    data["environment"]["air_density"] = "1.2 kg/m**3"
    data["ropes"] = [
        {"name": "test_rope", "part": part, "from": {"body": "hook"}, "to": to or {"body": "world"}, "drag": drag}
    ]
    return filled_gantry(data)


@pytest.mark.req("BLD-042")
@pytest.mark.req("LIB-020")
def test_bld_042_rope_segments_take_the_part_diameter() -> None:
    """Rope drag: the part's diameter (LIB-020; the 1/16 in part 1.5875 mm, the 3 mm part 3 mm), default C_d 1.2 with
    a note at the diameter; an explicit coefficient wins; a payload rope carries the same; no drag data, no fields."""
    result = build(_rope_data({}), default_registry(), shipped_materials())
    assert result.physics is not None
    rope = result.physics.ropes[0]
    assert rope.drag_coefficient == 1.2
    assert rope.diameter == pytest.approx(1.5875e-3, rel=1e-12)
    assert any(note.startswith("rope 'test_rope': drag coefficient 1.2 (rope") for note in result.notes)
    generic = build(
        _rope_data({"drag_coefficient": "1.6"}, "rope_3mm_steel_generic"), default_registry(), shipped_materials()
    )
    assert generic.physics is not None
    assert (generic.physics.ropes[0].drag_coefficient, generic.physics.ropes[0].diameter) == (1.6, 0.003)
    hung = build(_rope_data({}, to={"payload": "payload"}), default_registry(), shipped_materials())
    assert hung.payload_ropes[0].drag_coefficient == 1.2
    assert hung.payload_ropes[0].diameter == pytest.approx(1.5875e-3, rel=1e-12)
    data = gantry_data()
    data["ropes"] = [
        {"name": "bare", "part": "rope_1_16in_7x19_304", "from": {"body": "hook"}, "to": {"body": "world"}}
    ]
    bare = build(filled_gantry(data), default_registry(), shipped_materials())
    assert bare.physics is not None
    assert (bare.physics.ropes[0].drag_coefficient, bare.physics.ropes[0].diameter) == (None, None)
    failures: list[str] = []
    rope_entry = Rope.model_validate({"name": "r", "part": "p", "from": {"body": "a"}, "to": {"body": "b"}, "drag": {}})
    part = default_registry().part("rope_3mm_steel_generic")
    without = part.model_copy(update={"values": {"breaking_tension": 1.0}})
    assert drag_build.rope_drag(rope_entry, without, [], failures) == {}
    assert failures == ["rope 'r': drag needs the part's diameter (LIB-020) and part 'p' states none"]
    failures.clear()
    below = without.model_copy(update={"tier": "breaking", "unused": ["diameter"]})
    assert drag_build.rope_drag(rope_entry, below, [], failures) == {}
    assert failures == [
        "rope 'r': drag needs the part's diameter (LIB-020), which part 'p' at tier 'breaking' states above its tier; "
        "choose a part at the diameter's tier (LIB-006)"
    ]


@pytest.mark.req("BLD-042")
@pytest.mark.req("BLD-036")
def test_bld_042_case_payload_takes_its_box_drag() -> None:
    """The case payload is a box of edge a = PAYLOAD_EDGE: with the model's air density it gets face areas a^2 and
    C_d 1.05, on a weld or on a rope; without one, no drag."""
    windy, _ = _physics(_pendulum_data(air_density="1.2 kg/m**3"))
    placed = with_payload(windy, "payload", "link", 1.0)
    drag = placed.bodies[-1].drag
    assert drag is not None
    assert (drag.shape, drag.coefficient) == ("box", 1.05)
    assert drag.face_areas == (PAYLOAD_EDGE**2,) * 3
    still, _ = _physics(_pendulum_data())
    assert with_payload(still, "payload", "link", 1.0).bodies[-1].drag is None
    assert with_payload(windy, "payload", "link", 1.0, drag=False).bodies[-1].drag is None
    assert with_payload(windy, "payload", "link", 1.0, fixed=True, drag=False).bodies[-1].drag is None


@pytest.mark.req("BLD-036")
@pytest.mark.req("BLD-042")
def test_bld_036_payload_drag_note_and_opt_out() -> None:
    """The payload's drag is visible and controllable: one note line with the coefficient, the area rule, the com
    (no aerodynamic torque) and the speed range Re nu / a = 1e4 * 1.5e-5 / 0.1 = 1.5 to 1e6 * 1.5e-5 / 0.1 = 150 m/s
    (the range alone: the builder does not know the case's speeds); the case opts out with `drag: none`, only on an
    attached payload."""
    note = drag_build.payload_note("load", PAYLOAD_EDGE)
    assert note.startswith("payload 'load': box drag, coefficient 1.05 for every direction")
    assert "(abs(u_x) + abs(u_y) + abs(u_z)) a^2 for edge a = 0.1 m" in note
    assert "no aerodynamic torque" in note
    assert "1.5 to 150 m/s" in note
    assert "`drag: none`" in note
    assert drag_build.speed_range("box", PAYLOAD_EDGE) == pytest.approx((1.5, 150.0), rel=1e-12)
    attached = CasePayload.model_validate({"attached": True, "body": "link", "mass": "1 kg", "drag": "none"})
    assert attached.drag == "none"
    assert CasePayload.model_validate({"attached": True, "body": "link", "mass": "1 kg"}).drag is None
    for bad in (
        {"attached": True, "body": "link", "mass": "1 kg", "drag": "box"},
        {"attached": False, "drag": "none"},
    ):
        with pytest.raises(ValidationError):
            CasePayload.model_validate(bad)


@pytest.mark.req("BLD-042")
def test_bld_042_payload_rope_drag_failures_and_notes_are_kept() -> None:
    """A rope ending at a case payload takes the same drag path as the others: its default-coefficient note is in the
    build's notes, and a part without a diameter is a build error naming the rope and the part."""
    hung = build(_rope_data({}, to={"payload": "payload"}), default_registry(), shipped_materials())
    assert any(note.startswith("rope 'test_rope': drag coefficient 1.2 (rope") for note in hung.notes)
    registry = default_registry()
    values = registry.part("rope_1_16in_7x19_304").values
    diameter = values.pop("diameter")
    try:
        with pytest.raises(BuildError) as raised:
            build(_rope_data({}, to={"payload": "payload"}), registry, shipped_materials())
    finally:
        values["diameter"] = diameter
    assert raised.value.failures == [
        "rope 'test_rope': drag needs the part's diameter (LIB-020) and part 'rope_1_16in_7x19_304' states none"
    ]


@pytest.mark.req("DES-048")
def test_des_048_wind_without_air_density_is_a_build_error() -> None:
    """A wind acts only through drag: stated without an air density it is a build error naming the field, never
    silently dropped."""
    assert _failures(_pendulum_data(wind=["1 m/s", "0 m/s", "0 m/s"])) == [
        "environment: wind is stated but no air_density (DES-048): the wind acts only through drag"
    ]


# ===== Neutral model and translation (ENG-053) ===========================


def _neutral(air_density: str | None, body_drag: dict[str, Any] | None) -> dict[str, Any]:
    model, _ = _physics(_pendulum_data())
    data: dict[str, Any] = json.loads(model.model_dump_json())
    data["air_density"] = air_density
    data["bodies"][0]["drag"] = body_drag
    return data


@pytest.mark.req("ENG-053")
def test_neutral_drag_fields_and_their_errors() -> None:
    area = {"shape": "area", "coefficient": 1.0, "area": "0.01 m**2"}
    model = PhysicsModel.model_validate(_neutral("1.2 kg/m**3", area))
    assert model.bodies[0].drag is not None
    with pytest.raises(ValidationError, match="body 'link' has drag data but the model states no air_density"):
        PhysicsModel.model_validate(_neutral(None, area))
    for bad in (
        {"shape": "area", "coefficient": 1.0},
        {"shape": "area", "coefficient": 1.0, "area": "0.01 m**2", "radius": "1 m"},
        {"shape": "capsule", "coefficient": 1.0, "area": "0.01 m**2"},
        {"shape": "area", "coefficient": 0.0, "area": "0.01 m**2"},
        {"shape": "area", "coefficient": math.inf, "area": "0.01 m**2"},
        {"shape": "box", "coefficient": 1.0, "face_areas": ["1 m**2", "0 m**2", "1 m**2"]},
        {"shape": "cylinder", "coefficient": 1.0, "diameter": "0.1 m"},
    ):
        with pytest.raises(ValidationError):
            PhysicsModel.model_validate(_neutral("1.2 kg/m**3", bad))
    with pytest.raises(ValidationError):
        PhysicsModel.model_validate(_neutral("-1 kg/m**3", None))


@pytest.mark.req("ENG-053")
def test_translation_writes_drag_only_when_present() -> None:
    """The document gains `air_density`, `wind`, a body's `drag` (orientation normalised) and a rope's coefficient and
    diameter only with drag data, plus one approximation line per element (SCO-013)."""
    turned = {
        "shape": "cylinder",
        "coefficient": 1.2,
        "diameter": "0.02 m",
        "length": "0.5 m",
        "orientation": [2.0, 0.0, 0.0, 0.0],
    }
    model = PhysicsModel.model_validate(_neutral("1.2 kg/m**3", turned))
    translation = translate(model)
    document = json.loads(translation.text)
    assert document["bodies"][0]["drag"] == {
        "shape": "cylinder",
        "coefficient": 1.2,
        "diameter": 0.02,
        "length": 0.5,
        "orientation": [1.0, 0.0, 0.0, 0.0],
    }
    assert "drag" in document["elements"]
    assert any(line.startswith("air drag on body 'link'") for line in translation.report)
    plain = PhysicsModel.model_validate(_neutral(None, None))
    assert not any("air drag" in line for line in translate(plain).report)


_PAYLOAD_CASE = """id: D1
title: Pendulum carrying a payload in still air
design:
  name: pendulum
  version: 0.1.0
seed: 0
initial_state:
  joints: []
  payload:
    attached: true
    body: link
    mass: 1 kg{drag}
end:
  at: 0.01 s
  max_duration: 1 s
criteria:
  - name: period
    check: value
    quantity: joint:pivot.position
    statistic: period
    comparison: within
    target: 1.1596536 s
    relative_limit: 0.1 percent
"""


def _payload_run(tmp_path: Path, drag: str) -> Any:
    designs = tmp_path / "designs"
    (designs / "pendulum").mkdir(parents=True)
    data = _pendulum_data(air_density="1.2 kg/m**3")
    with (designs / "pendulum" / "design.yaml").open("w", encoding="utf-8") as stream:
        YAML(typ="safe", pure=True).dump(data, stream)
    case = tmp_path / "D1.yaml"
    case.write_text(_PAYLOAD_CASE.format(drag=drag), encoding="utf-8")
    services = Services(lambda: CoreDriver(designs_root=designs), core_builder, None, designs_root=designs)
    result: Any = run_case(case, services, None)
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    return result.report


@pytest.mark.req("TST-050")
@pytest.mark.req("BLD-036")
def test_tst_049_the_case_payload_drag_line_and_its_opt_out(tmp_path: Path) -> None:
    """Through the driver, with the design's air density stated: an attached payload carries its box drag (the
    translation's approximation line for the body) and the run's notes hold its payload_note line; with `drag: none`
    both are absent."""
    expected = drag_build.payload_note("payload", PAYLOAD_EDGE)
    dragged = _payload_run(tmp_path / "with", "")
    assert expected in dragged.notes
    assert any(line.startswith("air drag on body 'payload'") for line in dragged.approximations)
    for line in dragged.approximations:
        assert_plain(line)
    plain = _payload_run(tmp_path / "without", "\n    drag: none")
    assert not any(line.startswith("payload 'payload': box drag") for line in plain.notes)
    assert not any(line.startswith("air drag on body 'payload'") for line in plain.approximations)
