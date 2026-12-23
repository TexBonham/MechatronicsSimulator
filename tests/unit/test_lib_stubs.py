"""Component library spec (LIB), unit tier: the types LIB-018 names, the rigid body's data (LIB-029), the joints'
parameters (LIB-023), LIB-019 and LIB-027, each shipped milestone 2 part building its C++ built-in from its own catalog
values. A row still owed keeps its strict-xfail stub."""

import shutil
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError

from mechsim import _core as core
from mechsim.builder.build import build
from mechsim.design.schema import AngularDof, Design, DesignError, Joint, LinearDof, load_design, shipped_materials
from mechsim.design.step.document import import_step
from mechsim.library.registry import Registry, default_registry, load_registry
from mechsim.library.schema import CATALOG_DIR, CatalogFile, load_catalog_file, yaml_loader
from mechsim.physics.native.translate import UnmappableElementError, translate
from mechsim.physics.neutral import Body, Cylinder
from mechsim.testing.schema import ROOT
from tests.unit.step_support import ExactImporter
from tests.unit.test_native_translation import model_of, slider
from tests.unit.test_native_translation import pendulum_data as neutral_pendulum_data

# Catalog parameter -> make_signal_component parameter, per built-in; parameters absent here (mass, supply and coil
# ratings) describe the part, not the signal model.
BUILTIN_PARAMETERS: dict[str, dict[str, str]] = {
    "load_cell": {
        name: name
        for name in (
            "capacity",
            "sensitivity",
            "excitation_voltage",
            "resolution",
            "overload_limit",
            "nonlinearity",
            "noise",
            "delay",
            "sample_rate",
        )
    },
    "load_cell_amplifier": {name: name for name in ("gain", "offset", "output_full_scale", "bandwidth")},
    "serial_imu": {name: name for name in ("resolution", "gyro_resolution", "noise", "gyro_noise", "delay")},
    "watchdog": {name: name for name in ("timeout", "cutoff_delay", "manual_reset")},
    "brake": {name: name for name in ("brake_torque", "engage_delay", "release_delay", "power_off_engaged")},
}
PLACEMENT: dict[str, dict[str, Any]] = {
    "load_cell": {"payload": 0},
    "serial_imu": {"body": 0, "accel_rate": "accel_rate", "gyro_rate": "gyro_rate"},
    "brake": {"joint": 0},
}


def built_in(part_name: str) -> Any:
    registry = default_registry()
    part = registry.resolve_part(part_name)
    component_type = registry.component_type(part.type)
    assert component_type.plugin.cpp == part.type
    mapping = BUILTIN_PARAMETERS[part.type]
    params: dict[str, Any] = dict(PLACEMENT.get(part.type, {}))
    for name, value in part.values.items():
        if name in mapping:
            params[mapping[name]] = value
    component = core.make_signal_component(component_type.plugin.cpp, "part", params)
    component.start(core.ComponentClock(core.Rate(1000), core.Duration(1), 7))
    return component


@pytest.mark.req("LIB-019")
@pytest.mark.parametrize(
    ("part", "outputs"),
    [
        ("load_cell_5kg_generic", ["part.signal"]),
        ("load_cell_amplifier_generic", ["part.out"]),
        (
            "st_lsm6dso",
            ["part.accel_x", "part.accel_y", "part.accel_z", "part.gyro_x", "part.gyro_y", "part.gyro_z"],
        ),
        ("watchdog_24v_generic", ["part.tripped", "part.contact_closed"]),
    ],
)
def test_lib_019_catalog_types_build_their_cpp_built_in(part: str, outputs: list[str]) -> None:
    """The shipped catalog shall provide the types load cell, load-cell amplifier, IMU and watchdog."""
    assert built_in(part).outputs() == outputs


@pytest.mark.req("LIB-027")
@pytest.mark.parametrize(
    ("part", "inputs"),
    [("brake_24v_generic", ["part.release", "part.vcc"]), ("watchdog_24v_generic", ["part.heartbeat"])],
)
def test_lib_027_safety_parts_carry_their_parameters_into_the_built_in(part: str, inputs: list[str]) -> None:
    """Power and safety hardware types shall carry cutoff delay, brake torque and heartbeat timeout parameters where
    they apply."""
    assert built_in(part).inputs() == inputs


# ===== LIB-018: the shipped types ===========================================

# The row's catalog types, each by the name the library gives it, and its body and joint types, which are kinds of a
# design file's bodies and joints and not catalog entries (lib.md, "Body and joint types").
ROW_TYPES: dict[str, tuple[str, str]] = {
    "stepper (behavioral)": ("stepper_behavioral", "actuator"),
    "stepper driver": ("step_dir_driver", "driver"),
    "belt and pulley": ("belt_pulley", "transmission"),
    "lead screw": ("lead_screw", "transmission"),
    "limit switch": ("limit_switch", "sensor"),
    "encoder": ("incremental_encoder", "sensor"),
    "power supply": ("power_supply", "power"),
    "E-stop relay": ("estop_relay", "safety"),
}
ROW_JOINTS: dict[str, tuple[int, int]] = {
    "revolute": (0, 1),
    "prismatic": (1, 0),
    "fixed": (0, 0),
    "planar": (2, 1),
    "spherical": (0, 3),
}
LINEAR_DOF = {"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}
ANGULAR_DOF = {"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}


def missing_types(registry: Registry) -> list[str]:
    """The row's catalog types the registry does not provide: no type of that name and category, or no part of it."""
    parts = {registry.part(name).type for name in registry.part_names()}
    missing: list[str] = []
    for words, (name, category) in ROW_TYPES.items():
        if not registry.has_type(name) or registry.component_type(name).category != category or name not in parts:
            missing.append(words)
    return missing


def pendulum_data() -> dict[str, Any]:
    text = (ROOT / "designs" / "pendulum" / "design.yaml").read_text(encoding="utf-8")
    data: dict[str, Any] = yaml_loader().load(text)
    return data


def built_body(data: dict[str, Any]) -> Body:
    """The neutral model's body of a one-body design file, through the schema and the builder."""
    model = build(Design.model_validate(data), default_registry(), shipped_materials()).physics
    assert model is not None
    (body,) = model.bodies
    return body


@pytest.mark.req("LIB-018")
def test_lib_018_catalog_types() -> None:
    """The shipped catalog shall provide the types [...] stepper (behavioral), stepper driver, belt and pulley, lead
    screw, limit switch, encoder, power supply and E-stop relay."""
    assert missing_types(default_registry()) == []


@pytest.mark.req("LIB-018")
@pytest.mark.parametrize("words", sorted(ROW_TYPES))
def test_a_catalog_without_one_of_the_rows_types_is_found(tmp_path: Path, words: str) -> None:
    catalog = tmp_path / "catalog"
    shutil.copytree(CATALOG_DIR, catalog)
    (catalog / f"{ROW_TYPES[words][0]}.yaml").unlink()
    assert missing_types(load_registry(catalog)) == [words]


@pytest.mark.req("LIB-018")
@pytest.mark.parametrize("joint_type", sorted(ROW_JOINTS))
def test_lib_018_a_rigid_body_on_each_joint_type_builds(joint_type: str) -> None:
    """The row's rigid body and its joints, revolute, prismatic, fixed, planar and spherical."""
    data = pendulum_data()
    (joint,) = data["joints"]
    linear, angular = ROW_JOINTS[joint_type]
    joint.update(type=joint_type, linear=[dict(LINEAR_DOF)] * linear, angular=[dict(ANGULAR_DOF)] * angular)
    if joint_type in ("fixed", "spherical"):
        del joint["axis"]
    body = built_body(data)
    assert body.joint is not None
    assert body.joint.type == joint_type


def _design_joint(kind: str, linear: list[dict[str, Any]], angular: list[dict[str, Any]]) -> dict[str, Any]:
    data: dict[str, Any] = {
        "name": "joint",
        "type": kind,
        "parent": "world",
        "child": "link",
        "placement": {"position": ["0 m", "0 m", "0 m"]},
        "linear": linear,
        "angular": angular,
    }
    if kind in ("revolute", "prismatic", "planar"):
        data["axis"] = [0.0, 0.0, 1.0]
    return data


@pytest.mark.req("LIB-023")
def test_lib_023() -> None:
    """Every joint type shall carry range, friction, damping and backlash parameters per degree of freedom, and
    revolute and prismatic joints shall support travel limits (a planar range refused at load by name, none on a
    spherical, free or fixed joint)."""
    linear = {"friction": "1.5 N", "damping": "0.25 N*s/m", "backlash": "2 mm"}
    angular = {"friction": "1.5 N*m", "damping": "0.25 N*m*s/rad", "backlash": "0.002 rad"}
    travel = {
        "linear": {**linear, "limits": {"lower": "-1 m", "upper": "2 m"}},
        "angular": {**angular, "limits": {"lower": "-1 rad", "upper": "2 rad"}},
    }
    for kind, (slides, turns) in {
        "revolute": (0, 1),
        "prismatic": (1, 0),
        "fixed": (0, 0),
        "planar": (2, 1),
        "spherical": (0, 3),
        "free": (3, 3),
    }.items():
        joint = Joint.model_validate(_design_joint(kind, [linear] * slides, [angular] * turns))
        dofs: list[LinearDof | AngularDof] = [*joint.linear, *joint.angular]
        assert len(dofs) == slides + turns
        for dof in dofs:
            assert (dof.friction, dof.damping, dof.backlash) == (1.5, 0.25, pytest.approx(2e-3, rel=1e-15))
            assert dof.limits is None
        limited = _design_joint(kind, [travel["linear"]] * slides, [travel["angular"]] * turns)
        if kind in ("spherical", "free"):
            with pytest.raises(ValidationError, match="takes no limits"):
                Joint.model_validate(limited)
        else:
            ranged = Joint.model_validate(limited)
            limits = [dof.limits for dof in (*ranged.linear, *ranged.angular)]
            assert all(limit is not None and (limit.lower, limit.upper) == (-1.0, 2.0) for limit in limits)
    with pytest.raises(ValidationError, match="needs 0 linear and 0 angular"):
        Joint.model_validate(_design_joint("fixed", [], [angular]))
    data = neutral_pendulum_data()
    data["bodies"] = [slider("cart")]
    data["signals"] = {}
    cart = data["bodies"][0]["joint"]
    for kind, key in (("prismatic", "linear"), ("revolute", "angular")):
        unit = {"linear": "m", "angular": "rad"}[key]
        data["bodies"][0]["joint"] = {**cart, "type": kind, key: [{"lower": f"-1 {unit}", "upper": f"2 {unit}"}]}
        written = translate(model_of(data)).document["bodies"][0]["joint"]
        assert (written["lower"], written["upper"]) == ([-1.0], [2.0])
    data["bodies"][0]["joint"] = {
        **cart,
        "type": "planar",
        "linear": [{"lower": "-1 m", "upper": "2 m"}, {}],
        "angular": [{}],
    }
    with pytest.raises(UnmappableElementError, match="cart_joint"):
        translate(model_of(data))


@pytest.mark.req("LIB-028")
@pytest.mark.req("DES-023")
def test_lib_028_catalog_part_referenced_from_an_imported_step_body(tmp_path: Path) -> None:
    """A catalog part shall be referenceable from an imported STEP body, so that the body takes its component type and
    parameters from the catalog part.

    The import's catalog side, with a stand-in importer (no extra needed): `part=extrusion_2020_500mm_generic` writes
    catalog_part with the part's type; the pendulum with that body as its link loads, and the body resolves to the
    part's type and values; a body's reference to a part of another type is refused (DES-023 with OCP in
    test_des_stubs.py)."""
    folder = tmp_path / "design"
    folder.mkdir()
    step = folder / "source.step"
    step.write_bytes(b"stand-in\n")
    import_step(
        step,
        folder,
        "link",
        "aluminium_6063_t5_extrusion",
        process="extrusion",
        part="extrusion_2020_500mm_generic",
        importer=ExactImporter(),
    )
    entry: dict[str, Any] = yaml_loader().load((folder / "link.yaml").read_text(encoding="utf-8"))
    assert entry["catalog_part"] == {"type": "flexible_beam", "part": "extrusion_2020_500mm_generic"}
    assert (folder / "link.step").read_bytes() == b"stand-in\n"
    data: dict[str, Any] = yaml_loader().load((ROOT / "designs" / "pendulum" / "design.yaml").read_text("utf-8"))
    data["bodies"][0] = entry
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml_loader().dump(data, stream)
    body = load_design(folder / "design.yaml").bodies[0]
    assert body.catalog_part is not None
    registry = default_registry()
    part = registry.resolve_part(body.catalog_part.part, {})
    assert part.type == body.catalog_part.type
    assert part.values["area"] == pytest.approx(1.6e-4)
    assert part.values["second_moment"] == pytest.approx(7e-9)
    data["bodies"][0]["catalog_part"] = {"type": "payload", "part": "extrusion_2020_500mm_generic"}
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml_loader().dump(data, stream)
    with pytest.raises(DesignError, match="is not of type 'payload'"):
        load_design(folder / "design.yaml")


# ===== LIB-029: the rigid body's data =======================================


def _shape(body: Body) -> tuple[float, float, tuple[float, float, float]]:
    (shape,) = body.shapes
    assert isinstance(shape, Cylinder)
    return shape.radius, shape.length, shape.position


def _inertia(body: Body) -> tuple[float, ...]:
    held = body.inertia
    return held.ixx, held.iyy, held.izz, held.ixy, held.ixz, held.iyz


RIGID_BODY: dict[str, Callable[[Body], Any]] = {
    "mass": lambda body: body.mass,
    "center of mass": lambda body: body.com,
    "inertia": _inertia,
    "geometry": _shape,
    "material": lambda body: body.material,
}


def _edit(data: dict[str, Any], kind: str) -> Any:
    """Changes one of the five kinds of data in the design's body; returns the value the neutral model must carry."""
    (body,) = data["bodies"]
    declared = body["mass_properties"]
    if kind == "mass":
        declared["mass"] = "2.5 kg"
        return 2.5
    if kind == "center of mass":
        declared["com"] = ["0.125 m", "0.5 m", "-0.25 m"]
        return (0.125, 0.5, -0.25)
    if kind == "inertia":
        names = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        values = (0.5, 0.75, 1.0, 0.0625, 0.03125, -0.0625)
        declared["inertia"] = {name: f"{value} kg*m**2" for name, value in zip(names, values, strict=True)}
        return values
    if kind == "geometry":
        (shape,) = body["geometry"]["shapes"]
        shape.update(radius="0.0625 m", length="0.75 m", position=["0.375 m", "0 m", "0.5 m"])
        return (0.0625, 0.75, (0.375, 0.0, 0.5))
    body.update(material="bearing_steel_52100", process={"kind": "machined"})
    return "bearing_steel_52100"


@pytest.mark.req("LIB-029")
@pytest.mark.parametrize("kind", sorted(RIGID_BODY))
def test_lib_029(kind: str) -> None:
    """The rigid body type shall carry mass, center of mass, inertia, geometry and material parameters: each one given
    in the design reaches the neutral model's body as given (binary fractions, so exactly), and moves no other."""
    before = built_body(pendulum_data())
    data = pendulum_data()
    expected = _edit(data, kind)
    after = built_body(data)
    for name, read in RIGID_BODY.items():
        if name == kind:
            assert read(after) == expected
            assert read(before) != expected
        else:
            assert read(after) == read(before), name


@pytest.mark.req("LIB-029")
@pytest.mark.parametrize("field", ["material", "geometry"])
def test_a_rigid_body_without_its_material_or_geometry_does_not_load(field: str) -> None:
    data = pendulum_data()
    del data["bodies"][0][field]
    with pytest.raises(ValidationError, match=field):
        Design.model_validate(data)


def _shipped(name: str) -> dict[str, Any]:
    data: dict[str, Any] = yaml_loader().load((CATALOG_DIR / f"{name}.yaml").read_text(encoding="utf-8"))
    return data


def _refused(data: dict[str, Any], fragment: str) -> None:
    with pytest.raises(ValidationError) as caught:
        CatalogFile.model_validate(data)
    assert fragment in str(caught.value)


@pytest.mark.req("LIB-031")
def test_lib_031() -> None:
    """The library shall model rigid payloads with mass and attach point, and end effectors with capacity and attach
    and release events.

    Shipped: `payload` (category payload: mass, an `attach` mount) and `end_effector` (category end_effector:
    capacity, an `attach` mount, events attach and release); the gantry's hook is an end_effector instance on the hook
    body. Each rule is refused when broken.
    """
    registry = default_registry()
    load = registry.resolve_part("payload_2kg_generic", {})
    assert load.values["mass"] == pytest.approx(2.0)
    assert load.values["edge"] == pytest.approx(0.1)
    payload_type = load_catalog_file(CATALOG_DIR / "payload.yaml").component_type("payload")
    assert payload_type.category == "payload"
    assert [mount.name for mount in payload_type.mechanical.mounts] == ["attach"]
    hook = registry.resolve_part("hook_generic", {})
    assert hook.values["capacity"] == pytest.approx(5.0)
    effector = load_catalog_file(CATALOG_DIR / "end_effector.yaml").component_type("end_effector")
    assert effector.category == "end_effector"
    assert effector.events == ["attach", "release"]
    assert [mount.name for mount in effector.mechanical.mounts] == ["attach"]
    design = load_design(ROOT / "designs" / "gantry" / "design.yaml")
    instance = next(item for item in design.components if item.name == "hook_effector")
    assert (instance.type, instance.part) == ("end_effector", "hook_generic")
    assert [(binding.mount, binding.body) for binding in instance.mechanical] == [("attach", "hook")]

    data = _shipped("payload")
    data["types"][0]["mechanical"]["mounts"][0]["name"] = "top"
    _refused(data, "must carry an 'attach' mount")
    data = _shipped("payload")
    data["types"][0]["parameters"] = [item for item in data["types"][0]["parameters"] if item["name"] != "mass"]
    data["types"][0]["tiers"][0]["parameters"] = ["edge"]
    data["types"][0]["mechanical"]["mass"] = {"source": "geometry"}
    _refused(data, "must carry parameter 'mass'")
    data = _shipped("payload")
    data["types"][0]["events"] = ["attach"]
    _refused(data, "only an end_effector lists attach and release events")
    for kept in (["attach"], ["release"], []):
        data = _shipped("end_effector")
        data["types"][0]["events"] = kept
        _refused(data, "must list the events")
    data = _shipped("end_effector")
    data["types"][0]["events"] = ["attach", "release", "attach"]
    _refused(data, "duplicate type 'end_effector' event 'attach'")
    data = _shipped("end_effector")
    data["types"][0]["mechanical"]["mounts"][0]["name"] = "eye"
    _refused(data, "must carry an 'attach' mount")
    data = _shipped("end_effector")
    data["types"][0]["parameters"][1]["dimension"] = "[length]"
    data["types"][0]["parameters"][1]["minimum"] = "0 m"
    data["parts"][0]["values"]["capacity"] = "5 m"
    _refused(data, "parameter 'capacity' must have dimension [mass]")
    data = _shipped("end_effector")
    data["types"][0]["parameters"] = [item for item in data["types"][0]["parameters"] if item["name"] != "capacity"]
    data["types"][0]["tiers"][0]["parameters"] = ["mass"]
    data["types"][0]["ratings"]["absolute_maximums"] = []
    del data["parts"][0]["values"]["capacity"]
    data["parts"][0]["placeholders"] = []
    _refused(data, "must carry parameter 'capacity'")


@pytest.mark.req("LIB-036")
@pytest.mark.req("LIB-019")
def test_lib_036_analog_stand_in_is_withdrawn() -> None:
    """The IMU's analog stand-in is withdrawn (LIB-036's last clause, brief K2b): no `imu` type or part in the shipped
    catalog, no `imu` built-in in the core, and the serial IMU builds the six outputs in its place."""
    registry = default_registry()
    assert not registry.has_type("imu")
    assert not registry.has_part("imu_6axis_generic")
    with pytest.raises(ValueError, match="unknown built-in component type 'imu'"):
        core.make_signal_component("imu", "part", {})
    assert registry.component_type("serial_imu").plugin.cpp == "serial_imu"
