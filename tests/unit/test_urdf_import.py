"""URDF import (DES-021, DES-022, DES-024, DES-027, DES-037, DES-051): `mechsim.design.urdf`."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from ruamel.yaml import YAML

from mechsim.design.schema import load_design, validate_design_file
from mechsim.design.urdf import (
    UrdfError,
    XmlUrdfImporter,
    design_document,
    design_name,
    import_urdf,
    main,
    rpy_matrix,
    rpy_quaternion,
)

ROOT = Path(__file__).resolve().parents[2]
PENDULUM_URDF = ROOT / "tests" / "fixtures" / "urdf" / "pendulum.urdf"
MATERIAL = "aluminium_6063_t5_extrusion"
INERTIAL = (
    '<inertial><origin xyz="0 0 0"/><mass value="1"/>'
    '<inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>'
)


def _robot(body: str, name: str = "bot") -> str:
    return f'<?xml version="1.0"?>\n<robot name="{name}">\n{body}\n</robot>\n'


def _link(name: str, inertial: str = INERTIAL, extra: str = "") -> str:
    return f'<link name="{name}">{inertial}{extra}</link>'


def _joint(name: str, kind: str, parent: str, child: str, extra: str = "") -> str:
    return f'<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/>{extra}</joint>'


def _write(tmp_path: Path, text: str, name: str = "robot.urdf") -> Path:
    path = tmp_path / name
    path.write_text(text, encoding="utf-8")
    return path


def _error(tmp_path: Path, text: str) -> str:
    with pytest.raises(UrdfError) as raised:
        XmlUrdfImporter().import_file(_write(tmp_path, text))
    return str(raised.value)


def _matrix_of(quaternion: tuple[float, float, float, float]) -> list[list[float]]:
    w, x, y, z = quaternion
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def _load_yaml(path: Path) -> dict[str, object]:
    data = YAML(typ="safe", pure=True).load(path.read_text(encoding="utf-8"))
    assert isinstance(data, dict)
    return data


# ===== Bodies and joints (DES-021, DES-022) ============================


@pytest.mark.req("DES-021")
@pytest.mark.req("DES-022")
def test_pendulum_urdf_parses_into_its_bodies_and_joint() -> None:
    result = XmlUrdfImporter().import_file(PENDULUM_URDF)
    assert result.name == "pendulum"
    assert [body.name for body in result.bodies] == ["link"]
    properties = result.bodies[0].mass_properties
    # DES-022: the declared values are the design's values, unchanged.
    assert properties.mass == 1.0
    assert properties.center_of_mass == (0.25, 0.0, 0.0)
    assert properties.inertia == (5e-5, 0.020833333333333332, 0.020833333333333332, 0.0, 0.0, 0.0)
    assert len(result.joints) == 1
    joint = result.joints[0]
    assert (joint.name, joint.type, joint.parent, joint.child) == ("pivot", "revolute", "world", "link")
    assert (joint.lower, joint.upper) == (None, None)
    assert joint.axis == (0.0, 0.0, 1.0)
    assert joint.damping == 0.04520785330006282
    assert joint.position == (0.0, 0.0, 0.0)
    # -90 deg about z: (cos(-pi/4), 0, 0, sin(-pi/4)), each to the double's rounding.
    expected = (math.sqrt(0.5), 0.0, 0.0, -math.sqrt(0.5))
    for got, want in zip(joint.orientation, expected, strict=True):
        assert abs(got - want) <= 2e-16
    shape = result.bodies[0].shapes[0]
    assert (shape.shape, shape.radius, shape.length, shape.position) == ("cylinder", 0.01, 0.5, (0.25, 0.0, 0.0))


@pytest.mark.req("DES-021")
def test_rpy_is_fixed_axis_roll_pitch_yaw() -> None:
    # R = Rz(yaw) Ry(pitch) Rx(roll) at roll 0.1, pitch 0.2, yaw 0.3, by hand from
    # cr = 0.9950041652780258, sr = 0.09983341664682815, cp = 0.9800665778412416, sp = 0.19866933079506122,
    # cy = 0.955336489125606, sy = 0.29552020666133955:
    #   R11 = cy cp = 0.936293363584199          R12 = cy sp sr - sy cr = -0.275095847318244
    #   R13 = cy sp cr + sy sr = 0.218350663146334
    #   R21 = sy cp = 0.289629477625516          R22 = sy sp sr + cy cr = 0.956425085849232
    #   R23 = sy sp cr - cy sr = -0.036957013524625
    #   R31 = -sp = -0.198669330795061           R32 = cp sr = 0.097843395007256   R33 = cp cr = 0.975170327201816
    # The literals carry 15 decimals, so 1e-12 bounds their rounding plus the products' with room to spare; a wrong
    # order (Rx Ry Rz) moves R13 to sp = 0.199 and fails by far more.
    expected = [
        [0.936293363584199, -0.275095847318244, 0.218350663146334],
        [0.289629477625516, 0.956425085849232, -0.036957013524625],
        [-0.198669330795061, 0.097843395007256, 0.975170327201816],
    ]
    from_quaternion = _matrix_of(rpy_quaternion(0.1, 0.2, 0.3))
    from_matrix = rpy_matrix(0.1, 0.2, 0.3)
    for i in range(3):
        for j in range(3):
            assert abs(from_quaternion[i][j] - expected[i][j]) <= 1e-12
            assert abs(from_matrix[i][j] - expected[i][j]) <= 1e-12


@pytest.mark.req("DES-021")
def test_joint_origin_becomes_the_placement_in_the_parent_frame(tmp_path: Path) -> None:
    text = _robot(
        _link("base", "")
        + _link("arm")
        + _joint(
            "j",
            "fixed",
            "base",
            "arm",
            '<origin xyz="0.1 -0.2 0.3" rpy="0.1 0.2 0.3"/>',
        )
    )
    joint = XmlUrdfImporter().import_file(_write(tmp_path, text)).joints[0]
    assert joint.position == (0.1, -0.2, 0.3)
    # By hand, q = qz(0.3) qy(0.2) qx(0.1) with half angles 0.05, 0.1, 0.15 (cr = 0.99875026, sr = 0.04997917,
    # cp = 0.99500417, sp = 0.09983342, cy = 0.98877108, sy = 0.14943813):
    #   w = cr cp cy + sr sp sy = 0.983347443256356    x = sr cp cy - cr sp sy = 0.034270798550482
    #   y = cr sp cy + sr cp sy = 0.106020511061796    z = cr cp sy - sr sp cy = 0.143572175027392
    # 15-decimal literals: 1e-12 bounds their rounding.
    expected = (0.983347443256356, 0.034270798550482, 0.106020511061796, 0.143572175027392)
    for got, want in zip(joint.orientation, expected, strict=True):
        assert abs(got - want) <= 1e-12
    assert joint.parent == "world"


@pytest.mark.req("DES-021")
@pytest.mark.req("DES-022")
def test_inertial_rpy_turns_the_tensor_into_the_link_frame(tmp_path: Path) -> None:
    # Inertia diag(1, 2, 3) in axes turned 30 deg about z: R = Rz(30 deg), c = sqrt(3)/2, s = 1/2, and
    # I' = R I R^T: ixx = c^2 1 + s^2 2 = 1.25, iyy = s^2 1 + c^2 2 = 1.75, izz = 3,
    # ixy = c s 1 - s c 2 = -c s = -0.4330127018922193, ixz = iyz = 0. The transpose R^T I R gives ixy = +0.433, so the
    # sign tells the two apart. 1e-12 bounds the double rounding of the products of unit-scale terms.
    inertial = (
        '<inertial><origin xyz="0.1 0.2 0.3" rpy="0 0 0.5235987755982988"/><mass value="2"/>'
        '<inertia ixx="1" iyy="2" izz="3" ixy="0" ixz="0" iyz="0"/></inertial>'
    )
    text = _robot(_link("base", "") + _link("arm", inertial) + _joint("j", "fixed", "base", "arm"))
    properties = XmlUrdfImporter().import_file(_write(tmp_path, text)).bodies[0].mass_properties
    assert properties.mass == 2.0
    assert properties.center_of_mass == (0.1, 0.2, 0.3)
    for got, want in zip(properties.inertia, (1.25, 1.75, 3.0, -0.4330127018922193, 0.0, 0.0), strict=True):
        assert abs(got - want) <= 1e-12


@pytest.mark.req("DES-021")
@pytest.mark.parametrize(
    ("kind", "extra", "joint_type", "linear", "angular", "limits"),
    [
        ("fixed", "", "fixed", 0, 0, None),
        (
            "revolute",
            '<axis xyz="0 1 0"/><limit lower="-1" upper="2" effort="1" velocity="1"/>',
            "revolute",
            0,
            1,
            ("-1.0 rad", "2.0 rad"),
        ),
        ("continuous", '<axis xyz="0 1 0"/>', "revolute", 0, 1, None),
        (
            "prismatic",
            '<axis xyz="0 0 2"/><limit lower="-0.5" upper="0.5" effort="1" velocity="1"/>',
            "prismatic",
            1,
            0,
            ("-0.5 m", "0.5 m"),
        ),
        ("floating", "", "free", 3, 3, None),
        ("planar", '<axis xyz="0 0 1"/>', "planar", 2, 1, None),
    ],
)
def test_joint_types_map_to_library_types(
    tmp_path: Path, kind: str, extra: str, joint_type: str, linear: int, angular: int, limits: tuple[str, str] | None
) -> None:
    text = _robot(_link("base", "") + _link("arm") + _joint("j", kind, "base", "arm", extra))
    result = XmlUrdfImporter().import_file(_write(tmp_path, text))
    entry = design_document(result, MATERIAL, "machined")["joints"][0]
    assert entry["type"] == joint_type
    assert len(entry.get("linear", [])) == linear
    assert len(entry.get("angular", [])) == angular
    for dof in [*entry.get("linear", []), *entry.get("angular", [])]:
        if limits is None:
            assert "limits" not in dof
        else:
            assert (dof["limits"]["lower"], dof["limits"]["upper"]) == limits
    if kind == "prismatic":
        assert entry["axis"] == [0.0, 0.0, 1.0]
    out = tmp_path / "design.yaml"
    import_urdf(tmp_path / "robot.urdf", out, MATERIAL, "machined")
    assert validate_design_file(out) == []


@pytest.mark.req("DES-021")
def test_root_link_with_inertial_is_a_body_fixed_to_the_world(tmp_path: Path) -> None:
    text = _robot(_link("Base") + _link("arm") + _joint("j", "continuous", "Base", "arm", '<axis xyz="0 0 1"/>'))
    result = XmlUrdfImporter().import_file(_write(tmp_path, text))
    assert [body.name for body in result.bodies] == ["base", "arm"]
    assert [(j.name, j.type, j.parent, j.child) for j in result.joints] == [
        ("world_base", "fixed", "world", "base"),
        ("j", "revolute", "base", "arm"),
    ]


@pytest.mark.req("DES-021")
@pytest.mark.parametrize(
    ("text", "mapped"), [("Base-Link 2", "base_link_2"), ("arm", "arm"), ("A.B", "a_b"), ("2arm", None), ("_a", None)]
)
def test_names_map_to_design_names(text: str, mapped: str | None) -> None:
    assert design_name(text) == mapped


@pytest.mark.req("DES-021")
def test_bodies_and_joints_come_in_tree_order(tmp_path: Path) -> None:
    text = _robot(
        _link("c")
        + _link("base", "")
        + _link("b")
        + _joint("jc", "fixed", "b", "c")
        + _joint("jb", "fixed", "base", "b")
    )
    result = XmlUrdfImporter().import_file(_write(tmp_path, text))
    assert [body.name for body in result.bodies] == ["b", "c"]
    assert [joint.name for joint in result.joints] == ["jb", "jc"]


# ===== Structure errors (DES-021, DES-024) =============================

BAD_INERTIA = '<inertial><mass value="1"/><inertia ixx="{}" iyy="{}" izz="{}" ixy="{}" ixz="0" iyz="0"/></inertial>'
PAIR = _link("base", "") + "{}" + _joint("j", "fixed", "base", "arm")


@pytest.mark.req("DES-021")
@pytest.mark.parametrize(
    ("text", "message"),
    [
        ('<?xml version="1.0"?><model name="x"/>', "root element is <model>, not <robot>"),
        ("<robot", "not well-formed XML"),
        (_robot(PAIR.format(_link("arm", ""))), "link 'arm': no <inertial>"),
        (_robot(PAIR.format(_link("arm", '<inertial><mass value="nan"/></inertial>'))), "link 'arm' mass"),
        (_robot(PAIR.format(_link("arm", '<inertial><mass value="inf"/></inertial>'))), "must be finite"),
        (_robot(PAIR.format(_link("arm", '<inertial><mass value="0"/></inertial>'))), "link 'arm': mass must be"),
        (_robot(PAIR.format(_link("arm", '<inertial><mass value="-1"/></inertial>'))), "link 'arm': mass must be"),
        (_robot(PAIR.format(_link("arm", '<inertial><mass value="1"/></inertial>'))), "link 'arm': <inertial> has no"),
        (_robot(PAIR.format(_link("arm", "<inertial><inertia/></inertial>"))), "link 'arm': <inertial> has no <mass>"),
        (_robot(PAIR.format(_link("arm", BAD_INERTIA.format(1, 1, 1, 2)))), "link 'arm': inertia tensor is not posi"),
        (_robot(PAIR.format(_link("arm", BAD_INERTIA.format(0, 1, 1, 0)))), "link 'arm': inertia tensor is not posi"),
        (_robot(PAIR.format(_link("arm", BAD_INERTIA.format(1, 1, 3, 0)))), "link 'arm': inertia violates the tri"),
        (_robot(PAIR.format(_link("arm", BAD_INERTIA.format(3, 1, 1, 0)))), "link 'arm': inertia violates the tri"),
        (_robot(PAIR.format(_link("arm", BAD_INERTIA.format(1, 3, 1, 0)))), "link 'arm': inertia violates the tri"),
        (_robot(PAIR.format(_link("arm") + _link("arm"))), "link 'arm': duplicate link name"),
        (_robot(PAIR.format(_link("arm") + _link("ARM"))), "link 'ARM': maps to 'arm', as link 'arm' does"),
        (_robot(PAIR.format(_link("arm") + _link("2x"))), "link '2x': name does not map"),
        (
            _robot(PAIR.format(_link("arm") + _link("b")) + _joint("j", "fixed", "arm", "b")),
            "joint 'j': duplicate joint name",
        ),
        (
            _robot(PAIR.format(_link("arm") + _link("b")) + _joint("J", "fixed", "arm", "b")),
            "joint 'J': maps to 'j', as joint 'j' does",
        ),
        (_robot(_link("base", "") + _joint("j", "fixed", "base", "ghost")), "joint 'j': child link 'ghost' is not"),
        (_robot(_link("base", "") + _link("a") + _joint("j", "fixed", "ghost", "a")), "joint 'j': parent link 'ghos"),
        (_robot(_link("base", "") + _link("a") + _joint("j", "fixed", "a", "a")), "joint 'j': joins link 'a' to it"),
        (
            _robot(_link("a") + _link("b") + _joint("j1", "fixed", "a", "b") + _joint("j2", "fixed", "b", "a")),
            "kinematic loop: every link is a joint's child",
        ),
        (
            _robot(
                _link("base", "")
                + _link("a")
                + _link("b")
                + _link("c")
                + _joint("j1", "fixed", "base", "a")
                + _joint("j2", "fixed", "b", "c")
                + _joint("j3", "fixed", "c", "b")
            ),
            "kinematic loop through links 'b', 'c'",
        ),
        (
            _robot(
                _link("base", "")
                + _link("a")
                + _link("b")
                + _joint("j1", "fixed", "base", "b")
                + _joint("j2", "fixed", "a", "b")
            ),
            "joint 'j2': link 'b' is already the child of joint 'j1'",
        ),
        (_robot(_link("base", "") + _link("a") + _link("b") + _joint("j", "fixed", "base", "a")), "more than one root"),
        (
            _robot(PAIR.format(_link("arm") + _link("World")) + _joint("jw", "fixed", "arm", "World")),
            "link 'World': the name 'world' is the world",
        ),
        (_robot(_link("world", "")), "has no body: its only link is the world"),
        (_robot(""), "robot has no <link>"),
        (_robot("<link/>"), "a <link> has no name"),
        (
            _robot(_link("base", "") + _link("arm") + _joint("j", "revolute", "base", "arm")),
            "joint 'j': a revolute joint needs <limit>",
        ),
        (
            _robot(_link("base", "") + _link("arm") + _joint("j", "prismatic", "base", "arm")),
            "joint 'j': a prismatic joint needs <limit>",
        ),
        (
            _robot(
                _link("base", "")
                + _link("arm")
                + _joint("j", "revolute", "base", "arm", '<limit lower="1" upper="1"/>')
            ),
            "joint 'j': limit lower 1.0 must be below upper 1.0",
        ),
        (
            _robot(_link("base", "") + _link("arm") + _joint("j", "continuous", "base", "arm", '<axis xyz="0 0 0"/>')),
            "joint 'j': axis is the zero vector",
        ),
        (
            _robot(_link("base", "") + _link("arm") + _joint("j", "fixed", "base", "arm", '<dynamics damping="-1"/>')),
            "joint 'j': dynamics damping and friction must not be negative",
        ),
        (
            _robot(_link("base", "") + _link("arm") + _joint("j", "fixed", "base", "arm", '<origin xyz="1 2"/>')),
            "joint 'j' origin: xyz needs 3 numbers",
        ),
    ],
)
def test_structure_errors_name_the_element(tmp_path: Path, text: str, message: str) -> None:
    error = _error(tmp_path, text)
    assert message in error
    assert str(tmp_path / "robot.urdf") in error


@pytest.mark.req("DES-024")
@pytest.mark.parametrize("kind", ["gearbox", "spherical", "free", "Revolute"])
def test_joint_type_without_library_type_is_rejected_naming_the_joint(tmp_path: Path, kind: str) -> None:
    text = _robot(_link("base", "") + _link("arm") + _joint("elbow", kind, "base", "arm"))
    assert f"joint 'elbow': type '{kind}' has no library joint type (DES-024)" in _error(tmp_path, text)


@pytest.mark.req("DES-024")
def test_joint_without_type_is_rejected_naming_the_joint(tmp_path: Path) -> None:
    text = _robot(
        _link("base", "") + _link("arm") + '<joint name="elbow"><parent link="base"/><child link="arm"/></joint>'
    )
    assert "joint 'elbow': type None has no library joint type" in _error(tmp_path, text)


@pytest.mark.req("DES-024")
def test_mimic_is_rejected_naming_the_joint(tmp_path: Path) -> None:
    text = _robot(
        _link("base", "")
        + _link("a")
        + _link("b")
        + _joint("ja", "continuous", "base", "a")
        + _joint("jb", "continuous", "base", "b", '<mimic joint="ja" multiplier="2"/>')
    )
    assert "joint 'jb': <mimic> has no library equivalent (DES-024)" in _error(tmp_path, text)


# ===== Mesh references (DES-051, DES-027) ==============================


def _mesh_link(visual: str, collision: str) -> str:
    extra = (
        f'<visual><geometry><mesh filename="{visual}"/></geometry></visual>'
        f'<collision><geometry><mesh filename="{collision}" scale="1 1 1"/></geometry></collision>'
    )
    return _robot(_link("base", "") + _link("arm", INERTIAL, extra) + _joint("j", "fixed", "base", "arm"))


@pytest.mark.req("DES-051")
def test_mesh_references_resolve_relative_to_the_urdf_and_are_not_read(tmp_path: Path) -> None:
    folder = tmp_path / "robot"
    (folder / "meshes").mkdir(parents=True)
    # Not mesh data: the importer must never parse it.
    (folder / "meshes" / "arm.stl").write_bytes(b"\x00not a mesh")
    (folder / "meshes" / "arm_hull.stl").write_bytes(b"")
    urdf = _write(folder, _mesh_link("meshes/arm.stl", "file://meshes/arm_hull.stl"))
    result = XmlUrdfImporter().import_file(urdf)
    meshes = result.bodies[0].meshes
    assert [(mesh.role, mesh.reference, mesh.path) for mesh in meshes] == [
        ("visual", "meshes/arm.stl", str(folder / "meshes" / "arm.stl")),
        ("collision", "file://meshes/arm_hull.stl", str(folder / "meshes" / "arm_hull.stl")),
    ]
    assert result.bodies[0].shapes == []
    out_folder = tmp_path / "designs" / "arm"
    out_folder.mkdir(parents=True)
    out = out_folder / "design.yaml"
    import_urdf(urdf, out, MATERIAL, "machined")
    text = out.read_bytes().decode("utf-8")
    assert "#   arm visual: ../../robot/meshes/arm.stl (URDF: meshes/arm.stl)" in text
    assert "#   arm collision: ../../robot/meshes/arm_hull.stl (URDF: file://meshes/arm_hull.stl)" in text
    data = _load_yaml(out)
    assert data["status"] == "draft"
    assert data["bodies"][0]["geometry"] == "${arm_geometry}"  # type: ignore[index]
    assert data["open_parameters"][0]["name"] == "arm_geometry"  # type: ignore[index]
    assert validate_design_file(out) == []


@pytest.mark.req("DES-051")
@pytest.mark.req("DES-027")
@pytest.mark.parametrize(
    ("visual", "collision", "missing"),
    [
        ("gone.stl", "here.stl", "visual mesh file 'gone.stl'"),
        ("here.stl", "gone.dae", "collision mesh file 'gone.dae'"),
    ],
)
def test_missing_mesh_file_is_an_error_naming_it(tmp_path: Path, visual: str, collision: str, missing: str) -> None:
    (tmp_path / "here.stl").write_bytes(b"")
    error = _error(tmp_path, _mesh_link(visual, collision))
    assert f"link 'arm': missing {missing}" in error


@pytest.mark.req("DES-051")
def test_package_uri_is_an_error_naming_the_file(tmp_path: Path) -> None:
    error = _error(tmp_path, _mesh_link("package://bot/meshes/arm.stl", "x.stl"))
    assert "visual mesh 'package://bot/meshes/arm.stl': package:// references cannot be resolved" in error


@pytest.mark.req("DES-051")
def test_mesh_without_filename_is_an_error(tmp_path: Path) -> None:
    text = _robot(
        _link("base", "")
        + _link("arm", INERTIAL, "<visual><geometry><mesh/></geometry></visual>")
        + _joint("j", "fixed", "base", "arm")
    )
    assert "link 'arm': a <visual> mesh has no filename" in _error(tmp_path, text)


@pytest.mark.req("DES-021")
@pytest.mark.parametrize(
    ("geometry", "message"),
    [
        ("", "link 'arm': a <collision> has no <geometry>"),
        ('<geometry><capsule radius="1" length="1"/></geometry>', "is not a box, cylinder, sphere or mesh"),
        ('<geometry><box size="1 0 1"/></geometry>', "link 'arm': box size must be positive"),
        ('<geometry><sphere radius="-1"/></geometry>', "link 'arm': sphere radius must be positive"),
        ('<geometry><cylinder radius="1"/></geometry>', "link 'arm' cylinder: missing length"),
    ],
)
def test_bad_collision_geometry_is_an_error(tmp_path: Path, geometry: str, message: str) -> None:
    text = _robot(
        _link("base", "")
        + _link("arm", INERTIAL, f"<collision>{geometry}</collision>")
        + _joint("j", "fixed", "base", "arm")
    )
    assert message in _error(tmp_path, text)


@pytest.mark.req("DES-021")
def test_collision_primitives_become_design_primitives(tmp_path: Path) -> None:
    collision = (
        '<collision><origin xyz="0 0 0.5"/><geometry><box size="0.1 0.2 0.3"/></geometry></collision>'
        '<collision><geometry><sphere radius="0.05"/></geometry></collision>'
        '<visual><geometry><box size="9 9 9"/></geometry></visual>'
    )
    text = _robot(_link("base", "") + _link("arm", INERTIAL, collision) + _joint("j", "fixed", "base", "arm"))
    result = XmlUrdfImporter().import_file(_write(tmp_path, text))
    shapes = design_document(result, MATERIAL, "machined")["bodies"][0]["geometry"]["shapes"]
    assert shapes == [
        {
            "shape": "box",
            "position": ["0.0 m", "0.0 m", "0.5 m"],
            "orientation": [1.0, 0.0, 0.0, 0.0],
            "size": ["0.1 m", "0.2 m", "0.3 m"],
        },
        {
            "shape": "sphere",
            "position": ["0.0 m", "0.0 m", "0.0 m"],
            "orientation": [1.0, 0.0, 0.0, 0.0],
            "radius": "0.05 m",
        },
    ]


# ===== Design file (DES-037, units, determinism) =======================


@pytest.mark.req("DES-021")
@pytest.mark.req("DES-022")
def test_written_design_carries_explicit_units_and_loads(tmp_path: Path) -> None:
    out = tmp_path / "design.yaml"
    import_urdf(PENDULUM_URDF, out, MATERIAL, "extrusion")
    data = _load_yaml(out)
    body = data["bodies"][0]  # type: ignore[index]
    assert body["mass_properties"]["mass"] == "1.0 kg"
    assert body["mass_properties"]["com"] == ["0.25 m", "0.0 m", "0.0 m"]
    assert body["mass_properties"]["inertia"]["iyy"] == "0.020833333333333332 kg*m**2"
    joint = data["joints"][0]  # type: ignore[index]
    assert joint["angular"] == [
        {"friction": "0.0 N*m", "damping": "0.04520785330006282 N*m*s/rad", "backlash": "0.0 rad"}
    ]
    assert data["environment"] == {
        "gravity": ["0.0 m/s**2", "0.0 m/s**2", "-9.81 m/s**2"],
        "ambient_temperature": "298.15 K",
    }
    assert data["status"] == "release"
    design = load_design(out)
    assert design.bodies[0].material == MATERIAL
    assert design.joints[0].parent == "world"


@pytest.mark.req("DES-037")
@pytest.mark.parametrize(
    ("material", "process", "field"), [(None, "extrusion", "material"), (MATERIAL, None, "process")]
)
def test_body_without_material_or_process_is_rejected_at_load_not_import(
    tmp_path: Path, material: str | None, process: str | None, field: str
) -> None:
    out = tmp_path / "design.yaml"
    import_urdf(PENDULUM_URDF, out, material, process)
    assert field not in _load_yaml(out)["bodies"][0]  # type: ignore[index]
    errors = validate_design_file(out)
    assert any(f"bodies.0.{field}" in error or f"bodies[0].{field}" in error for error in errors), errors


@pytest.mark.req("DES-037")
def test_unknown_process_is_rejected(tmp_path: Path) -> None:
    with pytest.raises(UrdfError) as raised:
        import_urdf(PENDULUM_URDF, tmp_path / "design.yaml", MATERIAL, "printed")
    assert "process 'printed' must be one of machined, molded, extrusion" in str(raised.value)


@pytest.mark.req("DES-021")
def test_import_is_byte_identical_twice(tmp_path: Path) -> None:
    first = tmp_path / "a.yaml"
    second = tmp_path / "b.yaml"
    import_urdf(PENDULUM_URDF, first, MATERIAL, "extrusion")
    import_urdf(PENDULUM_URDF, second, MATERIAL, "extrusion")
    assert first.read_bytes() == second.read_bytes()


@pytest.mark.req("DES-021")
def test_module_command_writes_the_design_and_reports_errors(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    out = tmp_path / "design.yaml"
    assert main([str(PENDULUM_URDF), "--out", str(out), "--material", MATERIAL, "--process", "extrusion"]) == 0
    assert validate_design_file(out) == []
    bad = _write(tmp_path, _robot(_link("base", "")), "bad.urdf")
    assert main([str(bad), "--out", str(tmp_path / "bad.yaml")]) == 2
    assert "its only link is the world" in capsys.readouterr().err
    assert not (tmp_path / "bad.yaml").exists()
    missing = tmp_path / "missing.urdf"
    assert main([str(missing), "--out", str(out)]) == 2
    assert "cannot read" in capsys.readouterr().err


# ===== Review fix round: principal moments, root link, branches ========


@pytest.mark.req("DES-021")
def test_triangle_inequality_is_checked_on_the_principal_moments(tmp_path: Path) -> None:
    # Diagonal (1, 1.75, 1.75) passes a diagonal-only check, but iyz = 0.75 couples y and z: the y-z block
    # [[1.75, 0.75], [0.75, 1.75]] has eigenvalues 1.75 +/- 0.75, so the principal moments are (1, 1, 2.5), and
    # 1 + 1 < 2.5 breaks the triangle inequality.
    inertial = (
        '<inertial><mass value="1"/><inertia ixx="1" iyy="1.75" izz="1.75" ixy="0" ixz="0" iyz="0.75"/></inertial>'
    )
    text = _robot(_link("base", "") + _link("arm", inertial) + _joint("j", "fixed", "base", "arm"))
    assert "link 'arm': inertia violates the triangle inequality on its principal moments" in _error(tmp_path, text)


@pytest.mark.req("DES-021")
def test_off_diagonal_inertia_that_is_not_positive_definite_is_rejected(tmp_path: Path) -> None:
    # ixx = iyy = izz = 1, iyz = 1: the y-z block [[1, 1], [1, 1]] has eigenvalue 0, so the tensor is singular.
    inertial = '<inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="1"/></inertial>'
    text = _robot(_link("base", "") + _link("arm", inertial) + _joint("j", "fixed", "base", "arm"))
    assert "link 'arm': inertia tensor is not positive definite" in _error(tmp_path, text)


@pytest.mark.req("DES-021")
def test_root_world_joint_name_collision_is_an_error(tmp_path: Path) -> None:
    text = _robot(_link("base") + _link("arm") + _joint("world_base", "fixed", "base", "arm"))
    assert "joint 'world_base': the root link's world joint collides with a joint" in _error(tmp_path, text)


@pytest.mark.req("DES-021")
@pytest.mark.parametrize("tag", ["parent", "child"])
def test_joint_without_parent_or_child_is_an_error(tmp_path: Path, tag: str) -> None:
    ends = {"parent": '<child link="arm"/>', "child": '<parent link="base"/>'}
    text = _robot(_link("base", "") + _link("arm") + f'<joint name="j" type="fixed">{ends[tag]}</joint>')
    assert f"joint 'j': missing <{tag} link=...>" in _error(tmp_path, text)


@pytest.mark.req("DES-021")
def test_world_named_link_with_inertial_is_an_error(tmp_path: Path) -> None:
    text = _robot(_link("world") + _link("arm") + _joint("j", "fixed", "world", "arm"))
    assert "link 'world': the world link carries no <inertial>" in _error(tmp_path, text)


@pytest.mark.req("DES-051")
@pytest.mark.req("DES-027")
def test_world_root_link_meshes_are_kept_and_checked(tmp_path: Path) -> None:
    visual = '<visual><geometry><mesh filename="{}"/></geometry></visual>'
    text = _robot(
        _link("base", "", visual.format("base.stl")) + _link("arm") + _joint("j", "fixed", "base", "arm"), "bot"
    )
    assert "link 'base': missing visual mesh file 'base.stl'" in _error(tmp_path, text)
    (tmp_path / "base.stl").write_bytes(b"")
    result = XmlUrdfImporter().import_file(tmp_path / "robot.urdf")
    assert [(mesh.role, mesh.reference, mesh.path) for mesh in result.world_meshes] == [
        ("visual", "base.stl", str(tmp_path / "base.stl"))
    ]
    out = tmp_path / "design.yaml"
    import_urdf(tmp_path / "robot.urdf", out, MATERIAL, "machined")
    assert "#   world visual: base.stl (URDF: base.stl)" in out.read_bytes().decode("utf-8")


@pytest.mark.req("DES-051")
def test_world_root_link_collision_primitive_is_refused_naming_it(tmp_path: Path) -> None:
    collision = '<collision><geometry><box size="1 1 1"/></geometry></collision>'
    text = _robot(_link("base", "", collision) + _link("arm") + _joint("j", "fixed", "base", "arm"))
    message = _error(tmp_path, text)
    assert "link 'base': the root link is the world, and the design model holds no collision shapes" in message
    assert message.endswith("give the link an <inertial> so it becomes a body fixed to the world")


@pytest.mark.req("DES-021")
def test_status_follows_open_geometry(tmp_path: Path) -> None:
    out = tmp_path / "design.yaml"
    import_urdf(PENDULUM_URDF, out, MATERIAL, "extrusion")
    data = _load_yaml(out)
    assert (data["status"], data["version"], data["source_hash"]) == ("release", "0.1.0", "unset")
    assert "open_parameters" not in data
    text = _robot(_link("base", "") + _link("arm") + _joint("j", "fixed", "base", "arm"))
    import_urdf(_write(tmp_path, text), out, MATERIAL, "machined")
    data = _load_yaml(out)
    assert data["status"] == "draft"
    assert [item["name"] for item in data["open_parameters"]] == ["arm_geometry"]  # type: ignore[union-attr]


@pytest.mark.req("DES-021")
def test_written_design_uses_lf_on_every_platform_even_from_a_crlf_urdf(tmp_path: Path) -> None:
    crlf = tmp_path / "crlf.urdf"
    crlf.write_bytes(PENDULUM_URDF.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
    assert b"\r\n" in crlf.read_bytes()
    from_lf = tmp_path / "lf.yaml"
    from_crlf = tmp_path / "crlf.yaml"
    import_urdf(PENDULUM_URDF, from_lf, MATERIAL, "extrusion")
    import_urdf(crlf, from_crlf, MATERIAL, "extrusion")
    assert b"\r" not in from_lf.read_bytes()
    assert b"\r" not in from_crlf.read_bytes()
    assert from_crlf.read_bytes() == from_lf.read_bytes().replace(b"URDF pendulum.urdf", b"URDF crlf.urdf")
