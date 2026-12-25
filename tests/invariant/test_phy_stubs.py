"""Invariant tier stubs for the physics adapter spec (PHY), strict xfail until converted."""

import ast
import json
import math
import re
import struct
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from mechsim import _core as core
from mechsim.physics.native.prepare import prepare_model as prepare_native
from mechsim.physics.neutral import PhysicsModel, from_yaml
from mechsim.record.archive import RunArchive

PENDULUM = (Path(__file__).resolve().parents[2] / "schemas/examples/physics_model.pendulum.yaml").read_text()
ORIGIN = ("0 m", "0 m", "0 m")
INERTIA = {"ixx": "0.001 kg*m**2", "iyy": "0.001 kg*m**2", "izz": "0.001 kg*m**2"}


def _body(name: str, mass: str, joint: dict[str, Any], shapes: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    return {
        "name": name,
        "mass": mass,
        "com": ORIGIN,
        "inertia": INERTIA,
        "material": "steel",
        "parent": "world",
        "joint": joint,
        "shapes": shapes or [],
    }


def _base() -> dict[str, Any]:
    data = from_yaml(PENDULUM).model_dump(mode="json")
    data["gravity"] = ("0 m/s**2", "0 m/s**2", "-9.81 m/s**2")
    data["signals"] = {}
    return data


def driven() -> PhysicsModel:
    """A rotor driving a carriage through a compliant belt under a varying shaft torque."""
    data = _base()
    data["bodies"] = [
        _body("rotor", "0.1 kg", {"name": "spindle", "type": "revolute", "position": ORIGIN, "axis": (0, 0, 1)}),
        _body("carriage", "1 kg", {"name": "slide", "type": "prismatic", "position": ORIGIN, "axis": (1, 0, 0)}),
    ]
    data["transmissions"] = [
        {
            "name": "belt",
            "type": "belt_pulley",
            "shaft_joint": "spindle",
            "driven_joint": "slide",
            "efficiency": 0.9,
            "pulley_radius": "0.02 m",
            "stiffness": "1e5 N/m",
        }
    ]
    return PhysicsModel.model_validate(data)


def contact() -> PhysicsModel:
    """A box dropped onto the floor from 1 cm, tilted, so corners land one after another and friction acts."""
    data = _base()
    shape = {"shape": "box", "size": ("0.1 m", "0.1 m", "0.1 m"), "material": "steel"}
    half = 0.03
    turn = (math.cos(half), 0.8 * math.sin(half), 0.6 * math.sin(half), 0.0)
    joint = {"name": "drop", "type": "free", "position": ("0 m", "0 m", "0.06 m"), "orientation": turn}
    data["bodies"] = [_body("box", "2 kg", joint, [shape])]
    data["world_shapes"] = [{"shape": "plane", "material": "steel"}]
    data["contacts"] = {"default": {"stiffness": "1e5 N/m", "damping": "1e3 N*s/m", "friction": 0.5}}
    return PhysicsModel.model_validate(data)


def rope() -> PhysicsModel:
    """A load released at 0.2 rad on an unstretched rope: the first stretch overshoots towards 2 m g = 19.6 N and the
    rope snaps at 14 N."""
    data = _base()
    swing = 0.2
    start = (f"{math.sin(swing)} m", "0 m", f"{-math.cos(swing)} m")
    data["bodies"] = [_body("load", "1 kg", {"name": "hang", "type": "free", "position": start})]
    data["ropes"] = [
        {
            "name": "line",
            "from_body": "world",
            "from_point": ORIGIN,
            "to_body": "load",
            "to_point": ORIGIN,
            "segments": 4,
            "axial_stiffness": "1e5 N",
            "damping": "20 N*s",
            "mass_per_length": "0.01 kg/m",
            "rest_length": "1 m",
            "breaking_tension": "14 N",
        }
    ]
    return PhysicsModel.model_validate(data)


def member() -> PhysicsModel:
    """A cantilever on a fixed base, released from its straight start under gravity: the chain swings and its
    end-loads and node poses change every step."""
    data = _base()
    data["bodies"] = [_body("base", "1 kg", {"name": "mount", "type": "fixed", "position": ORIGIN})]
    section = {
        "elastic_modulus": "2e11 Pa",
        "second_moment_of_area": "1e-8 m**4",
        "density": "7800 kg/m**3",
        "area": "1e-4 m**2",
        "length": "1 m",
    }
    data["lumped_members"] = [
        {"name": "arm", "parent": "base", "position": ORIGIN, "section": section, "root": "clamped", "end": "free"}
    ]
    return PhysicsModel.model_validate(data)


def _load(model: PhysicsModel, adapter: str) -> Any:
    physics = core.make_physics_adapter(adapter)
    native = prepare_native(model, None, 1e-3)
    physics.load(core.PreparedModel(native.model_json, "", native.version), core.Rate(1000))
    return physics


def _drive(physics: Any, n: int) -> None:
    inputs = core.PhysicsInputs()
    inputs.generalized_forces = [0.002 * math.sin(n / 40.0), 0.0]
    physics.set_inputs(inputs)


def _joint_drive(physics: Any, n: int) -> None:
    """A real joint drive on the belt's shaft toward a moving rest (PHY-034), plus a small varying shaft torque."""
    inputs = core.PhysicsInputs()
    inputs.generalized_forces = [0.001 * math.sin(n / 30.0), 0.0]
    inputs.joint_drives = [core.JointDrive(0, 0.5 * math.sin(n / 50.0), 1.0, 0.05, n % 97 != 0)]
    physics.set_inputs(inputs)


def _no_inputs(physics: Any, n: int) -> None:
    del physics, n


def _bits(values: list[float]) -> bytes:
    return struct.pack(f"<{len(values)}d", *values)


def _record(out: Any) -> bytes:
    values: list[float] = [float(out.steps)]
    for body in out.bodies:
        values += [*body.position, *body.orientation, *body.angular_velocity, *body.linear_velocity]
    for joint in out.joints:
        values += [*joint.generalized_force, *joint.reaction.moment, *joint.reaction.force]
    for item in out.contacts:
        values += [float(item.body_a), float(item.body_b), *item.point, *item.force]
    for item in out.members:
        values += [*item.start.moment, *item.start.force, *item.end.moment, *item.end.force]
    for item in out.ropes:
        values += [item.tension, item.max_tension, float(item.slack)]
    for item in out.transmissions:
        values += [item.slip, item.shaft_load_torque, item.force, item.stretch]
    for item in out.model_changes:
        values += [float(int(item.kind)), float(item.index), item.value]
    values += list(out.joint_positions)
    values += [item.torque for item in out.joint_drive_torques]
    return _bits(values)


def _run(model: PhysicsModel, adapter: str, inputs: Callable[[Any, int], None], steps: int) -> list[bytes]:
    physics = _load(model, adapter)
    rows: list[bytes] = []
    for n in range(steps):
        inputs(physics, n)
        physics.step()
        rows.append(_record(physics.outputs()))
    return rows


CASES = [
    ("driven", driven, _drive, "native"),
    ("joint-drive", driven, _joint_drive, "native"),
    ("member", member, _no_inputs, "native"),
    ("contact", contact, _no_inputs, "native"),
    ("rope", rope, _no_inputs, "native"),
]


@pytest.mark.req("PHY-010")
@pytest.mark.parametrize(("name", "model", "inputs", "adapter"), CASES, ids=[f"{c[0]}-{c[3]}" for c in CASES])
def test_phy_010_run_twice_bitwise(
    name: str, model: Callable[[], PhysicsModel], inputs: Callable[[Any, int], None], adapter: str
) -> None:
    """The same neutral model and inputs run twice on one adapter give identical outputs at every step, bit for bit:
    a driven transmission (a varying shaft torque through a compliant belt), a real joint drive on that shaft
    toward a moving rest (disabled every 97th tick), a lumped cantilever (end-loads and node poses), a contact case
    (a tilted box landing on the floor, friction and per-corner contacts) and a rope case (a swinging load whose rope
    snaps)."""
    first = _run(model(), adapter, inputs, 600)
    second = _run(model(), adapter, inputs, 600)
    assert len(first) == len(second) == 600
    for step, (a, b) in enumerate(zip(first, second, strict=True)):
        assert a == b, f"{name} on {adapter}: step {step + 1} differs"


_BRIDGE_MODULES = ("mujoco", "mechsim.physics.mujoco")
ROOT = Path(__file__).resolve().parents[2]
_MUJOCO_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]mujoco', re.MULTILINE)


def _is_bridge(module: str) -> bool:
    return any(module == name or module.startswith(f"{name}.") for name in _BRIDGE_MODULES)


@pytest.mark.req("PHY-026")
def test_phy_026_nothing_imports_mujoco() -> None:
    """After retirement, no runtime code path shall import MuJoCo (ADR 0004, retired 2026-11-15): no module in the
    repository imports MuJoCo or the retired bridge package at any depth, dynamic imports included (the import
    checker's rule, run over the whole tree), and the bridge package is gone."""
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        import check_imports
    finally:
        sys.path.remove(str(ROOT / "tools"))
    found = check_imports.check_paths([ROOT], ROOT)
    offenders = [str(violation) for violation in found if "mujoco" in violation.message]
    assert offenders == []
    assert not (ROOT / "mechsim" / "physics" / "mujoco").exists()
    for path in sorted((ROOT / "mechsim").rglob("*.py")):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            names: list[str] = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            if isinstance(node, ast.ImportFrom) and node.module is not None and node.level == 0:
                names = [node.module, *(f"{node.module}.{alias.name}" for alias in node.names)]
            for name in names:
                assert not _is_bridge(name), f"{path.relative_to(ROOT)}:{node.lineno}: {name}"


@pytest.mark.req("PHY-026")
def test_phy_026_a_run_loads_no_mujoco_module(tmp_path: Path) -> None:
    """A run through the CLI, in a fresh interpreter, loads no MuJoCo or bridge module (the pendulum release case P1)
    and the extension offers no MuJoCo adapter."""
    script = (
        "import sys\n"
        "from mechsim.cli import main\n"
        "from mechsim import _core\n"
        f"case = {str(ROOT / 'test_cases' / 'pendulum' / 'P1_period.yaml')!r}\n"
        f"code = main(['run', case, '--out', {str(tmp_path)!r}])\n"
        f"print('LOADED', sorted(m for m in sys.modules if m == 'mujoco' or m.startswith(('mujoco.', "
        f"'mechsim.physics.mujoco'))))\n"
        "print('ADAPTERS', _core.physics_adapter_names(), hasattr(_core, 'MujocoAdapter'))\n"
        "sys.exit(code)\n"
    )
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False, cwd=ROOT)
    assert result.returncode == 0, result.stderr
    # The report prints the line's plain text; the archive has the adapter's name and the line itself (SCO-013).
    (path,) = tmp_path.glob("*.h5")
    with RunArchive(path) as archive:
        assert archive.identity.physics_adapter == "native"
        assert json.loads(archive.extra["approximations"])[0] == "physics adapter: native"
    assert "LOADED []" in result.stdout
    assert "ADAPTERS ['native', 'null'] False" in result.stdout


@pytest.mark.req("PHY-011")
@pytest.mark.req("PHY-026")
def test_phy_011_no_mujoco_header_anywhere() -> None:
    """C++ side of PHY-011 and PHY-026 (ADR 0004): no source under `core/`, `firmware/` or `board_interface/`
    includes a MuJoCo header, and the stepping adapter's directory is gone; the Python side is the import
    checker's test."""
    offenders = []
    for top in ("core", "firmware", "board_interface"):
        for path in sorted((ROOT / top).rglob("*")):
            if path.suffix not in {".c", ".cc", ".cpp", ".h", ".hpp"} or "build" in path.relative_to(ROOT).parts:
                continue
            if _MUJOCO_INCLUDE.search(path.read_text(encoding="utf-8", errors="replace")):
                offenders.append(path.relative_to(ROOT).as_posix())
    assert offenders == []
    assert not (ROOT / "core" / "physics" / "mujoco").exists()
    assert not (ROOT / "core" / "cmake" / "MuJoCo.cmake").exists()


@pytest.mark.req("PHY-011")
@pytest.mark.req("PHY-026")
@pytest.mark.parametrize(
    ("line", "fires"),
    [
        ("#include <mujoco/mujoco.h>", True),
        ('#include "mujoco.h"', True),
        ("  #  include <mujoco/mjdata.h>", True),
        ("int x;\n\t#include <mujoco/mujoco.h>\n", True),
        ("#include <mujocolike.h>", True),
        ("// #include <mujoco/mujoco.h>", False),
        ("the mujoco include was removed; see #include notes on mujoco", False),
        ('const char* text = "#include <mujoco/mujoco.h>";', False),
        ("#include <Eigen/Dense>", False),
    ],
)
def test_phy_011_the_include_check_fires_on_a_mujoco_include(line: str, fires: bool) -> None:
    """The C++ include check has a firing case (a regex that matches nothing would pass the scan above): an include
    directive naming a MuJoCo header fires, at any indentation and spacing; a commented-out line, prose and a string
    do not. The match is a prefix match on purpose (PHY-026): any include path beginning `mujoco` fires, so
    `<mujocolike.h>` does; bare `mj*.h` headers and path-prefixed includes are not matched. The CI step's grep
    (`.github/workflows/cpp.yml`) uses the same pattern."""
    assert (_MUJOCO_INCLUDE.search(line) is not None) == fires
    workflow = (ROOT / ".github" / "workflows" / "cpp.yml").read_text(encoding="utf-8")
    assert f"grep -rnE '{_MUJOCO_INCLUDE.pattern}'" in workflow
