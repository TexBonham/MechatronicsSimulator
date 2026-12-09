"""ENG stubs, reference tier (T3); Catch2 tests replace them with the C++ code."""

import math
from pathlib import Path
from typing import Any

import mechsim._core_ext as core
import pytest

from mechsim.physics.native import _engine as eng
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.neutral import from_yaml

_ROOT = Path(__file__).resolve().parents[2]


def _geometry(kind: str, position: tuple[float, float, float], body: int = -1) -> Any:
    g = eng.Geometry()
    g.kind = kind
    g.position = position
    g.body = body
    g.material = "steel"
    return g


@pytest.mark.req("ENG-019")
def test_eng_019() -> None:
    """The engine's collision detection shall agree with the closed-form contact set on contact existence, normal and
    penetration depth (ruling 23).
    """
    # Oracle: the closed-form contact set (ruling 23). Tolerance
    # (proposed): 1e-9 m depth, 1e-6 rad normal.
    # Sphere r 0.2 at z 0.15 over the floor: depth 0.05, normal sphere to plane -z.
    sphere = _geometry("sphere", (1.0, -2.0, 0.15))
    sphere.radius = 0.2
    found = eng.collide(sphere, _geometry("plane", (0.0, 0.0, 0.0)))
    print(f"sphere-plane: depth target 0.05, measured {found[0].depth!r}")
    assert len(found) == 1
    assert abs(found[0].depth - 0.05) <= 1e-9
    assert math.acos(min(1.0, -found[0].normal[2])) <= 1e-6
    # Box size (0.2, 0.4, 0.6) at z 0.25: its four bottom corners at z -0.05, depth 0.05 each.
    box = _geometry("box", (0.0, 0.0, 0.25))
    box.size = (0.2, 0.4, 0.6)
    found = eng.collide(box, _geometry("plane", (0.0, 0.0, 0.0)))
    assert len(found) == 4
    for c in found:
        assert abs(c.depth - 0.05) <= 1e-9


@pytest.mark.req("ENG-021")
def test_eng_021() -> None:
    """The engine shall bring a body dropped onto a plane to rest with steady penetration within tolerance, and shall
    stop a body driven into a fixed hard stop.
    """
    # 1 kg sphere r 0.05 dropped 0.1 m onto the floor, K_n 1e5 N/m, C_n 1e3 N s/m. At rest the damper carries
    # nothing, so K_n d = m g: d = 9.81e-5 m. zeta = C / (2 sqrt(K m)) = 1.58, slow decay root 112.7 1/s: the
    # transient is e^-112 of itself after 1 s. Spec (proposed): within 1 % of m g / K_n.
    body = eng.Body()
    body.name = "ball"
    body.joint.type = eng.JointType.Free
    body.mass = 1.0
    body.inertia = [[1e-3, 0.0, 0.0], [0.0, 1e-3, 0.0], [0.0, 0.0, 1e-3]]
    model = eng.MultibodyModel()
    model.bodies = [body]
    provider = eng.MultibodyProvider(model)
    ball = _geometry("sphere", (0.0, 0.0, 0.0), body=0)
    ball.radius = 0.05
    contacts = eng.ContactModel()
    contacts.geometries = [_geometry("plane", (0.0, 0.0, 0.0)), ball]
    contacts.default_parameters.stiffness = 1e5
    contacts.default_parameters.damping = 1e3
    provider.set_contact_model(contacts)
    q = provider.neutral_positions()
    q[2] = 0.15
    state = eng.State(q, [0.0] * 6)
    integrator = eng.SemiImplicitEuler()
    for _ in range(1000):
        provider.step(integrator, state)
    target = 9.81 / 1e5
    penetration = 0.05 - state.q[2]
    print(f"rest penetration: target {target:.6e} m, measured {penetration:.6e} m")
    assert abs(penetration - target) <= 0.01 * target


@pytest.mark.req("ENG-053")
@pytest.mark.xfail(strict=True, reason="stub")
def test_eng_053() -> None:
    """Quadratic air drag on bodies and rope segments with drag data, linearised implicitly per step."""
    raise NotImplementedError


def _pendulum_first_rows(static_start: bool) -> tuple[float, float]:
    """The shipped pendulum example (rod L = 0.5 m hanging along -y at joint coordinate 0), started at 0.4 rad: the
    angle in rad after the first and the second step of the native adapter."""
    model = from_yaml((_ROOT / "schemas" / "examples" / "physics_model.pendulum.yaml").read_text(encoding="utf-8"))
    joint = model.bodies[0].joint
    assert joint is not None
    prepared = prepare_model(model, {joint.name: 0.4}, static_start=static_start)
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    adapter.step()
    first = float(adapter.outputs().joint_positions[0])
    adapter.step()
    return first, float(adapter.outputs().joint_positions[0])


@pytest.mark.req("ENG-054")
def test_eng_054() -> None:
    """On request the run starts from the static equilibrium of the start pose; non-convergence is an error.

    Oracle (the Catch2 reference tests in core/engine/tests/test_reference_static_start.cpp carry the brief's oracles
    1 to 4; this is the end-to-end check through translation and the adapter): the first step is held, so the first
    row is the start angle exactly; the solve precedes the second step, and the pendulum's only static state in the
    start angle's basin is hanging, theta = 0, where gravity's torque m g (L / 2) sin(theta) vanishes. The solve
    leaves a torque residual below 1e-9 of the rotational scale, the largest applied torque at the start pose
    (ENG-054 row), m g (L / 2) sin(0.4) here, so the angle is within 1e-9 sin(0.4) < 1e-9 rad of 0, and the step
    from rest at the static state stays there. Without the request the rod starts at 0.4 rad and moves by g-scale
    h^2 per step only: within 1e-3 rad of 0.4."""
    held, requested = _pendulum_first_rows(True)
    _, unrequested = _pendulum_first_rows(False)
    print(f"static start: held {held!r}; theta target 0, measured {requested!r}; unrequested {unrequested!r}")
    assert held == 0.4
    assert abs(requested) <= 1e-9
    assert abs(unrequested - 0.4) <= 1e-3


@pytest.mark.req("ENG-055")
@pytest.mark.xfail(strict=True, reason="stub: per-run selection lands with E12c (adapter and run configuration)")
def test_eng_055() -> None:
    """A second-order integrator tier is selectable per run; backward Euler stays the unchanged default.

    The engine part (brief M4-E12a: the scheme, its refusals and the reference oracles) is carried by the Catch2
    tests tagged [ENG-055] in core/engine/tests/test_generalized_alpha.cpp and test_reference_second_order.cpp; this
    end-to-end check through the run configuration and the native adapter is E12c's."""
    raise NotImplementedError
