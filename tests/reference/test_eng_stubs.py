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
def test_eng_053() -> None:
    """Quadratic air drag on bodies and rope segments with drag data, linearised implicitly per step.

    Oracle (the Catch2 reference tests in core/engine/tests/test_reference_drag.cpp carry the brief's oracles; this is
    the end-to-end check through the neutral model, the translation and the adapter): the shipped pendulum's link on
    a prismatic joint along gravity (-y), com on the joint, a scalar drag C_d A = 0.1 m^2 in air of 1.2 kg/m^3, falls
    from rest. The scheme's fixed point is exactly c v^2 = m g, c = (1/2) rho C_d A, so v_t = sqrt(2 m g / (rho C_d
    A)) = 12.787 m/s; the error contracts by about 1 - 2 h / tau per step (tau = v_t / g), so after 20 tau it is near
    exp(-40) v_t. The speed is read as the last step's change of the joint coordinate over h (q advances by h v_end):
    its round-off is about eps |q| / (h v_t) = 2e-12 relative at |q| = 330 m. Asserted 1e-9 relative."""
    data = from_yaml((_ROOT / "schemas" / "examples" / "physics_model.pendulum.yaml").read_text(encoding="utf-8"))
    raw = data.model_dump(mode="json")
    body = raw["bodies"][0]
    body["com"] = ["0.0 m", "0.0 m", "0.0 m"]
    body["shapes"] = []
    body["joint"] = {"name": "drop", "type": "prismatic", "position": ["0 m"] * 3, "axis": [0.0, 1.0, 0.0]}
    body["drag"] = {"shape": "area", "coefficient": 1.0, "area": "0.1 m**2"}
    raw["air_density"] = "1.2 kg/m**3"
    model = type(data).model_validate(raw)
    c = 0.5 * 1.2 * 1.0 * 0.1
    terminal = math.sqrt(1.0 * 9.81 / c)
    steps = math.ceil(20.0 * terminal / 9.81 / 1e-3)
    prepared = prepare_model(model, {})
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(prepared.model_json, "", prepared.version), core.Rate(1000))
    previous = 0.0
    position = 0.0
    for _ in range(steps):
        previous = position
        adapter.step()
        position = float(adapter.outputs().joint_positions[0])
    measured = -(position - previous) / 1e-3
    print(f"terminal speed through the adapter: closed form {terminal!r} m/s, measured {measured!r} m/s")
    assert abs(measured - terminal) <= 1e-9 * terminal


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
def test_eng_055(tmp_path: Path) -> None:
    """A second-order integrator tier is selectable per run; backward Euler stays the unchanged default.

    The engine part (briefs M4-E12a to E12b2: the scheme, its refusals and the reference oracles) is carried by the
    Catch2 tests tagged [ENG-055] in core/engine/tests/test_generalized_alpha*.cpp and test_reference_second_order.cpp;
    this is the end-to-end check through the run configuration and the native adapter (brief M4-E12c): the shipped
    pendulum case P1 with `physics.integrator: generalized_alpha` runs on the tier (its metadata and archive name it,
    its first native line states it) and passes P1's own period criterion (0.1 percent of the closed form; the tier's
    own period error at x = omega h = 5.4e-3 is x^2 / 8 = 3.7e-6, ADR 0017); the shipped case runs on backward Euler.
    """
    import h5py

    from mechsim.testing.core_driver import core_services
    from mechsim.testing.runner import run_case

    case = _ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
    tier_case = tmp_path / "P1_period.yaml"
    tier_case.write_text(
        case.read_text(encoding="utf-8").rstrip() + "\nphysics:\n  integrator: generalized_alpha\n", encoding="utf-8"
    )
    tier = run_case(tier_case, core_services(), None, tmp_path / "tier")
    default = run_case(case, core_services(), None, tmp_path / "default")
    assert tier.metadata is not None
    assert default.metadata is not None
    assert (tier.metadata.physics_integrator, tier.metadata.physics_rho_inf) == ("generalized_alpha", 0.5)
    assert (default.metadata.physics_integrator, default.metadata.physics_rho_inf) == ("backward_euler", None)
    assert tier.archive is not None
    with h5py.File(tier.archive, "r") as h5:
        assert str(h5.attrs["physics_integrator"]) == "generalized_alpha"
        assert float(h5.attrs["physics_rho_inf"]) == 0.5
    assert tier.report is not None
    assert any("second-order tier (generalized-alpha" in line for line in tier.report.approximations)
    period = next(c for c in tier.score.criteria if c.name == "period")
    print(f"P1 on the tier: period target 1.1596536 s, measured {period.measured!r} s ({period.status})")
    assert period.status == "pass"
    assert tier.score.status == "pass"
