"""The closed four-bar against its closed forms (DES-056, DES-057, BLD-004): positions, rates and energy from the
recordings of whole runs. The closed forms and their derivations: `four_bar_support`.

Bounds. A loop open by a vector g at the closure, |g| <= delta, moves the two far links off the closed form: with the
crank angle given, b n(t3) dt3 - c n(t4) dt4 = g to first order (n the unit normal of a link), and the dot products with
e(t3) and e(t4), where n(t4) . e(t3) = -+ sin mu, give |dt4| <= delta / (c sin mu) and |dt3| <= delta / (b sin mu); the
second-order remainder is a factor 1 + O(delta / (c sin^2 mu)) = 1 + 1e-5. delta is the drift threshold the run is held
to (ENG-024), so nothing here is a number of its own.

Rates. The engine holds the closure's velocity rows J(x_n) v = 0 at the pose the step starts from (ADR 0013), each row
within `velocity_tolerance`, and records the rates beside the pose the step ends at. The closed form therefore holds
between a row's rates and the previous row's pose, with |dw4| <= sqrt(2) tolerance / (c sin mu) from the two planar
rows;
read against the pose of its own row it is off by the ratio's change over one step, at most max|d(w4 / w2)/dq| w2^2 h.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from ruamel.yaml import YAML

from mechsim.builder.build import build
from mechsim.design.schema import design_materials, load_design
from mechsim.library.registry import default_registry
from mechsim.physics.neutral import RunConfig
from mechsim.testing.core_driver import CoreDriver, core_services
from mechsim.testing.runner import RunResult, run_case
from mechsim.testing.schema import ROOT
from tests.reference import four_bar_support as bar

DESIGN = ROOT / "designs" / "four_bar" / "design.yaml"
CASES = ROOT / "test_cases" / "four_bar"
RUN = RunConfig()
ROCKER_BOUND = RUN.drift_threshold_linear / (bar.ROCKER * bar.SIN_MU_MIN)
COUPLER_BOUND = RUN.drift_threshold_linear / (bar.COUPLER * bar.SIN_MU_MIN)
ROCKER_RATE_BOUND = math.sqrt(2.0) * RUN.velocity_tolerance_linear / (bar.ROCKER * bar.SIN_MU_MIN)
COUPLER_RATE_BOUND = math.sqrt(2.0) * RUN.velocity_tolerance_linear / (bar.COUPLER * bar.SIN_MU_MIN)


def _yaml(path: Path) -> dict[str, Any]:
    data: dict[str, Any] = YAML(typ="safe", pure=True).load(path.read_text(encoding="utf-8"))
    return data


def _write(path: Path, data: dict[str, Any]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        YAML(typ="safe", pure=True).dump(data, stream)
    return path


def _run(root: Path, case: dict[str, Any], design: dict[str, Any]) -> tuple[RunResult, CoreDriver]:
    _write(root / "designs" / "four_bar" / "design.yaml", design)
    services = core_services(root / "designs")
    drivers: list[CoreDriver] = []
    make = services.driver

    def driver() -> Any:
        made: Any = make()
        drivers.append(made)
        return made

    result = run_case(_write(root / "cases" / f"{case['id']}.yaml", case), replace(services, driver=driver))
    assert result.report is not None, result.score
    assert not result.report.errored, result.report.error
    return result, drivers[-1]


@dataclass(frozen=True)
class Motion:
    """World link angles (crank, coupler, rocker) and rates per row, the start pose at row 0 with zero rates."""

    angles: np.ndarray
    rates: np.ndarray
    gap: float


def _motion(driver: CoreDriver, starts: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Motion:
    series = driver.recording().recording.series
    joints = np.asarray(series["physics/joint_positions"].values)[:, :3]
    joints = np.vstack([np.asarray([starts]), joints])
    reference = bar.pose(bar.REFERENCE_CRANK)
    crank = reference.crank + joints[:, 0]
    coupler = crank + joints[:, 1] + (reference.coupler - reference.crank)
    rocker = reference.rocker + joints[:, 2]
    spin = np.asarray(series["physics/bodies/angular_velocity"].values)
    spin = spin.reshape(spin.shape[0], -1, 3)[:, :3, 2]
    return Motion(
        np.stack([crank, coupler, rocker], axis=1),
        np.vstack([np.zeros((1, 3)), spin]),
        float(np.max(series["physics/constraints/translational_error"].values)),
    )


@dataclass(frozen=True)
class Errors:
    coupler: float
    rocker: float
    coupler_rate: float
    rocker_rate: float
    same_row_rate: float


def _errors(motion: Motion) -> Errors:
    coupler = rocker = coupler_rate = rocker_rate = same_row = 0.0
    previous = motion.angles[0]
    for angles, rates in zip(motion.angles, motion.rates, strict=True):
        exact = bar.pose(float(angles[0]))
        coupler = max(coupler, abs(bar.wrapped(float(angles[1]) - exact.coupler)))
        rocker = max(rocker, abs(bar.wrapped(float(angles[2]) - exact.rocker)))
        before = tuple(float(value) for value in previous)
        coupler_rate = max(coupler_rate, abs(rates[1] - rates[0] * bar.coupler_ratio(*before)))
        rocker_rate = max(rocker_rate, abs(rates[2] - rates[0] * bar.rocker_ratio(*before)))
        own = tuple(float(value) for value in angles)
        same_row = max(same_row, abs(rates[2] - rates[0] * bar.rocker_ratio(*own)))
        previous = angles
    return Errors(coupler, rocker, float(coupler_rate), float(rocker_rate), float(same_row))


def _closed_with(kind: str) -> dict[str, Any]:
    design = _yaml(DESIGN)
    if kind == "point":
        design["closures"][0]["type"] = "point"
        del design["closures"][0]["axis"]
    return design


def _wound(kind: str) -> dict[str, Any]:
    """The linkage driven like a clock: a 1 kg weight on a vertical guide pulls the crank round through the catalog's
    belt pulley (40 mm of travel a turn). Gravity is turned normal to the linkage's plane, so the drive's torque is the
    only one and the crank turns on and on. No start speed or drive is needed from the case (neither is in the format).
    """
    design = _closed_with(kind)
    design["environment"]["gravity"] = ["0 m/s**2", "0 m/s**2", "-9.81 m/s**2"]
    design["bodies"].append(
        {
            "name": "weight",
            "material": "aluminium_6063_t5_extrusion",
            "process": {"kind": "extrusion"},
            "geometry": {
                "kind": "primitives",
                "shapes": [{"shape": "box", "position": ["0 m", "0 m", "0 m"], "size": ["0.06 m", "0.06 m", "0.1 m"]}],
            },
        }
    )
    design["joints"].append(
        {
            "name": "guide",
            "type": "prismatic",
            "parent": "world",
            "child": "weight",
            "placement": {"position": ["-0.5 m", "0 m", "0 m"]},
            "axis": [0.0, 0.0, -1.0],
            "linear": [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}],
        }
    )
    design["components"] = [
        {
            "name": "winding",
            "type": "belt_pulley",
            "part": "gt2_20t_6mm_generic",
            "mechanical": [
                {"mount": "pulley_bore", "joint": "crank_pivot"},
                {"mount": "belt_clamp", "body": "weight"},
            ],
        }
    ]
    return design


@pytest.mark.req("DES-057", "BLD-004")
def test_full_turns_follow_the_closed_form(tmp_path: Path) -> None:
    """The crank driven through several whole turns: coupler and rocker angles and rates at every sample against the
    closed form of the recorded crank angle, for the hinge closure and for the point closure, and the two against each
    other. In a plane the hinge's two axis rows are already held by the tree's parallel axes, so the two closures give
    the same motion: each is within the bound of the same closed form, so within twice it of the other, at equal crank
    angles; the crank angles themselves agree to rounding (the rows that differ carry nothing)."""
    motions: dict[str, Motion] = {}
    for kind in ("hinge", "point"):
        case = _yaml(CASES / "F1_release.yaml")
        case["end"] = {"at": "0.6 s", "max_duration": "1 s"}
        case["criteria"] = case["criteria"][:1]
        _, driver = _run(tmp_path / kind, case, _wound(kind))
        motion = _motion(driver)
        motions[kind] = motion
        turns = float(motion.angles[-1, 0] - motion.angles[0, 0]) / (2.0 * math.pi)
        errors = _errors(motion)
        fastest = float(np.max(np.abs(motion.rates[:, 0])))
        slope = max(
            abs(_rocker_ratio(q + 1e-4) - _rocker_ratio(q - 1e-4)) / 2e-4
            for q in (2.0 * math.pi * k / 720 for k in range(720))
        )
        same_row_bound = slope * fastest**2 * 1e-3
        print(
            f"\n{kind}: {turns:.3f} turns, w2 up to {fastest:.3f} rad/s, gap {motion.gap:.3e} m "
            f"(at most {RUN.drift_threshold_linear:g})"
            f"\n  coupler {errors.coupler:.3e} rad (bound {COUPLER_BOUND:.3e}), rocker {errors.rocker:.3e} rad (bound "
            f"{ROCKER_BOUND:.3e})"
            f"\n  rates against the step's start pose: coupler {errors.coupler_rate:.3e} rad/s (bound "
            f"{COUPLER_RATE_BOUND:.3e}), rocker {errors.rocker_rate:.3e} rad/s (bound {ROCKER_RATE_BOUND:.3e})"
            f"\n  rocker rate against its own row's pose {errors.same_row_rate:.3e} rad/s (bound {same_row_bound:.3e})"
        )
        assert turns >= 1.0
        assert motion.gap <= RUN.drift_threshold_linear
        assert errors.coupler <= COUPLER_BOUND
        assert errors.rocker <= ROCKER_BOUND
        assert errors.coupler_rate <= COUPLER_RATE_BOUND
        assert errors.rocker_rate <= ROCKER_RATE_BOUND
        assert errors.same_row_rate <= same_row_bound
    apart = np.max(np.abs(motions["hinge"].angles - motions["point"].angles), axis=0)
    print(f"  hinge against point: crank {apart[0]:.3e}, coupler {apart[1]:.3e}, rocker {apart[2]:.3e} rad")
    assert apart[0] <= ROCKER_BOUND
    assert apart[1] <= 2.0 * COUPLER_BOUND
    assert apart[2] <= 2.0 * ROCKER_BOUND


def _rocker_ratio(q: float) -> float:
    at = bar.pose(q)
    return bar.rocker_ratio(q, at.coupler, at.rocker)


@pytest.mark.req("DES-057", "BLD-004")
@pytest.mark.parametrize("name", ["F1_release", "F2_start_pose"])
def test_shipped_swings_follow_the_closed_form(tmp_path: Path, name: str) -> None:
    """The two shipped cases, gravity in the plane, from the reference pose and from the start pose the case gives:
    every sample on the closed form, the start pose included."""
    case = _yaml(CASES / f"{name}.yaml")
    _, driver = _run(tmp_path, case, _yaml(DESIGN))
    given = {item["joint"]: float(item["position"].split()[0]) for item in case["initial_state"]["joints"]}
    starts = (given.get("crank_pivot", 0.0), given.get("crank_pin", 0.0), given.get("rocker_pivot", 0.0))
    motion = _motion(driver, starts)
    errors = _errors(motion)
    print(
        f"\n{name}: gap {motion.gap:.3e} m; coupler {errors.coupler:.3e}, rocker {errors.rocker:.3e} rad (bound "
        f"{ROCKER_BOUND:.3e}); rates {errors.coupler_rate:.3e}, {errors.rocker_rate:.3e} rad/s (bound "
        f"{ROCKER_RATE_BOUND:.3e})"
    )
    assert errors.coupler <= COUPLER_BOUND
    assert errors.rocker <= ROCKER_BOUND
    assert errors.coupler_rate <= COUPLER_RATE_BOUND
    assert errors.rocker_rate <= ROCKER_RATE_BOUND


def _energy(motion: Motion) -> np.ndarray:
    """T + V of the three uniform bars from the recorded angles and rates."""
    out = np.zeros(motion.angles.shape[0])
    for row, (angles, rates) in enumerate(zip(motion.angles, motion.rates, strict=True)):
        q, t3, t4 = (float(value) for value in angles)
        w2, w3, w4 = (float(value) for value in rates)
        half = 0.5 * bar.COUPLER
        vx = -bar.CRANK * w2 * math.sin(q) - half * w3 * math.sin(t3)
        vy = bar.CRANK * w2 * math.cos(q) + half * w3 * math.cos(t3)
        kinetic = 0.5 * (bar.SPINS[0] + 0.25 * bar.MASSES[0] * bar.CRANK**2) * w2**2
        kinetic += 0.5 * bar.MASSES[1] * (vx * vx + vy * vy) + 0.5 * bar.SPINS[1] * w3**2
        kinetic += 0.5 * bar.INERTIA_4 * w4**2
        rise = 0.5 * bar.MASSES[0] * bar.CRANK * math.sin(q)
        rise += bar.MASSES[1] * (bar.CRANK * math.sin(q) + half * math.sin(t3))
        rise += 0.5 * bar.MASSES[2] * bar.ROCKER * math.sin(t4)
        out[row] = kinetic + bar.GRAVITY * rise
    return out


@pytest.mark.req("DES-057", "BLD-004")
def test_energy_error_is_the_schemes_first_order_term(tmp_path: Path) -> None:
    """Released from rest off equilibrium, no friction: T + V from the recording less its start value is
    h e1(t) + O(h^2), e1 derived from the scheme on the exact motion (`bar.energy_error_coefficient`), sign included.

    No bound is a number read off a run. At steps h and h / 2 the peak error's ratio is 2 for a first-order error and
    the peak of what is left after h e1(t) has ratio 4 for a second-order one, each up to a factor 1 + O(h); the
    assertion is that the observed order, log2 of the ratio, is nearest to 1 and to 2: within a half of it. e1 is not
    one-signed: at this pose gravity's part is semi-implicit Euler, not backward, and energy is gained while the links
    first fall; over the second it is lost, and the final error has the sign and, to second order, the size derived."""
    design = load_design(DESIGN)
    model = build(design, default_registry(), design_materials(design)).physics
    assert model is not None
    assert [float(body.mass) for body in model.bodies] == pytest.approx(list(bar.MASSES), rel=1e-14)
    assert [float(body.inertia.izz) for body in model.bodies] == pytest.approx(list(bar.SPINS), rel=1e-14)
    reference = [1e-3 * row for row in range(1, 1001)]
    coefficient = np.asarray(bar.energy_error_coefficient(bar.REFERENCE_CRANK, reference))
    first: list[float] = []
    second: list[float] = []
    last = 0.0
    for microseconds in (1000, 500, 250):
        case = _yaml(CASES / "F1_release.yaml")
        case["rates"] = {"physics_step": f"{microseconds} us"}
        _, driver = _run(tmp_path / str(microseconds), case, _yaml(DESIGN))
        energy = _energy(_motion(driver))
        assert energy[0] == pytest.approx(bar.potential(bar.REFERENCE_CRANK), rel=1e-12)
        every = 1000 // microseconds
        error = energy[every::every] - energy[0]
        step = microseconds * 1e-6
        left = error - step * coefficient
        first.append(float(np.max(np.abs(error))))
        second.append(float(np.max(np.abs(left))))
        last = float(error[-1])
        print(
            f"\nh = {step:g} s: peak error {first[-1]:.4e} J, least {float(np.min(error)):.4e}, most "
            f"{float(np.max(error)):.4e}; at 1 s {last:.5e} J, derived {step * float(coefficient[-1]):.5e} J; left "
            f"after h e1 {second[-1]:.4e} J"
        )
        assert math.copysign(1.0, last) == math.copysign(1.0, float(coefficient[-1]))
    orders = [math.log2(first[k] / first[k + 1]) for k in range(2)]
    remainders = [math.log2(second[k] / second[k + 1]) for k in range(2)]
    print(f"observed orders {orders} (first), {remainders} (second)")
    assert all(abs(order - 1.0) < 0.5 for order in orders)
    assert all(abs(order - 2.0) < 0.5 for order in remainders)
