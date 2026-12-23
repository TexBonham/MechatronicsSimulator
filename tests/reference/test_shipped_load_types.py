"""Reference tests of the shipped payload, end effector, hook, rope and fastener grade types (LIB-021, brief M7-V6).

Tolerances: `docs/spec/lib.md`, "Shipped type reference tolerances" (proposed, owner reviews). The loads run through a
case on a small design, the way a user's do: a light arm on a joint to the world, 1 m up, gravity along -y, the case's
payload on the arm. At rest a joint's reaction (parent on child) carries the weight of everything below it.

The payload's mass is the shipped part's, copied into the case: a case payload names no catalog part yet (lib.md,
"Payload and end effector").
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim.integrity.checks.fastener import Fastener, FastenerParameters
from mechsim.integrity.plugin import JointLoads
from mechsim.library.registry import default_registry
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, core_builder
from mechsim.testing.runner import Services, run_case
from tests.reference.screw_axis_support import value
from tests.reference.test_integrity_checks import inputs

G = 9.81
STEP = 1e-3
ARM_MASS = 0.1
ARM_COM = 0.05
ARM_INERTIA = 1e-4
MOUNT_Y = 1.0
PAYLOAD_PART = "payload_2kg_generic"
ROPE_POINT = 0.06
SEGMENTS = 8
# The engine's static tolerance (lib.md row), relative.
EXACT = 1e-9

DESIGN = f"""name: loaded_arm
version: 1.0.0
source_hash: unset
status: release
environment:
  gravity: [0 m/s**2, {-G} m/s**2, 0 m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: arm
    material: aluminium_6063_t5_extrusion
    process: {{kind: extrusion}}
    geometry:
      kind: primitives
      shapes:
        - {{shape: box, position: [0 m, {-ARM_COM} m, 0 m], size: [0.02 m, 0.02 m, 0.02 m]}}
    mass_properties:
      mass: {ARM_MASS} kg
      com: [0 m, {-ARM_COM} m, 0 m]
      inertia: {{ixx: {ARM_INERTIA} kg*m**2, iyy: {ARM_INERTIA} kg*m**2, izz: {ARM_INERTIA} kg*m**2}}
joints:
  - name: mount
    type: fixed
    parent: world
    child: arm
    placement: {{position: [0 m, {MOUNT_Y} m, 0 m]}}
"""
PIVOT = """    type: revolute
    axis: [0.0, 0.0, 1.0]
    angular:
      - {friction: 0 N*m, damping: 0 N*m*s/rad, backlash: 0 rad}
"""
CASE = """id: L1
title: A payload on a light arm
design: {name: loaded_arm, version: 1.0.0}
seed: 0
initial_state:
  joints: [@joints@]
  payload: {attached: true, body: arm, mass: @mass@ kg}
rates: {physics_step: 1 ms}
physics: {adapter: native, substeps: 10}
end: {at: @end@ s, max_duration: 10 s}
criteria:
  - {name: reported, check: value, quantity: "pose:arm.y", statistic: final, comparison: at_most, limit: 2 m}
"""


class Loaded:
    """One case run on the arm design with `extra` sections: its series by time."""

    def __init__(self, folder: Path, design: str, mass: float, end: float, joints: str = "") -> None:
        home = folder / "designs" / "loaded_arm"
        home.mkdir(parents=True)
        (home / "design.yaml").write_text(design, encoding="utf-8")
        case = folder / "L1.yaml"
        text = CASE.replace("@joints@", joints).replace("@mass@", repr(mass))
        case.write_text(text.replace("@end@", repr(end)), encoding="utf-8")
        designs = folder / "designs"
        driver = CoreDriver(designs_root=designs)
        services = Services(lambda: driver, core_builder, RecordArchiver(designs), designs)
        result: Any = run_case(case, services, None, None)
        # Not an AssertionError: an expected failure must not take a run that broke for the difference it states.
        if result.report is None or result.report.errored:
            raise RuntimeError(f"the case did not run: {result.score.error}")
        self._view = driver.recording()
        self.times = np.asarray(self._view.times(), dtype=np.float64)

    def series(self, name: str, items: int = 0) -> Any:
        """A series as rows by items by components; `items` the count of a series recorded without names."""
        found = self._view.recording.series[name]
        return np.asarray(found.values, dtype=np.float64).reshape(len(self.times), items or len(found.names), -1)

    def _names(self, name: str) -> list[str]:
        return [str(item) for item in self._view.recording.series[name].names]

    def reaction(self, joint: str) -> Any:
        """The joint's vertical reaction, parent on child, per row (N)."""
        joints = self._names("physics/joint_positions")
        return self.series("physics/joints/reaction_force", len(joints))[:, joints.index(joint), 1]

    def position(self, body: str) -> Any:
        return self.series("physics/bodies/position")[:, self._names("physics/bodies/position").index(body), :]


# ===== Payload ==============================================================


@pytest.mark.req("LIB-031", "BLD-036", "LIB-021")
def test_the_payload_hangs_by_its_weight_and_swings_with_its_boxs_inertia(tmp_path: Path) -> None:
    """LIB-021: `payload`."""
    # At rest the payload's joint carries m g and the arm's mount (M + m) g, in the first row already: the pose is the
    # equilibrium and the payload is rigid on the arm, so a Newton-Euler recursion of a few products gives both.
    #
    # Swinging about the mount's axis z, the arm (M, c, I) and the box (m, its centre d below the axis, where the run
    # puts it; edge a, the part's 0.1 m, inertia m a^2 / 6 about its centre) are one compound pendulum:
    # w^2 = (M c + m d) g / (I + M c^2 + m a^2 / 6 + m d^2). The box's own inertia is 9 % of the denominator: without
    # it the period is 4.8 % short.
    #
    # Period, over the 8 between the first and the ninth downward crossing of zero (linear between rows: the
    # crossing's curvature term is (w h)^3 / 48, 1e-8 of a period). Raw within 0.1 %: the swing from 0.05 rad runs
    # long by theta^2 / 16 = 1.56e-4, and backward Euler at x = w h_p = 9e-4 by x^2 / 3 = 3e-7. Corrected by
    # theta^2 / 16 within 1e-5: the amplitude decays by w x t / 2 = 2.4 % over the run, which takes at most
    # 2 x 2.4 % x 1.56e-4 = 7.5e-6 off that term.
    mass = value(PAYLOAD_PART, "mass")
    edge = value(PAYLOAD_PART, "edge")
    still = Loaded(tmp_path / "still", DESIGN, mass, 0.01)
    for joint, load in (("payload_fixed", mass), ("mount", ARM_MASS + mass)):
        measured = still.reaction(joint)
        print(f"{joint}: {float(measured[0])!r} N, closed form {load * G!r} N")
        np.testing.assert_allclose(measured, load * G, rtol=EXACT, atol=0.0)

    drop = MOUNT_Y - float(still.position("payload")[0, 1])
    swing = 0.05
    design = DESIGN.replace("    type: fixed\n", PIVOT)
    start = f"{{joint: mount, position: {swing} rad, velocity: 0 rad/s}}"
    moving = Loaded(tmp_path / "moving", design, mass, 7.0, joints=start)
    inertia = ARM_INERTIA + ARM_MASS * ARM_COM**2 + mass * edge**2 / 6.0 + mass * drop**2
    omega = math.sqrt((ARM_MASS * ARM_COM + mass * drop) * G / inertia)
    angle = moving.series("physics/joint_positions")[:, 0, 0]
    falls = np.flatnonzero((angle[:-1] > 0.0) & (angle[1:] <= 0.0))
    crossings = moving.times[falls] + STEP * angle[falls] / (angle[falls] - angle[falls + 1])
    period = float(crossings[8] - crossings[0]) / 8.0
    target = 2.0 * math.pi / omega
    corrected = target * (1.0 + swing**2 / 16.0)
    print(
        f"payload d {drop!r} m: period {period!r} s, closed form {target!r} s ({period / target - 1.0:+.3e}), "
        f"amplitude-corrected {corrected!r} s ({period / corrected - 1.0:+.3e})"
    )
    assert period == pytest.approx(target, rel=1e-3, abs=0.0)
    assert period == pytest.approx(corrected, rel=1e-5, abs=0.0)


# ===== End effector and hook ================================================

TOOL_MASS = 0.05


@pytest.mark.req("LIB-020", "LIB-031", "LIB-021")
@pytest.mark.xfail(
    strict=True, raises=AssertionError, reason="nothing in a run reads a mounted tool: the builder drops its mass"
)
@pytest.mark.parametrize(
    ("kind", "part", "overrides"),
    [("end_effector", "hook_generic", {"mass": f"{TOOL_MASS} kg"}), ("hook", "hook_5kg_generic", {})],
)
def test_a_tools_own_weight_is_in_its_mounts_reaction(
    tmp_path: Path, kind: str, part: str, overrides: dict[str, str]
) -> None:
    """LIB-021: `end_effector`, `hook`."""
    # The arm's mount carries the arm, the tool on it and the payload the tool holds: (M + m_tool + m) g, a static
    # balance, 1e-9. The shipped hook has a mass of its own, 0.05 kg; the shipped end effector's is 0 kg ("the hook
    # body carries it", lib.md), with which a run without the tool would give the same, so it is given 0.05 kg here.
    # The run gives (M + m) g for both, 0.49 N short. The other parameter, the capacity, is a rating no check reads.
    design = DESIGN + (
        f"components:\n  - name: tool\n    type: {kind}\n    part: {part}\n    overrides: {json.dumps(overrides)}\n"
        "    mechanical:\n      - {mount: attach, body: arm}\n"
    )
    mass = value(PAYLOAD_PART, "mass")
    if not overrides:
        assert value(part, "mass") == TOOL_MASS
    measured = float(Loaded(tmp_path, design, mass, 0.1).reaction("mount")[-1])
    target = (ARM_MASS + TOOL_MASS + mass) * G
    print(f"{kind}: mount {measured!r} N, closed form {target!r} N ({measured - target:+.6f} N)")
    assert measured == pytest.approx(target, rel=EXACT, abs=0.0)


# ===== Rope =================================================================


@pytest.mark.req("LIB-020", "BLD-032", "LIB-021")
@pytest.mark.parametrize("part", ["rope_3mm_steel_generic", "rope_1_16in_7x19_304"])
def test_a_rope_stretches_by_its_load_over_ea_and_carries_its_own_weight(tmp_path: Path, part: str) -> None:
    """LIB-021: `rope`."""
    # The payload hangs still on a rope of rest length L, stiffness EA and mass per length mu, N = 8 segments of
    # l = L / N with the rope's mass at the nodes between them. The lowest segment carries the payload and half a
    # segment, (m + mu l / 2) g; each above it one segment more, so the top one (m + mu l / 2 + 7 mu l) g; the hook's
    # joint also the end fitting, (m_f + mu L + m) g. The stretches T_k l / EA sum to (m + mu L / 2) g L / EA, the
    # continuous rope's own: 1.2e-5 m and 5.5e-5 m here.
    #
    # The nodes start evenly spaced, a little off that state, and the load's slowest mode, the payload on the rope's
    # damping D, decays at D / (2 m L) = 42 1/s: 1e-9 takes 0.5 s, read at 1 s. The stretch is a difference of
    # coordinates near 1 m, good to 1e-15 m: 1e-10 of it, so 1e-9 holds for it too.
    mass = value(PAYLOAD_PART, "mass")
    length, stiffness, density = (value(part, name) for name in ("rest_length", "axial_stiffness", "mass_per_length"))
    design = DESIGN + (
        f"ropes:\n  - name: line\n    part: {part}\n    segments: {SEGMENTS}\n"
        f"    from: {{body: arm, point: [0 m, {-ROPE_POINT} m, 0 m]}}\n    to: {{payload: payload}}\n"
    )
    hung = Loaded(tmp_path, design, mass, 1.0)
    segment = density * length / SEGMENTS
    top = float(hung.series("physics/ropes/max_tension")[-1, 0, 0])
    drop = MOUNT_Y - ROPE_POINT - float(hung.position("payload")[-1, 1]) - value(PAYLOAD_PART, "edge") / 2.0
    stretch = (mass + density * length / 2.0) * G * length / stiffness
    expected = {
        "top tension (N)": (top, (mass + 7.5 * segment) * G),
        "load-end tension (N)": (
            float(hung.series("physics/ropes/tension")[-1, 0, 0]),
            (mass + 0.5 * segment) * G,
        ),
        "hook reaction (N)": (
            float(hung.reaction("payload_fixed")[-1]),
            (value(part, "end_fitting_mass") + density * length + mass) * G,
        ),
        "stretch (m)": (drop - length, stretch),
    }
    for name, (measured, target) in expected.items():
        print(f"{part} {name}: {measured!r}, closed form {target!r} ({measured / target - 1.0:+.2e})")
    for measured, target in expected.values():
        assert measured == pytest.approx(target, rel=EXACT, abs=0.0)


# ===== Fastener grade =======================================================

# ISO 898-1:2013: nominal stress under proof load S_p and minimum tensile strength R_m per property class (MPa, for
# d <= 16 mm; Tables 3 and 5), and the coarse thread pitches of ISO 261 (mm).
CLASSES = {
    "4.6": (225.0, 400.0),
    "4.8": (310.0, 420.0),
    "5.6": (280.0, 500.0),
    "5.8": (380.0, 520.0),
    "6.8": (440.0, 600.0),
    "8.8": (580.0, 800.0),
    "9.8": (650.0, 900.0),
    "10.9": (830.0, 1040.0),
    "12.9": (970.0, 1220.0),
}
PITCHES = {"M3": 0.5, "M3.5": 0.6, "M4": 0.7, "M5": 0.8, "M6": 1.0, "M7": 1.0, "M8": 1.25, "M10": 1.5}
# Two of the 72 proof loads are off the class's stress on the part's own stress area, as the catalog's secondary source
# lists them: class 4.8, 310 MPa, on 8.78 mm^2 is 2722 N and on 28.9 mm^2 8959 N.
WRONG_PROOF_LOADS = {
    ("4.8", "M4"): "catalog proof load 2770 N, 1.8 % above 310 MPa x 8.78 mm^2 = 2722 N",
    ("4.8", "M7"): "catalog proof load 8920 N, 0.4 % below 310 MPa x 28.9 mm^2 = 8959 N",
}


def stress_area(size: str) -> float:
    """ISO 898-1's nominal stress area (mm^2): a circle of the mean of the pitch diameter d - 3 H / 4 and the minor
    diameter less a sixth of the fundamental triangle, d - 5 H / 4 - H / 6, with H = P sqrt(3) / 2."""
    diameter, pitch = float(size[1:]), PITCHES[size]
    height = pitch * math.sqrt(3.0) / 2.0
    pitch_diameter = diameter - 0.75 * height
    root = diameter - 1.25 * height - height / 6.0
    return math.pi / 4.0 * ((pitch_diameter + root) / 2.0) ** 2


def third_figure(number: float) -> float:
    """One unit in the third significant figure."""
    return float(10.0 ** (math.floor(math.log10(number)) - 2))


def grades() -> list[Any]:
    cases: list[Any] = []
    for grade in CLASSES:
        for size in PITCHES:
            marks: list[Any] = []
            if (grade, size) in WRONG_PROOF_LOADS:
                reason = WRONG_PROOF_LOADS[(grade, size)]
                marks.append(pytest.mark.xfail(strict=True, raises=AssertionError, reason=reason))
            cases.append(pytest.param(grade, size, marks=marks))
    return cases


@pytest.mark.req("LIB-039", "INT-010", "LIB-021")
@pytest.mark.parametrize(("grade", "size"), grades())
def test_a_bolt_reaches_margin_one_at_its_grades_proof_stress_on_its_stress_area(grade: str, size: str) -> None:
    """LIB-021: `fastener_grade`."""
    # A bolt pulled along its axis with S_p A_s, the class's proof stress on the thread's stress area, is at its proof
    # load: the fastener check, rating the joint by grade and size, gives margin 1. The ultimate load is R_m A_s.
    #
    # The standard lists areas and loads to three significant figures and works the loads out from the listed areas. An
    # area is within half a unit of its third figure; a load within one unit of its own, for the standard does not say
    # which way it rounds (class 8.8 M6, 580 x 20.1 = 11658 N, is listed as 11600 N), plus the stress on the area's
    # half unit. The pitch is ISO 261's, exact.
    proof, strength = CLASSES[grade]
    area = stress_area(size)
    rounded = third_figure(area) / 2.0
    part = default_registry().fastener_grade(grade, size)
    assert part.type == "fastener_grade"
    assert value(part.name, "pitch") == pytest.approx(PITCHES[size] * 1e-3, rel=1e-12, abs=0.0)
    listed = value(part.name, "stress_area") * 1e6
    ultimate = value(part.name, "ultimate_load")
    pull = proof * area
    loads = np.tile([0.0, 0.0, pull], (3, 1))
    graded = FastenerParameters.model_validate({"grades": {"bolt": {"grade": grade, "size": size}}})
    joint = JointLoads("bolt", "fastener", "joint", loads, np.zeros((3, 3)))
    (row,) = Fastener().evaluate(inputs([], 3, joints=(joint,)), graded, 1).rows
    assert row.margin is not None
    rated = row.margin.typ * pull
    print(
        f"{grade} {size}: area {listed:.4g} mm^2, closed form {area:.5g}; proof {rated:.5g} N, closed form "
        f"{pull:.5g}; ultimate {ultimate:.5g} N, closed form {strength * area:.5g}"
    )
    assert abs(listed - area) <= rounded
    assert abs(ultimate - strength * area) <= third_figure(strength * area) + strength * rounded
    assert abs(rated - pull) <= third_figure(pull) + proof * rounded
