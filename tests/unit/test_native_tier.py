"""The second-order tier per run (TST-051, PHY-038, PHY-039, ENG-055; ADR 0017): `physics.integrator` and
`physics.rho_inf` in the run configuration select the engine's generalized-alpha tier through the native adapter; the
document carries them only on the tier, the run identity and the archive record them, and the approximation lines
state the tier's scheme. The engine's own oracles are in `core/engine/tests/test_generalized_alpha*.cpp` and
`test_reference_second_order.cpp`."""

from __future__ import annotations

import cmath
import dataclasses
import hashlib
import json
import math
import re
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import pytest

from mechsim import _core as core
from mechsim.design.schema import Design
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import (
    BIAS_LOSS_LIMIT,
    CONTACT_ACTIVATION_LIMIT,
    SNATCH_LIMIT,
    TIER_RESOLUTION,
    Scheme,
    UnmappableElementError,
    contact_activation_lines,
    driven_mode_lines,
    tier_bias_bound,
    tier_bias_loss,
    tier_lines,
    tier_matrix,
    tier_mode,
    tier_mode_text,
    translate,
)
from mechsim.physics.neutral import from_yaml
from mechsim.record import Recorder, RecordError, RunArchive
from mechsim.testing.core_driver import core_builder
from mechsim.testing.runner import RunnerError, prepare, run_config
from mechsim.testing.schema import DESIGNS_ROOT, ROOT
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_carried_members import _design_data, _physics
from tests.unit.test_native_translation import free_body, model_of, pendulum_data, slider
from tests.unit.test_record_support import BASE_RATE, finished, identity, synthetic_rows

P1 = ROOT / "test_cases" / "pendulum" / "P1_period.yaml"
PENDULUM = ROOT / "schemas" / "examples" / "physics_model.pendulum.yaml"
TIER = "generalized_alpha"


def _case_with(tmp_path: Path, physics: str) -> Path:
    text = P1.read_text(encoding="utf-8")
    path = tmp_path / "P1_period.yaml"
    path.write_text(f"{text.rstrip()}\n{physics}\n", encoding="utf-8")
    return path


def _adapter(document: dict[str, Any]) -> Any:
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(json.dumps(document), "", "1.0.0"), core.Rate(1000))
    return adapter


def _pendulum_document(**options: Any) -> dict[str, Any]:
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    joint = model.bodies[0].joint
    assert joint is not None
    document: dict[str, Any] = json.loads(prepare_model(model, {joint.name: 0.2}, **options).model_json)
    return document


# ===== Run configuration (TST-051) ===========================================


@pytest.mark.req("TST-051")
def test_the_default_is_backward_euler_and_the_case_field_selects_the_tier(tmp_path: Path) -> None:
    prepared = prepare(P1)
    assert prepared.case.physics.integrator == "backward_euler"
    assert prepared.case.physics.rho_inf is None
    build = core_builder(prepared.design)
    config = run_config(prepared.case, prepared.design, build)
    assert (config.physics_integrator, config.physics_rho_inf) == ("backward_euler", None)
    for physics in (
        "physics:\n  integrator: generalized_alpha",
        "physics:\n  integrator: generalized_alpha\n  rho_inf: 0.5",
    ):
        loaded = prepare(_case_with(tmp_path, physics), designs_root=DESIGNS_ROOT)
        config = run_config(loaded.case, loaded.design, build)
        assert (config.physics_integrator, config.physics_rho_inf) == (TIER, 0.5)
    stated = prepare(_case_with(tmp_path, "physics:\n  integrator: backward_euler"), designs_root=DESIGNS_ROOT)
    assert run_config(stated.case, stated.design, build) == config.__class__(
        **{**dataclasses.asdict(run_config(prepared.case, prepared.design, build))}
    )


@pytest.mark.req("TST-051")
@pytest.mark.parametrize(
    ("physics", "value"),
    [
        ("integrator: generalized_alpha\n  rho_inf: 0.4", "0.4"),
        ("integrator: generalized_alpha\n  rho_inf: 0.6", "0.6"),
        ("integrator: generalized_alpha\n  rho_inf: 1.0", "1.0"),
        ("rho_inf: 0.5", "0.5"),
        ("integrator: backward_euler\n  rho_inf: 0.5", "0.5"),
    ],
)
def test_rho_inf_off_the_tier_or_other_than_one_half_names_the_field_and_the_value(
    tmp_path: Path, physics: str, value: str
) -> None:
    with pytest.raises(RunnerError) as raised:
        prepare(_case_with(tmp_path, f"physics:\n  {physics}"), designs_root=DESIGNS_ROOT)
    assert "physics.rho_inf" in str(raised.value)
    assert value in str(raised.value)


@pytest.mark.req("TST-051")
@pytest.mark.parametrize("value", ["trapezoidal", "Generalized_Alpha", "1", "null", "[generalized_alpha]"])
def test_an_integrator_outside_the_two_tiers_is_a_validation_error_naming_the_field(tmp_path: Path, value: str) -> None:
    with pytest.raises(RunnerError) as raised:
        prepare(_case_with(tmp_path, f"physics:\n  integrator: {value}"), designs_root=DESIGNS_ROOT)
    assert "integrator" in str(raised.value)


@pytest.mark.req("TST-051")
@pytest.mark.parametrize(("field", "value"), [("physics.integrator", TIER), ("physics.rho_inf", "0.5")])
def test_the_tier_is_not_a_set_option(field: str, value: str) -> None:
    """ADR 0017 states the fields only: `--set physics.integrator=` and `--set physics.rho_inf=` are not
    run-configuration overrides, so each is refused as a binding that names no open parameter rather than selecting a
    tier."""
    with pytest.raises(RunnerError) as raised:
        prepare(P1, {field: value})
    assert f"binding '{field}': not an open parameter of the design or the case" in str(raised.value)


@pytest.mark.req("TST-051")
def test_the_archive_records_the_tier_and_reads_backward_euler_without_it(tmp_path: Path) -> None:
    rows = synthetic_rows(3, 10)
    for integrator, rho_inf in (("backward_euler", None), (TIER, 0.5)):
        recorder = Recorder(BASE_RATE)
        for row in rows:
            recorder.write_row(row)
        path = tmp_path / f"run-{integrator}.h5"
        stated = dataclasses.replace(identity(), physics_integrator=integrator, physics_rho_inf=rho_inf)
        recorder.flush(path, stated, finished(len(rows)))
        with h5py.File(path, "r") as h5:
            assert ("physics_integrator" in h5.attrs) is (rho_inf is not None)
            assert ("physics_rho_inf" in h5.attrs) is (rho_inf is not None)
        with RunArchive(path) as archive:
            assert archive.identity.physics_integrator == integrator
            assert archive.identity.physics_rho_inf == rho_inf


@pytest.mark.req("TST-051")
@pytest.mark.parametrize(("integrator", "rho_inf"), [("backward_euler", 0.5), (TIER, None), ("trapezoidal", None)])
def test_an_identity_with_rho_inf_off_its_tier_is_refused(integrator: str, rho_inf: float | None) -> None:
    with pytest.raises(RecordError):
        dataclasses.replace(identity(), physics_integrator=integrator, physics_rho_inf=rho_inf)


# ===== The adapter (PHY-038) ==================================================


@pytest.mark.req("PHY-038")
def test_the_document_carries_the_keys_only_on_the_tier() -> None:
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    for document in (translate(model).text, translate(model, integrator="backward_euler").text):
        assert "integrator" not in json.loads(document)
        assert "rho_inf" not in json.loads(document)
    for rho_inf in (None, 0.5):
        on_tier = json.loads(translate(model, integrator=TIER, rho_inf=rho_inf).text)
        assert (on_tier["integrator"], on_tier["rho_inf"]) == (TIER, 0.5)


@pytest.mark.req("PHY-038")
@pytest.mark.req("TST-051")
def test_a_default_document_is_the_tier_document_without_its_keys_byte_for_byte() -> None:
    """Invariant 6's structural half: the default document is the tier's with the two keys removed and serialised with
    the translation's own settings (absent and stated backward Euler alike), so the adapter steps a run without the
    fields from the same bytes as before."""
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    on_tier = json.loads(translate(model, integrator=TIER).text)
    del on_tier["integrator"]
    del on_tier["rho_inf"]
    rebuilt = json.dumps(on_tier, sort_keys=True, separators=(",", ":"), allow_nan=False)
    expected = hashlib.sha256(rebuilt.encode("utf-8")).hexdigest()
    for document in (translate(model).text, translate(model, integrator="backward_euler").text):
        assert hashlib.sha256(document.encode("utf-8")).hexdigest() == expected


@pytest.mark.req("PHY-038")
@pytest.mark.req("ENG-055")
def test_the_adapter_steps_the_tier_and_names_it() -> None:
    """The pendulum example (rod of 0.5 m, com 0.25 m below the pivot) from 0.2 rad: the adapter names its scheme;
    the tier's record counts the engine steps and holds the gravity mode at the start pose, omega_b^2 = (m g l / I)
    cos(0.2) for the rod's pivot inertia I (ENG-055 bias line support), to 1e-6 relative."""
    default = _adapter(_pendulum_document())
    tier = _adapter(_pendulum_document(integrator=TIER))
    assert default.integrator() == "backward_euler"
    assert tier.integrator() == TIER
    for _ in range(100):
        default.step()
        tier.step()
    values = tier.tier_record().values()
    assert values[0] == TIER
    assert values[1] == 0.5
    assert values[2] == 100
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    body = model.bodies[0]
    mass = float(body.mass)
    lever = math.hypot(*(float(c) for c in body.com))
    inertia = float(body.inertia.izz) + mass * lever**2
    expected = math.sqrt(mass * 9.81 * lever * math.cos(0.2) / inertia)
    print(f"pendulum gravity mode: closed form {expected!r} rad/s, adapter {values[5]!r} rad/s")
    assert values[5] == pytest.approx(expected, rel=1e-6)
    assert values[8] == pytest.approx(tier_bias_bound(0.5), abs=1e-9)
    assert default.tier_record().values()[0] == "backward_euler"
    assert abs(float(default.outputs().joint_positions[0]) - float(tier.outputs().joint_positions[0])) < 1e-3


@pytest.mark.req("PHY-038")
@pytest.mark.parametrize(
    ("edit", "named"),
    [
        ({"integrator": TIER, "rho_inf": 0.4}, "rho_inf"),
        ({"integrator": "backward_euler", "rho_inf": 0.5}, "rho_inf"),
        ({"rho_inf": 0.5}, "rho_inf"),
        ({"integrator": "trapezoidal"}, "integrator"),
        ({"integrator": 1}, "integrator"),
        ({"integrator": TIER, "rho_inf": "0.5"}, "rho_inf"),
    ],
)
def test_the_adapter_refuses_a_tier_it_does_not_carry_by_name(edit: dict[str, Any], named: str) -> None:
    document = {**_pendulum_document(), **edit}
    with pytest.raises(core.AdapterError) as raised:
        _adapter(document)
    assert named in str(raised.value)


@pytest.mark.req("PHY-038")
@pytest.mark.req("ENG-055")
def test_a_static_start_on_the_tier_marks_the_balanced_start() -> None:
    """ADR 0017 "Start": after the adapter's static start it calls `mark_static_start`, so the tier's first step from
    the solved state takes a_0 = M^-1 (f - c); the record's `balanced_start` is the engine's own
    `static_start_applied` at that step. Without a static start it is false; the pendulum then rests at theta = 0."""
    started = _adapter(_pendulum_document(integrator=TIER, static_start=True))
    plain = _adapter(_pendulum_document(integrator=TIER))
    for _ in range(3):
        started.step()
        plain.step()
    assert started.tier_record().values()[9] is True
    assert plain.tier_record().values()[9] is False
    assert abs(float(started.outputs().joint_positions[0])) <= 1e-9


def _slider_positions(adapter: Any, steps: int) -> list[float]:
    positions: list[float] = []
    for _ in range(steps):
        adapter.step()
        positions.append(float(adapter.outputs().joint_positions[1]))
    return positions


@pytest.mark.req("PHY-038")
def test_the_joint_spring_extras_reach_the_tier() -> None:
    """The adapter's joint-spring extras on the tier (PHY-038: `ExtendedProvider` adds them to the tier's smooth
    evaluations): a 2 kg slider on a 200 N/m spring, rest 0.02 m, started at 0, at 1 ms (gravity lies across its axis;
    the pendulum beside it hangs at rest). After 500 steps `set_spring_stiffness` makes it 800 N/m: omega = 20 rad/s,
    x = omega h = 0.02. The tier's period is the closed form 2 pi sqrt(m / k) over the frequency ratio theta / x of
    the amplification matrix's principal eigenvalue (`tier_mode`): 1 + 4.99969e-5 of it, x^2 / 8 = 5.0e-5 to leading
    order (the stiffness of 200 N/m would give twice the period). Measured from up-crossings of the equilibrium, which
    the scheme keeps exactly for a linear spring (q = rest, v = a = 0 is a fixed point), so neither the amplitude's
    decay (r^n sin(n theta) crosses where the sine does) nor the spurious roots (rho_inf per step; 100 steps skipped
    after each change) move a crossing. Each crossing is interpolated linearly between samples one step apart: near
    it |q''| <= A omega^2 sin x, so the value error is at most h^2 A omega^2 x / 8 and, on a slope of at least
    A omega cos x, the time error at most h x^2 / (8 cos x); the mean period over N - 1 periods is within
    h x^2 / (4 (N - 1) cos x) of the scheme's (2.7e-8 of it here). `set_spring_offset` 0.01 m then moves the
    equilibrium to rest + offset (the extra force K1 offset): the mean of the largest and smallest samples over the
    next n periods is within A (x^2 / 8 + n (1 - kept)) of it, each extreme sample within A (1 - cos(x / 2)) <=
    A x^2 / 8 of its peak and the amplitude losing at most 1 - kept per period."""
    h, mass, rest, stiffness, offset = 1e-3, 2.0, 0.02, 800.0, 0.01
    data = pendulum_data()
    data["bodies"] = [*data["bodies"], slider("cart")]
    data["bodies"][1]["joint"]["linear"] = [{"stiffness": "200 N/m", "rest": f"{rest} m"}]
    adapter = _adapter(json.loads(translate(model_of(data), step=h, integrator=TIER).text))
    for _ in range(500):
        adapter.step()
    adapter.set_spring_stiffness(1, stiffness)
    changed = _slider_positions(adapter, 4000)[100:]
    crossings = [
        i + (rest - changed[i]) / (changed[i + 1] - changed[i])
        for i in range(len(changed) - 1)
        if changed[i] < rest <= changed[i + 1]
    ]
    periods = len(crossings) - 1
    measured = (crossings[-1] - crossings[0]) / periods * h
    x = math.sqrt(stiffness / mass) * h
    kept, ratio = tier_mode(x, 0.5)
    closed = 2.0 * math.pi * math.sqrt(mass / stiffness)
    scheme = closed / ratio
    bound = h * x**2 / (4.0 * periods * math.cos(x))
    print(
        f"slider at 800 N/m on the tier: closed form {closed!r} s, scheme {scheme!r} s ({scheme / closed - 1.0:.6g}), "
        f"measured {measured!r} s ({measured / closed - 1.0:.6g}) over {periods} periods, bound {bound:.3g} s"
    )
    assert periods >= 10
    assert abs(measured - scheme) <= bound
    adapter.set_spring_offset(1, offset)
    moved = _slider_positions(adapter, 4000)[100:]
    amplitude = (max(moved) - min(moved)) / 2.0
    mean = (max(moved) + min(moved)) / 2.0
    spanned = math.ceil(len(moved) * h / scheme)
    allowed = amplitude * (x**2 / 8.0 + spanned * (1.0 - kept))
    print(
        f"after the offset: mean {mean!r} m against {rest + offset!r} m, amplitude {amplitude:.6g} m, "
        f"bound {allowed:.3g}"
    )
    assert amplitude > 0.0
    assert abs(mean - (rest + offset)) <= allowed


@pytest.mark.req("PHY-038")
def test_a_carried_joint_on_a_moving_parent_is_refused_at_load_by_name() -> None:
    """ADR 0017 Consequences (the carried-load lag's refusal, ruling 67; ENG-055): the tier has no first-order loss at
    low frequency to offset the carried load's lag, so a carried joint whose member's parent can move is refused at
    configuration. Through the adapter: `test_carried_members`'s bar (a 1 m member carrying the carriage on its slide)
    mounted on a vertical prismatic joint instead of fixed. The tier's load ends with `AdapterError` at step 0 naming
    the member and the carried body and pointing to backward_euler; the default tier loads the same model."""
    data = _design_data(["slide"])
    data["joints"][0] = {
        "name": "bar_mount",
        "type": "prismatic",
        "parent": "world",
        "child": "bar",
        "placement": {"position": ["0 m", "0 m", "0 m"]},
        "axis": [0.0, 0.0, 1.0],
        "linear": [{"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}],
    }
    model = _physics(Design.model_validate(data))
    assert _adapter(json.loads(translate(model, step=1e-3).text)).integrator() == "backward_euler"
    with pytest.raises(core.AdapterError) as raised:
        _adapter(json.loads(translate(model, step=1e-3, integrator=TIER).text))
    message = str(raised.value)
    print(f"tier refusal: {message}")
    assert raised.value.step == 0
    assert "carried joint of member 0" in message
    assert "carriage" in message
    assert "its member's parent moves" in message
    assert "ADR 0017 Consequences" in message
    assert "E12b2" not in message
    assert "run this model with backward_euler" in message


# ===== Approximation lines (PHY-039) ==========================================


@pytest.mark.req("PHY-039")
def test_the_amplification_matches_the_adr_numbers() -> None:
    """ADR 0017 (amp.py, pend.py; engine oracle 1): at rho_inf 0.5 the rail's x = 1.30 keeps 0.877 per period (within
    0.002); to leading order the loss is pi ((1 - rho) / (1 + rho))^3 x^3 = (pi / 27) x^3 and the frequency error
    (1/12 + 3 (1 - rho)^2 / (8 (1 + rho)^2)) x^2 = x^2 / 8, each coefficient at x = 0.01 within 1 percent (the next
    order is O(x) relative); x = 0 is exact."""
    kept, _ratio = tier_mode(1.30, 0.5)
    print(f"PHY-039 (1) rho_inf 0.5, x 1.30: kept per period {kept!r} (ADR 0.877, within 0.002)")
    assert abs(kept - 0.877) <= 0.002
    small = 0.01
    kept, ratio = tier_mode(small, 0.5)
    print(
        f"PHY-039 (1) rho_inf 0.5, x {small}: kept {kept!r}, 1 - kept {1.0 - kept:.6e} against (pi / 27) x^3 = "
        f"{math.pi / 27.0 * small**3:.6e}; frequency ratio {ratio!r}, 1 - ratio {1.0 - ratio:.6e} against x^2 / 8 = "
        f"{0.125 * small**2:.6e} (each within 1 percent)"
    )
    assert abs((1.0 - kept) / small**3 / (math.pi / 27.0) - 1.0) <= 0.01
    assert abs((1.0 - ratio) / small**2 / 0.125 - 1.0) <= 0.01
    assert tier_mode(0.0, 0.5) == (1.0, 1.0)


@pytest.mark.req("PHY-039", "INV-023")
def test_the_closed_form_mode_is_an_eigenvalue_of_the_amplification_matrix() -> None:
    """`tier_mode` solves the matrix's cubic without LAPACK; lambda rebuilt from its two numbers, theta = ratio x and
    r = kept^(theta / 2 pi), must leave det(A - lambda I) at rounding for A = `tier_matrix`, built apart from the cubic.

    With P the permanent of B = |A| + |lambda| I (each product of the determinant with its terms' sizes), u = 2^-52:
    the entries of A carry at most 6 roundings each, their products 2 and the sum of six 5, so the evaluation errs by
    at most (3 * 6 + 2 + 5) u P = 25 u P. An error d in lambda adds |p'(lambda)| d, and p' replaces one diagonal
    entry, each at least |lambda| in B, by 1, so |p'| <= 3 P / |lambda|; lambda's power, square roots, arctangent and
    its rebuilding take at most 13 roundings, 39 u P. Together 64 u P. The pair is the one complex pair of a real
    cubic, so an eigenvalue off the real axis is the principal one."""
    unit = 2.0**-52
    signs = {(0, 1, 2): 1, (1, 2, 0): 1, (2, 0, 1): 1, (0, 2, 1): -1, (1, 0, 2): -1, (2, 1, 0): -1}
    worst = 0.0
    for bias_jacobian in (True, False):
        for power in range(-120, 61):
            x = 10.0 ** (power / 20)
            kept, ratio = tier_mode(x, 0.5, bias_jacobian)
            theta = ratio * x
            assert 0.0 < theta < math.pi, x
            value = cmath.rect(kept ** (theta / (2.0 * math.pi)), theta)
            matrix = tier_matrix(x, 0.5, bias_jacobian).tolist()
            determinant, permanent = 0.0 + 0.0j, 0.0
            for order, sign in signs.items():
                product, size = complex(sign), 1.0
                for row, column in enumerate(order):
                    diagonal = float(row == column)
                    product *= matrix[row][column] - diagonal * value
                    size *= abs(matrix[row][column]) + diagonal * abs(value)
                determinant += product
                permanent += size
            residual = abs(determinant) / (unit * permanent)
            worst = max(worst, residual)
            assert residual <= 64.0, (x, bias_jacobian, residual)
    print(f"PHY-039 (1) rho_inf 0.5, x 1e-6 to 1e3: |det(A - lambda I)| at most {worst:.3g} u P (bound 64)")


@pytest.mark.req("PHY-039")
def test_a_mode_that_is_not_finite_is_an_error_not_a_line() -> None:
    for value in (math.nan, math.inf, -math.inf):
        for x, rho_inf in ((value, 0.5), (0.3, value)):
            with pytest.raises(UnmappableElementError, match="not finite"):
                tier_mode(x, rho_inf)
            with pytest.raises(UnmappableElementError, match="not finite"):
                tier_mode_text(x, rho_inf)


@pytest.mark.req("PHY-039")
def test_the_unresolved_flag_falls_at_the_ratio_threshold() -> None:
    """Below 0.99 in either: the frequency ratio crosses at x = 0.2860 (ADR 0.286), the amplitude at 0.4583, so the
    flag turns on between 0.2859 and 0.2861 and the amplitude's own crossing lies above it."""
    for x in (0.2859, 0.2861, 0.4582, 0.4584):
        kept, ratio = tier_mode(x, 0.5)
        print(f"PHY-039 (1) rho_inf 0.5, x {x}: kept {kept!r}, frequency ratio {ratio!r} (flag < {TIER_RESOLUTION})")
    assert tier_mode(0.2859, 0.5)[1] >= TIER_RESOLUTION
    assert tier_mode(0.2861, 0.5)[1] < TIER_RESOLUTION
    assert tier_mode(0.4582, 0.5)[0] >= TIER_RESOLUTION
    assert tier_mode(0.4584, 0.5)[0] < TIER_RESOLUTION
    assert "unresolved" not in tier_mode_text(0.2859, 0.5)
    assert "unresolved" in tier_mode_text(0.2861, 0.5)
    assert "rho_inf 0.5" in tier_mode_text(0.1, 0.5)


@pytest.mark.req("PHY-039")
def test_the_bias_line_formula_and_bound() -> None:
    """ADR 0017 "Bias without a Jacobian": loss per period pi [(1 - alpha_f) beta + ((1 - rho)/(1 + rho))^3] x_b^3 =
    (pi / 3) x_b^3 at 0.5 (exactly: (2/3)(4/9) + 1/27 = 1/3); against the matrix without the bias Jacobian at x_b =
    0.01 within 1e-3 relative (ADR 1.047e-6 both; the next order is O(x_b)); the 1e-3 line limit at x_b = 0.0985
    (3e-3 / pi)^(1/3); the refusal bound, half the first x_b with spectral radius above 1, 0.6547 (ADR 0.655, within
    5e-4)."""
    assert tier_bias_loss(0.2, 0.5) == pytest.approx(math.pi / 3.0 * 0.2**3, rel=1e-12)
    matrix_loss = 1.0 - tier_mode(0.01, 0.5, bias_jacobian=False)[0]
    print(
        f"PHY-039 (3) rho_inf 0.5: loss at x_b 0.2 {tier_bias_loss(0.2, 0.5)!r} against (pi / 3) x_b^3 "
        f"{math.pi / 3.0 * 0.2**3!r}; at x_b 0.01 the matrix {matrix_loss:.6e} against the formula "
        f"{tier_bias_loss(0.01, 0.5):.6e} (1e-3); line limit x_b {(3.0 * BIAS_LOSS_LIMIT / math.pi) ** (1.0 / 3.0)!r} "
        f"(0.0985), refusal bound {tier_bias_bound(0.5)!r} (0.655)"
    )
    assert abs(matrix_loss / tier_bias_loss(0.01, 0.5) - 1.0) <= 1e-3
    limit = (3.0 * BIAS_LOSS_LIMIT / math.pi) ** (1.0 / 3.0)
    assert tier_bias_loss(limit * (1 - 1e-9), 0.5) < BIAS_LOSS_LIMIT < tier_bias_loss(limit * (1 + 1e-9), 0.5)
    assert abs(limit - 0.0985) <= 5e-5
    bound = tier_bias_bound(0.5)
    assert abs(bound - 0.655) <= 5e-4
    assert max(abs(v) for v in __import__("numpy").linalg.eigvals(tier_matrix(2 * bound * 0.999, 0.5, False))) <= 1.0
    assert max(abs(v) for v in __import__("numpy").linalg.eigvals(tier_matrix(2 * bound * 1.001, 0.5, False))) > 1.0


@pytest.mark.req("PHY-039")
def test_the_run_lines_state_the_bias_parts_and_the_class_changes() -> None:
    h = 1e-3
    quiet = (TIER, 0.5, 1000, 0, 0, 50.0, 60.0, h, 0.6547, False)
    assert tier_lines(quiet) == ()
    assert tier_lines(("backward_euler", 0.0, 1000, 5, 0, 500.0, 500.0, h, 0.0, False)) == ()
    loud = (TIER, 0.5, 2000, 150, 0, 200.0, 300.0, h, 0.6547, True)
    lines = tier_lines(loud)
    assert len(lines) == 3
    assert "gravity mode at the start pose" in lines[0]
    assert f"{tier_bias_loss(0.2, 0.5):.3g}" in lines[0]
    assert "largest joint angular rate" in lines[1]
    assert f"{tier_bias_loss(0.3, 0.5):.3g}" in lines[1]
    assert "150 of 2000 engine steps (0.075)" in lines[2]


def _pendulum_lever_and_inertia(model: Any) -> tuple[float, float, float]:
    body = model.bodies[0]
    mass = float(body.mass)
    lever = math.hypot(*(float(c) for c in body.com))
    return mass, lever, float(body.inertia.izz) + mass * lever**2


def _load(document: str, rate: int) -> Any:
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(document, "", "1.0.0"), core.Rate(rate))
    return adapter


@pytest.mark.req("PHY-039")
def test_a_gravity_mode_above_half_the_bias_bound_is_refused_at_load() -> None:
    """PHY-039 (3): the example pendulum at rest at theta = 0 has omega_b^2 = m g l / I (1 kg, l = 0.25 m, I = m L^2 / 3
    about the pivot), omega_b = 5.42494 rad/s. At 9 Hz x_b = omega_b / 9 = 0.6028, below half the bias-lag bound
    (0.65465): the tier loads, its record holding omega_b to 1e-6 relative. At 8 Hz x_b = 0.6781, above it: an
    `AdapterError` at step 0 naming omega_b, x_b and the bound, each printed to six decimals (so each within 5e-7 of
    its value, omega_b and x_b also within the record's 1e-6). Backward Euler, which has no bias lag, loads at both."""
    model = from_yaml(PENDULUM.read_text(encoding="utf-8"))
    joint = model.bodies[0].joint
    assert joint is not None
    mass, lever, inertia = _pendulum_lever_and_inertia(model)
    omega = math.sqrt(mass * 9.81 * lever / inertia)
    bound = tier_bias_bound(0.5)
    assert omega / 9.0 < bound < omega / 8.0
    tier = prepare_model(model, {joint.name: 0.0}, integrator=TIER).model_json
    default = prepare_model(model, {joint.name: 0.0}).model_json
    values = _load(tier, 9).tier_record().values()
    assert values[5] == pytest.approx(omega, rel=1e-6)
    assert values[5] * values[7] < bound
    with pytest.raises(core.AdapterError) as raised:
        _load(tier, 8)
    message = str(raised.value)
    print(f"closed form omega_b {omega!r} rad/s, x_b at 8 Hz {omega / 8.0!r}; refusal: {message}")
    assert raised.value.step == 0
    found = re.search(
        r"gravity mode omega_b ([0-9.]+) rad/s at the start pose: x_b ([0-9.]+) above half the second-order tier's "
        r"bias-lag stability bound \(([0-9.]+), ADR 0017\)",
        message,
    )
    assert found is not None
    assert abs(float(found.group(1)) - omega) <= 1e-6 * omega + 5e-7
    assert abs(float(found.group(2)) - omega / 8.0) <= 1e-6 * omega / 8.0 + 5e-7
    assert abs(float(found.group(3)) - bound) <= 5e-7
    assert _load(default, 9).integrator() == "backward_euler"
    assert _load(default, 8).integrator() == "backward_euler"


def _scaled_pendulum(x_b: float) -> dict[str, Any]:
    data = pendulum_data()
    mass, lever, inertia = _pendulum_lever_and_inertia(model_of(data))
    gravity = (x_b / 1e-3) ** 2 * inertia / (mass * lever)
    data["gravity"] = ["0 m/s**2", f"{-gravity!r} m/s**2", "0 m/s**2"]
    document: dict[str, Any] = json.loads(prepare_model(model_of(data), {"pivot": 0.0}, integrator=TIER).model_json)
    return document


@pytest.mark.req("PHY-039")
def test_the_adapter_refuses_at_the_translation_bound() -> None:
    """The bias bound has two copies: the adapter's `tier_bias_refusal` (C++: the refusal and the record's bound) and
    `translate.tier_bias_bound(0.5)` (the bisection on the matrix the lines use). The record's copy equals the
    bisection's within 1e-12 (the bisection ends within 1.5 / 2^60 of the crossing, the spectral radius of a 3 x 3 of
    order-one entries is computed to a few eps with a slope of order one there, and the C++ literal is the 17-digit
    print). The refusal falls at it: the pendulum at 1 kHz with gravity scaled so that omega_b h is the bound times
    1 - 1e-6 loads and times 1 + 1e-6 is refused; omega_b^2 = m g l / I at theta = 0 is linear in g and the engine's
    central difference (step 1e-6, eps / step = 2e-10 relative) lies far inside 1e-6."""
    bound = tier_bias_bound(0.5)
    record = _adapter(_pendulum_document(integrator=TIER)).tier_record().values()
    print(f"adapter bound {record[8]!r}, translation bound {bound!r}")
    assert abs(record[8] - bound) <= 1e-12
    below = _adapter(_scaled_pendulum(bound * (1.0 - 1e-6))).tier_record().values()
    assert below[5] * below[7] < bound
    with pytest.raises(core.AdapterError) as raised:
        _adapter(_scaled_pendulum(bound * (1.0 + 1e-6)))
    assert "gravity mode omega_b" in str(raised.value)


@pytest.mark.req("PHY-039")
def test_the_velocity_part_of_the_bias_line_through_the_adapter() -> None:
    """PHY-039 (3), the velocity part: x_b = h times the largest angular rate of a neutral body's joint over the run
    (`keep_tier` each tier step), stated at the run's end by the same formula and limit. The example pendulum without
    gravity or damping on a joint spring k = I omega^2, omega = 50 rad/s (x = omega h = 0.05 at 1 ms), from rest at
    theta_0: a linear oscillator whose largest rate is theta_0 omega, run 300 steps (2.4 periods).
    (a) The record's rate is the largest published body angular speed over the steps (`outputs()`, 1e-12) and the
    amplification matrix's (`tier_matrix(x, 0.5)` over (u, h v, h^2 a) from the start rule's a_0 = -omega^2 theta_0 /
    (1 + x^2), ADR 0017 "Start" with v_0 = 0 and D = 0) to 1e-9. (b) Against the closed form theta_0 omega within
    1.25 x^2: the sampled peak within x^2 / 8 of the true one (v'' = -omega^2 v near it, at most h / 2 away), the
    frequency ratio 1 - x^2 / 8 to leading order, and the start rule's a_0 off -omega^2 theta_0 by x^2 / (1 + x^2) <=
    x^2 of it. (c) theta_0 = 3 rad gives x_b = 0.15, loss (pi / 3) x_b^3 = 3.5e-3 above 1e-3: one velocity line and no
    gravity line (omega_b = 0 without gravity); theta_0 = 1 rad gives x_b = 0.05, loss 1.3e-4: no line."""
    h, omega, steps = 1e-3, 50.0, 300
    x = omega * h
    data = pendulum_data()
    _mass, _lever, inertia = _pendulum_lever_and_inertia(model_of(data))
    data["gravity"] = ["0 m/s**2", "0 m/s**2", "0 m/s**2"]
    data["bodies"][0]["joint"]["angular"] = [{"stiffness": f"{inertia * omega**2!r} N*m/rad"}]
    model = model_of(data)
    matrix = tier_matrix(x, 0.5)
    for theta, stated in ((3.0, 1), (1.0, 0)):
        adapter = _adapter(json.loads(prepare_model(model, {"pivot": theta}, integrator=TIER).model_json))
        published = 0.0
        for _ in range(steps):
            adapter.step()
            published = max(published, float(np.linalg.norm(adapter.outputs().bodies[0].angular_velocity)))
        state = np.array([theta, 0.0, -(x**2) * theta / (1.0 + x**2)])
        oracle = 0.0
        for _ in range(steps):
            state = matrix @ state
            oracle = max(oracle, abs(float(state[1])) / h)
        values = adapter.tier_record().values()
        rate = values[6]
        print(
            f"theta_0 {theta}: record {rate!r} rad/s, published {published!r}, matrix {oracle!r}, "
            f"closed form {theta * omega!r} ({rate / (theta * omega) - 1.0:.3g} against {1.25 * x**2:.3g})"
        )
        assert values[5] == 0.0
        assert rate == pytest.approx(published, rel=1e-12)
        assert rate == pytest.approx(oracle, rel=1e-9)
        assert abs(rate / (theta * omega) - 1.0) <= 1.25 * x**2
        lines = tier_lines(values)
        velocity = [line for line in lines if "(largest joint angular rate)" in line]
        assert len(velocity) == stated
        assert [line for line in lines if "gravity mode" in line] == []
        assert len(lines) == stated
        for line in velocity:
            assert f"x_b = {rate * h:.3g}" in line
            assert f"{tier_bias_loss(rate * h, 0.5):.3g}" in line


def _lined_model(contact: bool) -> Any:
    data = pendulum_data()
    data["bodies"] = [*data["bodies"], free_body("load"), slider("cart")]
    data["ropes"] = [
        {
            "name": "line",
            "from_body": "world",
            "from_point": ("0 m", "0 m", "0 m"),
            "to_body": "load",
            "to_point": ("0 m", "0 m", "0 m"),
            "segments": 4,
            "axial_stiffness": "1e5 N",
            "damping": "20 N*s",
            "mass_per_length": "0.01 kg/m",
            "rest_length": "1 m",
        }
    ]
    if contact:
        data["bodies"][-2]["shapes"] = [{"shape": "sphere", "radius": "0.05 m", "material": "steel"}]
        data["contacts"] = {"default": {"stiffness": "1e5 N/m", "damping": "10 N*s/m", "friction": 0.5}}
    return model_of(data)


@pytest.mark.req("PHY-039")
def test_the_build_lines_state_the_tier_for_smooth_modes_and_ropes() -> None:
    """The rope's swing x = sqrt(g / L) h = 3.13e-3 at 1 ms: the tier line carries `tier_mode_text` of it, the rope's
    tier finding (U37) one line, the first line names the tier; the default tier's lines are unchanged."""
    model = _lined_model(False)
    x = math.sqrt(9.81 / 1.0) * 1e-3
    report = translate(model, step=1e-3, integrator=TIER).report
    assert report[0].startswith("native adapter: own engine, second-order tier (generalized-alpha, rho_inf 0.5")
    (swing,) = [line for line in report if line.startswith("rope 'line': lumped")]
    assert tier_mode_text(x, 0.5) in swing
    (finding,) = [line for line in report if line.startswith("rope 'line' on the second-order tier")]
    assert "iterated to convergence" in finding
    assert "ENG-055 U37" in finding
    default = translate(model, step=1e-3).report
    assert not [line for line in default if "second-order tier" in line]


@pytest.mark.req("PHY-039")
def test_the_snatch_line_is_the_default_tiers_only() -> None:
    """Ruling 22's snatch line is a backward Euler figure: the 2 kg load on the 1 m rope of EA 1e5 N has omega_s h =
    sqrt(EA / (L m)) h = 0.224 at 1 ms, above 0.2, so the default tier states it; on the tier a snatch is a
    slack-to-taut transition, which ends the run (PHY-039 (5)), and no snatch line is written."""
    model = _lined_model(False)
    snatch = math.sqrt(1e5 / (1.0 * 2.0)) * 1e-3
    assert snatch > SNATCH_LIMIT
    (line,) = [line for line in translate(model, step=1e-3).report if "snatch" in line]
    assert f"rope 'line': snatch omega_s h = {snatch:.3g} above {SNATCH_LIMIT}" in line
    # The substeps its plain text advises take the product to the limit or below (SCO-013), one fewer do not.
    advised = line.plain.substeps
    assert snatch / advised <= SNATCH_LIMIT < snatch / (advised - 1)
    assert not [line for line in translate(model, step=1e-3, substeps=advised).report if "snatch" in line]
    assert [line for line in translate(model, step=1e-3, integrator=TIER).report if "snatch" in line] == []


@pytest.mark.req("PHY-039")
def test_the_contact_lines_follow_the_tier() -> None:
    """Default tier (round 7 ruling 30, brief M5-E17): the line takes the engine's m_eff from the adapter's record. The
    free load (`free_body`) carries a sphere at its com, so its m_eff is its engine mass along every direction (the
    engine's closed form, `core/engine/tests/test_reference_contact.cpp`): its own mass plus the rope's end half-mass,
    the rope's 0.01 kg/m over its rest length lumped half at each of its N segments' ends (0.5 x 0.01 x 0.25 kg here,
    as the engine's body mass is recorded); under K_n 1e5 N/m at 1 ms K_n h^2 / m_eff is not above the limit; at 2 ms
    one activation line names it with its m_eff, and every shaped body is named exactly when its share is above. The
    slider 'cart' has no shape and is not in the record. On the tier the translation writes no activation line, one line
    stating the unilateral elements first order."""
    model = _lined_model(True)
    mass = float(model.bodies[-2].mass)

    def record(step: float) -> tuple[Any, ...]:
        document = translate(model, step=step).text
        adapter = _load(document, round(1.0 / step))
        values: tuple[Any, ...] = adapter.contact_activation_record().values()
        return values

    h, stiffness, bodies = record(2e-3)
    assert h == pytest.approx(2e-3, rel=1e-15)
    assert stiffness == 1e5
    names = [str(model.bodies[int(body)].name) for body, _, _ in bodies]
    assert "load" in names
    assert "cart" not in names
    (_, own, effective) = bodies[names.index("load")]
    assert own == pytest.approx(mass + 0.5 * 0.01 * 0.25, rel=1e-15)
    assert abs(effective - own) <= 1e-12 * own
    share = 1e5 * 2e-3**2 / effective
    assert share > CONTACT_ACTIVATION_LIMIT
    (line,) = contact_activation_lines(model, (h, stiffness, bodies))
    assert f"'load' (m_eff {effective:.6g} kg, own mass {own:.6g} kg, {share:.3g})" in line
    for name, (_, _, body_effective) in zip(names, bodies, strict=True):
        flagged = 1e5 * 2e-3**2 / body_effective > CONTACT_ACTIVATION_LIMIT
        assert (f"'{name}' (m_eff" in line) == flagged
    assert 1e5 * 1e-3**2 / mass <= CONTACT_ACTIVATION_LIMIT
    assert contact_activation_lines(model, record(1e-3)) == []
    assert contact_activation_lines(model, (2e-3, 1e5, [(len(model.bodies) - 2, mass, math.inf)])) == []
    for integrator in ("backward_euler", TIER):
        report = translate(model, step=2e-3, integrator=integrator).report
        assert [line for line in report if "first-order activation" in line] == []
    tier_report = translate(model, step=2e-3, integrator=TIER).report
    assert len([line for line in tier_report if "unilateral elements, first order" in line]) == 1


@pytest.mark.req("ENG-055")
@pytest.mark.parametrize(("default", "pair", "lines"), [(0.0, 0.0, 0), (5.0, 0.0, 1), (0.0, 5.0, 1)])
def test_a_damped_contact_on_the_tier_is_stated_as_a_known_limit(default: float, pair: float, lines: int) -> None:
    """A contact's damper on the tier acts only while the point pushes at the step's start (ENG-055, open row): one
    line when any pair is damped, none without damping and none on backward Euler."""
    data = _lined_model(True).model_dump(mode="json")
    data["contacts"]["default"]["damping"] = f"{default} N*s/m"
    other = {"materials": ["steel", "timber"], "stiffness": "1e5 N/m", "damping": f"{pair} N*s/m", "friction": 0.1}
    data["contacts"]["pairs"] = [other]
    model = model_of(data)
    for integrator in ("backward_euler", TIER):
        for line in translate(model, step=1e-3, integrator=integrator).report:
            assert_plain(line)
    said = "contact damping on the second-order tier"
    assert len([line for line in translate(model, step=1e-3, integrator=TIER).report if said in line]) == lines
    assert not any(said in line for line in translate(model, step=1e-3).report)


def _contact_pendulum(tmp_path: Path) -> Path:
    designs = tmp_path / "designs"
    folder = designs / "pendulum"
    folder.mkdir(parents=True)
    text = (DESIGNS_ROOT / "pendulum" / "design.yaml").read_text(encoding="utf-8")
    environment = "  ambient_temperature: 298.15 K\n"
    contact = '  contact:\n    default:\n      stiffness: 100000 N/m\n      damping: 0 N*s/m\n      friction: "0.5"\n'
    assert text.count(environment) == 1
    (folder / "design.yaml").write_text(text.replace(environment, environment + contact), encoding="utf-8")
    case = P1.read_text(encoding="utf-8").replace("  at: 24.4 s\n", "  at: 0.1 s\n")
    case_path = tmp_path / "P1_contact.yaml"
    case_path.write_text(f"{case.rstrip()}\nrates:\n  physics_step: 2 ms\n", encoding="utf-8")
    return case_path


@pytest.mark.req("PHY-039")
def test_a_run_through_the_driver_writes_the_contact_activation_line(tmp_path: Path) -> None:
    """PHY-039 (6) end to end (the E17 review's F2, brief M5-E17d): `CoreDriver` writes the line from the adapter's
    record into the run's approximation lines. The shipped pendulum with a contact model added (K_n 1e5 N/m, no floor)
    at a 2 ms physics step: its link carries a cylinder whose shape frame's origin is the link's com, L_c = 0.25 m from
    the revolute pivot, so the origin moves only along the tangent and m_eff = I_pivot / L_c^2 (the engine's closed
    form, `core/engine/tests/test_reference_contact.cpp`), I_pivot = I_zz + m L_c^2 = 0.0208333 + 1 x 0.0625 = 0.0833333
    kg m^2: m_eff = 4/3 kg. K_n h^2 / m_eff = 1e5 x 4e-6 x 3/4 = 0.3, above the limit 0.1 (m_eff below 10 K_n h^2 = 4
    kg), so the run's lines carry exactly one activation line naming 'link' with that share. At 1 ms the share is
    0.075 and the run writes none. On the tier the driver writes no activation line."""
    from mechsim.testing.core_driver import core_services
    from mechsim.testing.runner import run_case

    case = _contact_pendulum(tmp_path)
    services = core_services(tmp_path / "designs")
    result = run_case(case, services, None, tmp_path / "run")
    assert result.report is not None
    assert not result.report.errored, result.report.error
    lines = [line for line in result.report.approximations if "first-order activation" in line]
    effective = (1.0 * 0.5**2 / 12.0 + 1.0 * 0.25**2) / 0.25**2
    share = 1e5 * 2e-3**2 / effective
    assert effective == pytest.approx(4.0 / 3.0, rel=1e-15)
    assert share > CONTACT_ACTIVATION_LIMIT
    assert len(lines) == 1
    assert "(K_n = 100000 N/m, h = 0.002 s)" in lines[0]
    assert f"'link' (m_eff {effective:.6g} kg, own mass 1 kg, {share:.3g})" in lines[0]

    case.write_text(case.read_text(encoding="utf-8").replace("physics_step: 2 ms", "physics_step: 1 ms"), "utf-8")
    assert 1e5 * 1e-3**2 / effective <= CONTACT_ACTIVATION_LIMIT
    finer = run_case(case, services, None, tmp_path / "finer")
    assert finer.report is not None
    assert not finer.report.errored, finer.report.error
    assert [line for line in finer.report.approximations if "first-order activation" in line] == []

    case.write_text(f"{case.read_text(encoding='utf-8').rstrip()}\nphysics:\n  integrator: {TIER}\n", "utf-8")
    case.write_text(case.read_text(encoding="utf-8").replace("physics_step: 1 ms", "physics_step: 2 ms"), "utf-8")
    tier = run_case(case, services, None, tmp_path / "tier")
    assert tier.report is not None
    assert not tier.report.errored, tier.report.error
    assert [line for line in tier.report.approximations if "first-order activation" in line] == []


@pytest.mark.req("PHY-039")
def test_the_driven_line_reads_x_from_the_decay_on_the_tier() -> None:
    model = _lined_model(False)
    x = 0.4
    (line,) = driven_mode_lines(model, [(0, math.pi * x)], Scheme(TIER, 0.5))
    kept, ratio = tier_mode(x, 0.5)
    print(f"PHY-039 (1) driven joint: decay pi x {math.pi * x!r}, x {x}, kept {kept!r}, ratio {ratio!r}: {line}")
    assert tier_mode_text(x, 0.5) in line
    assert "unresolved" in line
    (default,) = driven_mode_lines(model, [(0, math.pi * x)])
    assert "backward Euler, rulings 44, 45" in default


@pytest.mark.req("PHY-038")
@pytest.mark.req("ENG-055")
def test_a_rope_changing_class_on_the_tier_ends_the_step_by_name() -> None:
    """ADR 0017 (rope transitions stay on the default tier until E12's gate oracle passes; ENG-055 U23): a 2 kg load
    hung 0.3 m below the rope's anchor on a 1 m rope falls slack until the rope comes taut (about 0.45 s); on the tier
    that step ends the run with an `AdapterError` naming the rope and the transition, at configuration nothing is
    refused; the default tier runs through it."""
    data = pendulum_data()
    data["bodies"] = [*data["bodies"], free_body("load")]
    data["ropes"] = [
        {
            "name": "line",
            "from_body": "world",
            "from_point": ("0 m", "0 m", "0 m"),
            "to_body": "load",
            "to_point": ("0 m", "0 m", "0 m"),
            "segments": 4,
            "axial_stiffness": "1e5 N",
            "damping": "20 N*s",
            "mass_per_length": "0.01 kg/m",
            "rest_length": "1 m",
        }
    ]
    model = model_of(data)
    default = _adapter(json.loads(translate(model, step=1e-3).text))
    for _ in range(1000):
        default.step()
    tier = _adapter(json.loads(translate(model, step=1e-3, integrator=TIER).text))
    message = ""
    for _ in range(1000):
        try:
            tier.step()
        except core.AdapterError as error:
            message = str(error)
            break
    print(f"tier refusal: {message}")
    assert "rope 0" in message
    assert "slack to taut" in message


def _stated_default(case: Path, folder: Path) -> Path:
    lines = [line for line in case.read_text(encoding="utf-8").splitlines() if not line.startswith("baseline:")]
    if "physics:" in lines:
        at = lines.index("physics:")
        lines.insert(at + 1, "  integrator: backward_euler")
    else:
        lines += ["physics:", "  integrator: backward_euler"]
    path = folder / case.name
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _numeric_digest(archive: Path) -> str:
    import numpy as np

    digest = hashlib.sha256()
    with h5py.File(archive, "r") as h5:
        names: list[str] = []
        h5.visititems(lambda name, item: names.append(name) if isinstance(item, h5py.Dataset) else None)
        for name in sorted(names):
            data = h5[name][()]
            if name.startswith("inputs/") or isinstance(data, (bytes, str)) or data.dtype.kind in "OSU":
                continue
            digest.update(name.encode("utf-8"))
            digest.update(np.ascontiguousarray(data).tobytes())
        assert "physics_integrator" not in h5.attrs
        assert "physics_rho_inf" not in h5.attrs
    return digest.hexdigest()


@pytest.mark.req("TST-051")
@pytest.mark.req("ENG-055")
@pytest.mark.long_run
@pytest.mark.parametrize("case", ["gantry/G1.yaml", "pendulum/P1_period.yaml"])
def test_a_run_without_the_fields_is_the_stated_default_bit_for_bit(tmp_path: Path, case: str) -> None:
    """Invariant 6 on G1 and the pendulum. This test compares two runs of the current code: the case as shipped and
    the same case stating `integrator: backward_euler` record identical numeric datasets (the stored input files
    aside, which differ by the stated line), and neither archive carries the tier's attributes. It does not compare
    against the code before the tier was selectable: that comparison was made by hand, once, at brief M4-E12c and
    again in its review (against the parent build, G1's 94 numeric datasets and P1's 47 identical)."""
    from mechsim.testing.core_driver import core_services
    from mechsim.testing.runner import run_case

    original = ROOT / "test_cases" / case
    shipped = run_case(original, core_services(), None, tmp_path / "shipped")
    stated = run_case(_stated_default(original, tmp_path), core_services(), None, tmp_path / "stated")
    assert shipped.archive is not None
    assert stated.archive is not None
    assert _numeric_digest(shipped.archive) == _numeric_digest(stated.archive)
