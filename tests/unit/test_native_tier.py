"""The second-order tier per run (TST-051, PHY-038, PHY-039, ENG-055; ADR 0017): `physics.integrator` and
`physics.rho_inf` in the run configuration select the engine's generalized-alpha tier through the native adapter; the
document carries them only on the tier, the run identity and the archive record them, and the approximation lines
state the tier's scheme. The engine's own oracles are in `core/engine/tests/test_generalized_alpha*.cpp` and
`test_reference_second_order.cpp`."""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import h5py
import pytest

from mechsim import _core as core
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import (
    BIAS_LOSS_LIMIT,
    CONTACT_ACTIVATION_LIMIT,
    TIER_RESOLUTION,
    Scheme,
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
def test_the_tier_is_not_a_set_option(tmp_path: Path) -> None:
    """ADR 0017 states the fields only: `--set physics.integrator=` is not a run-configuration override, so it is
    refused as an unknown open value rather than selecting a tier."""
    with pytest.raises(RunnerError):
        prepare(P1, {"physics.integrator": TIER})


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


# ===== Approximation lines (PHY-039) ==========================================


@pytest.mark.req("PHY-039")
def test_the_amplification_matches_the_adr_numbers() -> None:
    """ADR 0017 (amp.py, pend.py; engine oracle 1): at rho_inf 0.5 the rail's x = 1.30 keeps 0.877 per period (within
    0.002); to leading order the loss is pi ((1 - rho) / (1 + rho))^3 x^3 = (pi / 27) x^3 and the frequency error
    (1/12 + 3 (1 - rho)^2 / (8 (1 + rho)^2)) x^2 = x^2 / 8, each coefficient at x = 0.01 within 1 percent (the next
    order is O(x) relative); x = 0 is exact."""
    kept, _ratio = tier_mode(1.30, 0.5)
    assert abs(kept - 0.877) <= 0.002
    small = 0.01
    kept, ratio = tier_mode(small, 0.5)
    assert abs((1.0 - kept) / small**3 / (math.pi / 27.0) - 1.0) <= 0.01
    assert abs((1.0 - ratio) / small**2 / 0.125 - 1.0) <= 0.01
    assert tier_mode(0.0, 0.5) == (1.0, 1.0)


@pytest.mark.req("PHY-039")
def test_the_unresolved_flag_falls_at_the_ratio_threshold() -> None:
    """Below 0.99 in either: the frequency ratio crosses at x = 0.2860 (ADR 0.286), the amplitude at 0.4583, so the
    flag turns on between 0.2859 and 0.2861 and the amplitude's own crossing lies above it."""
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
    assert "6.5e-7 of E_0" in finding
    default = translate(model, step=1e-3).report
    assert not [line for line in default if "second-order tier" in line]


@pytest.mark.req("PHY-039")
def test_the_contact_lines_follow_the_tier() -> None:
    """Default tier: the free load of 1 kg (`free_body`) with a contact shape under K_n 1e5 N/m at 1 ms has K_n h^2 / m
    = 0.1, not above the limit; at 2 ms it is 0.4, so one activation line names it. On the tier no activation line,
    one line stating the unilateral elements first order."""
    model = _lined_model(True)
    mass = float(model.bodies[-2].mass)

    def activation(step: float, integrator: str) -> list[str]:
        report = translate(model, step=step, integrator=integrator).report
        return [line for line in report if "first-order activation" in line]

    share = 1e5 * 2e-3**2 / mass
    assert share > CONTACT_ACTIVATION_LIMIT
    (line,) = activation(2e-3, "backward_euler")
    assert f"'load' ({mass:.6g} kg, {share:.3g})" in line
    if 1e5 * 1e-6 / mass <= CONTACT_ACTIVATION_LIMIT:
        assert activation(1e-3, "backward_euler") == []
    assert activation(2e-3, TIER) == []
    tier_report = translate(model, step=2e-3, integrator=TIER).report
    assert len([line for line in tier_report if "unilateral elements, first order" in line]) == 1


@pytest.mark.req("PHY-039")
def test_the_driven_line_reads_x_from_the_decay_on_the_tier() -> None:
    model = _lined_model(False)
    x = 0.4
    (line,) = driven_mode_lines(model, [(0, math.pi * x)], Scheme(TIER, 0.5))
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
    """Invariant 6 on G1 and the pendulum: the case as shipped and the same case stating `integrator: backward_euler`
    record identical numeric datasets (the stored input files aside, which differ by the stated line) and neither
    archive carries the tier's attributes. (Against the code before the
    tier was selectable, the same digests were compared once at brief M4-E12c: equal; see the brief's report.)"""
    from mechsim.testing.core_driver import core_services
    from mechsim.testing.runner import run_case

    original = ROOT / "test_cases" / case
    shipped = run_case(original, core_services(), None, tmp_path / "shipped")
    stated = run_case(_stated_default(original, tmp_path), core_services(), None, tmp_path / "stated")
    assert shipped.archive is not None
    assert stated.archive is not None
    assert _numeric_digest(shipped.archive) == _numeric_digest(stated.archive)
