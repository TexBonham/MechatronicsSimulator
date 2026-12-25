"""What a run says of its ropes (PHY-041, PHY-036): the native adapter's rope record and the report lines from it.

Rig: the example pendulum's link (0.5 m, on a hinge, 0.785 rad behind the horizontal at joint angle 0) let go from a
start angle, a free body hung from its end by a rope at its rest length. The link's end moves on an arc, so on light
nodes a taut set comes back (ENG-047, "Rope, a set that comes back"), and where a segment turns far in a step the step
makes energy from nothing."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from mechsim import _core as core
from mechsim.physics.native import _engine as engine
from mechsim.physics.native.prepare import prepare_model
from mechsim.physics.native.translate import held_tensions, rope_lines
from mechsim.physics.neutral import PhysicsModel, from_yaml
from mechsim.run_lines import report_lines
from mechsim.testing.core_driver import held_rope_lines
from tests.unit.run_lines_support import assert_plain

ROOT = Path(__file__).resolve().parents[2]
PENDULUM = ROOT / "schemas" / "examples" / "physics_model.pendulum.yaml"
LINK = 0.5


def _model(segments: int, rigidity: float, rest: float, mass: float, angle: float, gap: float = 0.0) -> PhysicsModel:
    """The bob's start is `rest - gap` straight below the link's end at the start angle (hanging at angle 0)."""
    bob = f"""  - name: bob
    mass: {mass} kg
    com: [0 m, 0 m, 0 m]
    inertia: {{ixx: {1e-3 * mass} kg*m**2, iyy: {1e-3 * mass} kg*m**2, izz: {1e-3 * mass} kg*m**2}}
    material: aluminium_6063_t5_extrusion
    parent: world
    joint:
      name: bob_free
      type: free
      position: [{LINK * math.sin(angle)} m, {-LINK * math.cos(angle) - rest + gap} m, 0 m]
      orientation: [1.0, 0.0, 0.0, 0.0]
"""
    rope = f"""ropes:
  - name: sling
    from_body: link
    from_point: [{LINK} m, 0 m, 0 m]
    to_body: bob
    to_point: [0 m, 0 m, 0 m]
    segments: {segments}
    axial_stiffness: {rigidity} N
    damping: 0 N*s
    mass_per_length: 0.02 kg/m
    rest_length: {rest} m
"""
    text = PENDULUM.read_text(encoding="utf-8")
    assert text.count("\nsignals:\n") == 1
    return from_yaml(text.replace("\nsignals:\n", "\n" + bob + rope + "signals:\n"))


def _run(model: PhysicsModel, angle: float, steps: int, rate: int = 1000, **options: Any) -> Any:
    joint = model.bodies[0].joint
    assert joint is not None
    document = prepare_model(model, {joint.name: angle}, **options).model_json
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(document, "", "1.0.0"), core.Rate(rate))
    for _ in range(steps):
        adapter.step()
    return adapter


ENTRY = (0, 0.0, 0.0, 0.0, 0.0, 0, 0.0)


@pytest.mark.req("PHY-041")
def test_a_run_whose_ropes_did_neither_carries_no_line() -> None:
    model = _model(8, 2e5, 0.3, 1.0, 1.5)
    assert rope_lines(model, (1000, 1e-3, 0.1, [ENTRY])) == ()
    within = (0, 0.0, 0.0999, 0.5, 0.02, 0, 0.0)
    assert rope_lines(model, (1000, 1e-3, 0.1, [within])) == ()
    none = model.model_copy(update={"ropes": []})
    assert rope_lines(none, (1000, 1e-3, 0.1, [])) == ()


@pytest.mark.req("PHY-041")
def test_a_returned_set_and_a_step_over_the_limit_have_a_line_each() -> None:
    """Each line names its ropes with their counts, times and shares, and no rope that did not do it."""
    one = _model(8, 2e5, 0.3, 1.0, 1.5)
    model = one.model_copy(update={"ropes": [one.ropes[0], one.ropes[0].model_copy(update={"name": "stay"})]})
    came_back = (12, 0.25, 0.034, 0.5, 0.02, 0, 0.0)
    over = (0, 0.0, 0.42, 0.75, 0.31, 7, 0.0)
    (first,) = rope_lines(model, (2000, 5e-4, 0.1, [came_back, ENTRY]))
    assert first.startswith("rope 'sling': taut segments settled by the stretch their pull is made of")
    assert "in 12 of 2000 engine steps, the first at 0.25 s" in first
    assert "at most 3.4 % of the energy of the rope's own motion and stretch made from nothing in one step" in first
    assert "limit 10 %" in first
    assert "stay" not in first
    (second,) = rope_lines(model, (2000, 5e-4, 0.1, [ENTRY, over]))
    assert "the step of 0.0005 s is too long" in second
    assert second.startswith("rope 'stay': ")
    assert "more than 10 % of the energy of the rope's own motion and stretch made from nothing in 7 of 2000" in second
    assert "the worst at 0.75 s (42 %, a segment turning by 0.31 rad)" in second
    assert "smaller physics step (more substeps) or fewer segments" in second
    assert "sling" not in second
    both = rope_lines(model, (2000, 5e-4, 0.1, [came_back, over]))
    assert both == (first, second)


@pytest.mark.req("PHY-041", "SCO-013")
def test_the_plain_texts_name_every_rope_with_its_own_share_and_a_count_above_the_runs() -> None:
    """The number in brackets is each rope's own; the advised `substeps` go with the run's, and none is above 100."""
    one = _model(8, 2e5, 0.3, 1.0, 1.5)
    model = one.model_copy(update={"ropes": [one.ropes[0], one.ropes[0].model_copy(update={"name": "stay"})]})
    came_back = [(12, 0.25, 0.034, 0.5, 0.02, 0, 0.0), (3, 0.5, 0.0021, 0.75, 0.02, 0, 0.0)]
    over = [(0, 0.0, 0.42, 0.75, 0.31, 7, 0.0), (0, 0.0, 1.25, 12.3456, 0.31, 2, 0.0)]
    first = rope_lines(model, (2000, 5e-4, 0.1, came_back), 2)
    second = rope_lines(model, (2000, 5e-4, 0.1, over), 2)
    beyond = rope_lines(model, (2000, 5e-4, 0.1, over), 12)
    assert (len(first), len(second), len(beyond)) == (2, 2, 2)
    for line in (*first, *second, *beyond):
        assert_plain(line)
    printed = [[line.text for line in report_lines(lines)] for lines in (first, second, beyond)]
    for texts, name, shares in zip(
        printed,
        ("slack and taut", "too fast", "too fast"),
        (("3.4 %", "0.21 %"), *2 * (("42 % at 0.75 s", "125 % at 12.3 s"),)),
        strict=True,
    ):
        assert all(name in text for text in texts)
        for rope, share in zip(("sling", "stay"), shares, strict=True):
            assert sum(f"'{rope}' ({share})" in text for text in texts) == 1
    assert "until that is under 0.1 %" in printed[0][0]
    assert "`physics: {substeps: 20}`" in printed[1][0]
    assert "after that: right ones take about 120 `substeps`." in printed[2][0]


@pytest.mark.req("PHY-041")
def test_the_adapter_counts_the_steps_a_set_came_back_in() -> None:
    """Undamped, eight segments of 200 kN on 0.3 m under a 1 kg bob, let go from 1.5 rad: the set comes back in some
    steps of 0.6 s and no step passes the limit. A load anew starts the record anew."""
    model = _model(8, 2e5, 0.3, 1.0, 1.5)
    adapter = _run(model, 1.5, 600)
    steps, h, limit, ropes = adapter.rope_record().values()
    assert (steps, h, limit, len(ropes)) == (600, 1e-3, 0.1, 1)
    returned, first, share, at, turn, above, held = ropes[0]
    assert 0 < returned < 600
    assert 0.0 <= first < 0.6
    assert 0.0 < share <= limit
    assert 0.0 <= at < 0.6
    assert 0.0 < turn < 0.5
    assert (above, held) == (0, 0.0)
    (line,) = rope_lines(model, adapter.rope_record().values())
    assert f"in {returned} of 600 engine steps" in line
    assert "(under 0.1 %)" not in line.plain.printed()
    (finer,) = rope_lines(model, _run(model, 1.5, 600, substeps=5).rope_record().values(), 5)
    assert "(under 0.1 %)" in finer.plain.printed()
    assert finer.plain.printed().endswith("Nothing to do.")
    assert "raise `substeps` until that is under 0.1 %" in line.plain.printed()
    assert_plain(finer)
    record = adapter.rope_record()
    adapter.reset()
    joint = model.bodies[0].joint
    assert joint is not None
    adapter.load(core.PreparedModel(prepare_model(model, {joint.name: 1.5}).model_json, "", "1.0.0"), core.Rate(1000))
    assert record.values()[0] == 0
    assert record.values()[3] == [ENTRY]


@pytest.mark.req("PHY-041", "ENG-047")
def test_a_run_whose_set_came_back_ends_at_a_step_over_the_limit_by_name() -> None:
    """The same rope a third as long under a light bob turns too far in a step of 1 ms: the engine's error names the
    rope as the design does and says what helps; at 0.1 ms it runs within the limit."""
    model = _model(8, 2e5, 0.1, 0.05, 1.5)
    with pytest.raises(core.AdapterError, match=r"rope 'sling' moves too fast for a step of 0\.001 s") as caught:
        _run(model, 1.5, 600)
    assert "% of the energy of the rope's own motion and stretch from nothing (limit 10 %" in str(caught.value)
    assert "use a smaller physics step (more substeps) or fewer segments" in str(caught.value)
    fine = _run(model, 1.5, 6000, rate=10000).rope_record().values()
    assert fine[3][0][5] == 0
    assert fine[3][0][2] <= fine[2]


@pytest.mark.req("ENG-047")
def test_the_engines_error_reaches_python_with_its_time_and_cause() -> None:
    """The rod of 0.156 m spun at 23.2 rad/s of core/engine/tests/test_rope_taut.cpp through the engine's bindings."""
    rod = engine.Body()
    rod.name = "rod"
    rod.joint.type = engine.JointType.Revolute
    rod.joint.axis = [0.0, 0.0, 1.0]
    rod.mass = 0.5
    rod.com = [0.078, 0.0, 0.0]
    rod.inertia = (0.5 * 0.156**2 / 12.0 * np.eye(3)).tolist()
    bob = engine.Body()
    bob.name = "bob"
    bob.joint.type = engine.JointType.Translation
    bob.joint.position = [0.156, -0.105, 0.0]
    bob.mass = 1.08
    bob.inertia = (1e-3 * np.eye(3)).tolist()
    model = engine.MultibodyModel()
    model.gravity = [0.0, -9.81, 0.0]
    model.bodies = [rod, bob]
    rope = engine.Rope()
    rope.from_body, rope.to_body, rope.segments = 0, 1, 11
    rope.from_point = [0.156, 0.0, 0.0]
    rope.axial_rigidity, rope.mass_per_length, rope.rest_length = 1.34e6, 0.02, 0.105
    engine.add_rope(model, rope, [0.156, 0.0, 0.0], [0.156, -0.105, 0.0])
    provider = engine.MultibodyProvider(model)
    config = engine.StepConfig()
    config.h = 1e-3
    integrator = engine.SemiImplicitEuler(config)
    state = engine.State(provider.neutral_positions(), [23.2] + [0.0] * (provider.velocity_size() - 1))

    def run() -> None:
        for _ in range(250):
            provider.step(integrator, state)

    with pytest.raises(core.UnresolvedStepError, match="rope 0 moves too fast") as caught:
        run()
    assert caught.value.time == state.t
    assert caught.value.cause.startswith("rope 0 moves too fast")
    assert isinstance(caught.value, core.EngineError)


@pytest.mark.req("PHY-041")
def test_a_rope_that_no_set_came_back_in_runs_on_over_the_limit_with_its_line() -> None:
    """Three soft segments (20 kN) on 0.1 m, laid 9 cm short under a 1 kg bob: the rope is caught at 0.16 s with its
    light nodes turning a quarter of a radian in a step. No set comes back, so the run goes on, as it did before, and
    the line names the rope, the step and what helps: at the `substeps` its plain text advises the line is gone."""
    model = _model(3, 2e4, 0.1, 1.0, 1.0, gap=0.09)
    values = _run(model, 1.0, 700).rope_record().values()
    steps, _h, limit, ((returned, _first, share, at, turn, above, _held),) = values
    assert (steps, returned) == (700, 0)
    assert share > limit
    assert above > 0
    (line,) = rope_lines(model, values)
    assert f"in {above} of 700 engine steps, the worst at {at:.6g} s" in line
    assert f"turning by {turn:.3g} rad" in line
    advised = line.plain.substeps
    assert f"substeps: {advised}" in line.plain.printed()
    finer = _run(model, 1.0, 700, substeps=advised).rope_record().values()
    assert finer[0] == 700 * advised
    assert finer[3][0][5] == 0


@pytest.mark.req("PHY-036", "INT-031")
def test_the_held_tension_is_the_largest_force_of_every_substep() -> None:
    """A bob dropped 5 cm onto an undamped rope that breaks at 20 N, judged from 10 s on, ten engine steps to a physics
    step. Between the recorded rows lie nine engine steps, so the largest force the engine held back, which the report's
    line reads, is above the largest recorded tension, and at most the drop's energy bound M g (1 + sqrt(1 + 2 d k /
    (M g))), M the bob with half the rope's 6 g on it."""
    base = _model(1, 2e5, 0.3, 1.0, 0.0, gap=0.05)
    rope = base.ropes[0].model_copy(update={"breaking_tension": 20.0})
    model = base.model_copy(update={"ropes": [rope]})
    joint = model.bodies[0].joint
    assert joint is not None
    document = prepare_model(model, {joint.name: 0.0}, substeps=10, evaluation_start=10.0).model_json
    adapter = core.make_physics_adapter("native")
    adapter.load(core.PreparedModel(document, "", "1.0.0"), core.Rate(1000))
    recorded = 0.0
    for _ in range(300):
        adapter.step()
        recorded = max(recorded, adapter.outputs().ropes[0].max_tension)
    (held,) = held_tensions(adapter.rope_record().values())
    weight = 1.003 * 9.81
    assert recorded > 20.0
    assert recorded < held <= weight * (1.0 + math.sqrt(1.0 + 2.0 * 0.05 * (2e5 / 0.3) / weight))
    (line,) = held_rope_lines(model, [held], 10.0)
    assert f"a step pulled it with {held:.6g} N, above its breaking tension 20 N" in line
    assert held_rope_lines(model, [0.0], 10.0) == ()
