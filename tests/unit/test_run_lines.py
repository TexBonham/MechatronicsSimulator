"""An approximation line's two texts (SCO-013, brief M9-L2): the detail for who knows the simulator, the plain one for
who built a machine; how the report puts them, what the archive keeps, and that no line comes without a plain text."""

from __future__ import annotations

import ast
import copy
import json
import math
import pickle
import re
import typing
from collections.abc import Callable, Iterator, Sequence
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest

from mechsim.integrity import tier1
from mechsim.integrity.table import window_note
from mechsim.physics.native import prepare, translate
from mechsim.physics.native.translate import (
    CONTACT_ACTIVATION_LIMIT,
    GONE,
    KEPT_GOAL,
    LARGEST_ADVISED,
    Scheme,
    substeps_for,
    tier_lines,
)
from mechsim.physics.neutral import PhysicsModel
from mechsim.run_lines import (
    PLAIN_KEY,
    WIDTH,
    Approximation,
    Plain,
    number_text,
    plain_json,
    report_lines,
    with_plain,
)
from mechsim.testing import core_driver, core_wiring
from mechsim.testing.core_driver import core_builder, held_rope_lines
from mechsim.testing.foreign_lines import KINDS, known, own_lines
from mechsim.testing.runner import prepare as prepare_case
from mechsim.testing.schema import DESIGNS_ROOT
from tests.unit.run_lines_support import assert_plain
from tests.unit.test_native_run_lines import _belt, _driven_model, _slider

ROOT = Path(__file__).resolve().parents[2]
TIER = Scheme("generalized_alpha", 0.5)


def _line(detail: str, text: str = "it bends.", names: Sequence[tuple[str, str]] = (), **more: Any) -> Approximation:
    return Approximation(detail, Plain(text, "Flexible body", tuple(names), **more))


# ===== The two texts =====================================================


@pytest.mark.req("SCO-013")
def test_a_line_is_its_detail_with_the_plain_text_beside_it_and_neither_changes() -> None:
    line = _line("lumped member 'bar': x = 1", names=[("bar", "3 mm")])
    assert line == "lumped member 'bar': x = 1"
    assert line.startswith("lumped member")
    assert json.dumps([line]) == json.dumps(["lumped member 'bar': x = 1"])
    assert line.plain.printed() == "Flexible body 'bar' (3 mm): it bends."
    with pytest.raises(AttributeError):
        line.plain = Plain("other")  # type: ignore[misc]
    with pytest.raises(AttributeError):
        line.plain.text = "other"  # type: ignore[misc]
    for copied in (copy.deepcopy(line), copy.copy(line), pickle.loads(pickle.dumps(line))):
        assert (copied, copied.plain) == (line, line.plain)


@pytest.mark.req("SCO-013")
def test_alike_lines_are_printed_as_one_that_names_their_subjects_in_the_order_of_the_first() -> None:
    lines = [
        _line("a", "always so.", [("x", "")], always=True),
        _line("b", "take {substeps}.", [("one", "43 %")], substeps=9),
        _line("c", "other."),
        _line("d", "take {substeps}.", [("two", "19 %"), ("three", "")], substeps=17),
        _line("e", "take {substeps}.", [("two", "19 %")], substeps=3),
        "a line without a plain text",
        _line("f", "always so.", [("y", "")], always=True),
        Approximation("g", Plain("take {substeps}.", "Belt", (("one", "43 %"),), 2)),
    ]
    printed = report_lines(lines)
    assert [line.text for line in printed] == [
        "Flexible bodies 'one' (43 %), 'two' (19 %), 'three': take 17.",
        "other.",
        "a line without a plain text",
        "Belt 'one' (43 %): take 2.",
        "Flexible bodies 'x', 'y': always so.",
    ]
    assert [line.details for line in printed] == [("b", "d", "e"), ("c",), (lines[5],), ("g",), ("a", "f")]
    assert [line.always for line in printed] == [False, False, False, False, True]
    assert [line.plain for line in printed] == [True, True, False, True, True]
    assert report_lines([]) == ()


@pytest.mark.req("SCO-013")
def test_lines_without_a_plain_text_are_never_joined_and_a_long_join_goes_on_in_a_new_line() -> None:
    assert [line.text for line in report_lines(["same", "same"])] == ["same", "same"]
    names = [f"a_long_name_of_a_part_{n}" for n in range(20)]
    lines = [_line(f"detail {name}", "it bends.", [(name, "")]) for name in names]
    printed = report_lines(lines)
    assert len(printed) > 1
    assert all(len(line.text) <= WIDTH for line in printed)
    assert [detail for line in printed for detail in line.details] == [str(line) for line in lines]
    for name in names:
        assert sum(f"'{name}'" in line.text for line in printed) == 1
    # A name too long for any line stands alone rather than get lost.
    endless = "n" * (WIDTH + 1)
    assert report_lines([_line("d", names=[(endless, "")])])[0].text == f"Flexible body '{endless}': it bends."


@pytest.mark.req("SCO-013", "REC-012")
def test_an_archive_keeps_the_plain_texts_beside_the_details_and_an_older_one_reads_as_its_details() -> None:
    lines = (
        _line("a", "take {substeps}.", [("one", "43 %"), ("two", "")], substeps=9),
        "a line without a plain text",
        _line("c", always=True),
    )
    details = json.loads(json.dumps(list(lines)))
    read = with_plain(details, plain_json(lines))
    assert read == lines
    assert [getattr(line, "plain", None) for line in read] == [lines[0].plain, None, lines[2].plain]
    assert report_lines(read) == report_lines(lines)
    old = with_plain(details, None)
    assert old == lines
    assert not any(isinstance(line, Approximation) for line in old)
    with pytest.raises(ValueError, match="longer"):
        with_plain(details[:2], plain_json(lines))
    assert PLAIN_KEY == "approximations_plain"


# ===== No line without a plain text ======================================


def _returns_plain(function: Callable[..., Any]) -> bool:
    hint = typing.get_type_hints(function)["return"]
    return hint is Approximation or Approximation in _within(hint)


def _within(hint: Any) -> Iterator[Any]:
    for part in typing.get_args(hint):
        yield part
        yield from _within(part)


def _functions(module: ModuleType) -> list[ast.FunctionDef]:
    tree = ast.parse(Path(str(module.__file__)).read_text(encoding="utf-8"))
    return [node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)]


def _is_plain_call(node: ast.expr, module: ModuleType) -> bool:
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)):
        return False
    if node.func.id == "Approximation":
        return True
    named = getattr(module, node.func.id, None)
    return callable(named) and _returns_plain(named)


# Notes of the report, which are no approximation lines.
NOTES = {"static_start_lines"}


def _lines_without(module: ModuleType, functions: Sequence[ast.FunctionDef]) -> list[str]:
    """Where a function that makes approximation lines (its name ends in `_line` or `_lines`, or it fills `report`)
    returns or appends one that is no `Approximation`."""
    found: list[str] = []
    for function in functions:
        fills = any(argument.arg == "report" for argument in function.args.args) or function.name == "translate"
        makes = function.name.endswith(("_line", "_lines")) and function.name not in NOTES
        if makes and function.name != "_creep_line" and not _returns_plain(getattr(module, function.name)):
            found.append(f"{function.name}: annotated as plain strings")
        if not (fills or makes):
            continue
        for node in ast.walk(function):
            if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "append"):
                continue
            if not (isinstance(node.func.value, ast.Name) and node.func.value.id in ("report", "lines")):
                continue
            if not _is_plain_call(node.args[0], module):
                found.append(f"{function.name}, line {node.lineno}")
    return found


@pytest.mark.req("SCO-013")
@pytest.mark.parametrize("module", [translate, tier1])
def test_every_line_the_adapter_and_the_integrity_party_make_has_a_plain_text(module: ModuleType) -> None:
    assert _lines_without(module, _functions(module)) == []


@pytest.mark.req("SCO-013")
def test_a_line_added_without_a_plain_text_is_found() -> None:
    source = (
        "def rope_turn_lines(values) -> tuple[str, ...]:\n    lines = []\n    lines.append('rope turned')\n"
        "    return tuple(lines)\n"
        "def _rope(report):\n    report.append(f'rope')\n    report.append(Approximation('rope', PLAIN))\n"
    )
    module = ModuleType("added")
    exec(compile(source, "added", "exec"), module.__dict__)
    functions = [node for node in ast.parse(source).body if isinstance(node, ast.FunctionDef)]
    assert _lines_without(module, functions) == [
        "rope_turn_lines: annotated as plain strings",
        "rope_turn_lines, line 3",
        "_rope, line 6",
    ]


@pytest.mark.req("SCO-013")
def test_every_line_the_driver_adds_to_the_run_comes_from_a_maker_of_plain_texts() -> None:
    assert _returns_plain(core_wiring.tier_approximations)
    assert Approximation in _within(typing.get_type_hints(prepare.NativeArtifacts)["report"])
    assert Approximation in _within(typing.get_type_hints(tier1.Tier1Setup)["approximations"])
    fields = {"self.approximations", "prepared_native.report", "tier1.approximations"}
    seen: list[str] = []
    for function in _functions(core_driver):
        made: dict[str, ast.expr] = {}
        for node in ast.walk(function):
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    for name in ast.walk(target):
                        if isinstance(name, ast.Name):
                            made.setdefault(name.id, node.value)
        for node in ast.walk(function):
            if not isinstance(node, ast.Assign) or ast.unparse(node.targets[0]) != "self.approximations":
                continue
            assert isinstance(node.value, ast.Tuple), ast.unparse(node)
            for element in node.value.elts:
                part = element
                if isinstance(part, ast.Starred):
                    part = part.value
                text = ast.unparse(part)
                if isinstance(part, ast.Name):
                    part = made[part.id]
                assert text in fields or _is_plain_call(part, core_driver), f"line {node.lineno}: {text}"
                seen.append(text)
    assert len(seen) - seen.count("self.approximations") >= 14


# ===== Lines that come as text alone =====================================

LITERAL = re.compile(r'"((?:[^"\\]|\\.)*)"')


def _notes_of_the_signal_layer() -> list[str]:
    """The text of every note the signal layer's C++ sources raise, "7" where a value stands."""
    notes: list[str] = []
    for path in sorted((ROOT / "core").rglob("*.cpp")):
        if "tests" in path.relative_to(ROOT).parts:
            continue
        source = path.read_text(encoding="utf-8")
        for call in re.finditer(r"(?<![\w:])(?:note|start_notes_\.push_back)\(", source):
            depth, end = 1, call.end()
            quoted = False
            while depth > 0:
                char = source[end]
                if char == '"' and source[end - 1] != "\\":
                    quoted = not quoted
                elif not quoted:
                    depth += {"(": 1, ")": -1}.get(char, 0)
                end += 1
            argument = source[call.end() : end - 1]
            if LITERAL.search(argument) is None:
                continue
            pieces = [piece.strip() for piece in re.split(r'("(?:[^"\\]|\\.)*")', argument)]
            text = ""
            for piece in pieces:
                if piece.startswith('"'):
                    text += piece[1:-1]
                elif piece.strip("+ \n") != "":
                    text += "7"
            notes.append(text)
    return notes


@pytest.mark.req("SCO-013")
def test_every_note_of_the_signal_layer_has_a_plain_text() -> None:
    notes = _notes_of_the_signal_layer()
    # A new note is a new entry of `foreign_lines.KINDS`; a source this reads otherwise than it did is seen here too.
    assert len(notes) == 3, notes
    for note in notes:
        assert_plain(known(f"signals: {note}"))
        assert_plain(known(note))


@pytest.mark.req("SCO-013")
def test_a_note_of_a_kind_nobody_knows_is_printed_as_it_is() -> None:
    note = "own_sensor: reads one tick late"
    assert known(note) == note
    assert not isinstance(known(note), Approximation)
    (line,) = own_lines([note])
    assert line.plain.printed() == note
    with pytest.raises(AssertionError):
        assert_plain(line)


@pytest.mark.req("SCO-013")
def test_the_plain_texts_of_lines_made_elsewhere_carry_their_numbers() -> None:
    """One sample per kind, its detail as its maker writes it (`builder.build`, `builder.run_damping`,
    `integrity.table`, the signal layer), which the runs below print."""
    kinds = {"drive_belt": "Belt"}
    samples = {
        "part 'p' is at tier 'rigid'; its values above that tier are not used: stiffness (tier 'compliant'), "
        "backlash (tier 'compliant')": "Part 'p' (stiffness, backlash): ",
        "component masses are in no body's mass, which states all it carries: 1.25 kg in 2 components (BLD-047): "
        "m 1 kg, d 0.25 kg, s an open value, not in the sum": "The components' own masses, 1.25 kg in 2 of them, ",
        window_note(0.002): "Strength, bending and loads are judged from 0.002 s on; ",
        "transmission 'drive_belt': damping ratio stated 0.02 on the driven subtree's build-time mass; zeta = D / (2 "
        "sqrt(k m)) realised at build time 0.02 (m = 1.2 kg) and realised in this run 0.0168034 (m = 1.7 kg: "
        "tree-carried); D = 13.1453 N s/m (BLD-041, PHY-037, ruling 80)": "Belt 'drive_belt' (0.02, 0.017): ",
        "flexible body 'bar': damping ratio stated not found in the build at the unloaded first mode; zeta = c omega_c "
        "/ (2 k) realised at build time 0.01 (carried mass 0 kg) and realised in this run 0.01 (carried mass 0 kg: "
        "x); omega_c": "Flexible body 'bar' (not found in the build, 0.01): ",
        "cell: load cell 'cell' saturated at its overload limit 98.066500 N (first at layer step 12); the output is "
        "held at the limit, not modelled beyond it": "Load cell 'cell' (98.07 N): ",
        "signals: amp (some_class): the settling after power-up or a gain or channel change (4 conversions) is not "
        "modelled; conversions arrive at the new selection from the first": "Component 'amp': it reads right at once, "
        "where the first 4 readings ",
        "signals: serial devices latch their registers and execute transactions at the controller's 500 Hz ticks, "
        "coarser than the signal layer's step (round 7 ruling 9)": "Parts on a serial bus answer only as often as the "
        "controller runs, 500 times a second.",
    }
    hit: set[int] = set()
    for detail, start in samples.items():
        line = known(detail, kinds)
        assert line == detail
        assert_plain(line)
        assert isinstance(line, Approximation)
        assert line.plain.printed().startswith(start), line.plain.printed()
        hit |= {index for index, (pattern, _) in enumerate(KINDS) if pattern.match(detail) is not None}
    assert hit == set(range(len(KINDS)))
    many = ", ".join(f"value_number_{n} (tier 'fine')" for n in range(9))
    (listed,) = own_lines([f"part 'p' is at tier 'coarse'; its values above that tier are not used: {many}"])
    assert listed.plain.printed().startswith("Part 'p' (value_number_0 and 8 more): ")


# ===== The adapter's lines, and what they advise =========================


def _designs() -> list[str]:
    return sorted(path.parent.name for path in DESIGNS_ROOT.glob("*/design.yaml"))


def _physics(name: str) -> PhysicsModel:
    case = min(path for path in (ROOT / "test_cases" / name).glob("[A-Z]*.yaml"))
    model = core_builder(prepare_case(case).design).physics
    assert model is not None
    return model


@pytest.mark.req("SCO-013", "PHY-031", "PHY-039")
@pytest.mark.parametrize("integrator", ["backward_euler", "generalized_alpha"])
@pytest.mark.parametrize("name", _designs())
def test_the_adapters_lines_on_every_shipped_design_are_plain_and_none_is_dropped(name: str, integrator: str) -> None:
    report = prepare.prepare_model(_physics(name), step=1e-3, integrator=integrator).report
    for line in report:
        assert_plain(line)
    printed = report_lines(report)
    assert sorted(detail for line in printed for detail in line.details) == sorted(str(line) for line in report)
    assert all(len(line.text) <= WIDTH for line in printed)


def _x(detail: str) -> float:
    found = re.search(r"x = omega h = ([^:, ]+)", detail)
    assert found is not None
    return float(found.group(1))


@pytest.mark.req("SCO-013", "PHY-031", "PHY-039")
@pytest.mark.parametrize("substeps", [1, 3, 120])
@pytest.mark.parametrize("scheme", [Scheme(), TIER])
def test_the_substeps_a_ringing_line_advises_are_enough_and_no_fewer_are(scheme: Scheme, substeps: int) -> None:
    """The line of a belt's mode at x = omega h: with the substeps it advises the same model's line is flagged no more
    and states an amplitude kept of `KEPT_GOAL` or above, with one fewer it does not. The scheme decides both alone
    (PHY-031, PHY-039), so x goes from well followed to beyond every step advised."""
    model = _driven_model(_belt(1.0), (1.0, 0.0, 0.0))
    seen: set[str] = set()

    def mode(count: int, step: float) -> tuple[Approximation, float]:
        artifacts = prepare.prepare_model(
            model, step=step, substeps=count, integrator=scheme.integrator, rho_inf=scheme.rho_inf
        )
        (line,) = [item for item in artifacts.report if item.startswith("transmission '") and "compliant" in item]
        kept = re.search(r"amplitude kept per period ([^,]+),", line)
        assert kept is not None
        return line, float(kept.group(1))

    first, _ = mode(1, 1e-3)
    omega = _x(first) / 1e-3
    # Above the most advised, `substeps` of the case's own are judged as they stand, and more are not advised.
    wanted = {"advised", "followed", "beyond"}
    if substeps > LARGEST_ADVISED:
        wanted = {"followed", "beyond"}
    for x in (0.01, 0.1, 0.3, 0.5, 2.0, 20.0, 500.0):
        step = x * substeps / omega
        line, kept = mode(substeps, step)
        assert_plain(line)
        printed = line.plain.printed()
        advised = line.plain.substeps
        if advised > 0:
            assert advised > substeps
            assert f"`physics: {{substeps: {advised}}}`" in printed
            finer, finer_kept = mode(advised, step)
            assert "unresolved" not in finer
            assert finer_kept >= KEPT_GOAL
            assert finer.plain.substeps == 0
            coarser, coarser_kept = mode(advised - 1, step)
            assert "unresolved" in coarser or coarser_kept < KEPT_GOAL
            seen.add("advised")
        elif "is fine enough" in printed:
            assert "unresolved" not in line
            assert kept >= KEPT_GOAL
            seen.add("followed")
        else:
            assert f"more than {LARGEST_ADVISED} `substeps`" in printed
            assert substeps_for(x, scheme, substeps) is None
            assert ("dies at once" in printed) == (kept < GONE)
            seen.add("beyond")
    assert seen == wanted


@pytest.mark.req("SCO-013", "PHY-039")
def test_what_the_finer_method_lets_ring_slowly_is_said_as_that() -> None:
    """On the tier the frequency ratio falls below 0.99 first (x above 0.286), the amplitude at 0.458 (PHY-039 (1)): at
    x 0.4 a line speaks of the pace, not of a swing that dies."""
    (line,) = translate.driven_mode_lines(_driven_model(None, (1.0, 0.0, 0.0)), [(0, math.pi * 0.4)], TIER, 1)
    kept, pace = translate.tier_mode(0.4, 0.5)
    assert kept > 0.99 > pace
    assert "unresolved" in line
    assert f"({100.0 * pace:.0f} %): ringing is slower than the real one" in line.plain.printed()
    assert_plain(line)


@pytest.mark.req("SCO-013", "PHY-039")
def test_the_substeps_the_other_lines_advise_take_their_reason_away() -> None:
    """A blow's share goes as h^2 (PHY-039 (6)) and a bias mode's loss as h^3 (PHY-039 (3)), so at the advised count
    each is within its own limit and no line is left."""
    model = _driven_model(None, (1.0, 0.0, 0.0))
    stiffness, mass = 1e5, 0.4
    for substeps in (1, 2):
        h = 2e-3 / substeps
        (line,) = translate.contact_activation_lines(model, (h, stiffness, [(0, mass, mass)]), substeps)
        assert_plain(line)
        advised = line.plain.substeps
        finer = (2e-3 / advised, stiffness, [(0, mass, mass)])
        assert translate.contact_activation_lines(model, finer, advised) == []
        coarser = stiffness * (2e-3 / (advised - 1)) ** 2 / mass
        assert coarser > CONTACT_ACTIVATION_LIMIT

        def values(count: int) -> tuple[str, float, int, int, int, float, float, float, float, bool]:
            return ("generalized_alpha", 0.5, 1000, 0, 0, 220.0, 350.0, 1e-3 / count, 0.6, True)

        lines = tier_lines(values(substeps), substeps)
        assert len(lines) == 2
        for item in lines:
            assert_plain(item)
        assert tier_lines(values(max(item.plain.substeps for item in lines))) == ()
        assert len(tier_lines(values(max(item.plain.substeps for item in lines) - 1))) == 1
    # A loss of no energy has no share to state.
    (unbounded,) = translate.efficiency_damping_lines(_driven_model(_belt(0.95), (0.0, 1.0, 0.0)), [(0, 0.1, 0.0)])
    assert_plain(unbounded)
    assert "Belt 'belt' (without a bound): " in unbounded.plain.printed()
    (switched,) = tier_lines(("generalized_alpha", 0.5, 1000, 5, 0, 0.0, 0.0, 1e-3, 0.6, True))
    assert_plain(switched)
    assert "In 0.5 % of the time steps" in switched.plain.printed()


@pytest.mark.req("SCO-013", "ENG-015", "ENG-053")
def test_play_friction_and_stops_are_said_in_the_readers_units() -> None:
    slide = _slider("part", (1.0, 0.0, 0.0))
    slide["joint"] |= {"linear": [{"backlash": "2 mm", "friction": "5 N", "lower": "0 m", "upper": "1 m"}]}
    data = _driven_model(None, (1.0, 0.0, 0.0)).model_dump(mode="json")
    model = PhysicsModel.model_validate({**data, "bodies": [*data["bodies"], slide]})
    report = prepare.prepare_model(model, step=1e-3).report
    for line in report:
        assert_plain(line)
    printed = " ".join(line.plain.printed() for line in report)
    assert "(2 mm): its play, in brackets, changes nothing" in printed
    assert "creep, by at most 0.1 mm each second" in printed
    assert "a joint stops dead" in printed


@pytest.mark.req("SCO-013")
def test_a_payload_that_a_run_can_drop_is_said_to_hang_on_a_spring() -> None:
    """The weld's static sag g / w^2 at w = 2 pi 1000 Hz (ruling 23): 9.81 / (2000 pi)^2 = 2.48e-7 m = 0.00025 mm."""
    data = _driven_model(None, (1.0, 0.0, 0.0)).model_dump(mode="json")
    place = _slider("load", (1.0, 0.0, 0.0))["joint"]["position"]
    load = {**_slider("load", (1.0, 0.0, 0.0)), "joint": {"name": "load_free", "type": "free", "position": place}}
    model = PhysicsModel.model_validate({**data, "bodies": [*data["bodies"], load]})
    report = prepare.prepare_model(model, step=1e-3, payloads={"load": "carriage"}).report
    (line,) = [line for line in report if line.startswith("payload 'load'")]
    assert_plain(line)
    assert line.plain.printed().startswith("Payload 'load' (0.00025 mm): a very stiff spring holds it to the machine")


@pytest.mark.req("SCO-013", "PHY-036")
def test_a_rope_held_whole_says_what_it_bears() -> None:
    from mechsim.testing.core_driver import _rope_snap_gate

    model = _physics("rope_pendulum")
    (rope,) = model.ropes
    limit = float(rope.breaking_tension or 0.0)
    (line,) = held_rope_lines(model, [2.0 * limit], 0.01)
    assert_plain(line)
    assert (
        f"reached {number_text(2.0 * limit)} N, more than the {number_text(limit)} N it bears" in line.plain.printed()
    )
    assert [number_text(value) for value in (17123.4, 98.0665, 0.00012344, 0.0)] == ["17120", "98.07", "0.0001234", "0"]
    (off,) = _rope_snap_gate(model, None)[1]
    assert_plain(off)


@pytest.mark.req("SCO-013")
def test_the_spec_names_the_archives_key() -> None:
    assert f"`{PLAIN_KEY}`" in (ROOT / "docs" / "spec" / "rec.md").read_text(encoding="utf-8")
