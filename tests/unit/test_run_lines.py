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
from dataclasses import replace
from fractions import Fraction
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest

from mechsim.builder.build import component_mass_lines, unused_value_lines
from mechsim.builder.run_damping import member_mass_lines, run_damping_lines, stated_ratios
from mechsim.integrity import tier1
from mechsim.integrity.table import window_note
from mechsim.library.registry import default_registry
from mechsim.physics.native import prepare, translate
from mechsim.physics.native.translate import (
    CONTACT_ACTIVATION_LIMIT,
    COUNTS_ASKED,
    GONE,
    KEPT_ALONE,
    KEPT_GOAL,
    LARGEST_ADVISED,
    Scheme,
    substeps_for,
    tier_lines,
)
from mechsim.physics.neutral import PhysicsModel
from mechsim.run_lines import (
    NOTES_PLAIN_KEY,
    PLAIN_KEY,
    WIDTH,
    Approximation,
    Plain,
    note_text,
    number_text,
    plain_json,
    report_lines,
    with_plain,
)
from mechsim.testing import core_driver, core_wiring
from mechsim.testing.core_driver import core_builder, held_rope_lines
from mechsim.testing.foreign_lines import KINDS, known, own_lines
from mechsim.testing.runner import case_files, rate_refusal, rational_lcm
from mechsim.testing.runner import prepare as prepare_case
from mechsim.testing.schema import DESIGNS_ROOT
from tests.invariant.test_tiers_additive import _registry_with, lower_and_higher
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
    # A name without a number takes the one another line gives it, whichever comes first (the body that bends).
    without, given = _line("a", names=[("bar", "")]), _line("b", names=[("bar", "3 mm")])
    for order in ((without, given), (given, without)):
        (joined,) = report_lines(order)
        assert joined.text == "Flexible body 'bar' (3 mm): it bends."
        assert joined.details == tuple(str(line) for line in order)
    (both,) = report_lines([given, _line("c", names=[("bar", "4 mm")])])
    assert both.text == "Flexible bodies 'bar' (3 mm), 'bar' (4 mm): it bends."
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


def _lines_without(module: ModuleType, functions: Sequence[ast.FunctionDef]) -> list[str]:
    """Where a function that makes approximation lines (its name ends in `_line` or `_lines`, or it fills `report`)
    returns or appends one that is no `Approximation`."""
    found: list[str] = []
    for function in functions:
        fills = any(argument.arg == "report" for argument in function.args.args) or function.name == "translate"
        makes = function.name.endswith(("_line", "_lines"))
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


# ===== Notes of the report ===============================================


@pytest.mark.req("SCO-013", "REC-012")
def test_a_note_is_printed_in_its_plain_text_and_stored_as_its_detail() -> None:
    note = Approximation("static start (ENG-054): 9 solves", Plain("It is at rest."))
    assert [note_text(item) for item in (note, "a note without a plain text")] == [
        "It is at rest.",
        "a note without a plain text",
    ]
    stored = core_driver._notes_entry((note, "a note without a plain text"))
    assert json.loads(stored["notes"]) == [str(note), "a note without a plain text"]
    assert stored[NOTES_PLAIN_KEY] == plain_json([note, "a note without a plain text"])
    read = with_plain(json.loads(stored["notes"]), stored[NOTES_PLAIN_KEY])
    assert [note_text(item) for item in read] == ["It is at rest.", "a note without a plain text"]
    # An archive whose notes have no plain text keeps the bytes it had, and one without notes too.
    assert core_driver._notes_entry(("a note without a plain text",)) == {"notes": '["a note without a plain text"]'}
    assert core_driver._notes_entry(()) == {}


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
    # A line of this program's own whose wording changed is a detail alone too, printed and counted as that.
    for line in (known(note), *own_lines([note])):
        assert not isinstance(line, Approximation)
        assert report_lines([line])[0].plain is False
        with pytest.raises(AssertionError):
            assert_plain(line)


@pytest.mark.req("SCO-013")
def test_the_plain_texts_of_lines_made_elsewhere_carry_their_numbers() -> None:
    """One line per kind from its own maker (`builder.build`, `builder.run_damping`, `integrity.table`, the signal
    layer's sources), so that a word changed there is seen here."""
    design = prepare_case(case_files(ROOT / "test_cases" / "gantry")[0]).design
    registry = default_registry()
    built = core_builder(design)
    assert built.physics is not None
    kinds = {item.name: translate.transmission_kind(item) for item in built.physics.transmissions}
    (masses,) = component_mass_lines(design, registry)
    damping = member_mass_lines(built.physics)
    damping += run_damping_lines(built.physics, built.physics, None, stated_ratios(built, registry))
    _, _, host, _, everything = next(lower_and_higher(registry.component_type("belt_pulley")))
    (unused,) = unused_value_lines(host, _registry_with(everything))
    layer = [f"signals: {note}" for note in _notes_of_the_signal_layer()]
    weighed = [line for line in damping if "': weighs " in line]
    flexible = [line for line in damping if line.startswith("flexible body") and line not in weighed]
    assert len(weighed) == len(built.physics.lumped_members)
    turned = [line for line in damping if line.startswith("transmission")]
    assert len(flexible) > 0
    assert len(turned) > 0
    samples = [masses, unused, window_note(0.002), weighed[0], flexible[0], turned[0], *layer]
    hit: set[int] = set()
    printed: list[str] = []
    for detail in samples:
        line = known(detail, kinds)
        assert line == detail
        assert_plain(line)
        assert isinstance(line, Approximation)
        printed.append(line.plain.printed())
        hit |= {index for index, (pattern, _) in enumerate(KINDS) if pattern.match(detail) is not None}
    assert hit == set(range(len(KINDS)))
    total = re.search(r"carries: ([\d.]+) kg in (\d+) components", masses)
    assert total is not None
    assert f"own masses, {float(total.group(1)):.3g} kg in {total.group(2)} of them" in printed[0]
    named = re.match(r"part '([^']+)'", unused)
    assert named is not None
    assert re.match(rf"Part '{named.group(1)}' \((\w+, )*stiffness(, \w+)*\): the file gives ", printed[1]) is not None
    assert printed[2].startswith("Strength, bending and loads are judged from 0.002 s on; ")
    here = re.search(r"realised in this run (\S+) ", turned[0])
    assert here is not None
    assert printed[3].startswith("Flexible body 'rail_x' (0.7545 kg: 0.3708 and 0.3837): in brackets the weight: ")
    assert printed[5].startswith("Belt '")
    assert f", {float(here.group(1)):.2g}): in brackets the damping ratio you stated" in printed[5]
    many = ", ".join(f"value_number_{n} (tier 'fine')" for n in range(9))
    listed = known(unused.split("not used: ")[0] + f"not used: {many}")
    assert isinstance(listed, Approximation)
    assert listed.plain.printed().startswith(f"Part '{named.group(1)}' (value_number_0 and 8 more): ")


# ===== The adapter's lines, and what they advise =========================


def _designs() -> list[str]:
    return sorted(path.parent.name for path in DESIGNS_ROOT.glob("*/design.yaml"))


def _physics(name: str) -> PhysicsModel:
    model = core_builder(prepare_case(case_files(ROOT / "test_cases" / name)[0]).design).physics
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
    """The line of a belt's mode at x = omega h: with the substeps it advises, or says it would take, the same model's
    line is flagged no more and states an amplitude kept of `KEPT_GOAL` or above, with one fewer it does not (as far as
    the detail's three digits tell). The scheme decides both alone (PHY-031, PHY-039), so x goes from well followed to
    beyond every step advised."""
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

    # The belt of 1e5 N/m on the 2 kg carriage; the line states the same to three digits.
    omega = math.sqrt(1e5 / 2.0)
    first, _ = mode(1, 1e-3)
    assert _x(first) == pytest.approx(omega * 1e-3, rel=5e-3)
    # Above the most advised, `substeps` of the case's own are judged as they stand, and more are not advised.
    wanted = {"advised", "followed", "beyond"}
    if substeps > LARGEST_ADVISED:
        wanted = {"followed", "beyond"}
    if not scheme.tier:
        # What the tier follows it leaves above `KEPT_ALONE` (PHY-039).
        wanted.add("ended by the step")
    for x in (0.001, 0.01, 0.1, 0.3, 0.5, 2.0, 20.0, 500.0):
        step = x * substeps / omega
        line, kept = mode(substeps, step)
        assert_plain(line)
        printed = line.plain.printed()
        needed = substeps_for(x, scheme, substeps)
        if needed == substeps:
            # The belt states no damping: no "Nothing to do", but what would end the ringing (F1), and up to
            # `KEPT_ALONE` the run that leaves it nearly all, for a motor that has little to spare.
            assert "unresolved" not in line
            assert kept >= KEPT_GOAL
            assert "Nothing to do" not in printed
            alone = substeps_for(x, scheme, substeps, KEPT_ALONE)
            if alone == substeps:
                assert kept >= KEPT_ALONE
                assert "State that if you know it: `damping_ratio`." in printed
                seen.add("followed")
                continue
            seen.add("ended by the step")
            if alone > LARGEST_ADVISED:
                assert printed.endswith("a swing. State `damping_ratio` if you know it.")
                continue
            assert printed.endswith(f"State `damping_ratio`, or run again with `physics: {{substeps: {alone}}}`.")
            assert mode(alone, step)[1] >= KEPT_ALONE
            assert mode(alone - 1, step)[1] <= KEPT_ALONE
            continue
        finer, finer_kept = mode(needed, step)
        assert "unresolved" not in finer
        assert finer_kept >= KEPT_GOAL
        coarser, coarser_kept = mode(needed - 1, step)
        assert "unresolved" in coarser or coarser_kept <= KEPT_GOAL
        if needed <= LARGEST_ADVISED:
            assert line.plain.substeps == needed
            assert f"un again with `physics: {{substeps: {needed}}}`" in printed
            seen.add("advised")
        else:
            # No line advises more: it says about how many it would take, two digits, never too few.
            assert "un again" not in printed
            assert needed <= line.plain.substeps <= 1.1 * needed
            assert f"that takes about {line.plain.substeps} `substeps`" in printed
            assert ("dies at once" in printed) == (kept < GONE)
            seen.add("beyond")
    assert seen == wanted


@pytest.mark.req("SCO-013", "PHY-031")
def test_nothing_to_do_is_said_of_a_followed_mode_only_where_the_part_has_damping_of_its_own() -> None:
    """The review's F1: on the turntable the line of the undamped gear said "Nothing to do" at the count it advised, and
    the case failed at finer steps; with a damping ratio of 0.02 it passes at 1 to 280 substeps."""
    model = _driven_model(_belt(1.0), (1.0, 0.0, 0.0))
    data = model.model_dump(mode="json")
    data["transmissions"][0]["damping"] = "20 N*s/m"
    printed: list[str] = []
    for each in (model, PhysicsModel.model_validate(data)):
        (line,) = [item for item in prepare.prepare_model(each, step=1e-5).report if item.startswith("transmission '")]
        assert_plain(line)
        printed.append(line.plain.printed())
    assert "no damping is stated for the part. State that if you know it: `damping_ratio`." in printed[0]
    assert "Nothing to do" not in printed[0]
    assert "besides what the part's own damping takes. Nothing to do for the ringing." in printed[1]
    (coarser,) = [i for i in prepare.prepare_model(model, step=1e-4).report if i.startswith("transmission '")]
    assert_plain(coarser)
    assert "(93 %): no damping is stated, so only this time step ends the ringing, " in coarser.plain.printed()
    assert coarser.plain.printed().endswith(" State `damping_ratio`, or run again with `physics: {substeps: 7}`.")
    shaft = [body.name for body in model.bodies].index("motor")
    followed = [(shaft, math.pi * 0.01)]
    (beside,) = translate.driven_mode_lines(model, followed)
    assert_plain(beside)
    belt = model.transmissions[0].name
    assert beside.plain.printed().endswith(f"What to do about the ringing says the line on '{belt}'.")
    model = PhysicsModel.model_validate(data)
    (damped,) = translate.driven_mode_lines(model, followed)
    (undamped,) = translate.driven_mode_lines(model, followed, undamped=("motor_joint",))
    assert_plain(damped)
    assert_plain(undamped)
    assert beside == damped == undamped
    assert damped.plain.printed().startswith("Motor shaft 'motor_joint' (97 %): ")
    assert damped.plain.printed().endswith("Nothing to do for the ringing.")
    assert undamped.plain.printed().endswith("State `viscous_damping`, or run again with `physics: {substeps: 4}`.")
    (early,) = translate.driven_mode_lines(model, [(shaft, math.pi * 0.7)])
    assert_plain(early)
    assert "peak torque reads low, after a blow high" in early.plain.printed()
    (beyond,) = translate.driven_mode_lines(model, [(shaft, math.pi * 5.0)], substeps=50)
    assert_plain(beyond)


@pytest.mark.req("SCO-013")
def test_a_share_below_the_whole_is_never_printed_as_the_whole() -> None:
    shares = [1.0, 0.999999, 0.9999, 0.99754, 0.995, 0.9949, 0.4299, 0.0951, 0.0526, 0.00099]
    assert [translate.share_text(share) for share in shares] == [
        "100 %",
        "over 99.99 %",
        "99.99 %",
        "99.75 %",
        "99.5 %",
        "99 %",
        "43 %",
        "9.5 %",
        "5.3 %",
        "under 0.1 %",
    ]


@pytest.mark.req("SCO-013", "SIG-033", "PHY-034")
def test_a_steppers_line_asks_for_the_physics_step_it_can_be_judged_at() -> None:
    built = core_builder(prepare_case(case_files(ROOT / "test_cases" / "arm")[0]).design)
    longest = Fraction("0.0002")
    assert float(longest) == core_wiring.MOTOR_STEP
    for step in (longest, longest / 2):
        assert core_wiring.stepper_step_lines(built, step) == ()
    for static_start, end in ((False, "."), (True, "; if `static_start` fails, do as the error says.")):
        for step, asked in ((Fraction(1, 1000), "0.2"), (Fraction("0.000202"), "0.101"), (Fraction(1, 400), "0.15625")):
            lines = core_wiring.stepper_step_lines(built, step, static_start)
            assert [line.plain.subjects for line in lines] == [(("shoulder_motor", ""),), (("elbow_motor", ""),)]
            for line in lines:
                assert_plain(line)
                assert f"once per physics step of {float(step):.6g} s" in line
            (joined,) = report_lines(lines)
            assert joined.text == (
                "Motors 'shoulder_motor', 'elbow_motor': lost steps and `torque_margin` can be wrong at this time "
                f"step. Judge both with `rates: {{physics_step: {asked} ms}}`, not more `substeps`{end}"
            )


@pytest.mark.req("SCO-013", "SIG-033")
@pytest.mark.parametrize(
    ("tick", "step", "asked"),
    [
        ("1000", "1", "0.2"),
        ("2000", "0.5", "0.125"),
        ("400", "2.5", "0.15625"),
        ("400", "0.5", "0.125"),
        ("5000", "0.2", "0.2"),
        ("50", "20", "0.2"),
        (None, "0.333333333333", "0.111111111111"),
        ("3200", "0.3125", "0.15625"),
    ],
)
def test_the_step_asked_for_is_one_that_the_run_takes(tick: str | None, step: str, asked: str) -> None:
    """By hand: the fewest parts of the run's step, itself a whole part of the tick, that are 0.2 ms at most and end in
    a finite number of digits: 0.5 ms in 4, for a third of it does not; 2.5 ms in 16, for 13 to 15 do not."""
    seconds = Fraction(step) / 1000
    assert core_wiring.motor_step(seconds) == asked
    parts = seconds / (Fraction(asked) / 1000)
    assert parts.denominator == 1
    assert Fraction(asked) <= Fraction("0.2")
    if tick is not None:
        rate, control = 1000 / Fraction(asked), Fraction(tick)
        assert rate_refusal(rate, control, rational_lcm(rate, control)) is None


@pytest.mark.req("SCO-013", "SIG-033")
def test_beside_a_steppers_line_no_line_advises_substeps() -> None:
    """More engine steps under one drive can lose steps that the machine keeps, so every advice of a number gives way;
    what a line says, its subject, its detail and the other lines stay."""
    names = ("Flexible body", "tube")
    lines = [
        translate.driven_mode_lines(_driven_model(None, (1.0, 0.0, 0.0)), [(0, math.pi * 0.9)], None, 1)[0],
        Approximation(
            "ends", translate.advised("a head.", "Take 7.", "Most.", "Finest.", 7, *names[:1], ((names[1], ""),))
        ),
        Approximation("other", Plain("Nothing to do.", "Joint", (("slide", ""),))),
        "a plain string",
    ]
    told = translate.motor_step_first(lines)
    assert [str(line) for line in told] == [str(line) for line in lines]
    assert told[2:] == tuple(lines[2:])
    first, second = told[:2]
    assert isinstance(first, Approximation)
    assert isinstance(second, Approximation)
    assert_plain(first)
    assert first.plain.subjects == lines[0].plain.subjects
    assert first.plain.text.endswith(f" {translate.MOTOR_FIRST}")
    assert second.plain.printed() == f"Flexible body 'tube': a head. {translate.MOTOR_FIRST}"
    for line in (first, second):
        assert "substeps" not in line.plain.printed()


@pytest.mark.req("SCO-013", "PHY-039")
def test_the_joints_of_motors_without_damping_are_known() -> None:
    built = core_builder(prepare_case(case_files(ROOT / "test_cases" / "arm")[0]).design)
    assert built.physics is not None
    assert core_wiring.undamped_motors(built) == frozenset()
    assert core_wiring.undamped_motors(None) == frozenset()
    still = [
        item.model_copy(update={"parameters": {**item.parameters, "viscous_damping": 0.0}})
        for item in built.wiring.instances
        if "viscous_damping" in item.parameters
    ]
    wiring = built.wiring.model_copy(update={"instances": tuple(still)})
    joints = {item.shaft_joint for item in built.physics.transmissions}
    assert core_wiring.undamped_motors(built.model_copy(update={"wiring": wiring})) == joints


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


# ===== Numbers the engine takes (brief M9-P1) ============================


def _up_to(most: int) -> Callable[[int], bool]:
    return lambda count: count <= most


def _advising_lines(substeps: int) -> list[Approximation]:
    """Every kind of line that says to raise `substeps`, in a run at `substeps`, and the ringing lines from well
    followed to far beyond what is advised."""
    lines: list[Approximation] = []
    kinds = ((translate.FLEXIBLE, "ringing"), ("Gear", "ringing"), ("Motor shaft", "drive"), ("Rope", "swing"))
    for kind, motion in kinds:
        for scheme in (Scheme(), TIER):
            for x in (0.1, 0.4, 0.5, 1.0, 2.0, 3.2, 20.0, 500.0):
                plain = translate.mode_plain(kind, "a_part", x, scheme, substeps, motion)
                lines.append(Approximation(f"{kind} {motion} {scheme} {x}", plain))
    belt = _driven_model(_belt(0.95), (0.0, 1.0, 0.0))
    lines += translate.contact_activation_lines(belt, (2e-3, 1e5, [(0, 0.4, 0.4)]), substeps)
    lines += tier_lines(("generalized_alpha", 0.5, 1000, 0, 0, 220.0, 350.0, 1e-3, 0.6, True), substeps)
    lines += translate.efficiency_damping_lines(belt, [(0, 0.1, 0.2)], substeps)
    hung = _physics("rope_spring")
    assert len(hung.ropes) > 0
    for values in ((12, 0.25, 0.004, 0.5, 0.2, 0, 0.0), (0, 0.0, 0.3, 0.5, 0.2, 7, 0.0)):
        lines += translate.rope_lines(hung, (1000, 1e-3, 0.1, [values] * len(hung.ropes)), substeps)
    lines += prepare.prepare_model(hung, step=5e-3 * substeps, substeps=substeps).report
    return [line for line in lines if isinstance(line.plain, translate.Advice)]


@pytest.mark.req("SCO-013", "ENG-052", "PHY-035")
@pytest.mark.parametrize("substeps", [1, 10, 100])
def test_a_number_the_engine_does_not_take_is_never_advised(substeps: int) -> None:
    lines = _advising_lines(substeps)
    for kind in ("snatch omega_s h", "taut segments settled", "is too long for how fast", "bias without a Jacobian"):
        assert any(kind in line for line in lines), kind
    for kind in ("efficiency loss taken", "contact: first-order activation", "native adapter: own engine"):
        assert any(kind in line for line in lines) or (kind.startswith("native") and substeps > 20), kind
    assert all(line.plain.wants > substeps for line in lines)
    assert all(line.plain.substeps in (0, line.plain.wants) for line in lines)
    # Taken: not a letter changes.
    most_wanted = max(line.plain.wants for line in lines)
    kept = translate.within_reach(lines, substeps, _up_to(most_wanted))
    assert [line.plain for line in kept if isinstance(line, Approximation)] == [line.plain for line in lines]
    for line in lines:
        wanted = line.plain.wants
        assert "sure to run" not in line.plain.printed()
        for largest in {substeps, wanted - 1, max(substeps - 1, 1)}:
            (told,) = translate.within_reach([line], substeps, _up_to(largest))
            assert told == line
            assert_plain(told)
            printed = told.plain.printed()
            # Above 100 no number is asked for its own sake, so none is said to be sure.
            sure = min(largest, COUNTS_ASKED)
            assert {int(number) for number in re.findall(r"substeps: (\d+)", printed)} <= {sure}, printed
            assert str(wanted) not in re.findall(r"\d+", printed.partition("): ")[2]), printed
            if largest >= substeps >= sure:
                assert "un again" not in printed
                assert "ore `substeps` can end the run" in printed
            else:
                ways = (
                    "un again with `physics: {{substeps: {}}}`, the most that is sure to run",
                    ": {} `substeps` surely run, more may not; ",
                )
                ways += ("he most that is sure to run is `physics: {{substeps: {}}}`",)
                assert any(way.format(sure) in printed for way in ways), printed
        (refused,) = translate.within_reach([line], substeps, _up_to(0))
        assert_plain(refused)
        assert "Not even `substeps: 1` runs: " in refused.plain.printed()


@pytest.mark.req("SCO-013", "ENG-052")
def test_only_the_lines_out_of_reach_change_and_keep_their_place() -> None:
    model = _driven_model(_belt(1.0), (1.0, 0.0, 0.0))
    report = prepare.prepare_model(model, step=1e-3).report
    lines = ("a line of a component's own", *report, _line("detail", "take {substeps}.", substeps=70))
    told = translate.within_reach(lines, 1, _up_to(5))
    assert [str(line) for line in told] == [str(line) for line in lines]
    changed = [line for line, other in zip(lines, told, strict=True) if _said(line) != _said(other)]
    wanting = [line for line in report if isinstance(line.plain, translate.Advice) and line.plain.wants > 5]
    assert changed == wanting
    assert len(wanting) == 1
    # The time step's line asks for five times the run's number, which is taken here.
    assert any("or to 5 if none does" in _said(line) for line in told)


def _said(line: str) -> str:
    if isinstance(line, Approximation):
        return line.plain.printed()
    return line


# What the engine takes of the jib arm on its wire (ACC-056), as milestone 9's second reader found it.
ISLANDS = {*range(1, 15), 16, *range(19, 83), *range(84, 94)}


@pytest.mark.req("SCO-013", "ENG-052", "PHY-035")
def test_a_number_that_is_taken_stays_whatever_another_line_wants() -> None:
    """One refused number, the shaft's 460, took the tube's 28, which runs, down to 14: each line is asked for alone.
    A refused one names the count up to which every number is taken and never one beyond a gap."""

    def takes(count: int) -> bool:
        return count in ISLANDS

    def told(substeps: int, wants: Sequence[int], asks: Callable[[int], bool] = takes) -> list[str]:
        lines = [
            Approximation(f"line {count}", translate.advised("It is so.", "As it was.", "M {substeps}", "F", count))
            for count in wants
        ]
        lines = [Approximation(line, replace(line.plain, none="N")) for line in lines]
        return [_said(line).removeprefix("It is so. ") for line in translate.within_reach(lines, substeps, asks)]

    kept = "As it was."
    assert told(1, (28, 460, 15, 16, 9, 83, 93)) == [kept, "M 14", "M 14", kept, kept, "M 14", kept]
    # At the sure count, and in a run beyond it that the engine took, a refused number has nowhere surer to go.
    assert told(14, (28, 460)) == [kept, "F"]
    assert told(28, (56, 460)) == [kept, "F"]
    # The run's own number refused: back to the sure count. Not even 1 taken: the error says what to do, unless this run
    # stands on a number that is taken.
    assert told(15, (460,)) == ["M 14"]
    assert told(5, (30,), lambda count: count == 7) == ["N"]
    assert told(7, (30,), lambda count: count == 7) == ["F"]


@pytest.mark.req("ENG-052", "PHY-035")
def test_the_sure_count_is_that_up_to_which_every_number_was_asked_and_taken() -> None:
    """The engine's check is not monotone (`test_carried_stability.cpp`), so what is taken beyond a refusal is left, and
    past `COUNTS_ASKED` nothing is said to be sure."""
    asked: list[int] = []

    def takes(count: int) -> bool:
        asked.append(count)
        return count in ISLANDS

    assert translate.sure_substeps(takes) == 14
    assert asked == list(range(1, 16))
    assert translate.sure_substeps(_up_to(0)) == 0
    for most in (1, 99, 100, 101, 5999):
        assert translate.sure_substeps(_up_to(most)) == min(most, COUNTS_ASKED)


@pytest.mark.req("PHY-035", "ENG-052")
def test_the_report_and_the_error_ask_about_the_same_counts() -> None:
    """Each count up to it is asked one by one, by the report in Python and by the refusal in the adapter."""
    source = (ROOT / "core" / "physics" / "native" / "src" / "native_adapter.cpp").read_text(encoding="utf-8")
    assert re.findall(r"constexpr int counts_asked = (\d+);", source) == [str(COUNTS_ASKED)]


@pytest.mark.req("PHY-035", "PHY-031")
@pytest.mark.parametrize("name", ["gantry", "arm"])
def test_the_document_is_the_same_machine_at_every_number_of_substeps(name: str) -> None:
    """What the engine answers for another number, asked at the start of this run, is what that run would meet."""
    model = _physics(name)
    one, seven = (json.loads(prepare.prepare_model(model, step=1e-3, substeps=n).model_json) for n in (1, 7))
    assert seven.pop("substeps") == 7
    assert one == seven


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
    assert "(2 mm): this play, in brackets, changes nothing" in printed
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
    assert line.plain.printed().startswith("Payload 'load' (0.00025 mm): a very stiff spring holds the payload to ")


@pytest.mark.req("SCO-013", "PHY-036")
def test_a_rope_held_whole_says_what_it_bears() -> None:
    from mechsim.testing.core_driver import _rope_snap_gate

    model = _physics("rope_pendulum")
    (rope,) = model.ropes
    limit = float(rope.breaking_tension or 0.0)
    (line,) = held_rope_lines(model, [2.0 * limit], 0.01)
    assert_plain(line)
    said = f"reached {number_text(2.0 * limit)} N, more than the {number_text(limit)} N the rope bears"
    assert said in line.plain.printed()
    assert [number_text(value) for value in (17123.4, 98.0665, 0.00012344, 0.0)] == ["17120", "98.07", "0.0001234", "0"]
    (off,) = _rope_snap_gate(model, None)[1]
    assert_plain(off)


@pytest.mark.req("SCO-013")
def test_the_spec_names_the_archives_keys() -> None:
    spec = (ROOT / "docs" / "spec" / "rec.md").read_text(encoding="utf-8")
    assert f"`{PLAIN_KEY}`" in spec
    assert f"`{NOTES_PLAIN_KEY}`" in spec
