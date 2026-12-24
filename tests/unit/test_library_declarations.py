"""What a component type says it senses, acts on and transmits (LIB-008, DES-043; brief M8-U2): the three declarations
as a catalog file states them, what the built-in or the transmission form under a type asks of them, and that the
design's checks and the builder go by them and never by the type's name. Every type here is a user's, named `mine`, made
of a shipped one's data with one thing changed."""

from __future__ import annotations

import copy
import json
import math
from collections.abc import Callable
from pathlib import Path
from typing import Any, get_args

import jsonschema
import pytest
from pydantic import ValidationError

from mechsim.builder import BuildError, build
from mechsim.builder.preflight import design_problems
from mechsim.design.schema import Design, DesignError, design_materials, load_design, shipped_materials
from mechsim.library.registry import BUILT_INS, FORMS, Registry, RegistryError, default_registry
from mechsim.library.schema import DECLARING_CATEGORY, SCHEMA_PATH, CatalogError, TransmissionForm
from mechsim.physics.neutral import DRIVEN_JOINT_TYPES, GearPair, LeadScrew, PhysicsModel
from mechsim.testing.schema import ROOT
from tests.reference.gear_support import LINK_IC, SHAFT_IZZ, G, geared_design, physics_samples
from tests.unit.test_library_user_copies import _load
from tests.unit.test_library_user_parts import on_built_in, without_parameter, write

Data = dict[str, Any]
SWITCH = {"targets": ["joint"], "required": ["position", "actuate_above"]}


def mine(shipped: str, **declared: Any) -> tuple[Data, Data]:
    """The shipped type's data and a part under a user's names, these declarations in place of its own; None takes one
    out of the file."""
    kind, part = on_built_in(shipped)
    for name, value in declared.items():
        kind.pop(name, None)
        if value is not None:
            kind[name] = value
    return kind, part


def loaded(folder: Path, kind: Data, part: Data) -> Registry:
    """The shipped catalog with the pair's file joined to it, as `load_registry` joins a user's folder."""
    return default_registry().joined([write(folder / "mine.yaml", [kind], [part])])


def refused(folder: Path, kind: Data, part: Data) -> str:
    with pytest.raises((RegistryError, CatalogError)) as raised:
        loaded(folder, kind, part)
    assert str(folder / "mine.yaml") in str(raised.value)
    return str(raised.value)


# ===== In a catalog file ====================================================


SHIPPED: dict[str, Data] = {
    "belt_pulley": {"transmission": "belt_pulley"},
    "brake": {"acts_on": "joint"},
    "gear_pair": {"transmission": "gear_pair"},
    "incremental_encoder": {"senses": (["joint"], [], ["reversed"])},
    "lead_screw": {"transmission": "lead_screw"},
    "limit_switch": {"senses": (["joint"], ["position", "actuate_above"], [])},
    "linear_encoder": {"senses": (["joint"], [], ["reversed"])},
    "load_cell": {"senses": (["joint", "payload", "joint_reaction"], [], [])},
    "rotary_limit_switch": {"senses": (["joint"], ["position", "actuate_above"], [])},
    "serial_imu": {"senses": (["body"], [], [])},
}


@pytest.mark.req("LIB-008", "DES-043")
def test_the_shipped_types_declare_what_the_tables_by_name_held() -> None:
    """The tables brief M8-U2 took out of the design schema and the builder, by hand; every other type declares
    nothing."""
    found: dict[str, Data] = {}
    for name in default_registry().type_names():
        kind = default_registry().component_type(name)
        given: Data = {field: getattr(kind, field) for field in DECLARING_CATEGORY if getattr(kind, field) is not None}
        if kind.senses is not None:
            given["senses"] = (kind.senses.targets, kind.senses.required, kind.senses.optional)
        if len(given) > 0:
            found[name] = given
    assert found == SHIPPED


@pytest.mark.req("LIB-008", "DES-043")
def test_a_sensor_type_without_a_declaration_senses_a_joint_and_takes_no_field(tmp_path: Path) -> None:
    """A user's file of before the declarations still loads and is read as it was."""
    for place, absent in enumerate((None, "null")):
        kind, part = mine("incremental_encoder", senses=None)
        if absent is not None:
            kind["senses"] = None
        found = loaded(tmp_path / str(place), kind, part).component_type("mine")
        assert found.senses is None
        assert (found.sensing().targets, found.sensing().fields()) == (["joint"], ())


REFUSED: list[tuple[str, str, Data, tuple[str, ...]]] = [
    (
        "senses on an actuator",
        "stepper_behavioral",
        {"senses": {"targets": ["joint"]}},
        ("declares 'senses', which only a type of category 'sensor' does; its category is 'actuator'",),
    ),
    (
        "acts_on on an actuator",
        "stepper_behavioral",
        {"acts_on": "joint"},
        ("declares 'acts_on', which only a type of category 'safety' does; its category is 'actuator'",),
    ),
    ("acts_on on a sensor", "limit_switch", {"acts_on": "joint"}, ("'acts_on'", "category is 'sensor'")),
    ("a form on a supply", "power_supply", {"transmission": "gear_pair"}, ("'transmission'", "category is 'power'")),
    ("an unknown target", "load_cell", {"senses": {"targets": ["speed"]}}, ("senses: targets.0", "'joint_reaction'")),
    (
        "an unknown field",
        "limit_switch",
        {"senses": {**SWITCH, "optional": ["speed"]}},
        ("senses: optional.0", "'actuate_above'"),
    ),
    ("an unknown form", "gear_pair", {"transmission": "chain"}, ("transmission: ", "'lead_screw' or 'gear_pair'")),
    ("an unknown thing held", "brake", {"acts_on": "body"}, ("acts_on: ", "'joint'")),
    ("a flag for the thing held", "brake", {"acts_on": True}, ("acts_on: ", "'joint'")),
    (
        "a field twice in a list",
        "incremental_encoder",
        {"senses": {"targets": ["joint"], "optional": ["reversed", "reversed"]}},
        ("senses: duplicate field 'reversed'",),
    ),
    (
        "a field required and optional",
        "limit_switch",
        {"senses": {**SWITCH, "optional": ["position"]}},
        ("senses: duplicate field 'position'",),
    ),
    (
        "a target twice",
        "load_cell",
        {"senses": {"targets": ["payload", "payload"]}},
        ("senses: duplicate target 'payload'",),
    ),
    ("no target in the list", "load_cell", {"senses": {"targets": []}}, ("senses: targets", "at least 1 item")),
    ("no targets", "load_cell", {"senses": {"optional": []}}, ("senses: targets: Field required",)),
    ("a target that is no list", "load_cell", {"senses": {"targets": "joint"}}, ("senses: targets", "valid list")),
    (
        "an unknown key",
        "load_cell",
        {"senses": {"targets": ["joint"], "fields": []}},
        ("senses: fields: no such",),
    ),
    (
        "a position along no joint",
        "load_cell",
        {"senses": {"targets": ["payload", "body"], "required": ["position"]}},
        ("senses: field 'position' is a place along a joint, and 'joint' is not among the targets",),
    ),
]


@pytest.mark.req("LIB-008", "DES-043")
@pytest.mark.parametrize(("shipped", "declared", "said"), [case[1:] for case in REFUSED], ids=[c[0] for c in REFUSED])
def test_a_declaration_that_says_nothing_a_run_can_use_is_refused_naming_the_type(
    tmp_path: Path, shipped: str, declared: Data, said: tuple[str, ...]
) -> None:
    text = refused(tmp_path, *mine(shipped, **declared))
    assert "type 'mine'" in text
    for words in said:
        assert words in text


@pytest.mark.req("LIB-008", "DES-043")
def test_the_json_schema_holds_the_words_and_the_shape_of_the_declarations() -> None:
    schema = jsonschema.Draft202012Validator(json.loads(SCHEMA_PATH.read_text(encoding="utf-8")))
    for shipped in SHIPPED:
        kind, part = mine(shipped)
        assert schema.is_valid({"types": [kind], "parts": [part]}), shipped
    in_words = {"an unknown target", "an unknown field", "an unknown form", "an unknown thing held", "an unknown key"}
    in_shape = {"a flag for the thing held", "no target in the list", "no targets", "a target that is no list"}
    held = {case[0] for case in REFUSED if not schema.is_valid({"types": [mine(case[1], **case[2])[0]], "parts": []})}
    assert held == in_words | in_shape


# ===== What a type is built on ==============================================


LACKS: list[tuple[str, str, Data, tuple[str, ...]]] = [
    (
        "a switch without a declaration",
        "limit_switch",
        {"senses": None},
        ("field 'position' among 'required' under 'senses'", "field 'actuate_above' among 'required' under 'senses'"),
    ),
    (
        "a switch with one field",
        "rotary_limit_switch",
        {"senses": {"targets": ["joint"], "required": ["position"]}},
        ("which needs field 'actuate_above' among 'required' under 'senses'",),
    ),
    (
        "a switch whose position may be left out",
        "limit_switch",
        {"senses": {"targets": ["joint"], "required": ["actuate_above"], "optional": ["position"]}},
        ("which needs field 'position' among 'required' under 'senses'",),
    ),
    (
        "a switch that counts backwards",
        "limit_switch",
        {"senses": {**SWITCH, "optional": ["reversed"]}},
        ("; the file states field 'reversed' under 'senses', which the built-in does not read: remove it",),
    ),
    (
        "an encoder of a body",
        "incremental_encoder",
        {"senses": {"targets": ["body"]}},
        (
            "which needs target 'joint' under 'senses'; the file states target 'body' under 'senses', which the "
            "built-in does not read: remove it",
        ),
    ),
    (
        "an encoder of a payload too",
        "linear_encoder",
        {"senses": {"targets": ["joint", "payload"]}},
        ("; the file states target 'payload' under 'senses', which the built-in does not read: remove it",),
    ),
    (
        "a load cell on a body",
        "load_cell",
        {"senses": {"targets": ["body"]}},
        ("which needs target 'joint' or 'payload' or 'joint_reaction' under 'senses'",),
    ),
    ("an IMU without a declaration", "serial_imu", {"senses": None}, ("which needs target 'body' under 'senses'",)),
    ("a brake that holds nothing", "brake", {"acts_on": None}, ("which needs 'acts_on: joint'",)),
    (
        "a watchdog that holds a joint",
        "watchdog",
        {"acts_on": "joint"},
        ("; the file states 'acts_on', which the built-in does not read: remove it",),
    ),
    (
        "a relay that holds a joint",
        "estop_relay",
        {"acts_on": "joint"},
        ("; the file states 'acts_on', which the built-in does not read: remove it",),
    ),
]


@pytest.mark.req("LIB-008", "DES-043")
@pytest.mark.parametrize(("shipped", "declared", "said"), [case[1:] for case in LACKS], ids=[c[0] for c in LACKS])
def test_a_type_whose_declarations_are_not_what_its_built_in_reads_is_refused(
    tmp_path: Path, shipped: str, declared: Data, said: tuple[str, ...]
) -> None:
    text = refused(tmp_path, *mine(shipped, **declared))
    built_in = default_registry().component_type(shipped).plugin.cpp
    assert f"type 'mine' names the C++ built-in {built_in!r}" in text
    assert "needs no" not in text
    for words in said:
        assert words in text


@pytest.mark.req("LIB-008", "DES-043")
def test_a_type_without_senses_is_told_of_no_target_it_never_wrote(tmp_path: Path) -> None:
    """The joint a sensor senses by default stands in no file, so there is nothing to remove."""
    text = refused(tmp_path, *mine("serial_imu", senses=None))
    assert "type 'mine' names the C++ built-in 'serial_imu', which needs target 'body' under 'senses'" in text
    assert "the file states" not in text
    assert "'joint'" not in text


ENOUGH: list[tuple[str, str, Data]] = [
    ("an encoder without a declaration", "incremental_encoder", {"senses": None}),
    ("an encoder without a direction", "linear_encoder", {"senses": {"targets": ["joint"]}}),
    (
        "an encoder that must say its direction",
        "incremental_encoder",
        {"senses": {"targets": ["joint"], "required": ["reversed"]}},
    ),
    ("a load cell without a declaration", "load_cell", {"senses": None}),
    ("a load cell of a payload alone", "load_cell", {"senses": {"targets": ["payload"]}}),
    ("a belt without a form", "belt_pulley", {"transmission": None}),
]


@pytest.mark.req("LIB-008", "DES-043")
@pytest.mark.parametrize(("shipped", "declared"), [case[1:] for case in ENOUGH], ids=[c[0] for c in ENOUGH])
def test_a_type_that_gives_its_built_in_all_it_reads_loads(tmp_path: Path, shipped: str, declared: Data) -> None:
    assert loaded(tmp_path, *mine(shipped, **declared)).has_type("mine")


@pytest.mark.req("LIB-008")
def test_the_forms_are_the_neutral_models_and_each_is_a_shipped_types() -> None:
    assert set(FORMS) == set(get_args(TransmissionForm)) == set(DRIVEN_JOINT_TYPES)
    kinds = [default_registry().component_type(name) for name in default_registry().type_names()]
    assert sorted(kind.transmission for kind in kinds if kind.transmission is not None) == sorted(FORMS)
    assert set(FORMS).isdisjoint(BUILT_INS)


@pytest.mark.req("LIB-008")
@pytest.mark.parametrize("form", sorted(FORMS))
def test_a_transmission_without_what_its_form_reads_is_refused(tmp_path: Path, form: TransmissionForm) -> None:
    """Each parameter given another dimension, and each left out: the optional one may be."""
    for name in FORMS[form].reads():
        kind, part = mine(form)
        (stated,) = [item for item in kind["parameters"] if item["name"] == name]
        stated.clear()
        stated.update(name=name, dimension="[mass]", default="0 kg")
        part["values"].pop(name, None)
        text = refused(tmp_path / f"{name}_of_another_kind", kind, part)
        if name != "slip":
            assert f"type 'mine' names the transmission form {form!r}, which needs parameter {name!r} as " in text
        assert "'mine'" in text
        kind, part = mine(form)
        without_parameter(kind, part, name)
        part["placeholders"] = []
        if name in FORMS[form].optional:
            assert loaded(tmp_path / name, kind, part).has_type("mine")
        else:
            assert f"transmission type 'mine' must carry parameter {name!r}" in refused(tmp_path / name, kind, part)


OTHERS = [
    *(("gear_pair", name) for name in (*sorted(BUILT_INS), "belt_pulley", "lead_screw")),
    ("lead_screw", "brake"),
    ("lead_screw", "gear_pair"),
    ("belt_pulley", "step_dir_driver"),
    ("belt_pulley", "lead_screw"),
]


@pytest.mark.req("LIB-008", "DES-058")
@pytest.mark.parametrize(("form", "named"), OTHERS)
def test_a_form_beside_the_name_of_another_model_is_refused(tmp_path: Path, form: str, named: str) -> None:
    """It ran as its form while `validate` asked for the pins of what `plugin.cpp` names: a brake's power for a
    screw."""
    text = refused(tmp_path, *mine(form, plugin={"cpp": named}))
    what = f"the C++ built-in {named!r}"
    if named in FORMS:
        what = f"another form, {named!r}"
    said = f"type 'mine' names the transmission form {form!r}; its 'plugin.cpp' names {what}: write {form!r} there"
    assert said in text


@pytest.mark.req("LIB-008", "DES-058")
@pytest.mark.parametrize("plugin", [{"cpp": "my_gearbox"}, {"python": "my.gears:Gear"}])
def test_a_plugin_nothing_knows_beside_a_form_changes_nothing(tmp_path: Path, plugin: Data) -> None:
    data = _on_a_link("mine", "mine_1", ("input", "output"), {})
    told: list[tuple[PhysicsModel, list[str]]] = []
    for place, named in (("own", {"cpp": "gear_pair"}), ("unknown", plugin)):
        registry = loaded(tmp_path / place, *mine("gear_pair", plugin=named))
        design = Design.model_validate(data, context={"registry": registry})
        told.append((model_of(data, registry), design_problems(design, registry)))
    assert told[0] == told[1]
    assert told[0][0].transmissions[0].type == "gear_pair"


@pytest.mark.req("LIB-008")
def test_a_gears_ratio_is_no_belts_and_a_belts_travel_no_gears(tmp_path: Path) -> None:
    text = refused(tmp_path / "gear", *mine("gear_pair", transmission="belt_pulley"))
    assert "names the transmission form 'belt_pulley', which needs parameter 'ratio' as [length] / [angle]" in text
    text = refused(tmp_path / "belt", *mine("belt_pulley", transmission="gear_pair"))
    assert "names the transmission form 'gear_pair', which needs parameter 'ratio' as dimensionless" in text


@pytest.mark.req("LIB-008", "LIB-006")
def test_a_part_below_the_tier_of_a_forms_ratio_is_refused_and_below_its_stiffness_by_the_build(tmp_path: Path) -> None:
    kind, part = mine("gear_pair")
    rigid, compliant = kind["tiers"]
    rigid["parameters"].remove("ratio")
    compliant["parameters"].append("ratio")
    part["tier"] = "rigid"
    text = refused(tmp_path / "ratio", kind, part)
    assert "part 'mine_1' is at tier 'rigid' of type 'mine', whose transmission form 'gear_pair' needs 'ratio'" in text
    kind, part = mine("gear_pair")
    part["tier"] = "rigid"
    registry = loaded(tmp_path / "stiffness", kind, part)
    with pytest.raises(BuildError, match=r"sets no stiffness, which the engine needs; choose a part at tier 'compl"):
        model_of(_on_a_link("mine", "mine_1", ("input", "output"), {}), registry)


@pytest.mark.req("LIB-008")
def test_every_form_reads_self_locking_as_a_flag(tmp_path: Path) -> None:
    for form in sorted(FORMS):
        kind, part = mine(form)
        (flag,) = [item for item in kind["parameters"] if item["name"] == "self_locking"]
        flag.clear()
        flag.update(name="self_locking", dimension="dimensionless", default="0")
        part["values"].pop("self_locking", None)
        assert "parameter 'self_locking' as flag" in refused(tmp_path / form, kind, part)


# ===== In a design ==========================================================


def design_errors(folder: Path, name: str, kind: Data, part: Data, edit: Callable[[Data], None]) -> str:
    """What loading the arm says with component `name` of the user's type and `edit` made to it; empty when it loads."""
    registry = loaded(folder / "catalog", kind, part)
    data = copy.deepcopy(_load(ROOT / "designs" / "arm" / "design.yaml"))
    (component,) = [item for item in data["components"] if item["name"] == name]
    component.update(type="mine", part="mine_1")
    component.pop("overrides", None)
    edit(component)
    path = folder / "arm" / "design.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(data), encoding="utf-8")
    try:
        load_design(path, registry)
    except DesignError as error:
        return str(error)
    return ""


def _senses(**fields: Any) -> Callable[[Data], None]:
    """Fields added to the component's `senses`, or taken out of it by None."""

    def edit(component: Data) -> None:
        for name, value in fields.items():
            component["senses"].pop(name, None)
            if value is not None:
                component["senses"][name] = value

    return edit


ENCODER, HOME, BRAKE = "elbow_encoder", "elbow_home", "elbow_brake"
DESIGNS: list[tuple[str, str, str, Data, Callable[[Data], None], str]] = [
    ("an encoder as shipped", ENCODER, "incremental_encoder", {}, _senses(reversed=True), ""),
    (
        "an encoder without a direction",
        ENCODER,
        "incremental_encoder",
        {"senses": {"targets": ["joint"]}},
        _senses(reversed=True),
        "senses.reversed: type 'mine' takes no reversed",
    ),
    (
        "an encoder that must give its direction",
        ENCODER,
        "incremental_encoder",
        {"senses": {"targets": ["joint"], "required": ["reversed"]}},
        _senses(reversed=None),
        "senses.reversed: required for type 'mine'",
    ),
    (
        "an encoder of a joint alone on a body",
        ENCODER,
        "incremental_encoder",
        {"senses": {"targets": ["joint"]}},
        _senses(joint=None, body="wrist"),
        "senses.body: type 'mine' takes no body",
    ),
    ("a switch as shipped", HOME, "rotary_limit_switch", {}, _senses(), ""),
    (
        "a switch counting backwards",
        HOME,
        "rotary_limit_switch",
        {},
        _senses(reversed=True),
        "senses.reversed: type 'mine' takes no reversed",
    ),
    (
        "a switch without its side",
        HOME,
        "rotary_limit_switch",
        {},
        _senses(actuate_above=None),
        "senses.actuate_above: required for type 'mine'",
    ),
    (
        "a switch at a length of a turning joint",
        HOME,
        "rotary_limit_switch",
        {},
        _senses(position="1 mm"),
        "takes an angle as its position, got a length",
    ),
    ("a brake as shipped", BRAKE, "brake", {}, lambda component: None, ""),
    (
        "a brake without its joint",
        BRAKE,
        "brake",
        {},
        lambda component: component.pop("acts_on"),
        "acts_on: mine instance 'elbow_brake' must name the joint it acts on",
    ),
    (
        "an encoder that holds a joint",
        ENCODER,
        "incremental_encoder",
        {},
        lambda component: component.update(acts_on={"joint": "elbow"}),
        "acts_on: only brake instances act on a joint",
    ),
]


@pytest.mark.req("DES-043", "LIB-008")
@pytest.mark.parametrize(
    ("name", "shipped", "declared", "edit", "said"), [case[1:] for case in DESIGNS], ids=[c[0] for c in DESIGNS]
)
def test_an_instance_is_held_to_what_its_type_declares(
    tmp_path: Path, name: str, shipped: str, declared: Data, edit: Callable[[Data], None], said: str
) -> None:
    text = design_errors(tmp_path, name, *mine(shipped, **declared), edit)
    assert (text == "") is (said == "")
    assert said in text


@pytest.mark.req("DES-043", "LIB-008")
def test_the_refusal_of_a_joint_held_lists_the_types_that_declare_it(tmp_path: Path) -> None:
    """With a user's brake in the catalog there are two; a relay and a watchdog, of the same category, hold none."""
    registry = loaded(tmp_path / "catalog", *mine("brake"))
    data = geared_design(1.0, 0.1, True, components=[_component("relay", "estop_relay", "estop_relay_24v_generic")])
    data["components"][1]["acts_on"] = {"joint": "swing"}
    with pytest.raises(ValueError, match="acts_on: only brake, mine instances act on a joint"):
        Design.model_validate(data, context={"registry": registry})


@pytest.mark.req("DES-043", "LIB-008")
@pytest.mark.parametrize(
    ("targets", "senses", "said"),
    [
        (["payload"], {"payload": "payload"}, ""),
        (["payload"], {"joint": "swing"}, "senses.joint: type 'mine' takes no joint"),
        (["payload"], {}, "senses: type 'mine' must name one of payload"),
        (["payload", "joint"], None, "senses: sensor instance 'cell' must name the payload or joint it senses"),
        (["payload", "joint"], {"payload": "p", "joint": "swing"}, "names joint, payload; exactly one is allowed"),
    ],
)
def test_a_load_cell_takes_the_targets_its_type_declares(
    tmp_path: Path, targets: list[str], senses: Data | None, said: str
) -> None:
    registry = loaded(tmp_path, *mine("load_cell", senses={"targets": targets}))
    cell = _component("cell", "mine", "mine_1")
    if senses is not None:
        cell["senses"] = senses
    data = geared_design(1.0, 0.1, True, components=[cell])
    if said == "":
        assert Design.model_validate(data, context={"registry": registry}).components[1].type == "mine"
        return
    with pytest.raises(ValidationError) as raised:
        Design.model_validate(data, context={"registry": registry})
    assert said in str(raised.value)


# ===== Motion of a form, by hand ============================================


def _component(name: str, kind: str, part: str) -> Data:
    return {"name": name, "type": kind, "part": part, "mechanical": []}


def _on_a_link(kind: str, part: str, mounts: tuple[str, str], overrides: Data, **design: Any) -> Data:
    """The shaft and the link of `gear_support`, a transmission of the user's between them, no other force than the
    link's weight."""
    link = _component("drive", kind, part)
    link["overrides"] = overrides
    link["mechanical"] = [{"mount": mounts[0], "joint": "shaft_spin"}, {"mount": mounts[1], "body": "link"}]
    return geared_design(1.0, 0.1, False, geared=False, components=[link], **design)


def model_of(data: Data, registry: Registry) -> PhysicsModel:
    design = Design.model_validate(data, context={"registry": registry})
    built = build(design, registry, shipped_materials())
    assert built.physics is not None
    return built.physics


STEPS, H = 100, 1e-3
# Each step adds the acceleration to the speed and the new speed to the place: h^2 (1 + 2 + ... + n).
FALLEN = H * H * STEPS * (STEPS + 1) / 2.0


@pytest.mark.req("LIB-008", "BLD-005")
@pytest.mark.parametrize("form", ["belt_pulley", "lead_screw"])
def test_a_type_called_a_gear_that_declares_a_travel_moves_a_length_per_angle(tmp_path: Path, form: str) -> None:
    """A type named `gear_pair_of_mine` with a belt's values, 40 mm a turn: r = 0.04 / (2 pi) m/rad. The link, m = 1 kg
    on a vertical slide, falls and turns the shaft I_s through it without loss: x = r theta, and
    a = -m g / (m + I_s / r^2) = -9.81 / 3.467 = -2.829 m/s^2."""
    kind, part = mine("belt_pulley", transmission=form, plugin={"cpp": form})
    kind["name"] = part["type"] = "gear_pair_of_mine"
    registry = loaded(tmp_path, kind, part)
    slide = {"link_joint": "prismatic", "link_axis": (0.0, 1.0, 0.0)}
    stiff = {"stiffness": "1e8 N/m", "efficiency": "1"}
    model = model_of(_on_a_link("gear_pair_of_mine", "mine_1", ("pulley_bore", "belt_clamp"), stiff, **slide), registry)
    assert model.transmissions[0].type == form
    if isinstance(model.transmissions[0], LeadScrew):
        assert model.transmissions[0].lead == pytest.approx(0.04, rel=1e-12)
    r = 0.04 / (2.0 * math.pi)
    turned, fallen = physics_samples(model, {}, STEPS, 1000)[-1]
    assert fallen == pytest.approx(r * turned, rel=1e-4)
    assert fallen == pytest.approx(-G / (1.0 + SHAFT_IZZ / r**2) * FALLEN, rel=1e-3)


@pytest.mark.req("LIB-008", "BLD-045")
def test_a_type_called_a_belt_that_declares_a_gear_moves_an_angle_per_angle(tmp_path: Path) -> None:
    """A type named `belt_pulley_of_mine` with a gear's values, N = 20: the shaft turns N times the link. The link,
    m = 1 kg at c = 0.1 m on a horizontal arm, I_o = 0.002 + m c^2 = 0.012 kg m^2, falls about its joint and turns the
    shaft without loss: alpha = -m g c / (I_o + N^2 I_s) = -0.981 / 0.052 = -18.87 rad/s^2 while the arm is near the
    horizontal: after 30 steps it is 0.009 rad below it, whose cosine is within 1e-4 of 1."""
    kind, part = mine("gear_pair")
    kind["name"] = part["type"] = "belt_pulley_of_mine"
    registry = loaded(tmp_path, kind, part)
    stiff = {"stiffness": "1e6 N*m/rad", "efficiency": "1"}
    model = model_of(_on_a_link("belt_pulley_of_mine", "mine_1", ("input", "output"), stiff), registry)
    assert isinstance(model.transmissions[0], GearPair)
    steps = 30
    turned, fallen = physics_samples(model, {}, steps, 1000)[-1]
    assert turned == pytest.approx(20.0 * fallen, rel=1e-3)
    expected = -G * 0.1 / (LINK_IC + 0.01 + 400.0 * SHAFT_IZZ) * H * H * steps * (steps + 1) / 2.0
    assert fallen == pytest.approx(expected, rel=2e-3)


@pytest.mark.req("BLD-005", "BLD-045", "LIB-024", "DES-058")
@pytest.mark.parametrize("own", [False, True], ids=["override", "part"])
@pytest.mark.parametrize(
    ("form", "said"),
    [
        ("belt_pulley", "a belt cannot be: the engine's self-locking row is the lead screw's (BLD-005)"),
        ("gear_pair", "a gear pair cannot be: the engine's self-locking row is the lead screw's (LIB-040, BLD-045)"),
        ("lead_screw", ""),
    ],
)
def test_only_a_screw_locks_itself_and_the_others_are_refused(
    tmp_path: Path, form: TransmissionForm, said: str, own: bool
) -> None:
    """A belt so marked ran as one that is not, in silence. `validate` and the build say the same, of a value the part
    gives and of one the design does."""
    kind, part = mine(form)
    overrides: Data = {"self_locking": True}
    if own:
        part["values"].update(overrides)
        overrides = {}
    registry = loaded(tmp_path, kind, part)
    mounts, place = ("pulley_bore", "belt_clamp"), {"link_joint": "prismatic", "link_axis": (0.0, 1.0, 0.0)}
    if form == "gear_pair":
        mounts, place = ("input", "output"), {}
    if form == "lead_screw":
        mounts = tuple(mount["name"] for mount in kind["mechanical"]["mounts"])
    data = _on_a_link("mine", "mine_1", mounts, overrides, **place)
    design = Design.model_validate(data, context={"registry": registry})
    told = [line for line in design_problems(design, registry) if "self-locking" in line]
    if said == "":
        (screw,) = model_of(data, registry).transmissions
        assert isinstance(screw, LeadScrew)
        assert screw.self_locking is True
        assert told == []
        return
    line = f"transmission 'drive': part 'mine_1' is self-locking, which {said}"
    with pytest.raises(BuildError) as raised:
        model_of(data, registry)
    assert raised.value.failures == [line]
    assert told == [line]


@pytest.mark.req("LIB-008", "BLD-005", "DES-058")
def test_a_transmission_that_names_no_form_is_refused_with_the_field_to_add(tmp_path: Path) -> None:
    """As a user's file of before the declarations, whatever its built-in is called; `validate` says the same."""
    registry = loaded(tmp_path, *mine("gear_pair", transmission=None))
    data = _on_a_link("mine", "mine_1", ("input", "output"), {})
    said = (
        "transmission 'drive': type 'mine' has no neutral transmission model: its catalog entry names none under "
        "'transmission' (belt_pulley, lead_screw, gear_pair)"
    )
    with pytest.raises(BuildError) as raised:
        model_of(data, registry)
    assert raised.value.failures == [said]
    design = Design.model_validate(data, context={"registry": registry})
    told = [line for line in design_problems(design, registry) if "'mine'" in line]
    assert len(told) == 1
    assert told[0].startswith("transmission 'drive': its type 'mine' has no 'transmission' in its catalog file")


# ===== Open values of a rope (BLD-025) ======================================


@pytest.mark.req("BLD-032", "BLD-025")
@pytest.mark.parametrize(
    ("place", "said"),
    [
        (("from", "point", 0), "ropes[0].from.point[0]"),
        (("to", "point", 2), "ropes[0].to.point[2]"),
        (("rest_length",), "ropes[0].rest_length"),
    ],
)
def test_an_open_value_of_a_rope_is_pending_as_every_other(
    tmp_path: Path, place: tuple[str | int, ...], said: str
) -> None:
    """It ended the build in a TypeError; the build now says which value is open and makes no model without it."""
    data = _load(ROOT / "designs" / "rope_pendulum" / "design.yaml")
    holder: Any = data["ropes"][0]
    for key in place[:-1]:
        holder = holder[key]
    holder[place[-1]] = "${left_open}"
    declared = {"name": "left_open", "dimension": "[length]", "owed_by": "a case", "note": "test"}
    data.update(status="draft", open_parameters=[*data.get("open_parameters", []), declared])
    path = tmp_path / "rope_pendulum" / "design.yaml"
    path.parent.mkdir()
    path.write_text(json.dumps(data), encoding="utf-8")
    design = load_design(path)
    built = build(design, default_registry(), design_materials(design))
    assert built.pending == (said,)
    assert built.physics is None
    assert design_problems(design, default_registry()) == []
