"""The shared strict base for data-file models and the loaders' error formatter (L4, invariant 3)."""

from __future__ import annotations

import pytest
from pydantic import Field, ValidationError, create_model, field_validator

from mechsim.design import schema as design_schema
from mechsim.integrity.config import IntegrityConfig
from mechsim.library.schema import CatalogFile
from mechsim.schema_base import StrictModel, format_errors
from mechsim.testing.schema import Case, SuiteFile


class Leaf(StrictModel):
    value: int


class Node(StrictModel):
    name: str
    leaf: Leaf
    items: list[Leaf] = Field(default_factory=list)


class Other(StrictModel):
    label: str


class Choice(StrictModel):
    pick: Leaf | Other


class Checked(StrictModel):
    count: int

    @field_validator("count")
    @classmethod
    def _positive(cls, count: int) -> int:
        if count <= 0:
            raise ValueError("count must be positive\ncount must be positive\nsee the spec")
        return count


def _error(data: object) -> ValidationError:
    with pytest.raises(ValidationError) as caught:
        Node.model_validate(data)
    return caught.value


@pytest.mark.req("INV-003")
def test_unknown_key_rejected() -> None:
    error = _error({"name": "a", "leaf": {"value": 1}, "extra": 2})
    assert [item["type"] for item in error.errors()] == ["extra_forbidden"]


@pytest.mark.req("INV-003")
def test_unknown_nested_key_rejected() -> None:
    error = _error({"name": "a", "leaf": {"value": 1, "unit": "m"}})
    assert [item["loc"] for item in error.errors()] == [("leaf", "unit")]


def test_configuration_flags() -> None:
    assert StrictModel.model_config.get("extra") == "forbid"
    assert StrictModel.model_config.get("strict") is True
    assert Leaf.model_config.get("extra") == "forbid"


def test_strict_rejects_coercion() -> None:
    error = _error({"name": "a", "leaf": {"value": "1"}})
    assert [item["type"] for item in error.errors()] == ["int_type"]


def test_valid_data_accepted() -> None:
    node = Node.model_validate({"name": "a", "leaf": {"value": 1}, "items": [{"value": 2}]})
    assert node.leaf.value == 1
    assert node.items[0].value == 2


def test_format_one_error() -> None:
    error = _error({"name": "a", "leaf": {"value": 1}, "extra": 2})
    assert format_errors(error) == ["extra: no such field; here: items, leaf, name"]


def test_format_several_errors() -> None:
    error = _error({"name": 3, "leaf": {"value": "x"}, "items": [{"value": 1}, {"value": 2, "bad": 0}]})
    assert format_errors(error) == [
        "name: Input should be a valid string",
        "leaf.value: Input should be a valid integer",
        "items.1.bad: no such field; here: value",
    ]


class Empty(StrictModel):
    pass


class Ends(StrictModel):
    start: str = Field(alias="from")
    empty: Empty | None = None


Wide = create_model("Wide", __base__=StrictModel, **{f"field_{index:02d}": (int, 0) for index in range(15)})


@pytest.mark.req("INV-003")
def test_a_field_that_does_not_exist_is_told_with_those_that_do() -> None:
    """By the names the file writes; the other errors of the same data stand beside it, word for word; a model without
    a field says so; the copies of an error keep a text that looks like a template."""
    with pytest.raises(ValidationError) as caught:
        Ends.model_validate({"frm": "a", "start": "b", "empty": {"any": 1}})
    assert format_errors(caught.value) == [
        "from: Field required",
        "empty.any: no such field; there is none here",
        "frm: no such field; here: empty, from",
        "start: no such field; here: empty, from",
    ]

    class Braces(Leaf):
        @field_validator("value")
        @classmethod
        def _refused(cls, value: int) -> int:
            raise ValueError(f"write {{value: {value}}}")

    with pytest.raises(ValidationError) as caught:
        Braces.model_validate({"value": 3, "other": 1})
    assert format_errors(caught.value) == ["value: write {value: 3}", "other: no such field; here: value"]


@pytest.mark.req("INV-003")
def test_a_long_list_of_fields_is_cut_to_the_most_alike_and_says_so() -> None:
    with pytest.raises(ValidationError) as caught:
        Wide.model_validate({"feld_14": 1})
    (line,) = format_errors(caught.value)
    head, _, rest = line.partition("the most alike first: ")
    assert head == "feld_14: no such field; here, "
    names, _, more = rest.partition(" and ")
    assert (names.split(", ")[0], len(names.split(", ")), more) == ("field_14", 12, "3 more")


@pytest.mark.req("INV-003", "FAC-010")
@pytest.mark.parametrize(
    ("model", "data", "line"),
    [
        (
            Case,
            {"physics": {"step": "1 ms"}},
            "physics.step: no such field; here: adapter, integrator, rho_inf, static_start, substeps",
        ),
        (
            CatalogFile,
            {"types": [], "parts": [{"name": "a", "colour": "red"}]},
            "parts.0.colour: no such field; here: description, frame_device, load_factor_table, name, placeholders, "
            "serial_device, source, tier, torque_speed_curve, type, values",
        ),
        (
            IntegrityConfig,
            {"checks": [{"check": "rating", "severety": "warn"}]},
            "checks.0.rating.severety: no such field; here: check, parameters, severity, tier",
        ),
        (
            SuiteFile,
            {"suite": "x"},
            "suite: no such field; here: baseline, cases, design, name, note, sweeps, variations",
        ),
    ],
)
def test_the_models_of_files_name_their_fields(model: type[StrictModel], data: dict[str, object], line: str) -> None:
    with pytest.raises(ValidationError) as caught:
        model.model_validate(data)
    assert line in format_errors(caught.value)


def test_format_top_level_error_has_no_location() -> None:
    error = _error([1])
    assert format_errors(error) == ["Input should be a valid dictionary or instance of Node"]


def test_format_splits_lines_drops_prefix_and_deduplicates() -> None:
    with pytest.raises(ValidationError) as caught:
        Checked.model_validate({"count": 0})
    assert format_errors(caught.value) == ["count: count must be positive", "count: see the spec"]


def test_format_drops_union_branch_names() -> None:
    with pytest.raises(ValidationError) as caught:
        Choice.model_validate({"pick": {"value": 1, "label": "a"}})
    assert format_errors(caught.value) == [
        "pick.label: no such field; here: value",
        "pick.value: no such field; here: label",
    ]


def test_design_aliases_are_public_names() -> None:
    assert design_schema._Strict is StrictModel
    assert design_schema._format_errors is format_errors
