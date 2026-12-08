"""Support spacing (INT-014): for each structural member supported at its root and at its end, the largest span
between consecutive supports L over the section depth in the bending plane h = 2 c_y, against `max_span_to_depth`.
Equal to the limit passes."""

from __future__ import annotations

import itertools

from pydantic import Field

from mechsim.integrity.rules.plugin import DesignRule, RuleInputs, RuleRow, section_depth
from mechsim.physics.neutral import StructuralMember
from mechsim.schema_base import StrictModel

QUANTITY = "span_to_depth"


class SupportSpacingParameters(StrictModel):
    max_span_to_depth: float = Field(
        default=20.0,
        gt=0.0,
        description="Largest span between supports over the section depth in the bending plane (dimensionless). "
        "Default 20, placeholder, not sourced.",
    )


def supported_both_ends(member: StructuralMember) -> bool:
    positions = [float(support.at) for support in member.supports]
    return min(positions) == 0.0 and max(positions) == float(member.section.length)


def largest_span(member: StructuralMember) -> float:
    positions = sorted(float(support.at) for support in member.supports)
    return max(after - before for before, after in itertools.pairwise(positions))


class SupportSpacing(DesignRule):
    name = "support_spacing"
    requirement = "INT-014"
    parameters = SupportSpacingParameters

    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]:
        if not isinstance(parameters, SupportSpacingParameters):
            raise TypeError("support_spacing takes SupportSpacingParameters")
        limit = parameters.max_span_to_depth
        rows: list[RuleRow] = []
        for member in inputs.members:
            if not supported_both_ends(member):
                continue
            span = largest_span(member)
            found = section_depth(member, self.name, inputs.symmetric)
            value = span / found.depth
            detail: list[tuple[str, float]] = [("span", span), ("depth", found.depth)]
            if found.other is not None:
                detail.append(("other_plane_ratio", span / found.other))
            rows.append(RuleRow(member.name, QUANTITY, value, limit, value > limit, tuple(detail), found.note))
        return tuple(rows)


RULE = SupportSpacing
