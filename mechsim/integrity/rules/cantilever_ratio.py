"""Cantilever ratio (INT-015): for each structural member with a free end, the overhang L beyond its last support (or
before its first) over the section depth in the bending plane h = 2 c_y, against `max_cantilever_to_depth`. Equal to
the limit passes."""

from __future__ import annotations

from pydantic import Field

from mechsim.integrity.rules.plugin import DesignRule, RuleInputs, RuleRow, section_depth
from mechsim.physics.neutral import StructuralMember
from mechsim.schema_base import StrictModel

QUANTITY = "cantilever_to_depth"


class CantileverRatioParameters(StrictModel):
    max_cantilever_to_depth: float = Field(
        default=8.0,
        gt=0.0,
        description="Largest free overhang over the section depth in the bending plane (dimensionless). Default 8, "
        "placeholder, not sourced.",
    )


def overhangs(member: StructuralMember) -> list[tuple[str, float]]:
    """(end, length) of each free end: the root side when no support sits at 0, the end side when none sits at L."""
    positions = [float(support.at) for support in member.supports]
    length = float(member.section.length)
    found: list[tuple[str, float]] = []
    if min(positions) > 0.0:
        found.append(("root", min(positions)))
    if max(positions) < length:
        found.append(("end", length - max(positions)))
    return found


class CantileverRatio(DesignRule):
    name = "cantilever_ratio"
    requirement = "INT-015"
    parameters = CantileverRatioParameters

    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]:
        if not isinstance(parameters, CantileverRatioParameters):
            raise TypeError("cantilever_ratio takes CantileverRatioParameters")
        limit = parameters.max_cantilever_to_depth
        rows: list[RuleRow] = []
        for member in inputs.members:
            free = overhangs(member)
            if len(free) == 0:
                continue
            found = section_depth(member, self.name, inputs.symmetric)
            for end, length in free:
                subject = member.name
                if len(free) > 1:
                    subject = f"{member.name} ({end})"
                value = length / found.depth
                detail: list[tuple[str, float]] = [("overhang", length), ("depth", found.depth)]
                if found.other is not None:
                    detail.append(("other_plane_ratio", length / found.other))
                rows.append(RuleRow(subject, QUANTITY, value, limit, value > limit, tuple(detail), found.note))
        return tuple(rows)


RULE = CantileverRatio
