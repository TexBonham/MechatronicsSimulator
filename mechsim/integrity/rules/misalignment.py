"""Misalignment binding (INT-017): for each declared guide pair (two prismatic joints, or two revolute shafts), the
angle between their axes in the world frame at the reference configuration, atan2(abs(a x b), abs(a . b)) (equal to
acos(abs(a . b)) and well conditioned near 0; antiparallel axes read 0), against `max_misalignment`; for a prismatic
pair with `travel` and `clearance`, the lateral run-out over the travel, travel tan(angle), against the clearance."""

from __future__ import annotations

import math

from pydantic import Field

from mechsim.builder import mass
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import (
    AngleQuantity,
    DesignRule,
    LengthQuantity,
    RuleInputs,
    RuleRow,
    body_poses,
    world_axis,
)
from mechsim.physics.neutral import Joint
from mechsim.schema_base import StrictModel

PAIR_TYPES = ("prismatic", "revolute")


class GuidePair(StrictModel):
    first: str = Field(description="First joint of the pair (prismatic guide or revolute shaft).")
    second: str = Field(description="Second joint, of the same type.")
    travel: LengthQuantity | None = Field(default=None, description="Travel of a prismatic pair (needs clearance).")
    clearance: LengthQuantity | None = Field(default=None, description="Lateral clearance the run-out is judged by.")


class MisalignmentParameters(StrictModel):
    max_misalignment: AngleQuantity = Field(
        default=2.0 * math.pi / (180.0 * 60.0),
        description="Largest angle between the axes of a guide pair. Default 2 arcmin (5.818e-4 rad), the low end of "
        "the 2 to 10 arcmin SKF permits a deep groove ball bearing (docs/gantry-team-inputs.md, REPLACEABLE).",
    )
    pairs: list[GuidePair] = Field(default_factory=list, description="The guide pairs judged.")


def axis_angle(first: tuple[float, float, float], second: tuple[float, float, float]) -> float:
    dot = first[0] * second[0] + first[1] * second[1] + first[2] * second[2]
    cross = (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )
    return math.atan2(math.sqrt(cross[0] ** 2 + cross[1] ** 2 + cross[2] ** 2), abs(dot))


class Misalignment(DesignRule):
    name = "misalignment"
    requirement = "INT-017"
    parameters = MisalignmentParameters

    def evaluate(self, inputs: RuleInputs, parameters: StrictModel) -> tuple[RuleRow, ...]:
        if not isinstance(parameters, MisalignmentParameters):
            raise TypeError("misalignment takes MisalignmentParameters")
        joints: dict[str, tuple[Joint, str]] = {}
        for body in inputs.bodies:
            if body.joint is not None:
                joints[body.joint.name] = (body.joint, body.parent)
        poses = body_poses(inputs.bodies, {})
        rows: list[RuleRow] = []
        for pair in parameters.pairs:
            subject = f"{pair.first}/{pair.second}"
            axes: list[tuple[float, float, float]] = []
            kinds: list[str] = []
            for name in (pair.first, pair.second):
                found = joints.get(name)
                if found is None:
                    raise IntegrityError(f"design rule {self.name}: pair {subject}: no joint {name!r} in the build")
                joint, parent = found
                if joint.type not in PAIR_TYPES:
                    raise IntegrityError(
                        f"design rule {self.name}: pair {subject}: joint {name!r} is {joint.type}, not a prismatic "
                        "guide or a revolute shaft"
                    )
                frame = mass.compose(poses[parent], joint.position, joint.orientation)
                axes.append(world_axis(frame, joint.axis))
                kinds.append(joint.type)
            if kinds[0] != kinds[1]:
                raise IntegrityError(
                    f"design rule {self.name}: pair {subject}: joints of different kinds ({kinds[0]}, {kinds[1]})"
                )
            angle = axis_angle(axes[0], axes[1])
            limit = parameters.max_misalignment
            rows.append(RuleRow(subject, "misalignment", angle, limit, angle > limit))
            if pair.travel is None and pair.clearance is None:
                continue
            if pair.travel is None or pair.clearance is None:
                raise IntegrityError(
                    f"design rule {self.name}: pair {subject}: run-out needs both travel and clearance"
                )
            if kinds[0] != "prismatic":
                raise IntegrityError(
                    f"design rule {self.name}: pair {subject}: travel and clearance are for a prismatic pair"
                )
            runout = pair.travel * math.tan(angle)
            rows.append(
                RuleRow(subject, "run_out", runout, pair.clearance, runout > pair.clearance, (("travel", pair.travel),))
            )
        return tuple(rows)


RULE = Misalignment
