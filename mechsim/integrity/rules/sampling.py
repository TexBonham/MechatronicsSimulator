"""Joint sampling shared by the design rules that judge a joint range (INT-016, INT-018).

A limited revolute joint is sampled on a uniform grid from its lower to its upper limit, spacing delta; a point at
radius r from its axis then lies within r delta / 2 of its position at the nearest sample (the chord is at most the
arc). The configurations are every combination of the joints' samples, counted as configurations (the product of the
per-joint counts), never as joints, and capped by the rule's `max_configurations`: above it an error asks for coarser
sampling or an explicit list."""

from __future__ import annotations

import math
from collections.abc import Sequence

from mechsim.integrity.plugin import IntegrityError
from mechsim.physics.neutral import Joint

DEFAULT_MAX_CONFIGURATIONS = 4096


def joint_limits(joint: Joint) -> tuple[float | None, float | None]:
    """The lower and upper limit of a single-DOF joint's one degree of freedom (None where it states none)."""
    for linear in joint.linear:
        return linear.lower, linear.upper
    for angular in joint.angular:
        return angular.lower, angular.upper
    return None, None


def uniform_grid(lower: float, upper: float, count: int) -> list[float]:
    """`count` (at least 2) values from `lower` to `upper`, both included, evenly spaced; the upper limit exact."""
    step = (upper - lower) / (count - 1)
    values = [lower + index * step for index in range(count - 1)]
    values.append(upper)
    return values


def full_circle(count: int) -> list[float]:
    """`count` angles spaced 2 pi / count over a whole turn (a continuous joint); every angle is within pi / count."""
    return [2.0 * math.pi * index / count for index in range(count)]


def configuration_count(choices: Sequence[Sequence[object]]) -> int:
    count = 1
    for values in choices:
        count *= len(values)
    return count


def check_configurations(rule: str, count: int, cap: int, remedy: str, subject: str = "") -> None:
    """An error when `count` configurations exceed the rule's `max_configurations`, naming the remedy."""
    if count > cap:
        where = ""
        if subject != "":
            where = f" for {subject}"
        raise IntegrityError(
            f"design rule {rule}: {count} sampled configurations{where}, more than max_configurations {cap}; {remedy}"
        )


__all__ = [
    "DEFAULT_MAX_CONFIGURATIONS",
    "check_configurations",
    "configuration_count",
    "full_circle",
    "joint_limits",
    "uniform_grid",
]
