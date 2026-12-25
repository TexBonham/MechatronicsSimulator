"""Impact (INT-011): impact events are rises in the recording of a member's largest end force or a mount's reaction by
more than `step_threshold` within `rise_time`: a sample above the least one of that time before it. Without a
`rise_time` the rise is counted between consecutive samples, so what is an event then depends on the step. A new event
starts only after the previous one's window, with a rise after it. Over each event's window, from the sample that first
passes the threshold on, the peak stress along the member (the strength check's `member_normal_stress`: ends, node
springs, the moment under a carried load; ruling 72) times `impact_factor` is judged against the ultimate strength."""

from __future__ import annotations

from collections import deque

import numpy as np
from pydantic import Field, model_validator

from mechsim.integrity.beam import member_normal_stress, mount_stress, peak
from mechsim.integrity.plugin import (
    CheckResult,
    CheckRow,
    FloatArray,
    ForceQuantity,
    IntegrityCheck,
    RunInputs,
    SectionProperties,
    Spread,
    TimeQuantity,
    not_evaluated,
)
from mechsim.schema_base import StrictModel

FLAG = "impact_margin_below_minimum"
# Recorded times are rounded multiples of the step, so a sample exactly `rise_time` back, or exactly `window` after an
# event, reads a few 1e-16 s to either side of it; both count. Far below any step, far above the rounding.
TIME_SLACK = 1e-6


def judged(inputs: RunInputs, margin: Spread) -> tuple[str, ...]:
    if inputs.minimum_safety_factor is not None and margin.min < inputs.minimum_safety_factor:
        return (FLAG,)
    return ()


class ImpactParameters(StrictModel):
    impact_factor: float = Field(ge=1.0, description="Multiplier on the event's peak stress.")
    step_threshold: ForceQuantity = Field(
        description="Rise within `rise_time`, or between consecutive samples without one, that marks an impact event."
    )
    window: TimeQuantity = Field(description="Time after the event's first sample over which its peak is taken.")
    rise_time: TimeQuantity | None = Field(
        default=None,
        description="Time a rise is counted over: a sample is an event when its load is more than `step_threshold` "
        "above the least load of this time before it, so that the events do not depend on the step. Absent: between "
        "consecutive samples.",
    )

    @model_validator(mode="after")
    def _positive_rise_time(self) -> ImpactParameters:
        if self.rise_time is not None and self.rise_time <= 0.0:
            raise ValueError(f"rise_time must be above 0 s, got {self.rise_time:g} s")
        return self


def window_end(start: float, window: float) -> float:
    """The latest time that is still in the window of an event at `start`."""
    return start + window * (1.0 + TIME_SLACK)


def events(
    load: FloatArray, times: FloatArray, threshold: float, window: float, rise_time: float | None = None
) -> list[int]:
    """Row indices where `load` is more than `threshold` above its least value within `rise_time` before, or above the
    previous sample without one; one per window.

    A rise inside a window is that event's, whose peak has it: after the window the least value is taken from the
    window's last sample on. What a rise across the window's end adds after it, if that is within the threshold, is
    then no event, as no rise within the threshold is. The previous sample always counts, so that a `rise_time` below
    the step is the rule without one and not a check that sees nothing."""
    reach = 0.0
    if rise_time is not None:
        reach = rise_time * (1.0 + TIME_SLACK)
    found: list[int] = []
    # The rows within the reach that can still be the least one, their loads rising: the first is the least.
    rows: deque[int] = deque()
    for index in range(1, load.shape[0]):
        if len(found) > 0 and times[index] <= window_end(times[found[-1]], window):
            rows.clear()
            continue
        while len(rows) > 0 and load[rows[-1]] >= load[index - 1]:
            rows.pop()
        rows.append(index - 1)
        while len(rows) > 1 and times[index] - times[rows[0]] > reach:
            rows.popleft()
        if load[index] - load[rows[0]] <= threshold:
            continue
        found.append(index)
        rows.clear()
    return found


class Impact(IntegrityCheck):
    name = "impact"
    parameters = ImpactParameters

    def _rows(
        self,
        subject: str,
        load: FloatArray,
        stress: FloatArray,
        ultimate: Spread,
        inputs: RunInputs,
        parameters: ImpactParameters,
    ) -> list[CheckRow]:
        rows: list[CheckRow] = []
        times = inputs.times
        for index in events(load, times, parameters.step_threshold, parameters.window, parameters.rise_time):
            inside = (times >= times[index]) & (times <= window_end(times[index], parameters.window))
            value, time = peak(stress[inside] * parameters.impact_factor, times[inside])
            margin = ultimate.over(value)
            detail = (("event_time", float(times[index])), ("impact_factor", parameters.impact_factor))
            rows.append(
                CheckRow(subject, "impact_stress", value, time, 1, ultimate.min, margin, judged(inputs, margin), detail)
            )
        return rows

    def evaluate(self, inputs: RunInputs, parameters: StrictModel, tier: int) -> CheckResult:
        self.check_tier(tier)
        assert isinstance(parameters, ImpactParameters)
        rows: list[CheckRow] = []
        for member in inputs.members:
            if member.loads is None:
                rows.append(not_evaluated(member.name, "impact_stress", 1))
                continue
            loads = member.loads.scaled(inputs.load_factor)
            load = np.maximum(np.linalg.norm(loads.start_force, axis=1), np.linalg.norm(loads.end_force, axis=1))
            stress = member_normal_stress(
                loads, member.section, member, inputs.bodies, inputs.load_factor, member.spring_offsets
            ).max(axis=1)
            view = inputs.material(member.material)
            ultimate = Spread.of(view.strength_spread("ultimate", inputs.temperature, member.axis_body))
            rows += self._rows(member.name, load, stress, ultimate, inputs, parameters)
        for joint in inputs.joints:
            if joint.kind != "mount" or joint.member is None:
                continue
            held = inputs.member(joint.member)
            section: SectionProperties = held.section
            force = joint.force * inputs.load_factor
            stress = mount_stress(force, joint.moment * inputs.load_factor, section)
            ultimate = Spread.of(inputs.material(held.material).strength_spread("ultimate", inputs.temperature))
            rows += self._rows(joint.name, np.linalg.norm(force, axis=1), stress, ultimate, inputs, parameters)
        return CheckResult(self.name, tier, tuple(rows))


CHECK = Impact
