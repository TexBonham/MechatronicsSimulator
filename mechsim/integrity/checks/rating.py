"""Rated load of a tool (INT-039): the most the case payload pulls on each end effector (LIB-031) against its
capacity, both in kg.

Load: the recorded force of the payload's attachment to the tool's body (`inputs.payload_loads`: a fixed joint's
reaction, a weld's force, or on a rope the reaction where the rope hangs, with the rope and its end fitting). It is a
reaction, so a payload of mass m that moves with acceleration a pulls with m |a - g|: more than its weight while it is
lifted off. The tool's own weight is not in it.

A capacity rates a mass hanging at rest, so the load is stated as the mass that would pull as hard at rest: peak
force x load factor / |g|, |g| the design's own. A design without gravity uses standard gravity, and its row says so.

Samples: those in which something holds the payload to the tool's body, but for a weld's first `weld_settle` of each
hold, where it rings from its own start. A real peak in that time is not seen, and the row says so.
"""

from __future__ import annotations

import math
import re
from decimal import ROUND_CEILING, Context, Decimal

import numpy as np

from mechsim.integrity.beam import peak
from mechsim.integrity.plugin import (
    CheckResult,
    CheckRow,
    IntegrityCheck,
    IntegrityError,
    PayloadLoad,
    RunInputs,
    Spread,
    ToolLoad,
)
from mechsim.run_lines import Approximation, Plain
from mechsim.schema_base import StrictModel

FLAG = "load_above_capacity"
# What a line of the check about the whole run starts with; one about a tool names it (`_lead`).
RUN_LEAD = "rated load (INT-039): "
STANDARD_GRAVITY = 9.80665
# A payload's rope whose snatch the step does not resolve (`PayloadLoad.snatch`): on the row, in the stored note and in
# that note's plain text. The 15 percent (ruling 22) is of a rope between stiff ends and no
# bound: on an arm it was 45 (INT-039).
SNATCH_LABEL = (
    "the first pull of the payload's rope after slack reads too low at this step, by 15 % on a stiff machine and far "
    "more on one that gives"
)
SNATCH_CLAUSE = (
    "; the first peak of a snatch of its rope reads about 15 % low at this step between stiff ends and far lower where "
    "they give, so the pull may be more"
)
SNATCH_PLAIN = "; should its rope go slack, the first pull after that reads too low: the rope's line says what to do"
# A payload of exactly the capacity, at rest, is within it: its recorded force is m |g| to the round-off of a weld
# (INT-039's tolerance), so only more than that above the capacity is over it.
ROUND_OFF = 1e-8


class Rating(IntegrityCheck):
    name = "rating"
    takes_severity = True
    reads_tools = True

    def evaluate(self, inputs: RunInputs, parameters: StrictModel, tier: int) -> CheckResult:
        self.check_tier(tier)
        if len(inputs.tools) == 0:
            return CheckResult(self.name, tier, (), notes=(_note(f"{RUN_LEAD}the design has no end effector"),))
        if len(inputs.payload_carriers) == 0:
            note = f"{RUN_LEAD}the run has no payload on any body, so no end effector is judged"
            return CheckResult(self.name, tier, (), notes=(_note(note),))
        rows: list[CheckRow] = []
        notes: list[str] = []
        remarks: list[str] = []
        for tool in inputs.tools:
            if tool.body is None:
                notes.append(_note(f"{_lead(tool.name)}not judged, no mount of it is bound to a body"))
            elif tool.capacity is None:
                notes.append(_note(f"{_lead(tool.name)}not judged, the design holds its capacity open"))
            elif tool.payload is not None and not np.any(tool.payload.counted):
                notes.append(_note(self._unjudged(tool, tool.payload)))
            elif tool.payload is not None:
                row = self._row(tool, tool.payload, tool.capacity, inputs)
                rows.append(row)
                if FLAG in row.flags:
                    notes.append(self._line(tool, row))
                else:
                    remarks.append(_within_line(tool, row))
        bodies = {tool.body for tool in inputs.tools}
        for carrier in inputs.payload_carriers:
            if carrier not in bodies:
                line = f"{RUN_LEAD}not judged, the payload is on body {carrier!r}, which has no end effector"
                notes.append(_note(line))
        return CheckResult(self.name, tier, tuple(rows), notes=tuple(notes), remarks=tuple(remarks))

    def _unjudged(self, tool: ToolLoad, payload: PayloadLoad) -> str:
        reason = "no sample is left in which it holds the payload"
        if np.any(payload.settling):
            reason = f"{reason} longer than the {_settle(payload)} in which its weld settles"
        return f"{_lead(tool.name)}not judged, {reason}"

    def _row(self, tool: ToolLoad, payload: PayloadLoad, capacity: float, inputs: RunInputs) -> CheckRow:
        if not np.all(np.isfinite(payload.force)):
            raise IntegrityError(f"end effector {tool.name!r}: non-finite payload force (INT-039)")
        counted = payload.counted
        pull, time = peak(np.linalg.norm(payload.force[counted], axis=1), inputs.times[counted])
        gravity = inputs.gravity
        labels = [("part", tool.part), ("severity", self.severity)]
        if tool.placeholder:
            labels.append(("capacity", "placeholder value of the part"))
        if gravity == 0.0:
            gravity = STANDARD_GRAVITY
            labels.append(("gravity", f"standard, {STANDARD_GRAVITY} m/s^2: the design states none"))
        if np.any(payload.settling):
            text = f"the first {_settle(payload)} of each hold not counted, a real peak in them not seen"
            labels.append(("weld", text))
        if payload.snatch:
            labels.append(("snatch", SNATCH_LABEL))
        value = pull * inputs.load_factor / gravity
        ratio = math.inf
        if value > 0.0:
            ratio = capacity / value
        flags: tuple[str, ...] = ()
        if value > capacity * (1.0 + ROUND_OFF):
            flags = (FLAG,)
        detail = (("gravity", gravity), ("load_factor", inputs.load_factor), ("peak_force", pull))
        margin = Spread(ratio, ratio, ratio)
        return CheckRow(tool.name, "rated_load", value, time, 1, capacity, margin, flags, detail, tuple(labels))

    def _line(self, tool: ToolLoad, row: CheckRow) -> Approximation:
        detail = dict(row.detail)
        source, gravity, snatch = _said_of(tool, row)
        return _note(
            f"{_lead(tool.name)}FLAGGED ({self.severity}): at {row.time:.6g} s the payload pulls "
            f"as hard as {row.value:.5g} kg at rest ({detail['peak_force']:.5g} N, load factor "
            f"{detail['load_factor']:.6g}{gravity}), above the capacity of {row.limit:.6g} kg ({source}){snatch}",
            tool.name,
        )


def _note(detail: str, flagged: str | None = None) -> Approximation:
    """The note with its plain text (SCO-013): without the requirement's number, a load factor that changes nothing
    and the number that a snatch's first pull is no bound for (PHY-031: the rope's own line says how low it reads). Of
    the tool `flagged` without the severity, which fails no case, and with the criterion that does."""
    text = detail.replace(" (INT-039)", "", 1).replace(", load factor 1)", ")").replace(", load factor 1,", ",")
    text = f"{text.replace(SNATCH_CLAUSE, SNATCH_PLAIN)}."
    if flagged is not None:
        text = re.sub(r"FLAGGED \(\w+\)", "FLAGGED", text, count=1)
        text = f"{text} The case fails for it where a criterion asks for `rated_load:{flagged}`."
    return Approximation(detail, Plain(text))


def _lead(tool: str) -> str:
    return f"rated load of {tool!r} (INT-039): "


def unjudged_reason(tool: str, result: CheckResult) -> str:
    """Why `result` has no row of `tool`, as a criterion that reads it says it (SCO-014): what the check's own notes
    say of the tool, else of the run."""
    for lead in (_lead(tool), RUN_LEAD):
        reasons = [note.removeprefix(lead) for note in result.notes if note.startswith(lead)]
        if len(reasons) > 0:
            return "; ".join(reasons)
    return f"not judged, {tool!r} is no end effector on a body that carries the payload"


def _said_of(tool: ToolLoad, row: CheckRow) -> tuple[str, str, str]:
    """Where the capacity is from, and what else the reader of either line must know: whose gravity, a snatch."""
    source = f"part {tool.part}"
    if tool.placeholder:
        source = f"{source}, a placeholder value"
    gravity = ""
    if "gravity" in dict(row.labels):
        gravity = ", standard gravity: the design states none"
    snatch = ""
    if "snatch" in dict(row.labels):
        snatch = SNATCH_CLAUSE
    return source, gravity, snatch


def _within_line(tool: ToolLoad, row: CheckRow) -> Approximation:
    source, gravity, snatch = _said_of(tool, row)
    limit = float(row.limit or 0.0)
    factor = dict(row.detail)["load_factor"]
    load = f"{_at_most(row.value, limit)} kg"
    if factor != 1.0:
        load = f"{load} with the load factor {factor:.6g}"
    return _note(
        f"{_lead(tool.name)}at most {load}, at {row.time:.6g} s, within the capacity of "
        f"{limit:.6g} kg ({source}{gravity}){snatch}"
    )


def _at_most(value: float, limit: float) -> str:
    """`value`, which is within `limit`, rounded up to three digits, or to as many more as it takes not to read above
    the `limit`. Both to the round-off of a weld: 4 kg at rest is recorded as 4.000000002 kg and is at most 4 kg."""
    load = Decimal(min(value * (1.0 - ROUND_OFF), limit))
    capacity = Decimal(repr(limit))
    for digits in range(3, 18):
        rounded = Context(prec=digits, rounding=ROUND_CEILING).create_decimal(load)
        if rounded <= capacity:
            return f"{rounded.normalize():f}"
    return f"{limit:.12g}"


def _settle(payload: PayloadLoad) -> str:
    return f"{payload.settle * 1e3:.3g} ms"


CHECK = Rating
