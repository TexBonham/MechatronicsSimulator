"""The rules every plain text of an approximation line keeps (SCO-013), for the tests of the modules that make them."""

from __future__ import annotations

import re
from dataclasses import replace

from mechsim.run_lines import WIDTH, Approximation

# What a reader who has read no source cannot use: requirement numbers, rulings, ADRs, briefs, formulas.
FOREIGN = re.compile(
    r"[A-Z]{2,5}-\d{3}|\brulings?\b|\bADR\b|\bbrief\b|=|\bomega\b|\bzeta\b|\blambda\b|K_n|\bNone\b|\bnan\b"
)


# The names SCO-013 promises its line length for.
NAME_LENGTH = 20


def assert_plain(line: str) -> None:
    """The rules of a plain text (SCO-013): it is there and is not the detail, two sentences at most, none of `FOREIGN`,
    no place left unfilled, no "its" of what may be several parts, and no longer than a printed line may be, with the
    name it has and with one of `NAME_LENGTH` characters."""
    assert isinstance(line, Approximation), f"no plain text: {line}"
    printed = line.plain.printed()
    assert printed != str(line), line
    assert FOREIGN.search(printed) is None, printed
    assert len(printed) <= WIDTH, (len(printed), printed)
    assert len(re.findall(r"[.!?](?= [A-Z`]|$)", printed)) <= 2, printed
    assert printed.endswith("."), printed
    assert re.search(r"\{(?!substeps: \d+\}|physics_step: [\d.]+ ms\})", printed) is None, printed
    if line.plain.kind != "":
        assert re.search(r"\bits\b", line.plain.text) is None, printed
        named = replace(line.plain, subjects=tuple(("n" * NAME_LENGTH, value) for _, value in line.plain.subjects[:1]))
        assert len(named.printed()) <= WIDTH, (len(named.printed()), named.printed())
