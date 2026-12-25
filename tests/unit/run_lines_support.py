"""The rules every plain text of an approximation line keeps (SCO-013), for the tests of the modules that make them."""

from __future__ import annotations

import re

from mechsim.run_lines import WIDTH, Approximation

# What a reader who has read no source cannot use: requirement numbers, rulings, ADRs, briefs, formulas.
FOREIGN = re.compile(
    r"[A-Z]{2,5}-\d{3}|\brulings?\b|\bADR\b|\bbrief\b|=|\bomega\b|\bzeta\b|\blambda\b|K_n|\bNone\b|\bnan\b"
)


def assert_plain(line: str) -> None:
    """The rules of a plain text (SCO-013): it is there and is not the detail, two sentences at most, no longer than a
    printed line may be, none of `FOREIGN`, no place left unfilled."""
    assert isinstance(line, Approximation), f"no plain text: {line}"
    printed = line.plain.printed()
    assert printed != str(line), line
    assert FOREIGN.search(printed) is None, printed
    assert len(printed) <= WIDTH, (len(printed), printed)
    assert len(re.findall(r"[.!?](?= [A-Z`]|$)", printed)) <= 2, printed
    assert printed.endswith("."), printed
    assert re.search(r"\{(?!substeps: \d+\})", printed) is None, printed
