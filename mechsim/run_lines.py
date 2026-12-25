"""An approximation line of a run, or a note of its report, in its two texts (SCO-013): the detail, for who knows the
simulator, and the plain one, for who built a machine and reads its report. Made where the line is made, so neither can
fall behind the other."""

from __future__ import annotations

import json
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, replace

# The longest printed line is this and the prefix the report puts before it (17 characters at most), 240 together.
WIDTH = 223
# The archive's metadata key of `plain_json`, beside `approximations`, the details.
PLAIN_KEY = "approximations_plain"
# The same beside `notes`.
NOTES_PLAIN_KEY = "notes_plain"
Subjects = tuple[tuple[str, str], ...]


@dataclass(frozen=True)
class Plain:
    """What the simulator simplifies, what that does to this run's numbers, what to do about it. `subjects` are the
    parts it holds for, each a name and the number that is its own ("" for none), `kind` what they are, in the
    singular. Lines alike but for their subjects are printed as one, so `text` speaks of no single one of them.
    `{substeps}` in `text` stands for `substeps`, of which the printed line gives the largest. `always` marks what is so
    in every run of any machine with such a part."""

    text: str
    kind: str = ""
    subjects: Subjects = ()
    substeps: int = 0
    always: bool = False

    def printed(self) -> str:
        text = self.text.replace("{substeps}", str(self.substeps))
        if len(self.subjects) == 0:
            return text
        names: list[str] = []
        for name, value in self.subjects:
            label = f"'{name}'"
            if value != "":
                label += f" ({value})"
            names.append(label)
        kind = self.kind
        if len(names) > 1:
            kind = _plural(kind)
        return f"{kind} {', '.join(names)}: {text}"


class Approximation(str):
    """The detail of a line or a note, which is the string itself, so that whatever reads or stores them as text reads
    on; its plain text beside it."""

    __slots__ = ("_plain",)
    _plain: Plain

    def __new__(cls, detail: str, plain: Plain) -> Approximation:
        line = super().__new__(cls, detail)
        line._plain = plain
        return line

    def __getnewargs__(self) -> tuple[str, Plain]:  # type: ignore[override]
        return (str(self), self._plain)

    @property
    def plain(self) -> Plain:
        return self._plain


@dataclass(frozen=True)
class ReportLine:
    """One printed line and the details it stands for; `plain` is False for a line that has its detail alone."""

    text: str
    details: tuple[str, ...]
    always: bool = False
    plain: bool = True


def note_text(note: str) -> str:
    """A note as the report prints it: its plain text, or itself where it has none."""
    if isinstance(note, Approximation):
        return note.plain.printed()
    return note


def number_text(value: float) -> str:
    """Four digits at most, and no exponent below 1e15."""
    return f"{float(f'{value:.4g}'):.15g}"


def _plural(kind: str) -> str:
    if kind.endswith("y"):
        return kind[:-1] + "ies"
    return kind + "s"


def report_lines(lines: Iterable[str]) -> tuple[ReportLine, ...]:
    """The lines as the report prints them: alike ones as one that names their subjects, in the order of the first, a
    new line where one would grow past `WIDTH`; a line without a plain text (an older archive's, a part's of the user's
    own) as its detail; what is always so last."""
    entries: list[tuple[Plain | None, list[str]]] = []
    for line in lines:
        if not isinstance(line, Approximation):
            entries.append((None, [line]))
            continue
        for index, (plain, details) in enumerate(entries):
            joined = _joined(plain, line.plain)
            if joined is not None:
                entries[index] = (joined, [*details, str(line)])
                break
        else:
            entries.append((line.plain, [str(line)]))
    out: list[ReportLine] = []
    for plain, details in entries:
        if plain is None:
            out.append(ReportLine(details[0], tuple(details), plain=False))
        else:
            out.append(ReportLine(plain.printed(), tuple(details), plain.always))
    return tuple([line for line in out if not line.always] + [line for line in out if line.always])


def _joined(first: Plain | None, second: Plain) -> Plain | None:
    if first is None:
        return None
    if (first.text, first.kind, first.always) != (second.text, second.kind, second.always):
        return None
    subjects = _merged(first.subjects, second.subjects)
    joined = replace(first, subjects=subjects, substeps=max(first.substeps, second.substeps))
    if len(joined.subjects) > len(first.subjects) and len(joined.printed()) > WIDTH:
        return None
    return joined


def _merged(first: Subjects, second: Subjects) -> Subjects:
    """`first` and what `second` adds: a name without a number takes the one the other gives it."""
    merged = list(first)
    for name, value in second:
        if (name, value) in merged:
            continue
        if (name, "") in merged:
            merged[merged.index((name, ""))] = (name, value)
        elif value != "" or all(name != other for other, _ in merged):
            merged.append((name, value))
    return tuple(merged)


def plain_json(lines: Sequence[str]) -> str:
    """The plain texts beside the details, one entry per line in their order (REC-012): null for a line without one."""
    entries: list[dict[str, object] | None] = []
    for line in lines:
        if not isinstance(line, Approximation):
            entries.append(None)
            continue
        plain = line.plain
        entries.append(
            {
                "always": plain.always,
                "kind": plain.kind,
                "subjects": [list(item) for item in plain.subjects],
                "substeps": plain.substeps,
                "text": plain.text,
            }
        )
    return json.dumps(entries)


def with_plain(details: Sequence[str], text: str | None) -> tuple[str, ...]:
    """The lines read back from an archive: `text` is `plain_json`'s, None in an archive written before it."""
    if text is None:
        return tuple(details)
    lines: list[str] = []
    for detail, entry in zip(details, json.loads(text), strict=True):
        if entry is None:
            lines.append(detail)
            continue
        plain = Plain(
            text=str(entry["text"]),
            kind=str(entry["kind"]),
            subjects=tuple((str(name), str(value)) for name, value in entry["subjects"]),
            substeps=int(entry["substeps"]),
            always=bool(entry["always"]),
        )
        lines.append(Approximation(detail, plain))
    return tuple(lines)
