"""Regression baselines (SCO, ADR 0012 D4). Generates `schemas/baseline.json`.

A baseline is a suite's scoring summary as YAML in git: one entry per case and criterion with its status, measured
value, limit, time of the worst case and the identity of the run archive that produced it, never the archive itself.
Entries are sorted by case id (natural order, G3 before G10) then criterion name.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import math
import re
import sys
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import ConfigDict, Field, ValidationError, WithJsonSchema, field_serializer, model_validator

from mechsim.design.schema import Name, yaml_loader
from mechsim.record.archive import UNSET
from mechsim.schema_base import StrictModel, format_errors, one_line
from mechsim.testing.schema import ROOT, Case, CaseId, DesignRef, Measured, Quantity
from mechsim.textfiles import write_back, write_fresh
from mechsim.units import Time, dimensions_equal, read_quantity

SCHEMA_PATH = ROOT / "schemas" / "baseline.json"

Status = Literal["pass", "fail", "not_run", "error"]
GitHash = Annotated[str, Field(pattern=r"^[0-9a-f]{40}$")]
_CASE_ID = re.compile(r"^(.*?)([0-9]+)$")


class BaselineError(ValueError):
    """A baseline file failed to load; the message names the file, the path within it and the reason."""


class RunIdentity(StrictModel):
    """Which archive produced an entry: its run id and hashes (L8, D3). `design_files_hash` is
    `record.archive.design_files_hash` of the files the run read beside the design file; None in a baseline written
    before it was. `design_files` is the SHA-256 of each of those files by its path below the design's folder; None in a
    baseline written before it was and for a design with none."""

    run_id: Annotated[str, Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9_.\-]*$")]
    archive_sha256: Annotated[str, Field(pattern=r"^[0-9a-f]{64}$")]
    design_hash: GitHash
    case_hash: GitHash
    design_files_hash: Annotated[str, Field(pattern=r"^([0-9a-f]{64}|unset)$")] | None = Field(
        default=None,
        description="SHA-256 over the path and the bytes of every file of the design's own that the run was made of, "
        "'unset' for a design with none (SCO-011)",
    )
    design_files: dict[str, Annotated[str, Field(pattern=r"^[0-9a-f]{64}$")]] | None = Field(
        default=None,
        min_length=1,
        description="the SHA-256 of each of these files by its path below the design's folder (SCO-011)",
    )

    @model_validator(mode="after")
    def _files_beside_their_digest(self) -> RunIdentity:
        if self.design_files is not None and self.design_files_hash in (None, UNSET):
            raise ValueError("design_files names files, and design_files_hash says there are none or is left out")
        return self


# Read and written as a unit string ("0.003 s"), so the JSON Schema states a string, not the stored float.
WorstTime = Annotated[
    Time, WithJsonSchema({"type": "string", "pattern": r"^\s*[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?\s+\S.*$"})
]


class Entry(StrictModel):
    case: CaseId
    criterion: Name
    status: Status
    measured: Measured | None = None
    limit: str = Field(min_length=1, description="the criterion's limit as the case states it")
    worst_time: WorstTime | None = None
    run: RunIdentity | None = None

    @model_validator(mode="after")
    def _status_fields(self) -> Entry:
        if self.status in ("pass", "fail"):
            if self.measured is None or self.run is None:
                raise ValueError(f"a {self.status} entry needs measured and run")
        elif self.measured is not None or self.worst_time is not None:
            raise ValueError(f"a {self.status} entry takes no measured or worst_time")
        if self.status == "error" and self.run is None:
            raise ValueError("an error entry needs the run that errored")
        if self.status == "not_run" and self.run is not None:
            raise ValueError("a not_run entry takes no run")
        if self.worst_time is not None and self.worst_time < 0.0:
            raise ValueError(f"worst_time must not be negative, got {self.worst_time}")
        return self

    @field_serializer("worst_time", when_used="json")
    def _worst_time_text(self, value: float | None) -> str | None:
        """Written back as the unit string `Time` reads, so `load_baseline(baseline_text(b)) == b`."""
        if value is None:
            return None
        return f"{value!r} s"


def entry_key(entry: Entry) -> tuple[str, int, str]:
    match = _CASE_ID.match(entry.case)
    if match is None:
        return entry.case, 0, entry.criterion
    return match.group(1), int(match.group(2)), entry.criterion


class Baseline(StrictModel):
    """Root of a suite's `baseline.yaml`."""

    model_config = ConfigDict(extra="forbid", strict=True, title="BaselineFile")

    design: DesignRef
    suite: Name
    note: str | None = Field(
        default=None, min_length=1, description="a flag on the whole baseline, e.g. placeholder-geometry (SCO-009)"
    )
    entries: list[Entry] = Field(min_length=1)

    @model_validator(mode="after")
    def _sorted_and_unique(self) -> Baseline:
        errors: list[str] = []
        for index in range(1, len(self.entries)):
            previous = entry_key(self.entries[index - 1])
            current = entry_key(self.entries[index])
            if current == previous:
                errors.append(f"entries[{index}]: duplicate entry {self.entries[index].case}/{current[2]}")
            elif current < previous:
                errors.append(f"entries[{index}]: entries must be sorted by case then criterion")
        if len(errors) > 0:
            raise ValueError("\n".join(errors))
        return self


def sorted_baseline(baseline: Baseline) -> Baseline:
    return baseline.model_copy(update={"entries": sorted(baseline.entries, key=entry_key)})


def baseline_text(baseline: Baseline) -> str:
    """The deterministic YAML form scoring writes (SCO-011): sorted entries, unset fields left out."""
    data = sorted_baseline(baseline).model_dump(mode="json", exclude_none=True)
    stream = io.StringIO()
    yaml_loader().dump(data, stream)
    return stream.getvalue()


# ===== Diff ============================================================


FileDigests = Mapping[str, tuple[str, str]]
"""A design's own files: the path of each, and the SHA-256 of its bytes and of its bytes with LF line endings, which of
a file known by a baseline alone is that of its bytes."""
# A design imported again changes every hull file it has: a line names this many files and counts the rest.
NAMED_FILES = 10
# The share of the larger of two measured values by which they must differ for the diff to show both. Chosen: far below
# what anybody designs by, far above the last digits in which two computers may differ (INV-023).
MOVED = 1e-6


def file_digests(files: Iterable[tuple[str, bytes]]) -> dict[str, tuple[str, str]]:
    digests: dict[str, tuple[str, str]] = {}
    for name, content in files:
        lines = content.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        digests[name] = (hashlib.sha256(content).hexdigest(), hashlib.sha256(lines).hexdigest())
    return digests


@dataclass(frozen=True)
class Change:
    """`files`, on the last change of its case in a group, is the line that says the design's own files are not those of
    the baseline's run, and which (SCO-011); None when they are, or when one of the two runs does not say. `values` is
    `<then> -> <now>`, the measured values of a criterion whose status stayed and whose value moved (SCO-010)."""

    case: str
    criterion: str
    old: Status | None
    new: Status | None
    files: str | None = None
    values: str | None = None


@dataclass(frozen=True)
class BaselineDiff:
    """Newly passing: passes now, did not before. Newly failing: passed before, does not now (fail, error or not
    run). Unchanged: in both otherwise. Missing: only in the old baseline. Added: only in the new one (SCO-010)."""

    newly_passing: tuple[Change, ...]
    newly_failing: tuple[Change, ...]
    unchanged: tuple[Change, ...]
    missing: tuple[Change, ...]
    added: tuple[Change, ...]


def _files_of(run: RunIdentity, held: Mapping[str, FileDigests]) -> FileDigests | None:
    """The design's own files of the run: of an archive in the runs folder, else as its baseline names them."""
    joint = str(run.design_files_hash)
    if joint == UNSET:
        return {}
    if joint in held:
        return held[joint]
    if run.design_files is None:
        return None
    return {name: (digest, digest) for name, digest in run.design_files.items()}


def _files_line(old: RunIdentity, new: RunIdentity, held: Mapping[str, FileDigests]) -> str:
    before, after = _files_of(old, held), _files_of(new, held)
    if before is None or after is None:
        return (
            "the design's files beside design.yaml are not those of the baseline's run; which of them is not known: no "
            f"archive with the baseline's was in the runs folder (design_files_hash {str(old.design_files_hash)[:12]} "
            f"then, {str(new.design_files_hash)[:12]} now)"
        )
    names: list[str] = []
    for name in sorted({*before, *after}):
        if name not in before:
            names.append(f"{name} (added)")
        elif name not in after:
            names.append(f"{name} (gone)")
        elif before[name][0] != after[name][0]:
            if before[name][1] == after[name][1]:
                names.append(f"{name} (line endings alone)")
            else:
                names.append(name)
    if len(names) > NAMED_FILES:
        names = [*names[:NAMED_FILES], f"{len(names) - NAMED_FILES} more"]
    return f"the design's files changed since the baseline: {', '.join(names)}"


def _files_lines(old: Baseline, new: Baseline, held: Mapping[str, FileDigests]) -> dict[str, str]:
    """Per case both baselines have a run of, the line of `Change.files`."""
    lines: dict[str, str] = {}
    before = {entry.case: entry.run for entry in old.entries if entry.run is not None}
    for entry in new.entries:
        if entry.run is None:
            continue
        was, now = before.get(entry.case), entry.run
        if was is None or was.design_files_hash is None or now.design_files_hash is None:
            continue
        if was.design_files_hash != now.design_files_hash:
            lines[entry.case] = _files_line(was, now, held)
    return lines


def _values(old: Measured | None, new: Measured | None) -> str | None:
    """`0.609 -> 0.556 N m`, in three digits or as many more as tell the two apart: the last of 1 + n digits is worth
    at most 10^-n of the larger value; None where the value stayed."""
    if not isinstance(old, Quantity) or not isinstance(new, Quantity) or old.text == new.text:
        return None
    moved = abs(new.value - old.value) > MOVED * max(abs(old.value), abs(new.value))
    if not moved and dimensions_equal(old.dimension, new.dimension):
        return None
    unit = new.text.partition(" ")[2]
    if old.text.partition(" ")[2] != unit:
        return f"{old.text} -> {new.text}"
    was, now = read_quantity(old.text), read_quantity(new.text)
    larger = max(abs(was.magnitude), abs(now.magnitude))
    digits = max(3, 1 + math.ceil(-math.log10(abs(now.magnitude - was.magnitude) / larger)))
    # The unit of a rail's and a signal's own number, on and off.
    if unit == "1":
        unit = ""
    return f"{was.magnitude:.{digits}g} -> {now.magnitude:.{digits}g} {unit}".strip()


def _with_files(changes: list[Change], lines: Mapping[str, str]) -> tuple[Change, ...]:
    out: list[Change] = []
    for index, change in enumerate(changes):
        last = index + 1 == len(changes) or changes[index + 1].case != change.case
        if last and change.case in lines:
            change = replace(change, files=lines[change.case])
        out.append(change)
    return tuple(out)


def diff_baselines(old: Baseline, new: Baseline, held: Mapping[str, FileDigests] | None = None) -> BaselineDiff:
    """Diff a suite's new results against its baseline (SCO-009, SCO-010); both must be for the same suite. `held` is
    what the runs folder's archives say of the designs' own files, by their `design_files_hash`: from it, or from what
    the baseline says of them, `Change.files` names those that changed."""
    if old.suite != new.suite:
        raise ValueError(f"cannot diff suite {new.suite!r} against a baseline of suite {old.suite!r}")
    before = {entry_key(entry): entry for entry in old.entries}
    after = {entry_key(entry): entry for entry in new.entries}
    passing: list[Change] = []
    failing: list[Change] = []
    unchanged: list[Change] = []
    missing: list[Change] = []
    added: list[Change] = []
    for key in sorted(set(before) | set(after)):
        old_entry = before.get(key)
        new_entry = after.get(key)
        if new_entry is None and old_entry is not None:
            missing.append(Change(old_entry.case, old_entry.criterion, old_entry.status, None))
        elif old_entry is None and new_entry is not None:
            added.append(Change(new_entry.case, new_entry.criterion, None, new_entry.status))
        elif old_entry is not None and new_entry is not None:
            change = Change(new_entry.case, new_entry.criterion, old_entry.status, new_entry.status)
            if new_entry.status == "pass" and old_entry.status != "pass":
                passing.append(change)
            elif old_entry.status == "pass" and new_entry.status != "pass":
                failing.append(change)
            else:
                unchanged.append(replace(change, values=_values(old_entry.measured, new_entry.measured)))
    lines = _files_lines(old, new, held or {})
    groups = [_with_files(changes, lines) for changes in (passing, failing, unchanged, missing, added)]
    return BaselineDiff(*groups)


# ===== Files and schema ================================================


def check_against_cases(baseline: Baseline, cases: list[Case]) -> list[str]:
    """Every entry names a case of the suite and one of its criteria, with that criterion's limit text."""
    errors: list[str] = []
    by_id = {case.id: case for case in cases}
    for index, entry in enumerate(baseline.entries):
        case = by_id.get(entry.case)
        if case is None:
            errors.append(f"entries[{index}].case: no case {entry.case!r} in the suite")
            continue
        if case.design != baseline.design:
            errors.append(f"entries[{index}].case: {entry.case} is written against another design version")
        criteria = {criterion.name: criterion for criterion in case.criteria}
        criterion = criteria.get(entry.criterion)
        if criterion is None:
            errors.append(f"entries[{index}].criterion: {entry.case} has no criterion {entry.criterion!r}")
        elif criterion.limit_text() != entry.limit:
            errors.append(f"entries[{index}].limit: {entry.limit!r} differs from the case's {criterion.limit_text()!r}")
    return errors


def _load(path: Path) -> tuple[Baseline | None, list[str]]:
    try:
        data = yaml_loader().load(path.read_text(encoding="utf-8"))
    except Exception as error:
        return None, [f"{path}: YAML parse error: {one_line(error)}"]
    try:
        baseline = Baseline.model_validate(data)
    except ValidationError as error:
        return None, [f"{path}: {message}" for message in format_errors(error)]
    return baseline, []


def validate_baseline_file(path: Path) -> list[str]:
    return _load(path)[1]


def load_baseline(path: Path) -> Baseline:
    baseline, errors = _load(path)
    if baseline is None:
        raise BaselineError("\n".join(errors))
    return baseline


def baseline_target_note(path: Path) -> str | None:
    """The note a baseline written to `path` keeps (TST-027): the existing file's note text, None when the file is
    absent or has none. A file that exists but is not a valid baseline, or a folder that does not exist, is a
    `BaselineError` naming it (invariant 7); the suite checks its target with this before it runs any case."""
    if not path.parent.is_dir():
        raise BaselineError(f"{path}: no such folder: {path.parent}")
    if not path.exists():
        return None
    return load_baseline(path).note


def write_baseline(path: Path, baseline: Baseline) -> None:
    """Write `baseline` to `path` (the suite's `--write-baseline`, TST-027), keeping the text of the note of the
    baseline already there (`baseline_target_note`), in the writer's own YAML style; never a note of the writer's
    own. A file that exists but is not a valid baseline is a `BaselineError` naming it, never overwritten. A write-back:
    the existing file's line endings are kept; a new file is LF (round 6 ruling 18)."""
    note = baseline_target_note(path)
    write_back(path, baseline_text(baseline.model_copy(update={"note": note})))


def baseline_json_schema() -> dict[str, Any]:
    schema = Baseline.model_json_schema()
    schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
    schema["$id"] = SCHEMA_PATH.name
    return schema


def schema_text() -> str:
    return json.dumps(baseline_json_schema(), indent=2, sort_keys=True) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Regression baseline schema")
    parser.add_argument("--write-schema", action="store_true", help=f"write {SCHEMA_PATH}")
    parser.add_argument("--validate", type=Path, nargs="*", default=[], help="baseline files to validate")
    arguments = parser.parse_args(argv)
    if arguments.write_schema:
        write_fresh(SCHEMA_PATH, schema_text())
        return 0
    if len(arguments.validate) > 0:
        status = 0
        for path in arguments.validate:
            for message in validate_baseline_file(path):
                sys.stderr.write(message + "\n")
                status = 1
        return status
    sys.stdout.write(schema_text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
