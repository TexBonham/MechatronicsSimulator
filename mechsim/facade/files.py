"""File kinds and validation behind the facade's validate, read and write operations (FAC-010, FAC-017, DES-036)."""

from __future__ import annotations

import functools
import re
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path, PurePath
from typing import Any

from pydantic import ValidationError

from mechsim.builder import BuildError, build
from mechsim.builder.likely_mistakes import CHECK_FAILED as LOOK_FAILED
from mechsim.builder.likely_mistakes import WARNING, design_warnings, start_warnings
from mechsim.builder.preflight import CHECK_FAILED, design_problems
from mechsim.design.chip import validate_chip_file
from mechsim.design.schema import (
    DESIGN_FILE,
    Design,
    DesignError,
    catalog_beside,
    design_materials,
    design_registry,
    in_a_designs_catalog,
    load_design,
    read_design,
    yaml_loader,
)
from mechsim.integrity.config import FILE_NAME as INTEGRITY_FILE_NAME
from mechsim.integrity.config import load_config
from mechsim.integrity.fea_import import FeaImportError, load_result
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.service import RulesReport, rules_for_build
from mechsim.library.registry import Registry, RegistryError, check_catalog_file, default_registry
from mechsim.library.schema import CatalogError
from mechsim.materials.database import MaterialSet
from mechsim.materials.schema import MaterialError, load_material_file
from mechsim.physics.neutral import from_yaml
from mechsim.schema_base import format_errors, one_line
from mechsim.testing.baseline import validate_baseline_file
from mechsim.testing.runner import (
    Prepared,
    RunnerError,
    Services,
    design_as_run,
    design_without,
    emulated_problems,
    joint_starts,
    prepare,
    start_problems,
    variant_problems,
)
from mechsim.testing.schema import (
    DESIGN_REFUSED,
    DESIGNS_ROOT,
    ROOT,
    Case,
    CaseError,
    load_test_case,
    validate_suite_file,
    validate_test_case_file,
)

MATERIALS_DIR = (ROOT / "mechsim" / "materials" / "data").resolve()
WRITABLE_KINDS = ("design", "case")


def confine[P: PurePath](root: P, path: P, resolve: Callable[[P], P]) -> P | None:
    """`path` (relative to the resolved `root` unless absolute) resolved by `resolve`, or None when it lies outside
    `root` (FAC-017, FAC-021, FAC-022): under another anchor (a Windows drive or share, or a drive-relative `a:x`, which
    joining onto the root does not anchor there), or when resolving it raises `OSError` (on Windows a drive that does
    not exist): a path that cannot be resolved is never inside."""
    candidate = path
    if not path.is_absolute():
        candidate = root / path
    try:
        resolved = resolve(candidate)
    except OSError:
        return None
    if not resolved.is_relative_to(root):
        return None
    return resolved


def kind_of_text(path: Path, text: str) -> str | None:
    """design, case, suite, catalog, chip, baseline, material, material overrides, physics model, integrity or
    fea_result (INT-034: `schema_version`, `design_version` and `members`); None
    when it is none of them. Chips, materials, physics models and integrity configurations (`integrity.yaml`, INT-002)
    by location and name, the others by their top-level keys."""
    if path.name == "chip.yaml":
        return "chip"
    if path.name == INTEGRITY_FILE_NAME:
        return "integrity"
    if path.name.startswith("physics_model.") and path.suffix == ".yaml":
        return "physics_model"
    if path.resolve().parent == MATERIALS_DIR:
        return "material"
    data: Any = yaml_loader().load(text)
    if not isinstance(data, dict):
        return None
    keys = set(data)
    if "criteria" in keys:
        return "case"
    if {"suite", "entries"} <= keys:
        return "baseline"
    if {"cases", "baseline"} <= keys:
        return "suite"
    if {"types", "parts"} <= keys:
        return "catalog"
    if "material_overrides" in keys:
        return "material_overrides"
    if {"bodies", "joints"} <= keys:
        return "design"
    if {"schema_version", "design_version", "members"} <= keys:
        return "fea_result"
    return None


def file_kind(path: Path) -> str | None:
    return kind_of_text(path, path.read_text(encoding="utf-8"))


# A build that solves a lumped chain imports the compiled core (`builder.structure`, INV-023); without it the import
# raises `mechsim._core.CoreNotBuiltError` (an ImportError naming the extension), which cannot be imported here.
CORE_MODULES = ("mechsim._core", "mechsim._core_ext")


class DesignLines:
    """What one `validate` call has found in each design as its cases leave it, so that a folder of cases of one design
    has it checked and built once: lines by what was asked, the design's folder and its own text."""

    def __init__(self) -> None:
        self._found: dict[tuple[str, ...], list[str]] = {}

    def of(self, design: Design, asked: tuple[str, ...], find: Callable[[], list[str]]) -> list[str]:
        key = (*asked, str(design._source_dir), design.model_dump_json())
        if key not in self._found:
            self._found[key] = find()
        return self._found[key]


def design_rule_errors(
    case_path: Path,
    designs_root: Path,
    runner: Services | None = None,
    prepared: Prepared | None = None,
    known: DesignLines | None = None,
) -> list[str]:
    """`mechsim validate` on a test case (INT-038): the case resolves every open value, so its design is built with
    the caller's services (the run's builder, registry and rules hook; without a runner, the pure Python builder on
    the shipped catalog) and the design rules run. Each flagged `fail` row, a rule that cannot be evaluated, a case
    that does not prepare, a design that does not build or a build that needs the compiled core when it is not built
    (the rules then were not checked) is an error line; a design without `rules:` gives none. `prepared` is the case
    when the caller has prepared it, `known` what the call has found so far."""
    if prepared is not None:
        name = prepared.case.design.name
    else:
        try:
            name = load_test_case(case_path, designs_root, base_registry(runner)).design.name
        except CaseError as error:
            return [f"{case_path}: design rules not evaluated, the case does not prepare: {error}"]
    config_path = designs_root / name / INTEGRITY_FILE_NAME
    if not config_path.is_file():
        return []
    try:
        if len(load_config(config_path, catalog_beside(config_path.parent, base_registry(runner))).rules) == 0:
            return []
    except (IntegrityError, DesignError) as error:
        return [f"{case_path}: design rules: {error}"]
    if prepared is None:
        registry = None
        if runner is not None:
            registry = runner.registry
        try:
            prepared = prepare(case_path, designs_root=designs_root, registry=registry)
        except (RunnerError, DesignError) as error:
            return [f"{case_path}: design rules not evaluated, the case does not prepare: {error}"]
    design, adapter = prepared.design, prepared.case.physics.adapter
    if known is None:
        known = DesignLines()
    lines = known.of(design, ("rules", adapter), lambda: _rule_lines(design, adapter, designs_root, runner))
    return [f"{case_path}: {line}" for line in lines]


def _rule_lines(design: Design, adapter: str, designs_root: Path, runner: Services | None) -> list[str]:
    try:
        if runner is not None:
            built: Any = runner.builder(design, adapter)
        else:
            built = build(design, design_registry(design), design_materials(design))
        hook: Callable[[Any, Path], RulesReport | None] = rules_for_build
        if runner is not None and runner.rules is not None:
            hook = runner.rules
        report = hook(built, designs_root)
    except (RunnerError, BuildError, DesignError, MaterialError) as error:
        return [f"design rules not evaluated, the design does not build: {error}"]
    except ImportError as error:
        if error.name not in CORE_MODULES:
            raise
        return [f"design rules not evaluated, the compiled core is not built: {error}"]
    except IntegrityError as error:
        return [str(error)]
    if report is None:
        return []
    return list(report.failures())


def base_registry(runner: Services | None) -> Registry:
    """What a design's own catalog folder joins (DES-060): the runner's registry, else the shipped one."""
    if runner is None or runner.registry is None:
        return default_registry()
    return runner.registry


# What `validate` found in a file: its path, its kind and its errors, one line each.
type Entry = tuple[Path, str | None, list[str]]

AS_SAID = "does not load, as said of the file itself"
REFUSED_AS_SAID = "is refused by a run, as said of the file itself"

# The words before a catalog error in the entry of a design, of its integrity file and of its cases.
_CATALOG_ERROR = re.compile(r"((?:.*?: )?catalog: )(.*)")


def _designs_told_once(entries: Sequence[Entry], folders: Sequence[Path]) -> list[Entry]:
    """The entries, a case's error that its design does not load, or that a run refuses it, cut to one that names the
    design's file, when that file's own entry has it (FAC-010, DES-058)."""
    refused = {
        path.parent.resolve() / path.name: (path, kind, errors)
        for path, kind, errors in entries
        if kind in ("design", None) and len(errors) > 0
    }
    out: list[Entry] = []
    for path, kind, errors in entries:
        if kind == "case":
            errors = _without_its_problems(path, _without_its_design(path, errors, refused), refused, folders)
        out.append((path, kind, errors))
    return out


def _without_its_design(case: Path, lines: list[str], refused: Mapping[Path, Entry]) -> list[str]:
    """A design's error begins on the line that says so and goes on to the next of the case's own lines."""
    head = f"{case}: {DESIGN_REFUSED}"
    told: list[str] = []
    said: list[str] = []
    for line in [*lines, f"{case}: "]:
        if len(said) > 0 and line.startswith(f"{case}: "):
            told.extend(_design_told_elsewhere(case, said, refused))
            said = []
        if line.startswith(head) or len(said) > 0:
            said.append(line.removeprefix(head))
        else:
            told.append(line)
    return told[:-1]


def _design_told_elsewhere(case: Path, said: list[str], refused: Mapping[Path, Entry]) -> list[str]:
    """An entry that could not tell the file for a design has the case's error only when its lines are the same."""
    whole = [f"{case}: {DESIGN_REFUSED}{said[0]}", *said[1:]]
    folder, named, _ = said[0].partition(f"{DESIGN_FILE}: ")
    if named == "":
        return whole
    design = Path(folder) / DESIGN_FILE
    entry = refused.get(design.parent.resolve() / design.name)
    if entry is None:
        return whole
    shown, kind, lines = entry
    own = {line.removeprefix(f"{shown}: ") for line in lines}
    if kind != "design" and not own.issuperset(line.removeprefix(f"{design}: ") for line in said):
        return whole
    return [f"{case}: design: {shown} {AS_SAID}"]


# A line of a case about its design whatever the case (`_design_lines`).
_OF_A_DESIGN = re.compile(r"design '([^']+)': (.*)")


def _without_its_problems(
    case: Path, lines: list[str], refused: Mapping[Path, Entry], folders: Sequence[Path]
) -> list[str]:
    """What a run refuses of the design whatever the case is told of the design's file, once that very file's entry has
    the line; a line from a value the case gives names the value (`_design_lines`) and stays the case's."""
    told: list[str] = []
    for line in lines:
        found = None
        if line.startswith(f"{case}: "):
            found = _OF_A_DESIGN.fullmatch(line.removeprefix(f"{case}: "))
        if found is not None:
            design = _design_with(found.group(1), found.group(2), refused, folders)
            if design is not None:
                line = f"{case}: design: {design} {REFUSED_AS_SAID}"
        if line not in told:
            told.append(line)
    return told


def _design_with(name: str, said: str, refused: Mapping[Path, Entry], folders: Sequence[Path]) -> Path | None:
    """The file of the design `name` as its cases were checked against it, when its entry has the line `said`: the one
    named beside them (`folders`), else the shipped one. Another file of the design's name is another design."""
    beside = [folder for folder in folders if folder.resolve().name == name]
    place = [*beside, DESIGNS_ROOT / name][0].resolve() / DESIGN_FILE
    if place not in refused:
        return None
    shown, kind, lines = refused[place]
    # A line may name the file, spelled from the current folder for its entry and from the designs folder here.
    spelled = re.compile("|".join(re.escape(str(path)) for path in (shown.absolute(), shown)))

    def plain(line: str) -> str:
        return spelled.sub(lambda _: str(place), line)

    if kind == "design" and plain(said) in {plain(line.removeprefix(f"{shown}: ")) for line in lines}:
        return shown
    return None


def likely_mistakes(design: Design, registry: Registry) -> list[str]:
    """What is likely wrong in a design that a run takes (DES-061); nothing for one that a run refuses, whose errors
    `validate` tells first."""
    if len(design_problems(design, registry)) > 0:
        return []
    return design_warnings(design, registry)


def warnings_told_once(entries: Sequence[Entry], folders: Sequence[Path] = ()) -> list[list[str]]:
    """The warnings of each entry (path, kind, warnings) of one command: what the design's file alone brings is told of
    that file, and not again of its cases, or without an entry of it of the first case that has it (DES-061)."""
    # A look that failed takes an entry's kind, not the lines of the others: the file's name tells a design.
    designs = {
        path.parent.resolve() / path.name: (path, "design", warnings)
        for path, _, warnings in entries
        if path.name == DESIGN_FILE and len(warnings) > 0
    }
    of_cases: set[str] = set()
    out: list[list[str]] = []
    for path, _, warnings in entries:
        told: list[str] = []
        for line in warnings:
            said = line.removeprefix(f"{path}: {WARNING}")
            found = _OF_A_DESIGN.fullmatch(said)
            if found is not None:
                if said in of_cases or _design_with(found.group(1), WARNING + found.group(2), designs, folders):
                    continue
                of_cases.add(said)
            told.append(line)
        out.append(told)
    return out


def told_once(entries: Sequence[Entry], folders: Sequence[Path] = ()) -> list[list[str]]:
    """The errors of each entry (path, kind, errors) of one command: what is wrong with a design that does not load is
    told of its file and not again of its cases, and each line that a refused catalog file's own entry has is cut to
    one that names the file (DES-060); a line that entry does not have stays. The catalog files are told by the paths
    the entries and `folders`, those of designs named beside them, may spell them with."""
    entries = _designs_told_once(entries, folders)
    refused = [(path, errors) for path, kind, errors in entries if kind in ("catalog", None) and len(errors) > 0]
    spelled: dict[str, Path] = {}
    shown: dict[Path, str] = {}
    for path, _ in refused:
        place = path.parent.resolve() / path.name
        shown.setdefault(place, str(path))
        for spelling in (path, path.absolute(), place):
            spelled[str(spelling)] = place
        for folder in (*(entry[0].parent for entry in entries), *folders):
            if place.is_relative_to(folder.resolve()):
                spelled[str(folder / place.relative_to(folder.resolve()))] = place
    if len(spelled) == 0:
        return [errors for _, _, errors in entries]
    longest_first = "|".join(re.escape(text) for text in sorted(spelled, key=len, reverse=True))
    names = re.compile(rf"(?<![^\s'\"(])(?:{longest_first})(?!\w)")

    def plain(line: str) -> str:
        return names.sub(lambda found: str(spelled[found.group()]), line)

    said: dict[Path, set[str]] = {place: set() for place in shown}
    for path, errors in refused:
        said[spelled[str(path)]].update(plain(line) for line in errors)
    return [_cut(errors, spelled.get(str(path)), names, spelled, shown, said, plain) for path, _, errors in entries]


def _cut(
    errors: list[str],
    own: Path | None,
    names: re.Pattern[str],
    spelled: Mapping[str, Path],
    shown: Mapping[Path, str],
    said: Mapping[Path, set[str]],
    plain: Callable[[str], str],
) -> list[str]:
    told: list[str] = []
    cut: list[str] = []
    going_on: set[str] = set()
    for line in errors:
        head, text = "", line
        found = _CATALOG_ERROR.match(line)
        if found is not None:
            head, text = found.groups()
        named = dict.fromkeys(spelled[name] for name in names.findall(text))
        there = [place for place in named if place != own and plain(text) in said[place]]
        if len(there) > 0:
            going_on = set().union(*(said[place] for place in there))
            files = ", ".join(shown[place] for place in there)
            line = f"{head}{files} {AS_SAID}"
            if line not in cut:
                cut.append(line)
                told.append(line)
        elif plain(text) not in going_on:
            going_on = set()
            told.append(line)
    return told


def _case_errors(
    path: Path,
    designs_root: Path,
    runner: Services | None,
    preflight: bool,
    known: DesignLines,
    warned: list[str] | None = None,
) -> list[str]:
    """What a run would refuse of a valid test case (TST-030) and of the design it names (DES-058), its open values
    closed by the case: a closed value the design cannot take, else what the case's own run, sweeps and variations are
    refused for, with the design's problems, else its design rules (INT-038). A case that leaves a value to `--set` is
    checked as written, with its design, but for its sweeps and variations. `warned` takes the likely mistakes
    (DES-061)."""
    if not preflight:
        return design_rule_errors(path, designs_root, runner)
    registry = base_registry(runner)
    prepared: Prepared | None = None
    try:
        prepared = prepare(path, designs_root=designs_root, registry=registry)
        written, design = prepared.case, prepared.design
        told = start_problems(written, design)
        told.extend(variant_problems(prepared, designs_root, registry, told))
    except (RunnerError, DesignError) as error:
        refused = [line for line in str(error).splitlines() if ": unresolved " not in line]
        if len(refused) > 0:
            return [f"{path}: its values do not fit the design: {line.removeprefix(f'{path}: ')}" for line in refused]
        written = load_test_case(path, designs_root, registry)
        design = load_design(designs_root / written.design.name / DESIGN_FILE, registry)
        told = start_problems(written, design)
    errors = [f"{path}: {line}" for line in told]
    lines = _design_lines(written, design, designs_root, registry, prepared, known, ("problems", design_problems))
    if len(lines) > 0:
        return [*errors, *(f"{path}: {line}" for line in lines)]
    if warned is not None:
        likely = _design_lines(written, design, designs_root, registry, prepared, known, ("warnings", design_warnings))
        likely.extend(start_warnings(design, design_registry(design, registry), joint_starts(written)))
        warned.extend(f"{path}: {WARNING}{line}" for line in likely)
    if prepared is not None and runner is not None and len(told) == 0:
        asked = ("emulated", prepared.case.model_dump_json(include={"controller_mode", "faults", "physics", "rates"}))
        try:
            refused = known.of(design, asked, functools.partial(emulated_problems, prepared.case, design, runner))
        except (RunnerError, BuildError, DesignError, MaterialError) as error:
            return [*errors, f"{path}: design '{design.name}' does not build: {one_line(error)}"]
        errors.extend(f"{path}: {line}" for line in refused)
    return [*errors, *design_rule_errors(path, designs_root, runner, prepared, known)]


def _design_lines(
    case: Case,
    design: Design,
    designs_root: Path,
    registry: Registry,
    prepared: Prepared | None,
    known: DesignLines,
    check: tuple[str, Callable[[Design, Registry], list[str]]],
) -> list[str]:
    """What `check` says of the case's design as a run of the case takes it: what it refuses, or what is likely wrong.
    A line the design's file alone does not say comes from what the case gives, and names it: each value without which
    it is gone, else all of them."""
    asks, said_of = check

    def find(asked: Design) -> list[str]:
        return known.of(asked, (asks,), lambda: said_of(asked, design_registry(asked, registry)))

    lines = find(design_as_run(case, design))
    if len(lines) == 0 or prepared is None:
        return [f"design '{design.name}': {line}" for line in lines]
    alone = find(load_design(designs_root / case.design.name / DESIGN_FILE, registry))
    given = prepared.written.parameters
    without: dict[str, list[str]] = {}
    if not set(alone).issuperset(lines):
        for name in given:
            try:
                without[name] = find(design_as_run(case, design_without(prepared, name)))
            except (RunnerError, DesignError):
                without[name] = []  # The design does not load without it.
    told: list[str] = []
    for line in lines:
        head = f"design '{design.name}'"
        if line not in alone:
            behind = [name for name in given if line not in without[name]] or list(given)
            values = ", ".join(f"{name} = {given[name]}" for name in behind)
            head = f"{head} with {values or 'its open values at their defaults'}"
        told.append(f"{head}: {line}")
    return told


def _with_design_option(path: Path, errors: list[str]) -> list[str]:
    """The errors of a case, the one for a design that is not in the designs folder with where to give its file."""
    missing = f"{path}: design.name: no design file "
    advice = "if the design lies elsewhere, add `--design <folder>/<name>/design.yaml`"
    told: list[str] = []
    for line in errors:
        if line.startswith(missing):
            line = f"{line}: {advice}"
        told.append(line)
    return told


def other_design(path: Path, design: Path) -> str | None:
    """Why the case at `path` is not one of the design file `design` (`validate --design`, FAC-010): both names, or
    None for its own case and for a file that is no case or names no design (its validation says so)."""
    try:
        if file_kind(path) != "case":
            return None
        data: Any = yaml_loader().load(path.read_text(encoding="utf-8"))
        named = data["design"]["name"]
    except Exception:
        return None
    given = design.resolve().parent.name
    if not isinstance(named, str) or named == given:
        return None
    return (
        f"{path}: design.name: the case is for design '{named}', --design names '{given}' ({design}); a design's "
        "folder has the design's name"
    )


def validate_file(
    path: Path,
    designs_root: Path,
    runner: Services | None = None,
    *,
    preflight: bool = True,
    known: DesignLines | None = None,
    warned: list[str] | None = None,
) -> tuple[str | None, list[str]]:
    """The file's kind and every error in it, one line an item; no kind where the check of the design failed itself, as
    for a file that cannot be read: the command then ends with an error and not with a refusal. `preflight`: a design
    that passes its schema, and the design of a case, is checked for what a run would refuse (DES-058); a file about to
    be written is checked against its schema alone (FAC-017). `known` carries what one call has found from file to
    file. `warned` takes what is likely wrong in a design or a case without an error (DES-061), one line an item; a look
    for it that failed itself is an error of the check as well, and the others' lines stand beside it."""
    likely: list[str] = []
    kind, errors = _errors_of(path, designs_root, runner, preflight, known or DesignLines(), likely)
    if len(errors) == 0:
        failed = [line for line in likely if LOOK_FAILED in line]
        if len(failed) > 0:
            kind, errors = None, [f"{path}: {line.removeprefix(f'{path}: {WARNING}')}" for line in failed]
        if warned is not None:
            warned.extend(lines_of([line for line in likely if line not in failed]))
    return kind, lines_of(errors)


def lines_of(errors: Sequence[str]) -> list[str]:
    return [line for error in errors for line in error.splitlines()]


def _errors_of(
    path: Path, designs_root: Path, runner: Services | None, preflight: bool, known: DesignLines, warned: list[str]
) -> tuple[str | None, list[str]]:
    try:
        kind = file_kind(path)
    except Exception as error:
        return None, [f"{path}: YAML parse error: {one_line(error)}"]
    if kind is None and in_a_designs_catalog(path):
        kind = "catalog"
    if kind == "chip":
        return kind, validate_chip_file(path)
    if kind == "case":
        errors = validate_test_case_file(path, designs_root, base_registry(runner))
        if len(errors) == 0:
            errors = _case_errors(path, designs_root, runner, preflight, known, warned)
        if any(CHECK_FAILED in line for line in errors):
            kind = None
        return kind, _with_design_option(path, errors)
    if kind == "baseline":
        return kind, validate_baseline_file(path)
    if kind == "suite":
        return kind, validate_suite_file(path)
    if kind == "design":
        design, errors = read_design(path, base_registry(runner))
        if design is not None and preflight:
            lines = known.of(design, ("problems",), lambda: design_problems(design, design_registry(design)))
            errors = [f"{path}: {line}" for line in lines]
            if any(line.startswith(CHECK_FAILED) for line in lines):
                kind = None
            likely = known.of(design, ("warnings",), lambda: design_warnings(design, design_registry(design)))
            warned.extend(f"{path}: {WARNING}{line}" for line in likely)
        return kind, errors
    if kind == "material":
        try:
            load_material_file(path)
        except MaterialError as error:
            return kind, [str(error)]
        return kind, []
    if kind == "material_overrides":
        try:
            MaterialSet.from_files(path)
        except MaterialError as error:
            return kind, [str(error)]
        return kind, []
    if kind == "physics_model":
        try:
            from_yaml(path.read_text(encoding="utf-8"))
        except ValidationError as error:
            return kind, [f"{path}: {message}" for message in format_errors(error)]
        return kind, []
    if kind == "integrity":
        try:
            load_config(path, catalog_beside(path.parent, base_registry(runner)))
        except IntegrityError as error:
            return kind, [str(error)]
        except DesignError as error:
            return kind, [f"{path}: {line}" for line in str(error).splitlines()]
        return kind, []
    if kind == "fea_result":
        try:
            load_result(path)
        except FeaImportError as error:
            return kind, [str(error)]
        return kind, []
    if kind == "catalog":
        try:
            check_catalog_file(path, base_registry(runner))
        except (CatalogError, RegistryError) as error:
            return kind, [str(error)]
        return kind, []
    return None, [
        f"{path}: not a design, test case, suite, catalog, chip, baseline, material, physics model, integrity or FEA "
        "result file"
    ]
