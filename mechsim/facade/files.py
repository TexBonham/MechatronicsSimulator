"""File kinds and validation behind the facade's validate, read and write operations (FAC-010, FAC-017, DES-036)."""

from __future__ import annotations

from collections.abc import Callable
from pathlib import Path, PurePath
from typing import Any

from pydantic import ValidationError

from mechsim.builder import BuildError, build
from mechsim.builder.preflight import design_problems
from mechsim.design.chip import validate_chip_file
from mechsim.design.schema import DesignError, design_materials, load_design, validate_design_file, yaml_loader
from mechsim.integrity.config import FILE_NAME as INTEGRITY_FILE_NAME
from mechsim.integrity.config import load_config
from mechsim.integrity.fea_import import FeaImportError, load_result
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.service import RulesReport, rules_for_build
from mechsim.library.registry import Registry, default_registry
from mechsim.library.schema import CatalogError, load_catalog_file
from mechsim.materials.database import MaterialSet
from mechsim.materials.schema import MaterialError, load_material_file
from mechsim.physics.neutral import from_yaml
from mechsim.schema_base import format_errors
from mechsim.testing.baseline import validate_baseline_file
from mechsim.testing.runner import RunnerError, Services, prepare
from mechsim.testing.schema import ROOT, CaseError, load_test_case, validate_suite_file, validate_test_case_file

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


def design_rule_errors(case_path: Path, designs_root: Path, runner: Services | None = None) -> list[str]:
    """`mechsim validate` on a test case (INT-038): the case resolves every open value, so its design is built with
    the caller's services (the run's builder, registry and rules hook; without a runner, the pure Python builder on
    the shipped catalog) and the design rules run. Each flagged `fail` row, a rule that cannot be evaluated, a case
    that does not prepare, a design that does not build or a build that needs the compiled core when it is not built
    (the rules then were not checked) is an error line; a design without `rules:` gives none."""
    try:
        case = load_test_case(case_path, designs_root)
    except CaseError as error:
        return [f"{case_path}: design rules not evaluated, the case does not prepare: {error}"]
    config_path = designs_root / case.design.name / INTEGRITY_FILE_NAME
    if not config_path.is_file():
        return []
    try:
        if len(load_config(config_path).rules) == 0:
            return []
    except IntegrityError as error:
        return [f"{case_path}: design rules: {error}"]
    registry = None
    if runner is not None:
        registry = runner.registry
    try:
        prepared = prepare(case_path, designs_root=designs_root, registry=registry)
    except (RunnerError, DesignError) as error:
        return [f"{case_path}: design rules not evaluated, the case does not prepare: {error}"]
    try:
        if runner is not None:
            built: Any = runner.builder(prepared.design, prepared.case.physics.adapter)
        else:
            built = build(prepared.design, default_registry(), design_materials(prepared.design))
        hook: Callable[[Any, Path], RulesReport | None] = rules_for_build
        if runner is not None and runner.rules is not None:
            hook = runner.rules
        report = hook(built, designs_root)
    except (RunnerError, BuildError, DesignError, MaterialError) as error:
        return [f"{case_path}: design rules not evaluated, the design does not build: {error}"]
    except ImportError as error:
        if error.name not in CORE_MODULES:
            raise
        return [f"{case_path}: design rules not evaluated, the compiled core is not built: {error}"]
    except IntegrityError as error:
        return [f"{case_path}: {error}"]
    if report is None:
        return []
    return [f"{case_path}: {line}" for line in report.failures()]


def _registry(runner: Services | None) -> Registry:
    """The run's catalog: the runner's, else the shipped one."""
    if runner is None or runner.registry is None:
        return default_registry()
    return runner.registry


def case_design_problems(case_path: Path, designs_root: Path, runner: Services | None = None) -> list[str]:
    """What a run would refuse in the design a valid test case names (DES-058), its open values closed by the case: a
    closed value the design cannot take, else the design's problems. A case that leaves a value to `--set` has its
    design checked as written."""
    registry = _registry(runner)
    try:
        design = prepare(case_path, designs_root=designs_root, registry=registry).design
    except (RunnerError, DesignError) as error:
        refused = [line for line in str(error).splitlines() if ": unresolved " not in line]
        if len(refused) > 0:
            return [
                f"{case_path}: its values do not fit the design: {line.removeprefix(f'{case_path}: ')}"
                for line in refused
            ]
        name = load_test_case(case_path, designs_root).design.name
        design = load_design(designs_root / name / "design.yaml", registry)
    return [f"{case_path}: design '{design.name}': {line}" for line in design_problems(design, registry)]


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
    path: Path, designs_root: Path, runner: Services | None = None, *, preflight: bool = True
) -> tuple[str | None, list[str]]:
    """The file's kind and every error in it. `preflight`: a design that passes its schema, and the design of a case,
    is checked for what a run would refuse (DES-058); a file about to be written is checked against its schema alone
    (FAC-017)."""
    try:
        kind = file_kind(path)
    except Exception as error:
        return None, [f"{path}: YAML parse error: {error}"]
    if kind == "chip":
        return kind, validate_chip_file(path)
    if kind == "case":
        errors = validate_test_case_file(path, designs_root)
        if len(errors) == 0 and preflight:
            errors = case_design_problems(path, designs_root, runner)
        if len(errors) == 0:
            errors = design_rule_errors(path, designs_root, runner)
        return kind, errors
    if kind == "baseline":
        return kind, validate_baseline_file(path)
    if kind == "suite":
        return kind, validate_suite_file(path)
    if kind == "design":
        registry = _registry(runner)
        errors = validate_design_file(path, registry)
        if len(errors) == 0 and preflight:
            errors = [f"{path}: {line}" for line in design_problems(load_design(path, registry), registry)]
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
            load_config(path)
        except IntegrityError as error:
            return kind, [str(error)]
        return kind, []
    if kind == "fea_result":
        try:
            load_result(path)
        except FeaImportError as error:
            return kind, [str(error)]
        return kind, []
    if kind == "catalog":
        try:
            load_catalog_file(path)
        except CatalogError as error:
            return kind, [str(error)]
        return kind, []
    return None, [
        f"{path}: not a design, test case, suite, catalog, chip, baseline, material, physics model, integrity or FEA "
        "result file"
    ]
