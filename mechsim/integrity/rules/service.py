"""The pre-run hook of the build-time design rules (INT-038): `rules_for_build(build, designs_root)` is wired by
`testing.core_driver.core_services` as `Services.rules` and called after the build and before the driver is made, so a
`fail` row ends `mechsim run` and `mechsim suite` before any simulation (invariant 7); `validate_case` runs the same
rules for `mechsim validate` on a test case file. A design whose `integrity.yaml` lists no `rules:` gets None and
nothing changes."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from mechsim.integrity.config import FILE_NAME, IntegrityConfig, load_config
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import RuleRow, rule_inputs

if TYPE_CHECKING:
    from mechsim.builder.result import BuildResult


@dataclass(frozen=True)
class RuleResult:
    rule: str
    requirement: str
    severity: str
    row: RuleRow

    def line(self) -> str:
        row = self.row
        verdict = "within the limit"
        if row.flagged:
            verdict = f"FLAGGED ({self.severity})"
        return (
            f"design rule {self.rule} ({self.requirement}): {row.subject} {row.quantity} {row.value:.9g} against limit "
            f"{row.limit:.9g}: {verdict}"
        )


@dataclass(frozen=True)
class RulesReport:
    """Every rule row of a build, in configuration order."""

    results: tuple[RuleResult, ...]

    def failures(self) -> tuple[str, ...]:
        """One line per flagged row of a `fail` rule: rule, subject, value and limit (INT-038)."""
        return tuple(
            f"{result.line()}; the design fails before any simulation (INT-038)"
            for result in self.results
            if result.row.flagged and result.severity == "fail"
        )

    def lines(self) -> tuple[str, ...]:
        """The report lines a run carries: every row, flagged `warn` rows marked."""
        return tuple(result.line() for result in self.results)

    def to_json(self) -> list[dict[str, Any]]:
        return [
            {
                "rule": result.rule,
                "severity": result.severity,
                "subject": result.row.subject,
                "quantity": result.row.quantity,
                "value": result.row.value,
                "limit": result.row.limit,
                "flagged": result.row.flagged,
                "detail": dict(result.row.detail),
            }
            for result in self.results
        ]


def evaluate_rules(config: IntegrityConfig, build: BuildResult) -> RulesReport | None:
    """The listed rules over the build; None when the configuration lists none. A rule that cannot be evaluated
    raises `IntegrityError`."""
    entries = config.rule_entries()
    if len(entries) == 0:
        return None
    inputs = rule_inputs(build)
    results: list[RuleResult] = []
    for rule, severity, parameters in entries:
        for row in rule.evaluate(inputs, parameters):
            results.append(RuleResult(rule.name, rule.requirement, severity, row))
    return RulesReport(tuple(results))


def rules_for_build(build: BuildResult, designs_root: Path) -> RulesReport | None:
    """The runner's hook (`Services.rules`): the rules of `<designs_root>/<design name>/integrity.yaml` over the build;
    None without the file or without `rules:`. The designs root is the run's (`--design` moves it)."""
    path = designs_root / build.design.name / FILE_NAME
    if not path.is_file():
        return None
    return evaluate_rules(load_config(path), build)


def validate_case(case_path: Path, designs_root: Path) -> list[str]:
    """`mechsim validate` on a test case: the case resolves every open value, so its design is built and the design
    rules run; each flagged `fail` row, or a rule that cannot be evaluated, is an error line. No `rules:`: none."""
    from mechsim.builder import BuildError, build
    from mechsim.design.schema import DesignError, design_materials
    from mechsim.library.registry import default_registry
    from mechsim.materials.schema import MaterialError
    from mechsim.testing.runner import RunnerError, prepare

    try:
        prepared = prepare(case_path, designs_root=designs_root)
    except (RunnerError, DesignError):
        return []
    config_path = prepared.design_path.parent / FILE_NAME
    if not config_path.is_file():
        return []
    try:
        config = load_config(config_path)
        if len(config.rules) == 0:
            return []
        built = build(prepared.design, default_registry(), design_materials(prepared.design))
        report = evaluate_rules(config, built)
    except (BuildError, DesignError, MaterialError) as error:
        return [f"{case_path}: design rules: the design does not build: {error}"]
    except IntegrityError as error:
        return [f"{case_path}: {error}"]
    if report is None:
        return []
    return [f"{case_path}: {line}" for line in report.failures()]
