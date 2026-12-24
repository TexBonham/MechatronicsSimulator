"""The pre-run hook of the build-time design rules (INT-038): `rules_for_build(build, designs_root)` is wired by
`testing.core_driver.core_services` as `Services.rules` and called after the build and before the driver is made, so a
`fail` row ends `mechsim run` and `mechsim suite` before any simulation (invariant 7); `mechsim validate` on a test
case runs the same hook from the facade layer (`facade.files.design_rule_errors`). A design whose `integrity.yaml`
lists no `rules:` gets None and nothing changes."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from mechsim.design.schema import design_registry
from mechsim.integrity.config import FILE_NAME, IntegrityConfig, load_config
from mechsim.integrity.rules.plugin import NOT_JUDGED, RuleRow, rule_inputs
from mechsim.library.registry import Registry

if TYPE_CHECKING:
    from mechsim.builder.result import BuildResult


@dataclass(frozen=True)
class RuleResult:
    rule: str
    requirement: str
    severity: str
    row: RuleRow

    def line(self) -> str:
        """The row's report line; a row the rule did not judge (quantity `not_judged`) is its note alone."""
        row = self.row
        if row.quantity == NOT_JUDGED:
            return row.note
        verdict = "within the limit"
        if row.flagged:
            verdict = f"FLAGGED ({self.severity})"
        text = (
            f"design rule {self.rule} ({self.requirement}): {row.subject} {row.quantity} {row.value:.9g} against limit "
            f"{row.limit:.9g}: {verdict}"
        )
        if row.note != "":
            text = f"{text} [{row.note}]"
        return text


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
        """Every row as a JSON object; a not-judged row's value and limit are null."""
        return [
            {
                "rule": result.rule,
                "severity": result.severity,
                "subject": result.row.subject,
                "quantity": result.row.quantity,
                "value": _json_number(result.row, result.row.value),
                "limit": _json_number(result.row, result.row.limit),
                "flagged": result.row.flagged,
                "detail": dict(result.row.detail),
                "note": result.row.note,
            }
            for result in self.results
        ]


def _json_number(row: RuleRow, number: float) -> float | None:
    if row.quantity == NOT_JUDGED:
        return None
    return number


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


def rules_for_build(build: BuildResult, designs_root: Path, registry: Registry | None = None) -> RulesReport | None:
    """The runner's hook (`Services.rules`): the rules of `<designs_root>/<design name>/integrity.yaml` over the build;
    None without the file or without `rules:`. The designs root is the run's (`--design` moves it), as is the catalog
    the file's fastener grades are looked up in, `design_registry(design, registry)`."""
    path = designs_root / build.design.name / FILE_NAME
    if not path.is_file():
        return None
    return evaluate_rules(load_config(path, design_registry(build.design, registry)), build)
