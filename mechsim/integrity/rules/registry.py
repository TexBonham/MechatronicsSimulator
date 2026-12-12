"""Design rule registry (INT-038, mirroring INT-001): every module in `mechsim.integrity.rules` that defines `RULE`
(the interface, registry and hook modules aside),
plus the entry point group `mechsim.design_rules`, so a new rule is a module and nothing else."""

from __future__ import annotations

import importlib
import pkgutil
from importlib.metadata import entry_points

from mechsim.integrity import rules
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.rules.plugin import DesignRule

ENTRY_POINT_GROUP = "mechsim.design_rules"
INFRASTRUCTURE = ("plugin", "registry", "service")


def _add(found: dict[str, DesignRule], candidate: object, origin: str) -> None:
    if not isinstance(candidate, type) or not issubclass(candidate, DesignRule):
        raise IntegrityError(f"{origin}: RULE is not a DesignRule subclass")
    instance = candidate()
    if instance.name in found:
        raise IntegrityError(f"{origin}: duplicate design rule name {instance.name!r}")
    found[instance.name] = instance


def discover() -> dict[str, DesignRule]:
    """Every registered design rule by name, in name order."""
    found: dict[str, DesignRule] = {}
    for module_info in sorted(pkgutil.iter_modules(rules.__path__), key=lambda info: info.name):
        if module_info.name.startswith("_") or module_info.name in INFRASTRUCTURE:
            continue
        module = importlib.import_module(f"{rules.__name__}.{module_info.name}")
        if hasattr(module, "RULE"):
            _add(found, module.RULE, module.__name__)
    for point in sorted(entry_points(group=ENTRY_POINT_GROUP), key=lambda item: item.name):
        _add(found, point.load(), f"entry point {point.name}")
    return dict(sorted(found.items()))
