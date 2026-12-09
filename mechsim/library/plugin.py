"""Plugin resolution for signal-layer component types (LIB-009, ADR 0005, R-09).

A type resolves to its C++ built-in when `plugin.cpp` names one, to its Python class when only `plugin.python` is
given, and, when both are given, to the C++ built-in unless the run's `signals.slow_path` names the type. The Python
class is imported by name (`pkg.mod:Class`) from any importable package, so a user type ships as an installed
package (or one on `sys.path`); the registry has no per-design catalog folder. Every failure is a `PluginError`
naming the type, the module path and the cause, raised while the run is wired, before any step (invariant 7)."""

from __future__ import annotations

import importlib
from collections.abc import Collection, Iterable
from dataclasses import dataclass
from typing import Any

from mechsim.library.registry import Registry
from mechsim.library.schema import ComponentType

SIGNAL_METHODS = (
    "instance_name",
    "inputs",
    "outputs",
    "sample",
    "set_inputs",
    "latch_outputs",
    "output_values",
    "inject",
)
OPTIONAL_SIGNAL_METHODS = ("start", "begin_tick", "joint_drives", "take_notes")
LAYER_CALLS = ("begin_tick", "set_inputs", "sample", "latch_outputs", "take_notes", "output_values", "joint_drives")
SIGNAL_CATEGORIES = ("power", "safety", "sensor", "front_end", "driver", "actuator")


class PluginError(ValueError):
    """A plugin that cannot be resolved or loaded."""


@dataclass(frozen=True)
class SignalPlugin:
    """What one component type runs as: `cpp` the built-in's name, or `python` the class, called as
    `python(instance, params)`."""

    type_name: str
    cpp: str | None = None
    python: Any = None
    path: str | None = None


def import_plugin(type_name: str, path: str) -> Any:
    """The object `path` (`pkg.mod:Name`) names, imported by module name."""
    module_name, _, attribute = path.partition(":")
    if module_name == "" or attribute == "":
        raise PluginError(f"type '{type_name}': plugin.python '{path}': not of the form pkg.mod:Class")
    try:
        module = importlib.import_module(module_name)
    except Exception as error:
        raise PluginError(
            f"type '{type_name}': plugin.python '{path}': cannot import module '{module_name}': "
            f"{type(error).__name__}: {error}"
        ) from error
    if not hasattr(module, attribute):
        raise PluginError(
            f"type '{type_name}': plugin.python '{path}': module '{module_name}' has no attribute '{attribute}'"
        )
    return getattr(module, attribute)


def signal_component_class(type_name: str, path: str, base: type) -> Any:
    """The Python class of a signal-layer type: a subclass of `base` (the core's `SignalComponent`) defining every
    method the C++ interface declares pure (`SIGNAL_METHODS`)."""
    found = import_plugin(type_name, path)
    if not isinstance(found, type) or not issubclass(found, base):
        raise PluginError(f"type '{type_name}': plugin.python '{path}': not a SignalComponent subclass")
    inherited = set(base.__mro__)
    missing: list[str] = []
    for method in SIGNAL_METHODS:
        owner = next((klass for klass in found.__mro__ if method in vars(klass)), None)
        if owner is None or owner in inherited:
            missing.append(method)
    if len(missing) > 0:
        raise PluginError(f"type '{type_name}': plugin.python '{path}': lacks required method(s) {', '.join(missing)}")
    return found


def slow_path_problems(names: Collection[str], registry: Registry, instances: Iterable[tuple[str, str]]) -> list[str]:
    """Every problem of a `signals.slow_path` list against the run's catalog and the design's instances, given as
    (type, category) pairs: an entry named twice, one that is no catalog type, one without a `plugin.python`, and one
    that is the type of no signal-layer instance of the design (it would select nothing)."""
    used = {kind for kind, category in instances if category in SIGNAL_CATEGORIES}
    problems: list[str] = []
    seen: set[str] = set()
    for name in names:
        if name in seen:
            problems.append(f"signals.slow_path: type '{name}' is named more than once")
            continue
        seen.add(name)
        if not registry.has_type(name):
            problems.append(f"signals.slow_path: '{name}' is not a component type of the run's catalog")
            continue
        if registry.component_type(name).plugin.python is None:
            problems.append(f"signals.slow_path: type '{name}' has no plugin.python to run on the slow path")
            continue
        if name not in used:
            problems.append(f"signals.slow_path: type '{name}' is the type of no signal-layer instance of the design")
    return problems


def check_slow_path(names: Collection[str], registry: Registry, instances: Iterable[tuple[str, str]]) -> None:
    """`slow_path_problems` as one `PluginError`."""
    problems = slow_path_problems(names, registry, instances)
    if len(problems) > 0:
        raise PluginError("; ".join(problems))


def override_tier_problem(kind: ComponentType, part: str, tier: str, parameter: str) -> str | None:
    """Why an instance override of `parameter` is refused (LIB-016): on a signal-layer type, a parameter of a tier
    above the instance's selected `tier` (its part's) is not passed to the component, so the override would be
    recorded and not evaluated. None when the override is allowed."""
    if kind.category not in SIGNAL_CATEGORIES:
        return None
    if parameter in kind.tier_parameters(tier):
        return None
    for candidate in kind.tiers:
        if parameter in candidate.parameters:
            return (
                f"parameter {parameter!r} belongs to tier {candidate.name!r} of type {kind.name!r}, above the "
                f"instance's tier {tier!r} (part {part!r}); set it through a part at tier {candidate.name!r} "
                "(a user part if the catalog ships none)"
            )
    return None


def resolve_signal_plugin(component: ComponentType, slow_path: Collection[str], base: type) -> SignalPlugin:
    """The resolution rule of LIB-009 for one type."""
    plugin = component.plugin
    if plugin.cpp is not None and component.name not in slow_path:
        return SignalPlugin(component.name, cpp=plugin.cpp)
    if plugin.python is None:
        raise PluginError(f"signals.slow_path: type '{component.name}' has no plugin.python to run on the slow path")
    found = signal_component_class(component.name, plugin.python, base)
    return SignalPlugin(component.name, python=found, path=plugin.python)


def python_calls(found: type, base: type) -> int:
    """Calls into Python the signal layer makes per layer step on an instance of `found`: the methods of
    `LAYER_CALLS` it defines in Python (one it leaves to `base`, the C++ interface, is answered in C++)."""
    inherited = set(base.__mro__)
    count = 0
    for method in LAYER_CALLS:
        owner = next((klass for klass in found.__mro__ if method in vars(klass)), None)
        if owner is not None and owner not in inherited:
            count += 1
    return count
