"""The plain texts (SCO-013) of approximation lines that come as text alone: the signal layer's notes, which are C++ and
reach Python as recorded events, and the lines of `mechsim.builder` and `mechsim.integrity.table`. One entry per kind of
line; a line of no kind here stays its detail alone, which a test over the C++ sources and over runs refuses."""

from __future__ import annotations

import re
from collections.abc import Callable, Iterable, Mapping

from mechsim.run_lines import Approximation, Plain, number_text

_LISTED = 60


def _unused_values(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    names = re.findall(r"(\w+) \(tier '", found["values"])
    listed = ", ".join(names)
    if len(listed) > _LISTED:
        listed = f"{names[0]} and {len(names) - 1} more"
    return Plain(
        "the file gives the values in brackets for a higher `tier` than the part states, so they change nothing. If "
        "they should count, raise the part's `tier`.",
        "Part",
        ((found["name"], listed),),
    )


def _component_masses(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    return Plain(
        f"The components' own masses, {float(found['mass']):.3g} kg in {found['count']} of them, weigh nothing here "
        "unless you counted them into a body's `mass_properties`. If they matter, put them there; this line stays when "
        "you have."
    )


def _window(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    return Plain(
        f"Strength, bending and loads are judged from {found['start']} s on; what they were before is recorded and "
        "fails nothing. Nothing to do: `evaluate_from` under the case's `integrity` sets the time."
    )


def _damping(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    stated = found["stated"]
    kind = kinds.get(found["name"], "Flexible body")
    here = f"{float(found['here']):.2g}"
    text = (
        "in brackets the damping ratio you stated, then what that is with this run's load (one on a rope not "
        "counted); smaller means longer ringing. Nothing to do."
    )
    return Plain(text, kind, ((found["name"], f"{stated}, {here}"),))


def _member_mass(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    whole, section, own = [number_text(float(found[name])) for name in ("whole", "section", "own")]
    return Plain(
        "in brackets the weight: `section` plus `mass_properties`, or plus the shapes without them. State in "
        "`mass_properties` only what the section leaves out.",
        "Flexible body",
        ((found["name"], f"{whole} kg: {section} and {own}"),),
    )


def _saturated(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    return Plain(
        "loaded past the overload limit, in brackets, the cell read that limit and no more, while the real load went "
        "higher. If that load is meant, take a cell with a higher limit.",
        "Load cell",
        ((found["name"], f"{number_text(float(found['limit']))} N"),),
    )


def _settling(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    return Plain(
        f"readings are right at once, where the first {found['count']} of a real one are not settled yet, after "
        "power-up and after each change of channel or gain. Let your firmware skip those.",
        "Component",
        ((found["name"], ""),),
    )


def _serial(found: re.Match[str], kinds: Mapping[str, str]) -> Plain:
    return Plain(
        f"Parts on a serial bus answer only as often as the controller runs, {found['rate']} times a second. "
        "Nothing to do."
    )


KINDS: tuple[tuple[re.Pattern[str], Callable[[re.Match[str], Mapping[str, str]], Plain]], ...] = (
    (
        re.compile(
            r"part '(?P<name>[^']+)' is at tier '[^']+'; its values above that tier are not used: (?P<values>.+)"
        ),
        _unused_values,
    ),
    (
        re.compile(r"component masses are in no body's mass, [^:]*: (?P<mass>\S+) kg in (?P<count>\d+) components"),
        _component_masses,
    ),
    (re.compile(r"integrity evaluation from (?P<start>\S+) s \(integrity\.evaluate_from\)"), _window),
    (
        re.compile(
            r"(?:flexible body|transmission) '(?P<name>[^']+)': damping ratio stated (?P<stated>.+?) (?:at|on) the .*"
            r"realised in this run (?P<here>\S+) "
        ),
        _damping,
    ),
    (
        re.compile(
            r"flexible body '(?P<name>[^']+)': weighs (?P<whole>\S+) kg in all, (?P<section>\S+) kg of it its "
            r"section's and (?P<own>\S+) kg the body's own"
        ),
        _member_mass,
    ),
    (
        re.compile(r"(?:.*: )?load cell '(?P<name>[^']+)' saturated at its overload limit (?P<limit>\S+) N "),
        _saturated,
    ),
    (
        re.compile(
            r"(?:.*: )?(?P<name>[^ ]+) \([^)]*\): the settling after power-up or a gain or channel change "
            r"\((?P<count>\S+) conversions\)"
        ),
        _settling,
    ),
    (
        re.compile(
            r"(?:.*: )?serial devices latch their registers and execute transactions at the controller's "
            r"(?P<rate>\S+) Hz ticks"
        ),
        _serial,
    ),
)


def known(detail: str, kinds: Mapping[str, str] | None = None) -> str:
    """The line with its plain text when its kind is one of `KINDS`, else as it came. `kinds` names what each
    transmission is ("Belt")."""
    for pattern, plain in KINDS:
        found = pattern.match(detail)
        if found is not None:
            return Approximation(detail, plain(found, kinds or {}))
    return detail


def with_known(details: Iterable[str]) -> tuple[str, ...]:
    return tuple(known(detail) for detail in details)


def own_lines(details: Iterable[str], kinds: Mapping[str, str] | None = None) -> tuple[Approximation | str, ...]:
    """The lines of another package of this program, each of a kind known here: one that is not, after a change of its
    wording, is a detail alone and printed and counted as that, and a test refuses it."""
    return tuple(known(detail, kinds) for detail in details)
