"""Tier 1 integrity party setup (INT-023, INT-028, ADR 0010, round 5 rulings 27, 34, 35): the limits table the C++
party evaluates, from the build, the run's physics model and `integrity.yaml` beside the design file. Nothing
design-specific reaches C++: every limit arrives as data (invariant 2).

Tier 1 is on when `integrity.yaml` lists any of the checks `strength` (stress), `buckling` (buckling margin),
`deflection` or `fastener` (fastener load); listing `strength` at tier 2 adds the yield offset (ruling 35). The tier 2
entries `buckling_collapse` (INT-029) and `fastener_break` (INT-030) register the party too, for their requests. A
design without the file, or a file listing none of them, registers no party and runs as before."""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from mechsim.design.schema import design_registry
from mechsim.integrity.beam import effective_length_factor, hogging_intervals, own_weight_bound
from mechsim.integrity.checks.fastener import grade_load, rating
from mechsim.integrity.checks.strength import hogging_note
from mechsim.integrity.config import FILE_NAME, BreakingRating, IntegrityConfig, load_config
from mechsim.integrity.inputs import SPRINGS_PER_JOINT, member_axes, node_chains, section_properties
from mechsim.integrity.plugin import (
    IntegrityError,
    MaterialView,
    MemberInputs,
    NodeChain,
    Spread,
    Wrenches,
    magnitude,
)
from mechsim.library.registry import Registry
from mechsim.materials.database import MaterialSet
from mechsim.run_lines import Approximation, Plain, number_text
from mechsim.testing.schema import DESIGNS_ROOT

FORMAT = "mechsim-integrity-limits-1"
PARTY = "integrity"
MODEL_REQUESTS = "integrity.model_requests"
QUANTITIES = (("strength", "stress"), ("buckling", "buckling"), ("deflection", "deflection"), ("fastener", "fastener"))
YIELD_RULE = Approximation(
    "integrity tier 2 yield: placeholder plasticity rule (ruling 35): at the member end with the larger bending moment "
    "the nearest node spring takes the permanent offset (peak |M_n| - M_y) / k, M_y = sigma_y I_z / c_y, k = E I / l, "
    "M_n by statics over the half segment (its inertia neglected); planar bending about the member z axis",
    Plain(
        "A flexible body loaded past what its material bears stays bent, by a simple rule for its most loaded end. If "
        "one does, take it as the sign that it is too weak, not as the shape it would keep.",
        always=True,
    ),
)
NOT_EVALUATED = (
    "integrity tier 1: not evaluated on this adapter: its members are rigid (rulings 29 and 34; tier 1 runs on the "
    "native adapter)"
)


BUCKLING_COLLAPSE_RULE = (
    "integrity tier 2 buckling collapse (INT-029): at the first tick, from the evaluation start, at which a member's "
    "axial compression exceeds P_cr = pi^2 E I_min / (K L)^2, every node spring of the member goes from k to "
    "r k = {r:.6g} k for the rest of the run, once; r is the design's modelling choice (elastic post-buckling: a "
    "buckled column carries little more than P_cr), not a computed post-buckling stiffness"
)
BUCKLING_COLLAPSE_PLAIN = (
    "A flexible body pressed past its buckling load keeps {share} of its stiffness from then on: the "
    "`residual_stiffness_fraction` of `integrity.yaml`, not a computed value. Nothing to do."
)
FASTENER_BREAK_PLAIN = (
    "so that the joint can break, a very stiff spring stands in for a rigid one: under {design} N that gives by "
    "{sag}, and above {breaking} N the joint lets go. Nothing to do."
)
FASTENER_BREAK_LINE = (
    "integrity tier 2 fastener break (INT-030): fastening '{name}' built breakable: '{body}' welded to '{carrier}' in "
    "place of the rigid joint '{joint}' by an implicit 6-DOF spring-damper at the held body's centre of mass, sized "
    "for everything it holds at the reference configuration (composite M = {mass:.6g} kg, w = 2 pi {frequency:.0f} "
    "Hz: k = M w^2 = {stiffness:.6g} N/m, c = 2 M w; rotational K = I w^2, C = 2 I w, I the composite inertia tensor "
    "about the weld point); static sag under the composite's weight g / w^2 = {sag:.4g} m whatever M, and a load at "
    "lever arm d turns it by at most g / (d w^2) (I >= M d^2); deflection added under the design load {design:.6g} N: "
    "{design_sag:.3g} m, under the breaking load {breaking:.6g} N: {breaking_sag:.3g} m. Approximate: the composite "
    "is taken at the reference configuration (a subtree that moves far changes the true inertia; a payload released "
    "mid-run leaves the weld overdamped), and the weld is a {frequency:.0f} Hz element at the run's step (w h = "
    "{wh:.3g} at 1 ms: the scheme damps it, its static deflection is the only resolved effect). Released when its "
    "weld force exceeds the breaking load, after which the pair stays out of contact"
)


def breaking_load(name: str, entry: BreakingRating, registry: Registry | None = None) -> float:
    """A breakable fastening's breaking load (N): as given, else the catalog ultimate load of its class and size times
    the fastener count (LIB-039; `registry` the run's catalog, default the shipped one); an unknown class or size is an
    error."""
    if entry.breaking_load is not None:
        return float(entry.breaking_load)
    assert entry.grade is not None
    assert entry.size is not None
    assert entry.count is not None
    try:
        return grade_load(entry.grade, entry.size, "ultimate_load", registry) * entry.count
    except IntegrityError as error:
        raise IntegrityError(f"fastener break {name!r}: {error}") from error


@dataclass(frozen=True)
class Tier1Setup:
    """What the driver registers: the limits table (JSON), whether the party publishes model change requests
    (`publishes_requests`, the driver's wiring flag: yield, buckling collapse or fastener break) and the run's
    approximation lines. Halting is the test case's field (rulings 4, 50), never this file's."""

    limits: str
    publishes_requests: bool
    approximations: tuple[Approximation, ...]


# The event kind of a tier 1 crossing before the case's evaluation start (TST-044): recorded, never counted.
BEFORE_EVALUATION_KIND = "integrity_before_evaluation"

# The native document's `ends` of a member with a pinned root, whose spring-free pin segment publishes node 0.
PINNED_ROOT_ENDS = "simply_supported"


def enabled(config: IntegrityConfig) -> dict[str, bool]:
    """Tier 1 quantities and the yield offset the configuration turns on (listed checks only)."""
    listed = {str(entry.check): int(entry.tier) for entry in config.checks}
    out = {quantity: check in listed for check, quantity in QUANTITIES}
    out["yield_offset"] = listed.get("strength", 0) >= 2
    return out


def tier1_enabled(config: IntegrityConfig) -> bool:
    flags = enabled(config)
    return any(flags[quantity] for _, quantity in QUANTITIES)


def requests_enabled(config: IntegrityConfig) -> bool:
    """Whether the party publishes model change requests: yield, buckling collapse or fastener break."""
    return enabled(config)["yield_offset"] or config.buckling_collapse() is not None or len(config.fastener_break()) > 0


def first_springs(native: Mapping[str, Any]) -> list[int]:
    """Each lumped member's first node spring, read from the prepared native model document (the adapter's own spring
    order, `core/physics/native/CLAUDE.md`): every revolute and prismatic DOF (one each) and planar joint (three) of the
    neutral bodies in document order, then each member's N node springs root to tip. A joint type the order does not
    name is an error, never a zero."""
    count = 0
    bodies = native["bodies"]
    for body in bodies[: int(native["neutral_bodies"])]:
        kind = str(body["joint"]["type"])
        if kind not in SPRINGS_PER_JOINT:
            raise IntegrityError(f"body {body['name']!r}: joint type {kind!r} has no place in the spring order")
        count += SPRINGS_PER_JOINT[kind]
    out: list[int] = []
    for member in native["members"]:
        out.append(count)
        count += int(member["segments"])
    return out


def published_names(model: Any, native: Mapping[str, Any]) -> tuple[str, ...]:
    """The bodies the native adapter publishes per tick, by name: the prepared document's neutral bodies (the build's
    plus those a case adds at run time, such as a payload and its shackle), then each lumped member's nodes root to
    tip, `<member>.node<k>`, each member's node count from its document entry (`segments`, plus node 0 for the pin
    segment of a pinned root, `ends` simply_supported; `mechsim.physics.native.member_node_names`), its name from the
    physics model's member at the same place (the document's member list must match it)."""
    names = [str(body["name"]) for body in native["bodies"][: int(native["neutral_bodies"])]]
    entries = list(native["members"])
    if len(entries) != len(model.lumped_members):
        raise IntegrityError(
            f"the native model lists {len(entries)} members, the physics model {len(model.lumped_members)}"
        )
    for lumped, entry in zip(model.lumped_members, entries, strict=True):
        count = int(entry["segments"])
        if entry["ends"] == PINNED_ROOT_ENDS:
            count += 1
        names.extend(f"{lumped.name}.node{k}" for k in range(count))
    return tuple(names)


def _parameters(config: IntegrityConfig, check: str) -> Any:
    for entry in config.checks:
        if str(entry.check) == check:
            return entry.parameters
    return None


def _supports(member: Any) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for support in member.supports:
        condition = str(support.condition)
        if condition == "roller":
            condition = "pinned"
        out.append({"at": float(support.at), "condition": condition})
    return out


def _support_pairs(member: Any) -> tuple[tuple[float, Any], ...]:
    return tuple((float(support.at), support.condition) for support in member.supports)


def _effective_length(member: Any, section: Any, config: IntegrityConfig, buckling: bool) -> float:
    parameters = _parameters(config, "buckling")
    if parameters is not None and str(member.name) in parameters.effective_length_factors:
        return float(parameters.effective_length_factors[str(member.name)])
    empty = np.zeros((0, 3), dtype=np.float64)
    view = MemberInputs(
        name=str(member.name),
        material=str(member.material),
        section=section,
        supports=tuple((float(s.at), s.condition) for s in member.supports),
        loads=Wrenches(empty, empty, empty, empty),
    )
    try:
        return effective_length_factor(view)
    except IntegrityError:
        if buckling:
            raise
        return 1.0


def node_record(chain: NodeChain | None, inputs: MemberInputs, gravity: float) -> dict[str, Any] | None:
    """The chain's record; a carrying chain also gets `hogging` (ruling 79): `bound` 3 w l^2 (N m, live, no design-load
    factor) and the `intervals` (m) where the own weight's moment hogs."""
    if chain is None:
        return None
    out = chain.to_limits()
    if chain.carries:
        member = replace(inputs, nodes=chain)
        out["hogging"] = {
            "bound": own_weight_bound(member, gravity),
            "intervals": [[lo, hi] for lo, hi in hogging_intervals(member)],
        }
    return out


def trace_notes(limits: str, trace: Any) -> tuple[str, ...]:
    """The party's own-weight lines (ruling 79) from its trace: one per member whose `hogging_bound` is set, the same
    text as the strength check's (`hogging_note`)."""
    members = json.loads(limits)["members"]
    out: list[str] = []
    for place, bound in enumerate(trace.hogging_bound):
        if bound > 0.0:
            out.append(hogging_note(str(members[place]["name"]), float(bound), float(trace.hogging_read[place])))
    return tuple(out)


def limits_table(
    build: Any,
    model: Any,
    config: IntegrityConfig,
    materials: Mapping[str, MaterialView],
    native: Mapping[str, Any],
    registry: Registry | None = None,
) -> dict[str, Any]:
    """The limits table: one record per lumped member the build lists as a structural member (index in
    `PhysicsOutputs.members` = its place in `model.lumped_members`), one per rated fastening. `native` is the prepared
    native model document the run loads; its member list must match the model's. Node indices and the exact published
    body count (`bodies`, checked by the party) come from that document, never the build's layout (INT-006)."""
    flags = enabled(config)
    design = build.design
    structural = design.structural
    minimum = 1.0
    deflection_limit: float | None = None
    if structural is not None:
        if structural.minimum_safety_factor is not None:
            minimum = float(structural.minimum_safety_factor)
        deflection_limit = float(structural.accuracy_target)
    temperature = float(design.environment.ambient_temperature)
    gravity = magnitude(design.environment.gravity)
    structural_members = {str(member.name): member for member in build.members}
    records = {str(record.member): record for record in getattr(build, "lumped", ())}
    axes = member_axes(build)
    springs = first_springs(native)
    names = published_names(model, native)
    chains = node_chains(model, names)
    if len(springs) != len(model.lumped_members):
        raise IntegrityError(
            f"the native model lists {len(springs)} members, the physics model {len(model.lumped_members)}"
        )
    members: list[dict[str, Any]] = []
    for index, lumped in enumerate(model.lumped_members):
        name = str(lumped.name)
        if lumped.structural_member is not None:
            name = str(lumped.structural_member)
        member = structural_members.get(name)
        if member is None:
            continue
        section = section_properties(member.section)
        if str(member.material) not in materials:
            raise IntegrityError(f"member {name!r}: material {member.material!r} has no integrity view")
        view = materials[str(member.material)]
        axis = axes.get(name, (1.0, 0.0, 0.0))
        yield_strength = Spread.of(view.strength_spread("yield", temperature, axis)).min
        segments = int(lumped.segments)
        segment_length = float(lumped.section.length) / segments
        stiffness = float(lumped.section.elastic_modulus) * float(lumped.section.second_moment_of_area)
        stiffness = stiffness / segment_length
        record = records.get(name)
        if record is not None:
            segment_length = float(record.segment_length)
            stiffness = float(record.node_stiffness)
        members.append(
            {
                "name": name,
                "index": index,
                "area": section.area,
                "i_y": section.i_y,
                "i_z": section.i_z,
                "c_y": section.c_y,
                "c_z": section.c_z,
                "length": section.length,
                "elastic_modulus": section.elastic_modulus,
                "effective_length_factor": _effective_length(member, section, config, flags["buckling"]),
                "allowable_stress": yield_strength / minimum,
                "yield_strength": yield_strength,
                "deflection_limit": deflection_limit,
                "supports": _supports(member),
                "first_spring": springs[index],
                "segments": segments,
                "segment_length": segment_length,
                "node_stiffness": stiffness,
                "nodes": node_record(
                    chains.get(name),
                    MemberInputs(name, str(member.material), section, _support_pairs(member), None),
                    gravity,
                ),
            }
        )
    fastenings = _fastenings(build, model, config, native, members, minimum, flags["fastener"], registry)
    return {
        "format": FORMAT,
        "minimum_safety_factor": minimum,
        "bodies": len(names),
        "checks": {
            "stress": flags["stress"],
            "buckling": flags["buckling"],
            "deflection": flags["deflection"] and deflection_limit is not None,
            "fastener": flags["fastener"],
            "yield_offset": flags["yield_offset"],
            **_collapse(config),
        },
        "members": members,
        "fastenings": fastenings,
    }


def design_folder(design: Any, designs_root: Path = DESIGNS_ROOT) -> Path:
    """The folder a run reads `integrity.yaml` and the materials overrides from (INT-022, INT-023, ruling 27): the
    folder of the design file the run loaded, wherever it lives; `<designs_root>/<design name>` only for a design that
    was not loaded from a file."""
    source = getattr(design, "_source_dir", None)
    if isinstance(source, Path):
        return source
    return designs_root / str(design.name)


def _collapse(config: IntegrityConfig) -> dict[str, float]:
    residual = config.buckling_collapse()
    if residual is None:
        return {}
    return {"buckling_collapse": residual}


def welds(native: Mapping[str, Any]) -> dict[int, int]:
    """The prepared native document's payload welds, {held body: carrier} by neutral body index."""
    return {int(entry["body"]): int(entry["carrier"]) for entry in native.get("payloads", [])}


def _fastenings(
    build: Any,
    model: Any,
    config: IntegrityConfig,
    native: Mapping[str, Any],
    members: list[dict[str, Any]],
    minimum: float,
    rated: bool,
    registry: Registry | None,
) -> list[dict[str, Any]]:
    """One record per rated fastening (with `fastener` listed) and per breakable one (`fastener_break`). A fastening
    whose held body is welded to its carrier in the native document reads the weld (`weld`, INT-030); a breakable one
    must be welded (`mechsim.builder.breakable.breakable_fastenings`)."""
    breakable = config.fastener_break()
    known = {str(fastening.name) for fastening in model.fastenings}
    for name in sorted(breakable):
        if name not in known:
            raise IntegrityError(f"fastener break: no fastening {name!r} in the model")
    if not rated and len(breakable) == 0:
        return []
    ratings: Mapping[str, float] = {}
    if rated:
        ratings = _parameters(config, "fastener").ratings
    order = [str(body.joint.name) for body in model.bodies if body.joint is not None]
    index = {str(body["name"]): place for place, body in enumerate(native["bodies"][: int(native["neutral_bodies"])])}
    welded = welds(native)
    places = {str(entry["name"]): place for place, entry in enumerate(members)}
    holders: dict[str, int] = {}
    for structural in build.members:
        for mount in getattr(structural, "mounts", ()):
            if str(structural.name) in places:
                holders[str(mount)] = places[str(structural.name)]
    out: list[dict[str, Any]] = []
    for fastening in model.fastenings:
        name = str(fastening.name)
        limit: float | None = None
        if rated:
            limit = rating(name, str(fastening.kind), ratings)
        if limit is None and name not in breakable:
            continue
        if str(fastening.joint) not in order:
            raise IntegrityError(f"fastening {name!r}: joint {fastening.joint!r} is not in the model")
        held: int | None = None
        if str(fastening.kind) == "mount" and str(fastening.joint) in holders:
            held = holders[str(fastening.joint)]
        record: dict[str, Any] = {
            "name": name,
            "joint": order.index(str(fastening.joint)),
            "load_limit": None,
            "member": held,
        }
        if limit is not None:
            record["load_limit"] = limit / minimum
        body = index.get(str(fastening.body_b))
        carrier = index.get(str(fastening.body_a))
        if body is not None and carrier is not None and welded.get(body) == carrier:
            record["weld"] = body
        if name in breakable:
            if "weld" not in record:
                raise IntegrityError(
                    f"fastener break: fastening {name!r} is not built breakable: its held body "
                    f"{fastening.body_b!r} is not welded to {fastening.body_a!r} in the run's model"
                )
            record["breaking_load"] = breaking_load(name, breakable[name], registry)
        out.append(record)
    return out


def break_lines(
    model: Any,
    config: IntegrityConfig,
    table: Mapping[str, Any],
    design_load: float | None,
    native: Mapping[str, Any],
) -> tuple[Approximation, ...]:
    """One approximation line per breakable fastening: the weld's gains as the native document's payload entry states
    them (`payloads[].weld`, written by the build: `mechsim.builder.breakable.weld_gains`), its compliance against
    the rigid joint it replaces and the static deflection it adds under the design load (the design's rated load times
    1 + allowance times g, else the composite's weight) and under the breaking load."""
    fastenings = {str(fastening.name): fastening for fastening in model.fastenings}
    gravity = magnitude(model.gravity)
    entries = {int(entry["body"]): entry for entry in native.get("payloads", [])}
    lines: list[Approximation] = []
    for record in table["fastenings"]:
        if record.get("breaking_load") is None:
            continue
        fastening = fastenings[str(record["name"])]
        weld = entries.get(int(record["weld"]), {}).get("weld")
        if weld is None:
            raise IntegrityError(
                f"fastener break: fastening {record['name']!r}: the native document states no weld gains for "
                f"{fastening.body_b!r}"
            )
        frequency = float(weld["frequency"])
        w = 2.0 * np.pi * frequency
        mass = float(weld["mass"])
        stiffness = float(weld["stiffness"])
        design = mass * gravity
        if design_load is not None:
            design = design_load
        breaking = float(record["breaking_load"])
        detail = FASTENER_BREAK_LINE.format(
            name=record["name"],
            body=fastening.body_b,
            carrier=fastening.body_a,
            joint=fastening.joint,
            mass=mass,
            frequency=frequency,
            stiffness=stiffness,
            sag=gravity / (w * w),
            design=design,
            design_sag=design / stiffness,
            breaking=breaking,
            breaking_sag=breaking / stiffness,
            wh=w * 1e-3,
        )
        text = FASTENER_BREAK_PLAIN.format(
            design=number_text(design), sag=f"{1e3 * design / stiffness:.2g} mm", breaking=number_text(breaking)
        )
        lines.append(Approximation(detail, Plain(text, "Fastening", ((str(record["name"]), ""),))))
    return tuple(lines)


def design_load(design: Any) -> float | None:
    """The design load (N): rated load times 1 + allowance times g when the design states the rule (INT-019)."""
    structural = design.structural
    if structural is None:
        return None
    gravity = magnitude(design.environment.gravity)
    return float(structural.design_load.rated_load) * (1.0 + float(structural.design_load.allowance)) * gravity


class Tier1Service:
    """`configuration(build)`: the design's `integrity.yaml` (None without the file, ruling 27); `(build, model,
    native) -> Tier1Setup | None`: None without the file or when it turns no tier 1 quantity on. `config` replaces the
    file; `design_dir` maps a design to its folder (default `design_folder`: the run's design file's folder);
    the run's catalog is `design_registry(design, registry)`."""

    def __init__(
        self,
        designs_root: Path = DESIGNS_ROOT,
        config: IntegrityConfig | None = None,
        design_dir: Callable[[Any], Path] | None = None,
        registry: Registry | None = None,
    ) -> None:
        self.designs_root = designs_root
        self.config = config
        self.design_dir = design_dir
        self.registry = registry

    def _folder(self, design: Any) -> Path:
        if self.design_dir is not None:
            return self.design_dir(design)
        return design_folder(design, self.designs_root)

    def configuration(self, build: Any) -> IntegrityConfig | None:
        if self.config is not None:
            return self.config
        path = self._folder(build.design) / FILE_NAME
        if not path.is_file():
            return None
        return load_config(path, design_registry(build.design, self.registry))

    def __call__(self, build: Any, model: Any, native: Mapping[str, Any]) -> Tier1Setup | None:
        design = build.design
        folder = self._folder(design)
        config = self.configuration(build)
        if config is None or not (tier1_enabled(config) or requests_enabled(config)):
            return None
        overrides: Path | None = None
        if design.materials is not None and design.materials.overrides is not None:
            overrides = folder / design.materials.overrides
        materials = MaterialSet.from_files(overrides)
        views: dict[str, MaterialView] = {}
        for member in build.members:
            views[str(member.material)] = materials.integrity_view(str(member.material))
        table = limits_table(build, model, config, views, native, design_registry(design, self.registry))
        approximations: tuple[Approximation, ...] = ()
        if table["checks"]["yield_offset"]:
            approximations = (YIELD_RULE,)
        residual = config.buckling_collapse()
        if residual is not None:
            text = BUCKLING_COLLAPSE_PLAIN.format(share=f"{100.0 * residual:.3g} %")
            line = Approximation(BUCKLING_COLLAPSE_RULE.format(r=residual), Plain(text, always=True))
            approximations = (*approximations, line)
        approximations = (*approximations, *break_lines(model, config, table, design_load(design), native))
        return Tier1Setup(
            json.dumps(table, sort_keys=True),
            requests_enabled(config),
            approximations,
        )
