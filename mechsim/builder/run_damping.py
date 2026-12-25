"""The per-run damping lines (BLD-040, BLD-041, PHY-037, rulings 80, 82): the ratio a design states is anchored at a
member's unloaded first mode and at a transmission's driven subtree's build-time mass; what a run realises is lower
when it carries more. Each line prints three figures: the ratio stated in the data, exactly as stated; the ratio
realised at build time (the build's model); the ratio realised in this run (the run's model, which adds run-time bodies
such as a rope payload's end fitting `<payload>_shackle` fixed to its carrier).

The mass counted is what the engine counts (ENG-052's m_c), through the one count `driven.driven_subtree`: the
bodies of the joint tree below the root and every lumped member chain rooted on one of them (its segment bodies as the
engine builds them, rho A (L - l / 2) on a clamped root and rho A L on a pinned one, and for a roller or clamped far end
the roller body, roller_mass_fraction x rho A L), all carried rigidly. A case payload hung on a rope or welded is
parented to the world, not in the tree: it reaches a member or a belt through the rope's tension or the weld's reaction
only, a pendulum or a separate body to the member's or the belt's mode, never a rigid mass on it, so it is never
counted.

Per damped member (node damping c, node stiffness k = E I / l): realised zeta = c omega_c / (2 k), omega_c the chain's
first mode with the carried mass at its worst foot point (`structure.lowest_carried_frequency`; omega_1 unloaded, which
returns the stated ratio). Per damped compliant transmission (output damper D, stiffness k): realised zeta = D / (2
sqrt(k m)), m the driven mass, the same count the builder's anchor uses (brief M3-X1h), so the build-time figure is
the stated ratio. Per damped gear pair (a revolute output, round 8 ruling 1): realised zeta = D / (2 sqrt(k I)), I
the same subtree's inertia about the driven joint's axis at the reference configuration (`driven.driven_inertia`),
the builder's anchor for a gear.

`member_mass_lines` goes out with them: what a flexible body weighs, the body's own mass and its chain's (BLD-048)."""

from __future__ import annotations

import math

from mechsim.builder import structure
from mechsim.builder.physics import transmission_values
from mechsim.builder.result import BuildError, BuildResult
from mechsim.library.registry import Registry
from mechsim.physics.driven import chain_mass, driven_inertia, driven_subtree
from mechsim.physics.neutral import BeltPulley, GearPair, LeadScrew, LumpedMember, PhysicsModel

CasePayload = tuple[str, str, float, bool]


class _Carried:
    """What a set of subtrees carries at build time and in the run, as the engine counts it."""

    def __init__(self, built: PhysicsModel, run: PhysicsModel, roots: tuple[str, ...], payload: CasePayload | None):
        self.built = 0.0
        self.run = 0.0
        self.chains = 0.0
        built_names: set[str] = set()
        run_names: set[str] = set()
        for root in roots:
            built_subtree = driven_subtree(built, root)
            built_names |= built_subtree.bodies
            self.built += built_subtree.mass
            run_subtree = driven_subtree(run, root)
            run_names |= run_subtree.bodies
            self.run += run_subtree.mass
            self.chains += run_subtree.chain_mass
        self.added = sorted(run_names - built_names)
        self.payload = "this run has no case payload"
        if payload is not None:
            name, carrier, mass, _ = payload
            self.added = [body for body in self.added if body != name]
            label = f"case payload '{name}' {float(mass):.6g} kg on '{carrier}'"
            self.payload = f"its {label} is not on it"
            if name in run_names:
                self.payload = f"with the {label} as a body of the subtree"
            elif carrier in run_names:
                self.payload = (
                    f"the {label} not counted: it hangs from the carrier outside the joint tree and reaches it "
                    "through the rope's tension or the weld's reaction only"
                )

    def describe(self) -> str:
        bodies = "no run-time bodies"
        if len(self.added) > 0:
            bodies = "run-time bodies " + ", ".join(f"'{name}'" for name in self.added)
        return f"tree-carried bodies only, member chains on them {self.chains:.6g} kg; {bodies}; {self.payload}"


def _member_ratio(member: LumpedMember, carried: float) -> float:
    section = member.section
    length = float(section.length)
    segments = int(member.segments)
    flexural = float(section.elastic_modulus) * float(section.second_moment_of_area)
    per_length = float(section.density) * float(section.area)
    omega = structure.loaded_first_frequency(member.root, member.end, segments, length, flexural, per_length)
    if carried > 0.0:
        omega, _ = structure.lowest_carried_frequency(
            member.root, member.end, segments, length, flexural, per_length, carried
        )
    return float(member.node_damping) * omega / (2.0 * flexural * segments / length)


def _stated(value: float | None) -> str:
    if value is None:
        return "not found in the build"
    return repr(value)


def _member_line(
    built: PhysicsModel, run: PhysicsModel, member: LumpedMember, stated: float | None, payload: CasePayload | None
) -> str:
    carried = _Carried(built, run, tuple(member.carries), payload)
    title = member.name
    if member.structural_member is not None:
        title = member.structural_member
    return (
        f"flexible body '{title}': damping ratio stated {_stated(stated)} at the unloaded first mode; zeta = c "
        f"omega_c / (2 k) realised at build time {_member_ratio(member, carried.built):.6g} (carried mass "
        f"{carried.built:.6g} kg) and realised in this run {_member_ratio(member, carried.run):.6g} (carried mass "
        f"{carried.run:.6g} kg: {carried.describe()}); omega_c is the chain's first mode with the carried mass at its "
        "worst foot point, an estimate of the moving carriage's mode (BLD-040, PHY-037, ruling 80)"
    )


def _transmission_line(
    built: PhysicsModel,
    run: PhysicsModel,
    transmission: BeltPulley | LeadScrew | GearPair,
    stated: float | None,
    payload: CasePayload | None,
) -> str:
    driven = next(
        body for body in run.bodies if body.joint is not None and body.joint.name == transmission.driven_joint
    )
    carried = _Carried(built, run, (driven.name,), payload)
    damping = float(transmission.damping)
    stiffness = float(transmission.stiffness)
    if isinstance(transmission, GearPair):
        built_inertia = driven_inertia(built, driven.name)
        run_inertia = driven_inertia(run, driven.name)
        return (
            f"transmission '{transmission.name}': damping ratio stated {_stated(stated)} on the driven subtree's "
            f"build-time inertia about the driven joint's axis; zeta = D / (2 sqrt(k I)) realised at build time "
            f"{damping / (2.0 * math.sqrt(stiffness * built_inertia)):.6g} (I = {built_inertia:.6g} kg m^2) and "
            f"realised in this run {damping / (2.0 * math.sqrt(stiffness * run_inertia)):.6g} (I = "
            f"{run_inertia:.6g} kg m^2: {carried.describe()}); D = {damping:.6g} N m s/rad (BLD-041, PHY-037, "
            "ruling 80, round 8 ruling 1)"
        )
    at_build = damping / (2.0 * math.sqrt(stiffness * carried.built))
    in_run = damping / (2.0 * math.sqrt(stiffness * carried.run))
    return (
        f"transmission '{transmission.name}': damping ratio stated {_stated(stated)} on the driven subtree's "
        f"build-time mass; zeta = D / (2 sqrt(k m)) realised at build time {at_build:.6g} (m = "
        f"{carried.built:.6g} kg) and realised in this run {in_run:.6g} (m = {carried.run:.6g} kg: "
        f"{carried.describe()}); D = {damping:.6g} N s/m (BLD-041, PHY-037, ruling 80)"
    )


def stated_ratios(build: BuildResult, registry: Registry) -> dict[str, float]:
    """The damping ratio each lumped member body and each transmission instance states in the data, by name."""
    stated: dict[str, float] = {}
    for record in build.lumped:
        if record.damping_ratio is not None:
            stated[record.body] = float(record.damping_ratio)
    for component in build.design.components:
        if registry.has_type(component.type) and registry.component_type(component.type).category == "transmission":
            stated[component.name] = float(transmission_values(component, registry).get("damping_ratio", 0.0))
    return stated


# What becomes of the half segment at a member's root, by its support (BLD-048).
ROOT_HALVES = {
    "clamped": "the half segment at the clamped root, {half:.6g} kg, is the parent's and weighs nothing",
    "pinned": "the half segment at the pinned root weighs, {half:.6g} kg",
}


def _member_mass_line(built: PhysicsModel, member: LumpedMember) -> str:
    own = next(float(body.mass) for body in built.bodies if body.name == member.parent)
    section = member.section
    segments = int(member.segments)
    whole = float(section.density) * float(section.area) * float(section.length)
    chain = chain_mass(member)
    title = member.name
    if member.structural_member is not None:
        title = member.structural_member
    half = whole / (2.0 * segments)
    far = f"that at the free end weighs, {half:.6g} kg"
    if member.end != "free":
        roller = float(member.roller_mass_fraction) * whole
        far = f"that at the {member.end} end weighs, {half:.6g} kg, and with it a roller of {roller:.6g} kg"
    return (
        f"flexible body '{title}': weighs {own + chain:.6g} kg in all, {chain:.6g} kg of it its section's and "
        f"{own:.6g} kg the body's own, from its mass_properties or its shapes: the chain of {segments} segments stands "
        f"beside the body, not in its place; the whole section is rho A L = {whole:.6g} kg, of which "
        f"{ROOT_HALVES[member.root].format(half=half)}, and {far} (BLD-048)"
    )


def member_mass_lines(built: PhysicsModel) -> tuple[str, ...]:
    """One line per lumped member of the build's model `built` on what its body weighs (BLD-048)."""
    return tuple(_member_mass_line(built, member) for member in built.lumped_members)


def run_damping_lines(
    built: PhysicsModel, run: PhysicsModel, payload: CasePayload | None, stated: dict[str, float]
) -> tuple[str, ...]:
    """`member_mass_lines`, then one line per damped lumped member and damped compliant transmission of the run's model
    `run` (the build's model `built` with the run's bodies and case payload added by `builder.payload.with_payload`);
    `payload` is the case payload as (body, carrier body, mass kg, attached at the start), None for none; `stated` from
    `stated_ratios`. A member whose chain has no first mode, which a build refuses, is a `BuildError` naming it."""
    lines = [*member_mass_lines(built)]
    failures: list[str] = []
    for member in run.lumped_members:
        if float(member.node_damping) > 0.0:
            try:
                lines.append(_member_line(built, run, member, stated.get(member.parent), payload))
            except structure.ChainError as error:
                segments = int(member.segments)
                failures.append(structure.chain_failure(member.parent, member.root, member.end, segments, error))
    if len(failures) > 0:
        raise BuildError(failures)
    for transmission in run.transmissions:
        if float(transmission.damping) > 0.0:
            lines.append(_transmission_line(built, run, transmission, stated.get(transmission.name), payload))
    return tuple(lines)
