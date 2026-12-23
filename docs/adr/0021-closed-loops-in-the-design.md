# ADR 0021: Closed loops in the design file

Date: 2026-12-23
Status: Accepted (owner 2026-12-23, milestone 7 gate)
Closes rulings: round 10 plan, decision 2 A (closed loops in a design file, milestone 7); BLD-004
Supersedes: none (ADR 0003's constraints element gains its design-file source; DES-002's open row "Closed-loop mates")

## Context
A design file places its bodies on a tree: every body has exactly one parent joint (DES-002), so a four-bar, a slider
driven through a link or any other closed linkage could not be written. The rest of the path existed: the engine closes
loops with bilateral velocity rows and a position projection, and ends the run when a loop drifts past 1e-6 m or 1e-6 rad
(ENG-012, ENG-024, ADR 0013); the neutral model has a hinge and a point constraint (ADR 0003, Constraints); the native
adapter maps both. Missing were the design's words for it, the checks, and the builder's step (BLD-004).

Two facts of the engine shape the decision. Its position projection runs after every step whatever the gap, so a start
pose that leaves a loop open is closed in the first step by moving the bodies, with nothing reported; the drift error
appears only when three iterations do not converge. Measured on the four-bar at 1 ms with the builder's check off: started at
crank_pivot -1.570796, crank_pin 1.491622, rocker_pivot -0.164327 rad (case F2's start with the rocker 0.4 rad on), a gap of
0.0993 m was closed in the first step, the rocker moved -0.381 rad, and nothing was reported; the same 0.0993 m from the
reference pose (the rocker 0.4 rad on) ended the run on drift. Which of the two happens depends on the pose, not on the gap.
And a closure's force acts on the rigid body frames, which for a flexible body is the frame its lumped beam hangs from,
not the beam.

## Decision

### 1. The format
A new optional top-level list, `closures`, beside `joints` and read like it.

| Field | Meaning |
|---|---|
| `name` | In the one name space of bodies, joints, components and ropes |
| `type` | `hinge` (revolute closure, five rows) or `point` (spherical closure, three rows): the engine's and the neutral model's words |
| `parent`, `child` | The two bodies; `world` only as the parent |
| `position` | The closing point, in the parent's frame |
| `axis` | A unit vector in the parent's frame; a hinge needs it, a point takes none |

The place is given once. The builder finds it in the child from the reference configuration, every joint at zero, so the
reference configuration must be an assembled pose: that is the author's one duty, and the file cannot contradict itself.

| Considered | Not taken, because |
|---|---|
| A second parent joint on a body, the loop found by the loader | Which joint is cut would follow from file order; a joint's limits, friction and coordinate cannot be honoured on the cut one |
| Anchors in both bodies | Two numbers for one place; a file could state a gap |
| `revolute` and `spherical` as the type names | They are joints with coordinates, limits and friction, which a closure has not; the words are answered with the right ones |
| A closing frame (position and orientation) | On a point the orientation says nothing, and a field that says nothing would have to be ignored |

### 2. What is refused, by name
At load (DES-056): an unknown body, a body closed on itself, a duplicate name, a hinge without an axis or a point with one, any
other closure type, any other field (limits, friction, damping, backlash, bearings, a motor), two bodies fixed to each other, two
already joined by a joint, a second closure between the same two bodies, a flexible body in the loop, and a motor, transmission,
sensor, brake or carried load on the closure. "The same two bodies" counts bodies fixed to them, either way round.

A closure beside a joint (a second bearing on a shaft) can leave a freedom; it is refused as not supported in version 1, not as
impossible. So is every second closure on a pair: two points apart in a hinge's plane make the pair rigid and the run ends at its
first step with a solver error naming nothing, a hinge written twice runs with the second at zero force, and the one legitimate
case, two points on one axis, is one hinge. The motion is the same;
what the one hinge does not record is how the pair's moment splits between the two places.

Not detected: bodies made rigid by closures over several pairs. Measured on the four-bar: with the coupler also pinned to the
world, or with two or three braces across the linkage, the run stands still, the forces of a redundant structure being one split
of many; with one brace from crank to rocker it ends at its first step with `constraint solver did not converge within 50
iterations`, which names no closure. Both keep invariant 7; neither says "rigid".

Before the first step (BLD-004): a start pose whose gap at a closure is above the run's drift threshold, in metres or in
radians between a hinge's axes. The check is in the native translation, the one place every native run passes with its start
coordinates; it reads the threshold from the run configuration.

### 3. Loads
| Reader | With a closure |
|---|---|
| Recording | The force on the parent, world axes, and both drift errors, in `physics/constraints` (already recorded) |
| Joint reactions, so mounts, fasteners and bearings on tree joints | Right: the engine's reactions include the closure's force |
| Flexible members | Refused in the loop; a flexible body outside it reads its load through a tree joint, right |
| The closing pin itself | No bearing, no rating, no check: the force is in the recording only |
| Load case export (INT-032, INT-033) | Lists tree joints only, so a link's load set there lacks the closure's force; the file carries a note naming each closure, and the run's report says so |
| A direction the tree already holds | Overconstrained (a planar loop's out-of-plane rows): the closure carries nothing there, the tree's joints all of it; one of many equilibria, and the run's report says so |
| Driven mass, stated damping ratios, a brake's inverse inertia | Count the tree below the driven joint, not the bodies coupled through the loop; the run's report says so |
| Design rules `tip_over`, `clearance` | Sample each joint on its own, so they judge poses the loop cannot reach and may flag them; the loop adds no miss, but `tip_over` keeps unlimited joints at the reference, in a loop as elsewhere. Neither rule reads `closures`: listing the closed pair under `clearance`'s `ignore` is the design author's duty |

## Consequences
- Designs with closed loops build and run with no change to the engine, the neutral model or the case format. A design
  without closures gives the same neutral model, engine document and report as before (invariant 6).
- A case that starts elsewhere than the reference pose must give a coordinate for every joint the loop moves, closed to the
  drift threshold; the error says which closure is open and by how much. There is no solver that completes a pose.
- The bodies of a closure do not collide with each other, as jointed bodies do not.
- `designs/four_bar/` is the example (DES-057); its tests hold the motion to the linkage's closed forms.

## Open items
- Limits, friction, backlash, bearings and a motor on a closing joint, and a sliding closure: when a design needs one.
- A flexible body in a loop: needs the closure's force on the beam's nodes (the engine's carried-load path, ENG-052).
- The closure's force as an entry of the load case export, and a rating for the closing pin (INT).
- A named error for a loop made rigid over several pairs, or a mobility check at load.
- A start pose completed from one coordinate; closures in sweep and variation addresses (TST).
