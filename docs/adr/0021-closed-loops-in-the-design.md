# ADR 0021: Closed loops in the design file

Date: 2026-12-23
Status: Proposed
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
appears only when three iterations do not converge (measured on the four-bar: 0.099 m closed silently, 0.34 m refused).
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
other closure type, any other field (limits, friction, damping, backlash, bearings, a motor), two bodies fixed to each other or
already joined by a joint, a flexible body in the loop, and a motor, transmission, sensor, brake or carried load on the closure.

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
| Load case export (INT-032, INT-033) | Lists tree joints only, so a link's load set there lacks the closure's force |
| A direction the tree already holds | Overconstrained (a planar loop's out-of-plane rows): the closure carries nothing there, the tree's joints all of it; one of many equilibria, and the run's report says so |
| Driven mass, stated damping ratios, a brake's inverse inertia | Count the tree below the driven joint, not the bodies coupled through the loop; the run's report says so |
| Design rules `tip_over`, `clearance` | Sample each joint over its own range, so they judge poses the loop cannot reach: false flags are possible, a miss is not; the closed pair is listed under `ignore` |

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
- The closure in the load case export, and a rating for the closing pin (INT).
- A start pose completed from one coordinate; closures in sweep and variation addresses (TST).
