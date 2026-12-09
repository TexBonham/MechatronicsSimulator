# G16 at a light payload: diagnosis, report (2026-12-09)

Read-only diagnosis (general-purpose, Opus) of an aside in the E11 review: G16 with a 0.3 kg or 0.05 kg payload
ends "q is not finite". The report as returned, filed by the coordinator; nothing in the repository was changed.
Archives, logs, scripts and the edited case and design copies stayed in the session's scratch folder.

## Short answer

The trigger is the case and design geometry; the divergence is an engine defect; the rope is not the cause. At
home the trolley puts the payload box flush against the frame upright (its face at y = 0.05 m, the plane of the
upright's face, no gap). Every payload mass touches the upright at about 5.38 s. The rated-load run passes, but
its payload rubs the upright through the whole lift (6054 contact rows, the last at 15.17 s, contact force up to
about 14.5 N). With a light payload the box-box friction contact goes unstable; the rope is taut and steady until
the contact explodes, and only then snaps.

Reproduce: `uv run mechsim run test_cases/gantry/G16.yaml --set "payload_mass=0.05 kg" --out <dir>` ends
`physics: physics at step 5397: engine: q is not finite` (the nominal run, NEMA 23 on every axis, during the rest
after homing, before the lift command at 6 s).

| Run | Outcome |
|---|---|
| 4.536 kg, 2 kg, 1 kg | pass to 26 s, contact force at most about 14.5 N |
| 0.5 kg | error at 5.923 s |
| 0.3 kg | error at 5.442 s |
| 0.1 kg | error at 5.398 s |
| 0.05 kg | error at 5.397 s |
| 0.05 kg, substeps 10 (case copy) | error at 7.646 s; the same explosion at 5.399 to 5.401 s |
| G12 at 0.05 kg (its own substeps 10) | error at 7.646 s, identical (same homing) |
| 0.05 kg, contact friction 0 (design copy) | pass |
| 0.05 kg, upright moved 1 cm in y (design copy) | pass, no contact |

## Events before the failure (0.5 kg)

Contact frame and payload starts at row 5381 with 15 N. From then on the single contact point alternates every
step between the bottom edge (z 0.12) and the top edge (z 0.22) of the face. The payload's angular velocity flips
sign each step and grows about 1.7 times per step (0.57, 1.1, 1.8, 3.2, 5.8, 10, 17, 31, 52, 86, 137 rad/s); the
contact force 34, 67, 130, 198, 365, 660, 1121, 1947, 3387 N. The rope's taut set flips in step (tension 0, 56,
0, 196, 0, 956 N); the rope snaps at 7188 N (row 5395); the freed payload hits the floor at high spin and q goes
non-finite. At 0.05 kg the flip grows about 10 times per step (18.6, 472, 4914 N), the rope snaps at 2.8e5 N at
5.385 s and the load cell saturates at 5.388 s. A jump at a transition followed by a two-step flip, not a slow
exponential growth.

## First principles

Contact normal, K_n = 1e5 N/m, x = sqrt(K / m) h: 0.148 at 4.536 kg, 0.316 at 1 kg, 0.447 at 0.5 kg, 1.41 at
0.05 kg (0.141 at substeps 10). Rope: EA = 107.26 kN over about 0.02 m between hook and shackle, k about 5.4e6
N/m: x about 1.09 at 4.536 kg (and the rated load passes, so a large rope x alone is harmless, as backward Euler
predicts), about 10 at 0.05 kg. With friction off the same contact at 0.05 kg decays. The element that matters is
the regularised friction on a box-box contact that has one witness point: the tangential damping is mu lambda /
v_s, about 0.5 x 15 / 1e-4 = 7.5e4 N s/m; the normal force is set by the overlap the trolley imposes, about the
same at every mass, so the damping per unit of payload inertia scales as 1 / m. That damping is linearised at one
edge point and the next step applies the force at the opposite edge (`collide`'s box-box EPA gives one point,
round 5 ruling 23): the step's implicit damping acts about the wrong lever arm and the rotation overshoots with a
sign flip.

## Conclusion

- Engine defect, confidence medium to high: `core/engine/src/multibody_provider.cpp`, the contact assembly loop
  that calls `contact_force` (`core/engine/src/contact.cpp`): one witness point for a box-box face contact plus
  very stiff regularised friction damping on that point. Candidate fixes: a face-face manifold (as box on plane
  already has), or a stated, refused or substepped condition on mu lambda h / (v_s m).
- Missing report line: the only contact line is "contact: penalty spring-damper per pair (K_n, C_n, mu),
  friction regularised below 0.0001 m/s": no x = omega h and no bound for the contact or friction damping against
  the lightest contacting body.
- Case and design: the placeholder geometry homes the payload flush against the upright, so it rubs even at the
  rated load. For the gantry team and brief X1.
- Second anomaly, not explained: after the rope snaps, the free payload's speed grows exponentially with no
  contact (29 to 2e7 m/s over 1.6 s while the angular rate stays at 411 rad/s, substeps 10); in the 1-substep run
  the shackle accelerates upward at about 40 m/s^2 after the snap. Something in the released-load path still acts
  on these bodies, or the explicit bias terms gain energy at omega h = 0.41.

Smallest fixture without the gantry: a fixed box wall 0.1 m wide; a 0.05 kg box of 0.1 m on a rope (EA 107 kN,
0.02 m) from a kinematic carrier that moves it sideways until its face is flush with the wall's with about 0.15
mm overlap, offset half a width along the face; K_n 1e5 N/m, C_n 1000 N s/m, mu 0.5, v_s 1e-4 m/s, h 1 ms,
gravity on. Expected: the contact point alternates between edges each step and the force blows up; with mu 0 or
a 1 kg box it stays stable.

Not determined: the growth law's eigenvalue and whether the taut-set flip adds to it at 0.5 kg; the cause of the
free-body growth after release.

## Follow-up: the rub's effect at the rated load (same agent, 2026-12-09)

The shipped cases on the shipped design against a design copy whose only change is the frame's first box shape
(the upright, 0.1 x 0.1 x 1.2 m): `position` `[0.05 m, 0 m, 0.6 m]` to `[0.05 m, -0.01 m, 0.6 m]`, so its face
moves from y = 0.05 m to 0.04 m. In the five cases run, no pass or fail result changes and no scored value moves
by more than 0.5 mm, 0.0007 N m or 5e-8 m. G12 was not run by the agent (over 3 minutes a run); the coordinator
runs that pair separately.

| Case | Criterion | Shipped | Gap |
|---|---|---|---|
| G16 | lifted | 0.300070 m | 0.300070 m |
| G16 | torque_margin_lift_motor | 0.438539 N m at 7.927 s | 0.438468 N m at 7.927 s |
| G16 | missed_steps_lift_motor | 0.000306 | 0.000306 |
| G16 | torque_margin_x, y | 0.71769, 0.71841 N m | 0.71726, 0.71799 N m |
| G16 | arrived_x, y | 0.400026, 0.250025 m | 0.400026, 0.250026 m |
| G5 | lift_up_ignored | 5.2e-9 m | 4.6e-8 m |
| G5 | lowered | 0.099692 m | 0.099692 m |
| G6 | lift_stopped, set_down | 0.209079, 0.049987 m | the same |
| G3 | final_x, final_y | 0.400025, 0.250025 m | identical |
| G7 | hook_held | 2.238 mm | 2.236 mm |
| G7 | resumed_x, resumed_y | 0.400029, 0.250017 m | 0.400027, 0.250028 m |

Contact on the shipped design: frame and payload is the only pair in contact in any of these runs; G3 has none.

| Case | Rows in contact (with force) | Span | Normal force, max and mean | Friction along the lift, max | Share of 44.5 N |
|---|---|---|---|---|---|
| G16 | 6148 (6054) | 5.38 to 15.17 s | 12.5, 0.019 N | 2.54 N | 5.7 percent |
| G5 (1 kg payload) | 10791 (10618) | 5.38 to 26 s | 12.9, 0.008 N | 4.03 N | 9.1 percent |
| G6 | 7446 (7382) | 5.38 to 16.29 s | 12.5, 0.016 N | 2.54 N | 5.7 percent |
| G7 (2 kg payload) | 5470 (5341) | 5.38 to 22.21 s | 74.8, 0.15 N | 19.7 N | 44 percent |

The rub is mostly a light touch (mean normal force 0.02 N or less, except G7). The gap copy is not contact-free
in G7: 66 rows (34 with force) between 16.54 and 18.56 s, normal force up to 52.7 N: after G7's reset and re-home
the swinging payload hits the upright's face; on the shipped design that episode peaks at 84.6 N at 16.38 s. A
1 cm gap covers a payload hanging still at home, not one swinging after a re-home: the design brief picks a
clearance larger than the swing amplitude (a bigger gap, a home position further from the upright, or a hang
point further from it).

G12, run by the coordinator the same way (286 s a run): no status changes (the two settle criteria fail on both
designs, as recorded since round 5). Shipped against gap: `move_swing_x` 0.012940 against 0.012446 rad,
`move_swing_y` 0.010499 against 0.008911 rad, `move_settle_x` 5.204 against 5.160 s, `estop_swing_x` 0.045381
against 0.047699 rad, `estop_settle_x` 7.5 s on both (did not settle in the window). Contact on the shipped
design: frame and payload, 818 rows (748 with force) from 5.393 to 8.173 s, normal force at most 10.3 N (mean
0.077 N), friction along the lift at most 3.5 N; none on the gap copy. So the rub ends before G12's moves and does
not damp the swing: the swing values move by 4 to 15 percent because the payload starts the move from a slightly
different state, not because friction acts during it.
