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
