# Milestones

Sources: requirements doc "Instructions for the planning session" (milestone plan), architecture doc "Repository starting point" and Risks, rulings 2026-11-02, ADRs 0001, 0004, 0009, 0010, 0011, 0012. Phase sequence before milestone 1 (W-06): 0a rulings and ADRs; 0c scaffolding; 0b spec and stubs with the calibration spike; phase 1 contracts, schemas, facade protocol.

## Milestones 1 to 6

| | M1 | M2 | M3 | M4 | M5 | M6 |
|---|---|---|---|---|---|---|
| Goal | Rigid gantry model, controller runtime, tests G1-G4 | Sensors, fault injection, safety hardware | Rope swing, flexible members, structural checks | CAD import, FEA load export, Simscape and Fusion cross-checks by feature equalisation (M4-1). Runs over rounds 6 and 7 (owner 2026-12-08): round 6 physics, CAD, FEA and integrity; round 7 serial buses, the IMU with an anti-sway policy, emulated mode | A second, different design proves the app is general; STEP import as the optional extra `mechsim[cad]` (owner 2026-12-12, report T) | Hardening: a recording repeats across machines, the emulated chip is data, the seams found in round 8 refuse what they cannot handle (owner 2026-12-22, round 9 plan decision 1) |
| Test cases | G1-G4; pendulum references (R-03) | G5-G11, G13, G14 | G12, G15, G16 (torque margin and missed steps per motor and part carried by the report, SCO-031, SCO-032, judged from the last rest at or before the evaluation start, 1 s since brief M3-GV (9 s before), with a before-span note per motor, rulings 91, 93) | Acceptance criteria 3 and 4, rewritten as analytical checks (ACC-037 to ACC-043), with the import and export seams as feature equalisation (URDF import, FEA load-case export and FEA result import (requirements doc, Physics and structural analysis requirements, "Load handoff with FEA tools"), the MAT export of REC-017) and the analytical checks, with no direct Simscape or Fusion comparison and no seam exercised on a gantry case (M4-1); G12 with air drag (round 6: drag alone does not settle it, ACC-026 stays a strict expected failure) and the anti-sway firmware policy on the IMU (round 7, ruling 4 of 2026-12-08). Round 7 outcome: G12's move settles with the policy (`move_settle_x` 5.159 s to 0 s, each axis at rest within the law's hold plus one period, ACC-026's move half converted); `estop_settle_x` still fails (the E-stop cuts the rail, so the swing keeps only the scheme's loss; ACC-026's E-stop half a strict expected failure owed by the gantry team: damping or a brake); G1 to G4 pass every criterion in both modes (CTL-015), the cross-mode tolerance still the owner's | Acceptance criterion 5 (two-joint arm, R-03). Round 8 outcome: the arm's nine cases A1 to A9 (ACC-046 to ACC-054) pass natively against their rows, baseline 57 entries; ACC-044 converted (the suite passes, nothing under `core/`, `mechsim/` or `schemas/` names the arm); ACC-048 also passes emulated on the H7 (FW-070: A3's worst tick 2586 of 5120 cycles; the counted worst path estimated about 4460) | No new suite. G2 to G4 send `home` at 10 ms; every recorded pin of G1 to G4 equal row for row between native and emulated (CTL-015, owner 2026-12-22); the arm's worst counted path measured emulated (FW-070: 3872 of 5120 cycles, an instruction count on Renode) |
| Engine | MuJoCo adapter (ADR 0004) | MuJoCo adapter (ADR 0004) | Own engine (native adapter); MuJoCo retired at the gate, 2026-11-15 (ADR 0004) | Own engine | Own engine | Own engine; the lumped chain's solves in `core/structure/` |
| Library components | Limit switches, encoders, step/dir drivers, UART operator link, power rail with E-stop relay | not set | not set | not set | The library plus the generic parts the second design showed missing (round 8 ruling 1, Decisions log row 57): `gear_pair` (LIB-040, BLD-045) and `rotary_limit_switch` with an angle position (LIB-041, DES-043); no arm-specific code; the arm's gear, brake override and driver current are placeholders, the design draft | None |
| Integrity checks | None | None | Strength, deflection, buckling, fatigue, fastener, impact, resonance screening (ADR 0009); in-loop tier 1 and multi-segment beams; part of tier 2 (ADR 0010) | Bearing life; build-time rules: support spacing, cantilever ratio, clearance, misalignment binding, tip-over (ADR 0009); rest of tier 2 (ADR 0010) | None | None new; the bearing check's arithmetic off numpy's CPU-dependent kernels (INT-013, INV-023) |
| Other scope | Native controller runtime; designs/gantry and designs/pendulum; record, score, replay from archive; recorder streaming seam (invariant 9) | Fault fan-out, facade service and browser client, Windows CI (R1): done | Rope model ADR 0016 (P4, round 5 ruling 2); transmission (belt) compliance in the physics model (round 4 ruling 35), G6 re-derived | URDF import now (bodies, joints, mass properties, mesh references), STEP moved to milestone 5 by the owner (2026-12-12, M4-2); air drag on the payload and rope, air density as environment data (M4-7); the engine carry items of M4-6: E9 proper (efficiency at the step's end rate), the static start (round 5 ruling 87), engine step performance, the second-order integrator tier (round 5 ruling 21); round 7: emulated mode on Renode, on the STM32 H7 Renode reference platform (owner 2026-12-12 after the peripheral smoke test, report S; the gantry team's NUCLEO-G474RE has no Renode platform); Renode transport ADR (C6); I2C and SPI peripheral modes in the chip vocabulary and signal layer (round 4 ruling 2), serial sensors drop their analog stand-in | `designs/arm/`, `test_cases/arm/`, `firmware/app/arm/`; STEP import as `mechsim[cad]` (ADR 0020, rulings 9 to 11); milestone 4's carry (CTL-010, FW-051 on Renode, G12 emulated in CI, U37 met, INV-022, the engine's m_eff, the static start and the joint reader fixes) | INV-023 (one digest under every OpenBLAS kernel and numpy feature set) with the CI pin dropped, INV-022's Windows digest stored; the H7's facts in `chips/stm32h7/chip.yaml` (DES-052) and an emulated binding refused off its pin's line (CTL-039); STEP hulls hashed with a required unit line (ADR 0020 amendment); a fixed payload's mass change (TST-052); the arm firmware's lows (FW-062, FW-063); g++ and clang prints compared (`docs/briefs/round-09/report-r1.md`) |
| Gate | G1-G4 and pendulum references pass on the MuJoCo adapter; Windows joins CI (R1) | Listed G cases pass | Listed G cases pass; G12 limits and minimum safety factor not set (owed by gantry team). On the sourced parts (brief M3-GV, 2026-11-15): G15 safety factors pass (rail_x 37.96, rail_y 24.04, neither rail flagged) and both settled-deflection criteria pass against targets re-derived for the 2040 section (brief M3-GV2: 1.4541401e-5 and 5.2288134e-5 m, measured 1.45415e-5 and 5.22721e-5 m; ACC-029 and ACC-030 converted on the 10-substep record, ruling 103); G12 settle still fails (no swing damping); G16 passes nominally, and its NEMA 17 lift run stalls at 7.43 s (margin -0.308 N m) on the published curve's 60 rpm point (0.30 N m); design finding (ruling 99 (e)): the lift belt carries 55.5 N in G15 (63.5 N on the sizing rule) against the GT2 6 mm working tension 26.2 N, no GT2 width up to 12 mm covers it, the 6 mm belt stays flagged (`docs/gantry-team-inputs.md`) | Criteria 3 and 4 by the import and export seams and the analytical checks (M4-1; architecture doc, Validation); no direct Simscape or Fusion comparison; the matching tolerances not set (owed by gantry team). Passed with owner confirmations: round 6 gate 2026-12-10; milestone 4 gate (round 7) 2026-12-13, Fable gate review at `ab1a629`, the confirmations in `docs/queue.md` ("Milestone 4 gate report") | Second design builds and tests with library and data files only, read as round 8 ruling 1. Passed with owner confirmations: milestone 5 gate (round 8) 2026-12-18, Fable gate review at `090019d` (code of `6869547`, CI green on every job), the confirmations in `docs/queue.md` ("Milestone 5 gate report") | Passed with owner confirmations: milestone 6 gate (round 9) 2026-12-22, Fable gate review at `b953968`, its fixes at `8614787`; the confirmations in `docs/queue.md` ("Milestone 6 gate report"). Known limit: identical recordings are shown on x86-64 CPUs with FMA and AVX2 only (glibc's own variants; ruled 2026-12-23, Decisions log row 55; each run records its level, REC-029) |

## Milestone 7: version 1 finished (round 10)

| | M7 |
|---|---|
| Goal | No version 1 requirement without a real test, a ruling or a named debtor |
| New in the simulator | Closed loops in a design file (`closures`, ADR 0021); joint backlash (ADR 0003 amendment 2026-12-23) |
| New designs and cases | `designs/four_bar/`, F1 and F2 |
| Tests | The stubs of INV, FW, KER, LIB, DES, REC, SIG and TST converted (V2 to V4); a reference test per shipped type a run reads (V6) |
| Data rules | Unit kinds told apart, a part read at its tier (V5); the CPU feature level recorded (V1); component masses reported (BLD-047) |
| Measured | Engine speed (ENG-029), stepper pull-out torque (LIB-022) |
| Test runner | A brake follows a payload's mass change; baselines and output folders refused before a run (S1) |
| Gate | Milestone 7 gate (round 10) 2026-12-23, Fable gate review at `a723669`: pass with owner confirmations; confirmed by the owner 2026-12-23, every item of `docs/briefs/round-10/gate-decisions.md` at its recommendation; merged to main (PR #12) |

## Milestone 8: bring your own machine (round 11)

| | M8 |
|---|---|
| Goal | Someone who has never seen the repository describes, checks, runs and scores a machine of their own, with their own parts and firmware, no shipped file edited |
| The proof | A fresh reader with only `designs/GUIDE.md` and the command line brought a belt-driven lift with a motor, belt, gripper and firmware of its own; kept as ACC-055 (`tests/fixtures/lift/`). The gate reviewer repeated it with a geared turntable and types of its own, native and emulated |
| New for a design | `firmware.application` (DES-059) and `catalog` (DES-060): firmware and parts in the design's own folder, both in the archive as they ran (REC-030); `mechsim channels` writes the pin header (FAC-024) |
| New at `validate` | What a run would refuse of a design (DES-058) and of a case (TST-030), one line an error, with what to do |
| Types | Known by what they declare (`senses`, `acts_on`, `transmission`, `plugin.cpp`), never by name; a user's copy of any shipped type runs (LIB-007, LIB-008) |
| Checks and report | A tool's rated load (INT-039); a stepper outside its model's range (SCO-033) |
| Engine | A recorded joint reaction carries the rope force the step applied (ENG-047): G7 and G9 read 72.6 N on the hook, not a push of 129.5 N that never acted |
| Gate | Milestone 8 gate (round 11) 2026-12-24, Opus audit and Fable gate review: pass with owner confirmations; confirmed by the owner the same day, every item of `docs/briefs/round-11/gate-decisions.md` at its recommendation; merged to main (PR #13) |

Tier 2 split between M3 and M4: M3 yield offset and rope snap, M4 buckling collapse and fastener break (ADR 0010
amendment 2026-11-11, round 5 ruling 3; owner confirms at the gate).

## Engine packages in parallel

Built alongside milestone 1, which ran on the MuJoCo adapter (ADR 0001, ADR 0005 consequences; retired 2026-11-15).

| # | Package | Status |
|---|---|---|
| 1 | Math core and integrators | Calibration spike (R-12), before phase 1 |
| 2 | Rigid multibody: six joint types, kinematic loops | Calibration spike (R-12), before phase 1 |

ADR 0001 names packages 1 and 2 only. "Engine package breakdown beyond packages 1 and 2: after the spike, using its cost model" (ADR 0001 open item). Working names from the phase 0c brief, unnumbered and not ruled: constraints and limits; collision detection; contact solver; flexible members; cables and ropes; transmissions and actuators; failure coupling; determinism and solver health; debug viewer; bindings and packaging; validation suite.

Spike references: pendulum and loaded beam. Output: the project's measured cost model.

## MuJoCo adapter retirement criteria (ADR 0004)

Retired on 2026-11-15 at 29a41d0 (brief M3-RM; owner gate decision 1b, its condition met when brief M3-X2i landed).
Criteria as decided by the owner: criterion 1 met; criterion 2 decided, the four G10 misses below stand as the record
and E9 (the efficiency-damping release artefact, bounded and published per run) is milestone 4's item. The rows below
are the record as it stood at the gate.

| Criterion | | Status (briefs M3-X2b, M3-X2c, 2026-11-14) | Evidence |
|---|---|---|---|
| 1 | Own engine passes the analytical reference suite | Met | PHY-023, `tests/acceptance/test_phy_stubs.py::test_phy_023`: the reference tier enumerated and run on native in a fresh interpreter, 94 passed, 4 expected failures (other modules' unconverted stubs), the 2 bridge-only variants left out; every bridge-parametrized test has its native variant. PHY-021 differential (`tests/reference/test_phy_stubs.py::test_phy_021`) passed; both retired with the bridge, the tier now runs whole on native |
| 2 | Own engine matches the gantry baselines | Not met: four misses of record, all G10, now explained (brief M3-X2i: a model difference at the homing latch and its consequences); the owner decides whether they stand in the way of retirement (ruling 83); E9 bounded and published per run (brief M3-X2i) | PHY-024, `tests/acceptance/test_phy_stubs.py`: `test_phy_024`, a strict expected failure asserting no miss, and `test_phy_024_misses_of_record`, which passes only while the misses equal the list of record (brief M3-X2d). Each criterion is compared at its own axis's tolerance (differential tolerance row, `docs/spec/phy.md`): positions one full step (0.2 mm) plus that axis's belt stretch at rest in that case (lift: (payload + the build's driven mass, 0.4064 kg) g on 1e5 N/m, 0.240 mm empty, 0.436 mm with 2 kg, 0.779 mm with 5.5 kg; x and y 0.2 mm, no load at rest); event times 3 ms; counts exact. Four misses of record, all G10, after the native baseline's regeneration with E8 (brief M3-X2h; 15 values in the rope cases G5, G6, G7, G9, G12, G15 moved, no status changed): G10 `stall_fault` (8 ms) and `slip_fault` (20 ms) explained, the firmware's mismatch rebuilt from both archives (brief M3-X2i): native's counts run ahead by the homing settle (counts zeroed at the latch, then the compliant belt lets go of the homing tension: 2.89 and 2.80 counts), the drive's belt stretch (2.99 counts) and the coast (-0.02 and +0.26 counts), so the crossing comes 3.44 and 9.93 ms earlier and the stop phase v / a, v rising at a, shortens by as much: 6.9 and 19.9 ms predicted against 8 and 20 ms, the rest count and tick quantisation; a model difference (compliant against rigid x belt), not an engine fault; G10 `stall_rehomed` (14 ms) and `slip_carriage_stopped` (0.73 mm against 0.2 mm, which passed before only under the pooled 0.783 mm) its consequences. G7 `hook_held` and G9 `load_held` explained (brief M3-X2g, ruling 94) and no longer misses: the drive is cleared (no rotor damping); on native (a) the belt's efficiency loss, an implicit shaft damping frozen at the step's start rate (ruling 47), holds the released rotor about 2 ms, and (b) before E8 the rope went slack and did not take up again; a three-mass backward-Euler model predicted 2.180 and 1.140 mm against 2.177 and 1.146 observed; with E8 native holds 1.821 mm against the bridge's 2.177 mm, 0.357 mm at the head, inside 0.436 mm. E9 (ruling 94): mechanism (a) bounded and published (brief M3-X2i): per step the frozen damping removes abs(omega_end) / max(abs(omega_start), omega_s) times the loss, above 2 only for a shaft leaving rest; a released rotor lags at most 1 + ln(beta^2 a h / omega_s) / ln((1 + beta) / (2 beta)) + 1/2 steps plus a logarithmic tail (G7: 4.6 steps bound, 3.2 to 3.6 by the recurrence); each native run states the largest ratio per transmission (G7 lift belt 19.97 at 15.033 s); the end-rate form is milestone 4 item E9. G6 `lift_stopped` (0.600 mm) is within its own 5.5 kg lift tolerance. G1 to G5, G8, G11, G13, G14 and P1, P2 within tolerance. Native baseline `test_cases/gantry/baseline.yaml` against `test_cases/gantry/bridge_baselines/`; causes in `test_cases/gantry/README.md` |
| After retirement | Comparison recordings kept as fixed baselines (YAML scoring summaries in git, D4); MuJoCo no longer a runtime dependency | Done 2026-11-15 (brief M3-RM): baselines in place, MuJoCo removed from the build, the wheel, the runtime and CI; `physics.adapter: mujoco` refused naming the retired adapter | PHY-025, `tests/unit/test_phy_stubs.py::test_phy_025`: 13 gantry and 2 pendulum fixed bridge baselines, generated once. PHY-026, `tests/invariant/test_phy_stubs.py`: nothing anywhere imports MuJoCo or the bridge package (import checker), no source includes a MuJoCo header, a run loads no MuJoCo module and the extension registers no MuJoCo adapter |

Gated on the criteria, not a date.

## Milestone 9: what is recorded is what acted, and what is said can be acted on (round 12)

| | M9 |
|---|---|
| Goal | A recorded force is the force the step applied; a line of `validate` or of the report is true and says what to do |
| Recorded forces | Welds (ENG-035), contacts (ENG-020) and drag (ENG-053) as the step applied them, with the reactions they carry (ENG-013); a rope lets go on the force that acted (ENG-047, ENG-034) and ends the run where its taut set gains energy past a tenth (ADR 0016 amendment 2026-12-25) |
| Engine faults found | A load on a flexible body refused by round-off at sound time steps (ENG-052, held to 60 digits); a static start on a stiff wire (ENG-054); a tick's motor pulses all in the first of its finer steps (SIG-038) |
| Checks | Impact read as a rise over a time (INT-011); a tool's rated load as a criterion (`rated_load`, SCO-014) |
| New at `validate` | Likely mistakes as warnings: switches, coils, supplies, a driver too weak, encoder lines (DES-061); one set of rules with the run (DES-058, TST-030) |
| Report | Each approximation in plain words with what to do, its detail in the archive (SCO-013); a motor judged at a time step of 0.2 ms (SIG-033) |
| Archive, baseline | All that lies beside a design, and a digest over it (REC-030); a baseline keeps a `pass` or `fail`, and says what moved |
| The proof | Four readers with only `designs/GUIDE.md` and the command line built and used a jib arm (ACC-056, `tests/fixtures/jib/`); two reviewers a carriage on a screw (ACC-057, `tests/fixtures/carriage/`) and a belt drive with little to spare. A turntable with types of its own joined ACC-055, native and emulated |
| Gate | Milestone 9 gate (round 12) 2026-12-25: Opus audit without blocker or major; the Fable gate review at `0c59357` failed one item, the report's advice on motors, closed by brief M9-P5; its fresh confirmation: pass with owner confirmations, the reference tier without a miss; confirmed by the owner 2026-12-26, every item of `docs/briefs/round-12/gate-decisions.md` at its recommendation |

## After milestone 9: fidelity items and carry

The fidelity items were assigned here by ruling 8 of 2026-12-08 (`docs/briefs/round-06/plan.md`) under M4-6: kept, not
dropped, and taken up by the next milestone that needs them. Milestone 5's carry was closed by round 9, and
milestone 6's by round 10, milestone 7's by round 11 and milestone 8's by round 12, but for the rows below.

| Item | Source | Reason it waits |
|---|---|---|
| Full two-way coupling of a carried load (the carried body riding the deflected member, its back-reaction on the member) | Round 5 rulings 69, 70; ENG-052, PHY-035 | Assigned past milestone 4 by M4-6; the one-way load path and its validity flag (ENG-052) stand meanwhile |
| True stick friction | Round 5 ruling 38 | Assigned past milestone 4 by M4-6 |
| INT-005 plate theory | M4-6; INT-005 | Assigned past milestone 4 by M4-6 |
| Two-axis bending with the torsion lock | Round 5 rulings 65, 33; M4-6 | In milestone 4 only if a milestone 4 case needs it (M4-6); none does (plan assumption 9) |
| The MSVC runtime's math functions across CPUs, and the engine's own Eigen solves from 32 allowed angles against cache-size blocking | Round 9 gate review; INV-023 | Unmeasured; Windows digests equal on two CPU types, shipped members have at most 17 hinges |
| The H7's shape left in C++: 16-bit encoder limits and mid-scale start, the HX711 protocol, one I2C bus, one frame channel, an error text naming the `stm32h7` preset | Round 9, H1 review F4 | Needed before a chip unlike the H7 |
| CTL-024 emulated (SPI) | Round 9 plan, out of scope | No design binds SPI |
| FW-035 and FW-070 in real H7 time | Round 9, brief M6-F1 | Renode counts instructions (0.64 cycles each); needs the board |
| Engine speed with a load on the rope and at finer steps (ENG-029) | Round 10, P1 | Reported, no floor (decision 1); a brief on the rope is a candidate |
| Damped contact on the second-order tier rebounds too fast (ENG-055) | Round 10, second review of B1 | No shipped case has one; the drive rows' cure, with friction reviewed |
| A transmission's backlash on the second-order tier (refused), and its damper's pull on the default tier (ENG-043) | Round 10, B1 | A brief when a design needs both; the pull is small |
| A coordinate for the part behind a joint's free play (ENG-015) | Round 10, B1 | No shipped design has a joint with backlash |
| ACC-038, a stepper at its curve's last speed | Milestone 6 gate review; round 10, P1 | Needs a motor model with electrical detail |
| Two case files of one id in a folder suite share an archive name | Round 10, S1 review; milestone 9 gate, item 24 | Refused only when a baseline is in play; a warning is ruled for the next milestone |
| The gantry's hook: a part with a real rating in place of the 5 kg placeholder, which INT-039 flags at `warn` | Round 10, decision 6; `docs/gantry-team-inputs.md` | From the gantry team |
| A motor's drive renewed within the time step, so that lost steps and torque margin are right at 1 ms (SIG-033, PHY-034); the static start's tolerance never below one rounding of the position times its stiffness (ENG-054) | Milestone 9 gate, items 14, 15 | Ruled 2026-12-26: the next milestone, first; G12 and G15 move |
| A flexible body that swings with a load at one place of it (ENG-052) | Milestone 9 gate, item 22 | Ruled 2026-12-26: the next milestone, second; a load that slides along it stays as now |
| The section of a flexible body weighed once, not twice (BLD-048) | Milestone 9 gate, item 17 | Ruled 2026-12-26: the next milestone, third; the gantry's recordings and G15's target move once |
| A rope's force along the direction at the end of the step (ENG-047) | Milestone 9 gate, item 13 | Ruled 2026-12-26: the next milestone, with the first; every rope recording moves |
| A criterion on a rope's pull that the report calls wrong is an error; a start at rest on an overloaded rope is one; a rope that snaps has its line; the integrity table's `snap` reads the applied force (INT-022) | Milestone 9 gate, items 8, 20, 23 | Ruled 2026-12-26: the next milestone |
| A damping ratio for the arm's gears and `substeps: 7` for A6 | Milestone 9 gate, item 16 | Ruled 2026-12-26: the next milestone; the arm's baseline moves |
| The memory a run needs told, and refused above a limit; the report's notes in plain words and the lines it lacks; `validate` on a payload hung from another body | Milestone 9 gate, items 4, 9, 24, 25 | Ruled 2026-12-26: the next milestone, one brief |
| A real driver of 3 A or more in the catalogue; a time step given as a part of the tick, for ticks such as 3 kHz | Milestone 9 gate, items 18, 26 | Ruled 2026-12-26: the next milestone |

## Open values owed by the gantry team

From `docs/rulings/2026-11-02-planning-rulings.md`, "Still open". Answers from `docs/gantry-team-inputs.md` (gantry
team 2026-11-11).

| Value | Where it bites (source) | Status |
|---|---|---|
| STM32 part, after the peripheral smoke test | M4 emulated mode (architecture doc Risks) | Answered 2026-11-11: NUCLEO-G474RE (STM32G474RE), pending the milestone 4 smoke test; target flags open |
| Encoder placement | Design parameter, both supported (Decisions log row 14) | Answered 2026-11-11: axis side, on the frame |
| Flexible members, sections, static or dynamic 1 cm target | M3; planning default: rails flexible, static target, dynamic reported (Decisions log row 17) | Rail length answered 2026-11-11: 0.5 m per rail; material answered 2026-11-11: PETG printed lengthwise, the rails since replaced by a sourced 2040 aluminium extrusion (owner decision 4, brief M3-GV); section a replaceable sourced value; static or dynamic target still open (planning default stands) |
| Workspace dimensions and rated load | G15, G16 use rated load; design-load rule | Answered 2026-11-11: rated load 10 lb = 4.536 kg (overload 5.216 kg); workspace 0.5 m, 0.5 m, lift 0.5 m |
| Swing angle and settle time limits for G12; minimum safety factor | G12 and G15 pass criteria | Minimum safety factor answered 2026-11-11: 1.5, in the design; G12 limits still open (0.1 rad, 5 s placeholders) |
| New-target-during-move and lift-while-moving policies | G13 "defined policy" | New target answered 2026-11-11: operator choice, reject or queue, default reject; lift-while-moving still open (reject placeholder) |
