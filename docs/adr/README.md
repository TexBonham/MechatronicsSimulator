# Architecture decision records

Decisions of record for the simulator. Source rulings: `docs/rulings/2026-11-02-planning-rulings.md`. Process rulings
(W-01 to W-07) are not ADRs and stay in that file; product rulings R-01 to R-03 are rows in the architecture doc's
Decisions log.

| ADR | Title | Status | Closes rulings |
|---|---|---|---|
| [0001](0001-own-physics-engine.md) | Own physics engine in C++ | Accepted | R-04, R-07, R-12, R-13 |
| [0002](0002-collision-and-contact-scope.md) | In-house collision detection and v1 contact scope | Accepted | R-05, R-06 |
| [0003](0003-neutral-physics-model-and-adapters.md) | Engine-neutral physics model behind adapters | Accepted; amendment 2026-12-23 (joint backlash, brief M7-B1) accepted 2026-12-23 | R-10, P2, P3, P4 |
| [0004](0004-mujoco-adapter-lifecycle.md) | MuJoCo adapter as bridge and differential oracle, then retired | Accepted; implemented, retired 2026-11-15 (owner confirmed 2026-11-17) | R-11 |
| [0005](0005-core-runtime-and-language-split.md) | C++ core runtime, Python application layer, tiered plugins | Accepted | R-08, R-09, R-14 |
| [0006](0006-headless-core-and-facade.md) | Headless core, single facade, invariant nine | Accepted | R-15 |
| [0007](0007-front-end.md) | Browser client over a local service, replaceable by a standalone app | Accepted | R-16, R-17 |
| [0008](0008-spec-first-and-test-tiers.md) | Spec before code, strict-xfail stubs, traceability, spec maintenance | Accepted | R-18, T1, T2, T3, T4 |
| [0009](0009-mechanical-integrity-scope.md) | Checks as plugins; v1 check set and milestone placement | Accepted | R-19, R-20 |
| [0010](0010-mid-run-structural-failure.md) | In-loop detection and modeled consequences of structural failure | Accepted; amended 2026-11-11 (tier 2 split, halt field; round 5 rulings 3, 4, owner confirms at the gate); amended 2026-12-08 (how a fastener break is built and released, brief M4-I6; for the owner) | R-21 |
| [0011](0011-firmware-and-native-tick-contract.md) | Firmware language, build, polled native tick, HAL placement | Accepted | C1, C2, C3, C4, C5, C6 |
| [0012](0012-data-conventions.md) | Units, seeding, signal naming, versioning, archives, baselines, tooling | Accepted | L1-L10, D1, D2, D3, D4, R1, R2 |
| [0013](0013-own-engine-integrator.md) | Own-engine integrator | Accepted; later tier opened by ADR 0017 (2026-12-08) | P2 (own-engine half) |
| [0014](0014-mujoco-bridge-split.md) | MuJoCo bridge split: Python translation, C++ stepping | Accepted; MuJoCo half retired 2026-11-15 | refines R-11, ADR 0004 |
| [0015](0015-facade-protocol.md) | Facade protocol: JSON over WebSocket, binary series frames | Accepted | R-16 (protocol), FAC-018 to FAC-020 |
| [0016](0016-rope-model.md) | Rope model: lumped chain with unilateral tension, slack, length change and snap | Accepted (owner 2026-12-12); amendment 2026-12-25 (snap on the applied force, a set that comes back, the energy limit, brief M9-E3) accepted 2026-12-26 | P4; round 5 ruling 2 |
| [0017](0017-second-order-integrator-tier.md) | Second-order integrator tier: generalized-alpha for smooth forces and loop rows, backward Euler impulse for unilateral ones, selected per run | Accepted (owner 2026-12-12); amended 2026-12-12 (ruling 35); round 7 and round 8 amendments accepted 2026-12-22; round 9 amendment (no kernel pin) and round 10's (a transmission's backlash refused on the tier) accepted 2026-12-23 | round 5 ruling 21; M4-6 |
| [0018](0018-serial-buses.md) | Serial buses: I2C and SPI transaction mailbox, HX711 frame channel, board interface 3.0 | Accepted (owner 2026-12-12) | round 4 ruling 2; M4-4 |
| [0019](0019-renode-transport.md) | Renode transport: External Control C client from a per-run Renode child process, kernel-owned lockstep, pin map, faults, Linux-only CI | Accepted (owner 2026-12-12; the H7 part); round 7 amendment (as built) accepted 2026-12-22 | C6; M4-3 |
| [0020](0020-step-import-extra.md) | STEP import as the optional extra `mechsim[cad]`: OCP and CoACD behind `mechsim/design/step/`, hulls written as files the build reads without the extra, the STEP file's hash checked at build | Accepted (owner 2026-12-22); round 9 amendment (hull hashes) accepted 2026-12-23 | M4-2 (owner 2026-12-12); round 8 rulings 9, 10, 11 |
| [0021](0021-closed-loops-in-the-design.md) | Closed loops in the design file: `closures`, a hinge or point closure between two bodies of the joint tree, its place given once, an open start pose refused | Accepted (owner 2026-12-23) | round 10 plan, decision 2; DES-056 |

To add an ADR, copy `0000-template.md` to the next free number with a short slug and fill every section. Add a row to
the table above and a row to the Decisions log in the architecture doc, marking "Changes doc" Yes where the ADR
contradicts existing doc text.
