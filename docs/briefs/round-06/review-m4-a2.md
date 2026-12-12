# Review: M4-A2 (ADR 0017 second-order integrator tier, ADR 0018 serial buses)

Reviewer: Fable (general-purpose), read-only. Review from the documents and the diff only, never the writer's
summary. The commit under review is the single commit on `wip/06-a2` in `/home/user/MechatronicsSimulator-06-a2`
(`git show --stat HEAD` there); the brief it answers is `docs/briefs/round-06/m4-a2.md`. Also read: ADR 0011,
0013, 0016, `core/engine/CLAUDE.md` (Step order, MultibodyProvider), `core/signals/CLAUDE.md`,
`core/controller/CLAUDE.md`, `board_interface/mechsim_board.h`, round 5 rulings 21, 38, 43, 45, 47, 66, 87, 89 in
`docs/queue.md`, rulings 4 and 5 in `docs/briefs/round-06/plan.md`, and
`docs/briefs/round-06/report-s.md` (the Renode smoke test, which the writer did not have). Call cap 30. Change
nothing in the repository; numerical checks go in `/home/user/scratch-06-ra2/`.

ADR 0017. Re-derive, do not trust:
1. For each option the ADR weighs, the amplification on u'' + omega^2 u = 0: spectral radius against x = omega h,
   leading-order amplitude and period errors, the limit as x grows. In particular generalized-alpha's parameter
   formulas in rho_inf (Chung and Hulbert: alpha_m = (2 rho - 1) / (rho + 1), alpha_f = rho / (rho + 1),
   gamma = 1/2 - alpha_m + alpha_f, beta = (1 - alpha_m + alpha_f)^2 / 4) and whether the ADR's form matches the
   convention it states. Check numerically.
2. The proposed tolerances at 1 ms (rigid pendulum period and amplitude within 0.01 percent over 20 periods;
   cantilever first mode within 0.1 percent; ACC-037 within 0.1 percent; energy at most E0 (1 + 1e-9) without
   events and E0 (1 + 0.05) with events): does each follow from the scheme's formulas at the x of that case, with
   margin stated? Is an energy bound of 5 percent growth with events defensible, or does it hide a defect (the
   project's rule: energy never increases with no input, round 5 ruling 66)?
3. The claim that one linear solve per step suffices with an LU and a finite-difference bias Jacobian: cost
   against the current LLT, determinism of a finite-difference Jacobian (step size rule, bit-reproducibility
   across compilers), and whether an analytic Jacobian is available from what the provider already assembles.
4. What stays first order (constraints, limits, contact onset, the rope taut set, the frozen-rate switches) and
   whether mixing it with a second-order update is consistent and stable: name any case where it is not.
5. The interaction with brief E10 (the efficiency loss becomes a Coulomb-like torque in a re-solve, brief
   `m4-e10.md`) and brief E11 (static start, `m4-e11.md`): does the ADR contradict either?
6. Invariant 6 (the default's results bit-identical) and invariant 4.

ADR 0018. Check:
7. The mailbox against ADR 0011 C3 (polled, plain C struct per tick), invariants 1 and 8 and CTL-015 (the same
   firmware source in both modes): can firmware written against the mailbox run unchanged on a real I2C or SPI
   peripheral under Renode, and what does the board layer under `firmware/board/<chip>/` have to do? Does the
   smoke test report change anything the ADR assumes (the External Control API has no I2C call; an LSM6DSO model
   exists; SPI slave callbacks exist)?
8. The capacity rule and timing arithmetic (bytes per tick at the bus clock; the stated one-tick reply latency
   against a 1 kHz control loop and the anti-sway use of the IMU, ruling 4).
9. The board interface version bump to 3.0: what breaks for the existing firmware and the native runtime's
   version check, and whether zero-filling outputs before each tick changes any existing behaviour (UART counts,
   held levels during a freeze: `core/controller/CLAUDE.md`).
10. The HX711 frame channel: is it a faithful abstraction of a data-ready, 24-bit clocked read at 10 or 80
    samples per second, including the gain-select pulses and what firmware must do on the real part?
11. The fault modes and determinism.

For both: template sections complete, status Proposed, README and Decisions log rows consistent, the ADR 0013
amendment accurate, nothing design-specific (R-01).

Report: per ADR a verdict (accept, accept with fixes, reject) and findings with file:line and severity (blocker,
major, minor), then the list of decisions the owner should look at first. Under 500 words.
