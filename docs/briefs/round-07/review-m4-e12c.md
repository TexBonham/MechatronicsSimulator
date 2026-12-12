# Review brief: M4-E12c (the second-order tier selectable per run, its approximation lines, the cases on the tier)

Stage review from the spec and the diff (W-02), Fable, fresh, read-only. Subject: `wip/07-e12c` cb8e4eb, cut from the
round head cbe39df (landing 5): aef95b8 (Parts A and B) and cb8e4eb (Part C). Diff: `git diff cbe39df cb8e4eb` (31 files,
about 1490 insertions). Brief of record: `m4-e12c.md` (coordinator's checkout
`/home/user/MechatronicsSimulator/docs/briefs/round-07/`); ADR 0017 (rows "Run configuration", "Approximation line on the
tier", "Gantry and suite cases on the tier", "Start", oracles 5 and 8); `docs/spec/eng.md` (the tier's section, U20 to
U37), `phy.md` (PHY-031, PHY-038, PHY-039 new), `tst.md` (TST-051 new); round 6 ruling 45, round 7 rulings 17 and 21
(`docs/queue.md`). The writer's report is condensed in your prompt. Use your own detached worktree (`git -C
/home/user/MechatronicsSimulator worktree add --detach /home/user/MechatronicsSimulator-07-e12c-review cb8e4eb`, removed
when you finish); scratch `/home/user/scratch-07-e12c-review`. Call cap 70. `MECHSIM_JOBS=2`, `-n 2`.

## Check, in this order

1. Part A, the run configuration: `physics.integrator` and `physics.rho_inf` (0.5 only, refused with `backward_euler` and
   at any other value, by field and value); the schema regenerated; `RunConfig`, `RunMetadata`, `RunIdentity` and the
   archive's root attributes (present only on the tier; an archive without them reads as backward Euler; the run id
   unchanged). ADR 0017 says "recording header and the run's determinism key": is the run's determinism key really
   unchanged for a default run and changed for a tier run (two runs of one case on different tiers must not share a
   key or a cached result: `content_key`, TST-046)? Neither field is reachable by `--set`: is that stated and tested?
2. Part A, the adapter: `make_integrator(config, provider)` over the provider wrapper (the joint-spring extras and every
   tier hook passed through: is any hook dropped or doubled?), `mark_static_start` after the static start (ADR 0017
   "Start"), refusals by name at load or at the step (invariant 7), `tier_record()`. The one engine addition,
   `MultibodyProvider::gravity_mode_frequency(q)`: is it right off a pendulum (a chain, a body with offset mass)?
3. Bit identity of a default run: G1's numeric datasets have an unchanged digest, P1's archive is byte-identical, and G1's
   archive grew by 2.5 KB (the new default-tier contact activation line in its stored approximations). Does any baseline
   digest or canonical form include the approximation lines, so that every gantry baseline entry would move? Run the
   baseline check (the invariant tier's baseline test) at cb8e4eb and say whether it passes unchanged.
4. Part B, the formulas (derive them yourself from the generalized-alpha amplification matrix; do not take the tests'
   numbers): the amplitude kept per period and the frequency ratio from the principal eigenvalue; x = 1.30 keeps 0.877;
   the small-x coefficients pi/27 and 1/8; the flag between x = 0.2859 and 0.2861 at rho_inf 0.5. The bias line's loss
   per period pi[(1 - alpha_f) beta + ((1 - rho)/(1 + rho))^3] x_b^3 (pi/3 x_b^3 at 0.5), the line above 1e-3, the
   refusal above x_b = 0.6547: is the refusal a stated rule in the spec or ADR, or new behaviour the owner must rule?
   The class-change line, the rope line citing U37, the first-order contact line.
5. The default tier's contact activation line: K_n h^2 / m above 0.1 with each body's own mass, so G1's three motor
   shafts are flagged (a rotating shaft's effective mass at contact is not its mass). Is the line correct as stated, and
   what would m_eff be? Classify: fix now, or the owner's ruling.
6. Part C: ACC-037 on the tier at 1 ms (period +3.90e-5 against T_N, amplitude +4.42e-5 after 20 periods; oracle 5's
   0.1 percent); E13's drag references on both tiers (the drag-alone closed form kept on the default tier, ENG-053's
   note); G12 refused at load ("carried joint of member 1 (body 3: trolley; its member's parent moves ...)"). Is that
   refusal a real limit of the tier (E12b2's carried joints on fixed parents only) or an adapter mapping error? No
   gantry case moved and no baseline entry changed: check.
7. Spec and tests (R-18): PHY-038, ENG-055 converted, ENG-003's run-configuration sentence, PHY-039 and TST-051, the
   contract `CLAUDE.md` files. The engine's refusal text still says "(E12b2)": stale. Anything the merge with landing 6
   (R2d edited the run configuration's controller fields and the generated schemas) or the gate will trip on.

Run (in your worktree): `MECHSIM_JOBS=2 tools/locked_build.sh core debug-sanitize -R 'native|generalized|ENG-055|drag'`
(the writer did not run the sanitizer build, nor re-run the engine's `[ENG-055]` cases after its last formatting
cleanup); `uv run pytest -n 2 tests/unit/test_native_tier.py tests/invariant -q`; the ACC-037 test once.

## Verdict

Accept, accept with fixes, or reject, with findings by severity at file:line with evidence, separating what must be fixed
before landing from what belongs to the gate or the owner.
