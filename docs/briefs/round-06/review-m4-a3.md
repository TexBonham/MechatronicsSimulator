# Review: M4-A3 (ADR 0019, the Renode transport)

Reviewer: Fable (general-purpose), read-only. Commit 345103b on `wip/06-a3` in
`/home/user/MechatronicsSimulator-06-a3` (`git show --stat HEAD`). The brief: `docs/briefs/round-06/m4-a3.md`.
Evidence base: `docs/briefs/round-06/report-s.md`. Read with it: `docs/adr/0011-*.md`, `docs/adr/0018-serial-buses.md`,
`core/controller/CLAUDE.md`, `docs/spec/ctl.md` (CTL-008 to CTL-022), `board_interface/`, the owner's ruling M4-3
in `/home/user/MechatronicsSimulator/docs/queue.md`. Call cap 25. Change nothing.

An ADR is reviewed for whether its decisions follow from evidence, whether a writer of briefs R1 and R2 could
build from it, and whether it claims more than was shown. Check, with section and severity (blocker, major,
minor):
1. Evidence: every number traced to the spike report's section or marked as an estimate with its derivation
   (the ADR's own: 18 quadrature edges per tick, 48 step pulses per tick, a 26 s case in 13 to 16 minutes, the
   60 minute CI gate): recompute each estimate from the gantry's data (encoder resolution and top speed, step
   rate, the control period) and say whether it holds. Anything stated as verified that the spike did not run
   (the watchdog, SPI, I2C beyond one WHO_AM_I read, USART through the route the ADR chooses).
2. Lockstep (decision 2): "one `run_for(T)` per tick; the firmware ticks from SysTick at half-period phase; the
   runtime checks one firmware tick per period and Renode time against kernel time". Does this give the emulated
   controller the same view as the native shim (ADR 0011: inputs latched at the tick's start, outputs read at
   its end, the tick polled), or does a SysTick-driven tick at half-period phase change the latency by half a
   period against native (G1 to G4 "pass with the same firmware", CTL-015: would the results differ between
   modes, and is that stated)? What is "one firmware tick per period" checked against, and what happens on a
   miss (an error, invariant 7)?
3. The pin map (decision 3), class by class: encoders as quadrature edges through GPIO (the spike's 3996 of 4000
   count: an open item: is a lost count acceptable to carry into R2 or a blocker for position accuracy);
   counting step pulses by callback (ordering against direction changes within a tick); ADC "set at each code's
   centre voltage" (why, and does it reproduce the signal layer's quantisation exactly); UART transmit by a
   bus-access callback and receive by monitor command "only on ticks with bytes" at about 100 ms of wall time
   each (the ADR departs from the spike, which called it unusable per tick: is the operator link's traffic
   sparse enough in G1 to G16, and is determinism kept); I2C and SPI "answered from the signal layer's devices"
   (invariant 1: how, concretely: which Renode peripheral forwards a transaction to the runtime within a
   `run_for`, and does a transaction that needs an answer inside the same tick deadlock against lockstep; ADR
   0018's mailbox answers at tick boundaries: consistent?); duty-cycle PWM and CAN refused by name.
4. Process, version and boundary (decisions 1 and 5): a run-configuration path and `tools/renode.lock`; "the
   image's board-interface version and tick rate are read over the system bus at load" (how: a fixed address? a
   symbol? does that couple the runtime to the firmware beyond the board interface, invariant 8); no Renode type
   across `core/controller`'s interface (CTL-017); the client vendored at a pinned commit with its licence "not
   verified": is that acceptable for an ADR or must it be an open item blocking R2's vendoring.
5. Faults (decision 4): freeze and slow-down as not advancing Renode (KER-021: physics and signals keep
   stepping); brownout hold; reset reloads the image (what survives: RTC, backup domain: stated); emulator faults
   as run errors with time and cause.
6. Options: are the rejected transports (the monitor, a GDB stub, a plugin on Renode's side, pyrenode3) weighed
   fairly against the ruled one, with the reason each fails?
7. Form: the template's sections, Status "Proposed", the README row, the Decisions log row, the open items list
   (the STM32 part is the owner's), `chips/README.md`; nothing in `docs/spec/` changed beyond Source cells.

Report: verdict (accept, accept with fixes, reject), findings in the order above, and the three things the
owner should look at first. Under 400 words.
