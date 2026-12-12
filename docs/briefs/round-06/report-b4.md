# M4-B4: sourced stand-ins for the build-time rule limits, report (2026-12-09)

Read-only research (general-purpose, Opus, with web access) for ruling M4-5; the report as returned, filed by the
coordinator. Nothing in the repository was edited. Only two figures come from documents that were opened and read
in full context (the 10 degree stability tilt and the ISO 13854 crushing gaps); the span and cantilever ratios
come from concrete design codes and the misalignment figures from a ball-rail catalogue, and neither fits the
rules cleanly. No source gave a design-clearance value.

| Limit | Stand-in | Source | Fetched | Conversion |
|---|---|---|---|---|
| `max_span_to_depth` | 20 (keep) | EN 1992-1-1:2004 Table 7.4N, simply supported, lightly stressed: 20; cross-check FprEN 1992-1-1:2023 Table 9.3 row 1: 12 to 22 | 2004 table: no, cited from memory; 2023 table: yes (CVUT span-depth assessment slides, people.fsv.cvut.cz/~holanjak/vyuka/CM01/presentations/general/span-depth-assessment.pdf) | direct ratio |
| `max_cantilever_to_depth` | 8 (keep) | Same table, cantilever K = 0.4, 0.4 x 20 = 8; 2023 Table 9.3 row 4: 6 to 10 | K = 0.4 yes (structville.com, "Check for deflection of structures according to Eurocode 2", 2020); 2023 row yes | K x basic ratio |
| `max_misalignment` | 0.69 arcmin (2.0e-4 rad); for `run_out`, clearance 20 micrometres | NSK Linear Guides catalogue, LW series, Table 8 (p. A177/A178, PDF dated 2017; docs.rs-online.com/6cff/A700000014193477.pdf) | yes | e2 = 100 micrometres over 500 mm = 2e-4 rad; e1 = 20 micrometres over an unstated length |
| `min_clearance` | 0 m (keep; no source found for a design clearance) | ISO 13854:1996 Table 1 (safety gaps only; preview at cdn.standards.iteh.ai) | yes | none |
| Tip-over `margin` | an angle form: stable at a 10 degree tilt in any direction | IEC 60950-1:2005 clause 4.1, read in the identical IS 13252 (Part 1):2010, p. 125 (law.resource.org/pub/in/bis/S04/is.13252.1.2010.pdf) | yes | margin >= h_cm tan 10 degrees = 0.176 h_cm |

Notes.

1. Span to depth. EN 1992-1-1:2004 gives 20 for a simply supported member at 0.5 percent reinforcement (from
   memory); the 2023 table read says "simply supported 22/19/17" and assumes a long-term deflection limit of
   l/250. Both are for reinforced concrete buildings, not metal machine frames: 20 is a rule of thumb with a
   citation, not a requirement; machine frames usually need less deflection than l/250. Alternative: the AISC
   Commentary guide L/d <= 800/Fy (Fy in ksi) for fully stressed steel floor beams, not read (aisc.org refused).
   No T-slot maker (80/20, Bosch Rexroth, item, MiSUMI) publishes a span ratio; they offer deflection calculators.
2. Cantilever. The 2023 table reads "Cantilever 7 7 6 / 8 7 6 / 10 9 8"; the same caveats.
3. Misalignment. The NSK table: "Permissible values of parallelism in two rails e1: Z0, ZT 20 [LW17] ... Z1, ZZ 9;
   (height) e2: Z0, ZT 100 micrometres/500 mm; Z1, ZZ 45 micrometres/500 mm." e2 is the only figure stated per
   length, so the only angle; it is a height difference between the rails (twist), not the yaw angle the rule
   measures: a proxy. e1 has no stated length and fits the `run_out` check better. These are preloaded ball-rail
   limits, much tighter than 2 arcmin. No source found for V-wheel guides (the DualVee catalogues give component
   tolerances only). Alternatives not fetched: the HIWIN and THK rail-to-rail tables.
4. Clearance. ISO 13854 Table 1: body 500, head 300, leg 180, foot 120, arm 120, hand, wrist or fist 100, toes
   50, finger 25 mm. They apply only where a person can reach into the gap: an optional per-pair rule for
   reachable pinch points, not the default. The gantry's 0.0100 m frame and lift carriage gap would fail a 25 mm
   finger gap. For a machine running clearance: no source found; 0 m stays a placeholder.
5. Tip-over. The clause: "A unit having a mass of 7 kg or more shall not fall over when tilted to an angle of 10
   degrees from its normal upright position." (and a 20 percent of weight push, at most 250 N, at up to 2 m, for
   floor-standing units of 25 kg or more). A fixed distance cannot express it: the rule needs an angle parameter
   or an evaluation with gravity tilted 10 degrees in the worst direction. It is an electrical-equipment
   stability test, not a crane rule. Alternative as a load factor: OSHA 29 CFR 1910.180(c)(1)(i) (fetched): rated
   load at most 75 percent of the tipping load for crawler cranes without outriggers, 85 percent for truck cranes
   and extended outriggers, a payload factor of 1.33 at margin 0 (a new `payload_factor`, to be reconciled with
   the gantry's 15 percent design load).

Coordinator's reading (planned default, for the owner at the gate): the two ratios keep their values with the
citation and the caveat that the source is a concrete code; misalignment keeps 2 arcmin as the default with the
NSK ball-rail figure recorded as the tighter reference for preloaded ball rails (no V-wheel source); clearance
stays a placeholder with ISO 13854 offered as an optional reachable-gap rule; tip-over gains a tilt-angle form
(default 10 degrees) in a follow-up brief, the bare margin kept beside it.
