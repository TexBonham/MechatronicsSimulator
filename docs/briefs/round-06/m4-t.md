# M4-T: STEP dependency spike (read-only)

Agent: general-purpose (Opus). Read-only for the repository: change no tracked file, make no commit. Work in a scratch
folder outside the repository (`/home/user/scratch-06-t/`) with its own environment (`uv venv --python 3.12`). Read
first: root `CLAUDE.md` (tables), `mechsim/design/cad.py` (the import interface, 1 file), spec rows DES-017 to
DES-024, DES-027, DES-037 (`docs/spec/des.md`), LIB-028 (`lib.md`), ruling M4-2 (`docs/queue.md`, search "M4-2"),
Decisions log rows 19 and 22 and the "Data and files" paragraph of the architecture doc (search "Open CASCADE").
Call cap 40.

## Question (ruling M4-2: STEP is a separate decision after a dependency spike)

What would STEP import cost the project as a dependency, and does it work? The architecture names Open CASCADE
through the OCP bindings and CoACD for convex decomposition.

## What to establish

1. Wheels: for `cadquery-ocp` (and `cadquery-ocp-novtk` if it exists) and `coacd`, from the PyPI JSON API: latest
   version, wheels for CPython 3.12 and 3.13 on manylinux x86_64, win_amd64, macOS arm64 and x86_64, wheel size,
   licence. Installed size and import time measured here on 3.12.
2. Mass properties (DES-018): write a 40 x 20 x 10 mm box and a cylinder of radius 5 mm and height 30 mm to STEP
   with OCP, read them back, compute volume, centre of mass and the inertia tensor about the centre of mass with
   `GProp`, and compare with the closed forms (box: V = a b c, I_xx = m (b^2 + c^2) / 12 and cyclic; cylinder:
   V = pi r^2 h, I_axis = m r^2 / 2, I_transverse = m (3 r^2 + h^2) / 12; density 2700 kg/m^3). Report the relative
   errors and propose a tolerance for DES-018 and DES-022 from them. State the STEP file's length unit handling.
3. Convex decomposition (DES-019, DES-020): tessellate an L-shaped solid (non-convex) and run CoACD; report hull
   count, the volume of the union against the solid's, run time, and whether two runs with the same seed give
   byte-identical hulls (invariant 4 needs determinism); what CoACD exposes for a seed and a thread count.
4. Failure behaviour (invariant 7): what happens on a truncated STEP file and on a file with no solid: exception
   type and message.
5. Alternatives in one table (dependency size, licence, STEP read, mass properties, maintenance): OCP alone, gmsh's
   OpenCASCADE kernel, build123d or cadquery on top of OCP, no STEP at all (URDF with mesh references only).

## Report

Write the full report to `/tmp/claude-0/s/701120927851/scratchpad/reports/report-t.md`: the tables above with
measured numbers, the commands run, and a recommendation the owner can decide on: take the dependency or not, as a
core dependency or an optional extra (`mechsim[cad]`), with the risks. Mark anything not run as not run. Final message
under 200 words: the recommendation, the two proposed tolerances, the report path.
