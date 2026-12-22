# ADR 0020: STEP import as the optional extra `mechsim[cad]`

Date: 2026-12-18
Status: Accepted (owner 2026-12-22, "go with default for all"; the proposed tolerances DES-018 1e-6, DES-022 5 % and DES-020's rule accepted with it); amendment of 2026-12-22 (round 9, hull hashes) proposed, for the owner at the milestone 6 gate
Closes rulings: M4-2 (STEP import, ruled by the owner 2026-12-12 after spike T: milestone 5, as an optional extra);
round 8 rulings 9, 10 and 11 (coordinator, for the owner's confirmation at the milestone 5 gate)
Supersedes: Architecture doc, Technology recommendation, "Data and files" in part (OCP and CoACD are used only in the
optional extra and only at import; the build reads the hull files the import wrote and needs neither)

## Context
The architecture doc (Technology recommendation, Data and files) reads STEP with Open CASCADE through the OCP Python
bindings for geometry, mass properties and mesh export, with collision meshes from convex decomposition (CoACD); the
design spec carries it as DES-017 to DES-020, DES-022's STEP half and DES-023 (with LIB-028), inside ADR 0002's v1
contact scope (primitives and convex hulls, no mesh contact) and Decisions log rows 19 (a STEP body as a catalog part)
and 22 (declared mass properties win, STEP recomputes them as a cross-check). Spike T (`docs/briefs/round-06/report-t.md`)
measured the packages: OCP's `GProp` matches closed forms to 1e-12 or better, CoACD gives identical hulls for a seed
whatever the thread count, but OCP is about 380 MB installed, a transfer after a failed read ends the interpreter, a
well-formed file with a face removed reads as done with the wrong volume, OCCT prints to standard output, CoACD
voxel-remeshes an unwelded mesh, and coacd 1.0.14 has no macOS x86_64 wheel. URDF (DES-021) needs neither package. The
owner chose on 2026-12-12 to take STEP import in milestone 5 as the optional extra `mechsim[cad]` (report T's
recommendation). Brief M5-C1 built it; its review found a partly unreadable file imported with the wrong mass
(invariant 7) and no path from the import to a build, and brief M5-C1b closed both under round 8 rulings 9 to 11.

## Decision
As built in briefs M5-C1 and M5-C1b.

### 1. The extra and its pins
| Item | Decision |
|---|---|
| Extra | `[project.optional-dependencies] cad` in `pyproject.toml`: `cadquery-ocp-novtk==8.0.1.*` (Apache-2.0; the bundled OCCT LGPL-2.1 with exception) and `coacd==1.0.14` (MIT); installed by `pip install mechsim[cad]` or `uv sync --extra cad` |
| Not taken | `cadquery-ocp` (pulls VTK, a 140 MB wheel), cadquery and build123d (large dependency trees), gmsh (GPL, needs system libGLU) (report T, Alternatives) |
| Core install | Has neither package. `mechsim`, `mechsim.design` and `mechsim.facade` import as before; every STEP entry point raises one error (`CadExtraMissingError`) naming the extra and both install commands (DES-017) |
| Loading | `mechsim.design.step.step_importer(seed, threshold)` loads the importer lazily, so OCP's import time (about 0.5 s) is paid by an import only |

### 2. The boundary
Every OCP import is in `mechsim/design/step/occt.py` and every CoACD import in `mechsim/design/step/hulls.py`; neither
module is imported outside `mechsim/design/step/` and `tests/`, a rule of `tools/check_imports.py` (modules `OCP` and
`coacd`, DES-017). `__init__.py`, `document.py` and `obj.py` import no OCP. `importer.py` holds `OcpStepImporter`, the
`StepImporter` of `mechsim/design/cad.py`, with one lock around OCCT and CoACD. The OCP calls stay in one adapter so an
OCP major version (whose API changed between 7 and 8, report T risk 3) is a change to `occt.py` and the pin only.

### 3. The seam
| Entry | Behaviour |
|---|---|
| `Facade.import_step(step, out, body, material, process=None, seed=0, declared=None, part=None)` (FAC-023) | Writes into `out` the body's design entry `<body>.yaml` (a mapping the design's `bodies` list takes, with a header comment: the file's length units, the solids, the volume, the body size, the hull files, the CoACD threshold and seed, the hull volume ratio and count, the DES-020 flag, the mass check, OCCT's messages), the STEP file copied byte for byte as `<body>.step` and the hull files, every file with LF line endings; nothing written and no folder made before the import succeeds; a missing input `not_found`, a refused file, name, material, process, part, seed or declared body `validation_failed` (field `step`), a missing extra `validation_failed` naming `mechsim[cad]` |
| `mechsim import-step <file.step> --body --material --out [--process] [--seed] [--part] [--declared]` | Through the facade, confined to `--files-root` as `import-urdf` is; prints the files written, the flag and the notes |
| `python -m mechsim.design.step` | The same arguments and files, unconfined |
| `--declared <design.yaml>` (DES-022) | The design body of the imported name gives declared mass properties, compared with the recomputed ones by `cross_check_mass` at the entry's `mass_check_tolerance`; a mismatch is reported (the outcome's `mass_check`, the entry's header, the CLI output), not an error, and the declared values are written (Decisions log row 22) |
| `--part <name>` (DES-023, LIB-028) | Writes the body's `catalog_part` with the type taken from the part; the body then takes its component type and parameters from the part |

### 4. The reader and its refusals (invariant 7)
- `ReadFile`'s status is checked before any transfer call; any status but done is an error (a transfer after a failed
  read ends the process, report T risk 1).
- Lengths are read in metres (`SetSystemLengthUnit(1000.0)` after `ReadFile`, invariant 3); the file's own length unit
  names are kept as `file_units`.
- The file holds at least one solid and nothing outside its solids. No solid, a face or shell outside every solid, a
  solid of non-positive volume, two solids sharing volume (a common volume over 1e-9 of the smaller one's), and every
  read failure (missing, empty, truncated, garbage) are errors naming the file by its name, never its absolute path.
- The model check: a file read as done whose complete model check reports any failure (an entity with a syntax error,
  a deleted entity, an unresolved reference), geometry-related or not, is refused naming the file and the failures, so
  a partly read file never imports as a smaller body (brief M5-C1b; round 8 ruling 10, kept strict). Any other failure
  inside a read is an error naming the file.
- Several disjoint solids in one file are one body, their mass properties summed and their hulls kept together.
- OCCT's standard-output printers are removed before each read and the read's file printer on every exit; messages go
  to the result's `messages` and nothing is printed (report T risk 4).
- Mass properties (DES-018): `BRepGProp.VolumeProperties_s` in its default (exact) mode per solid, summed; mass the
  material's typical density times the volume; centre of mass in the body frame; inertia about the centre of mass in
  the body frame's axes as the design's tensor entries.

### 5. The body frame
The body frame is the STEP file's own frame, in metres: the centre of mass, the inertia and the hull vertices are in
it, and the design's joint placements place that frame. With `--declared`, the declared design body's frame must be the
same; the entry's header and the command's help say so (brief M5-C1b).

### 6. Hulls written as files and read by the build without the extra (round 8 ruling 9)
- Each solid is tessellated (`BRepMesh_IncrementalMesh`, linear deflection 1e-3 of the body size, angular 0.2 rad) and
  its vertices welded (a grid of 1e-9 of the body size, degenerate triangles dropped) before `coacd.run_coacd`
  (preprocess `auto`), so a mesh is never voxel-remeshed for the vertices its faces duplicate (report T risk 5).
- Each hull is written as a Wavefront OBJ file `<body>_hull_<n>.obj` beside the entry: vertices in metres in the body
  frame as `repr` floats, triangles, LF line endings. Hull files of that body's pattern left by an earlier import are
  removed first.
- The entry's `step` geometry records the import (DES-019): `file` (the `<body>.step` copy), `mass_check_tolerance`,
  `hulls` (relative to the entry's folder, unique), `seed` (0 to 2^32 - 1, default 0) and `threshold` ((0, 1], default
  0.05), both required with hulls since the hull bytes depend on the seed (report T risk 8), `file_units`,
  `needs_mesh_contact` and `sha256`. The same file, seed and threshold give byte-identical hull files and a
  byte-identical entry, whatever folder the STEP file is read from.
- The build (BLD-044) reads the listed files with `mechsim.design.step.obj.read_hull`, without OCP or CoACD, into
  neutral convex hulls whose vertices are the files' values exactly; it never decomposes again. A core install without
  the extra builds and runs an imported body. A missing or malformed hull file, or hull files with no design folder to
  resolve them against, is a build failure naming the body and the file.
- The mass cross-check is the import's (DES-022, reported); the build uses the entry's mass properties with a note.
- The re-import path (`build(..., step_importer=, base=)`, Python API only) imports the STEP file again and
  cross-checks the declared values at the entry's `mass_check_tolerance` with the import's body size (the largest edge
  of the solids' bounding box); a mismatch there is a build failure (BLD-011). Listed hull files win over the
  re-import's hulls, which are used only when the geometry lists none.

### 7. Refusals at build
| Case | Result | Source |
|---|---|---|
| A body flagged at import (`needs_mesh_contact: true`), or flagged by the importer on the re-import path | Build failure naming the body | DES-020, BLD-012 |
| A STEP body with neither hull files nor an importer, on a `status: release` design | Build failure naming the body; on a draft design a note naming it | Round 8 ruling 10, BLD-044 |
| The entry's `sha256` differs from the SHA-256 of the STEP file the geometry names (hashed without OCP), or the STEP file is missing | Build failure naming the body and the file (stale hulls after an edited STEP file) | Round 8 ruling 11, BLD-044 |
| An entry with hull files and no `sha256` (written before ruling 11) | Builds with a note | BLD-044 |

STEP and hull errors name files relative to the design file's folder or by their name, never by an absolute path
(ruling 11).

The flag rule (DES-020, brief M5-C1): a body is flagged when the sum of its hull volumes exceeds the solid volume by
more than 5 percent or its hulls number more than 32; both quantities are reported with the flag (the result, the
entry's header, the CLI output). CoACD provides no such rule (report T); a flagged body still imports, with the flag
recorded, and the build refuses it, so a body that needs mesh contact is never approximated outside ADR 0002's scope.

### 8. CI
`.github/workflows/python.yml` job `python-cad` (ubuntu-24.04): `uv sync --locked --extra cad`, then
`MECHSIM_REQUIRE_CAD=1 uv run pytest -m cad -n 4 -rs`; the variable turns a STEP test's skip into a failure. The other
Python jobs install no extra, and the STEP tests there skip naming `mechsim[cad]` (round 8 plan, assumption 7).

## Consequences
- The core install is unchanged: no new core dependency, URDF import (DES-021) as before, and a design with an imported
  body builds and runs from the files the import wrote.
- Installing the extra costs about 390 MB (OCP about 380 MB, coacd 13 MB; report T). Only STEP users and the
  `python-cad` job pay it.
- The extra is tested on Linux CI only. Windows and macOS installs were not run (wheel availability read from PyPI), and
  coacd 1.0.14 has no macOS x86_64 wheel: there the extra needs a source build of coacd or is unsupported.
- The model check is strict on any load failure: a real export with a defective styling or other non-geometric entity
  is refused until cleaned (ruling 10, kept strict for the owner).
- The build trusts the entry's hull list and flag. It checks the STEP file's hash, not the hull files' content against
  the STEP file nor the flag against the hulls, so a hand-edited hull file or `needs_mesh_contact: false` builds as
  written. The entry, the STEP copy and the hull files are design data under review like any design file (invariant 3).
- A run's collision geometry is the hull files byte for byte, so it does not depend on the CoACD build or the platform
  that runs it (invariant 4); re-importing on another platform may give different hull bytes (CoACD determinism was
  measured on one Linux host, report T), which shows as changed hull files in the design's diff.
- A design carrying an imported body keeps the STEP copy and the hull files in version control beside its entry.
- Imports in one process are serialized by the importer's lock (and the facade's write lock).
- Milestone placement: milestone 5 (owner 2026-12-12); DES-017 to DES-020, DES-022's STEP half, DES-023 and LIB-028
  moved from milestone 4.

## Proposed tolerances (T4, for the owner)
| Requirement | Proposed | Measure | Evidence |
|---|---|---|---|
| DES-018 | 1e-6 relative | Volume and mass relative to the closed form; centre-of-mass offset over the body size; each inertia term's error over the largest closed-form principal moment | Report T: the default (exact) integration within round-off (worst 8.3e-13, a box written in INCH); worst 1.8e-8 in the adaptive mode, not used |
| DES-022 | 5 percent | One value for the mass, the centre-of-mass offset over the body size and the inertia norm; an error equal to the tolerance passes; a mismatch reported, not an error | Report T's proposal; not measured against real Fusion values; revisit with the first real part |
| DES-020 flag rule | Hull volume excess over 5 percent, or more than 32 hulls | Per body, both quantities reported | Brief M5-C1; report T's welded L-section gives 2 hulls and +0.009 percent |

The spec rows carry DES-018 and DES-022 as "not set (owed by owner, proposed ...)" and DES-020's rule as proposed for
the owner; none is changed by this ADR.

## Open items
- No protocol kind for `import_step`: the facade method and the CLI exist, but the WebSocket protocol (ADR 0015) has an
  `import_urdf` kind and none for `import_step`, so the browser client cannot import a STEP file. A later protocol
  version adds it.
- The hull count depends on the pose: CoACD decomposes the mesh as posed in the STEP file's frame (called without its
  PCA alignment), so the same part posed differently in its file can give a different hull set and count, and near
  either limit a different DES-020 verdict. No test fixes the dependence; the seed and threshold recorded do not
  capture it.
- CoACD's thread independence was measured on a small case only (report T); curved and large meshes were not run.
- Installs on Windows and macOS, and macOS x86_64 support for coacd, are open beyond milestone 5.
- For the owner at the milestone 5 gate: round 8 rulings 9, 10 (both halves: the release-design refusal and the strict
  model check) and 11; the three proposed values above.

## Amendment 2026-12-22: hull files hashed, their unit required (round 9; proposed, the owner confirms at the milestone 6 gate)
Round 8's gate audit found that a hand-edited hull file, or one written in millimetres, builds silently. Brief M6-S1
closes both. This replaces two statements above.

- Decision, the entry's `hulls`: each item is now `{file, sha256}`, not a bare path. An entry with bare paths is refused;
  import the STEP file again.
- Decision, the hull file: its first line is `# mechsim hull, unit: m`. Any other first line is refused, and the build
  never rescales.
- Consequences, "The build trusts the entry's hull list and flag": the build now checks each hull file's bytes against
  its recorded hash before parsing it, and fails naming the file on a mismatch. A hand-edited hull file no longer builds
  as written.

Still trusted, as design data under review (invariant 3): `needs_mesh_contact`, `seed`, `threshold` and the list itself.
Removing a hull from the list builds a smaller collision shape with no error. The hash covers file bytes only.
