# M4-T: STEP dependency spike, report (2026-12-08)

Read-only spike (brief `m4-t.md`); the writer's report as returned, filed by the coordinator. Work was done in a
scratch folder with its own Python 3.12 environment on a 4-core Linux x86_64 host; nothing in the repository
changed. For the owner's decision under ruling M4-2.

## Recommendation

Take STEP import as an optional extra, `mechsim[cad]`, not a core dependency. Pin `cadquery-ocp-novtk==8.0.1.*`
(Apache-2.0; the bundled OCCT is LGPL-2.1 with exception) and `coacd==1.0.14` (MIT). Avoid `cadquery-ocp` (pulls in
VTK, a 140 MB wheel), cadquery and build123d (large dependency trees) and gmsh (GPL, needs system libGLU). URDF
needs neither package, so the core stays light and only STEP users pay about 390 MB installed.

It works: mass properties from `GProp` match the closed forms to 1e-12 or better, and CoACD gives identical hulls
for a given seed regardless of thread count.

Proposed tolerances: DES-018 1e-6 relative (worst measured error 1.8e-8, in the adaptive mode; the default
integration is exact to round-off). DES-022 5 percent, one tolerance for mass, centre-of-mass offset over body size
and inertia norm; not measured against real Fusion values, revisit with the first real part.

## Risks the implementation brief must carry

| # | Risk | Measured | Mitigation |
|---|---|---|---|
| 1 | Process crash (invariant 7) | Calling `NbRootsForTransfer()` or `TransferRoots()` after a failed `ReadFile` segfaults the interpreter (exit 139); no Python exception | Check the `ReadFile` status first and raise on `RetFail` or `RetError`; optionally import in a subprocess |
| 2 | Silent wrong geometry | A well-formed file with one ADVANCED_FACE removed reads as `RetDone`, returns a SHELL that `BRepCheck` calls valid, volume 6400 instead of 8000 mm^3; a file with no solid gives volume 0 and no error | Require at least one `TopAbs_SOLID`; reject faces and shells |
| 3 | OCP API changes between major versions | In OCP 8: `TColStd_SequenceOfAsciiString` gone, `TopoDS.Face_s` became `TopoDS.Face`, `RemovePrinters` takes a `Standard_Type` | Pin exactly; keep every OCP call in one adapter behind `StepImporter` |
| 4 | OCCT writes to stdout | Banners and errors printed to stdout | Remove the default printer and route messages into the import report |
| 5 | CoACD remeshes unwelded meshes | Per-face triangulation duplicates vertices on shared edges; with `auto` preprocessing CoACD voxel-remeshes: hulls of 57 and 79 vertices, about 12 percent extra volume, 4 s | Weld vertices first: hulls of 8 and 10 vertices, +0.009 percent volume, 0.18 to 0.37 s |
| 6 | Platform gap | coacd 1.0.14 has no macOS x86_64 wheel | Source build there, or mark the extra unsupported; OCP covers all four targets |
| 7 | Size | OCP about 380 MB installed; import 0.52 to 0.59 s | Install the extra only in the CI job that runs the CAD tests |
| 8 | Hull bytes depend on the seed | Seeds 0 and 7 give equal hulls but different bytes | Store the seed in the run configuration |

## Wheels (PyPI JSON, 2026-12-08)

| Package | Latest | cp312 / cp313 manylinux x86_64 | win_amd64 | macOS arm64 | macOS x86_64 | Wheel (cp312 linux) | Licence | Dependencies |
|---|---|---|---|---|---|---|---|---|
| cadquery-ocp | 8.0.1.1.0 (2026-10-05) | yes / yes | yes | yes | yes | 67.2 MB | Apache-2.0 | cadquery-ocp-proxy, vtk==9.6.2 (140 MB) |
| cadquery-ocp-novtk | 8.0.1.1.0 (2026-10-05) | yes / yes | yes | yes | yes | 66.8 MB | Apache-2.0 | cadquery-ocp-proxy (pure Python) |
| coacd | 1.0.14 (2026-08-28) | abi3 cp39+: yes / yes | yes | yes | no | 2.7 MB | MIT | numpy |

OCP requires Python >= 3.11, < 3.15 and glibc 2.28 or later. Installed: OCP about 380 MB, coacd 13 MB. Import
time: OCP 0.586 s cold, 0.52 to 0.54 s warm; coacd 0.25 s cold, 0.10 s warm.

## Mass properties (DES-018)

Solids built with `BRepPrimAPI`, written with `STEPControl_Writer` (unit MM, M or INCH), read back, integrated with
`BRepGProp.VolumeProperties_s`, density 2700 kg/m^3. `MatrixOfInertia` is about the centre of mass in global axes.

| Solid | STEP unit | GProp mode | V rel err | m rel err | com err / size | I diag max rel err | I offdiag / max I |
|---|---|---|---|---|---|---|---|
| box 40 x 20 x 10 mm | MM | default | 4.2e-16 | 3.2e-16 | 0 | 5.5e-16 | 0 |
| box | MM | eps 1e-9 | 4.2e-16 | 3.2e-16 | 0 | 4.7e-16 | 0 |
| box | M | default | 4.2e-16 | 3.2e-16 | 0 | 5.5e-16 | 0 |
| box | INCH | default | 7.0e-13 | 7.0e-13 | 3.4e-13 | 8.3e-13 | 3.5e-16 |
| cylinder r 5, h 30 mm | MM | default | 1.8e-16 | 2.7e-16 | 1.4e-16 | 5.7e-15 | 2.1e-17 |
| cylinder | MM | eps 1e-9 (adaptive) | 0 | 1.4e-16 | 1.4e-16 | 1.8e-8 | 5.1e-17 |
| cylinder rotated 90 degrees about X, moved (100, -50, 25) mm | MM | default | 1.8e-16 | 1.4e-16 | 1.1e-15 | 3.0e-13 | 4.9e-15 |
| same, moved | MM | eps 1e-9 | 5.4e-16 | 4.1e-16 | 1.1e-15 | 1.8e-8 | 2.0e-14 |

Units: the file declares its length unit and stores coordinates in it; the reader converts to its system unit (mm
by default). `SetSystemLengthUnit(1000.0)` called after `ReadFile` returns metres directly (before `ReadFile` it has
no effect); `FileUnits` reports the file's own unit. Recommendation: set metres after `ReadFile` (invariant 3) and
record the file's unit in the import result.

## Convex decomposition (DES-019, DES-020)

L-section solid (40 x 40 x 10 mm less a 30 x 30 mm corner, 7.0e-6 m^3), tessellated to 20 triangles,
`coacd.run_coacd(mesh, seed, preprocess_mode)` at threshold 0.05.

| Mesh | Preprocess | Hulls | Hull vertices | Sum of hull volumes / solid | Time |
|---|---|---|---|---|---|
| unwelded | auto | 2 | 57, 79 | 1.103 | 3.9 to 4.3 s |
| unwelded | off | 2 | 8, 10 | 1.00009 | 0.59 s |
| welded | auto | 2 | 8, 10 | 1.00009 | 0.18 to 0.37 s |

Determinism (SHA-256 over vertex and face bytes): the same seed gives identical hulls across three runs in one
process, across two processes, and with `OMP_NUM_THREADS` 1, 4 and unset. Seed 1 gives slightly different hulls;
seed 7 the same geometry as seed 0 with different bytes. CoACD takes `seed` as an argument and has no thread-count
argument (`OMP_NUM_THREADS` only); thread independence was tested on this small case only. DES-020's flag rule is
not provided by CoACD (a threshold on hull count or union excess is a brief decision).

## Failure behaviour (invariant 7)

| Input | `ReadFile` result | Next |
|---|---|---|
| Truncated (half, before END-ISO, mid-entity), garbage text, empty file | `IFSelect_RetFail`, no exception, a parse message on stdout | transfer segfaults |
| Missing file | `IFSelect_RetError` | transfer segfaults |
| Face only, no solid | `RetDone` | SHELL, 0 solids, volume 0, no error |
| One ADVANCED_FACE removed | `RetDone` | SHELL, 0 solids, `BRepCheck` valid, volume 6400 instead of 8000 mm^3, no error |

No case raises a Python exception. The importer must turn a status other than `RetDone`, zero solids, or a
non-positive volume into an error naming the file.

## Alternatives

| Option | Size | Licence | STEP read | Mass properties | Verdict |
|---|---|---|---|---|---|
| OCP (novtk) with coacd | 67 MB wheel, about 390 MB installed (measured) | Apache-2.0 and MIT | yes, measured | GProp, 1e-12 measured | recommended, as an extra |
| gmsh (OCC kernel) | 40 MB wheel, 105 MB installed | GPLv2+ | yes | by its API | import failed here (system `libGLU.so.1` missing); ruled out by licence and system libraries |
| build123d on OCP | OCP plus about 17 dependencies | Apache-2.0 | yes | wraps GProp | heavy for about 50 lines of OCP; not installed |
| cadquery on OCP | OCP with VTK plus casadi, nlopt, numba and more | Apache-2.0 | yes | wraps GProp | heaviest; pins `cadquery-ocp<8.0`; not installed |
| No STEP (URDF with mesh references) | 0 | n/a | no | trusts URDF values, no cross-check | the M4-2 baseline; defers DES-017, 018, 019 and DES-022's recompute |

## Not run

build123d and cadquery installs; gmsh mass properties; any comparison with values declared in Fusion; CoACD on
curved or large meshes; installs on Windows and macOS (wheel availability read from PyPI only); `cadquery-ocp` with
VTK.
