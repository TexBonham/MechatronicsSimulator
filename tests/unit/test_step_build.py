"""An imported STEP body built and run without the extra (round 8 ruling 9, BLD-044, DES-019, DES-020): the hull files
the import writes are the run's collision geometry. Fixtures are OCP primitives written to STEP (`step_support`); the
oracles are closed forms of the L-section and of the engine's stated contact law, never the importer's output."""

from __future__ import annotations

import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Any

import numpy
import pytest
from ruamel.yaml import YAML

from mechsim.builder import BuildError, build
from mechsim.builder.mass import apply, rotation
from mechsim.design.schema import design_materials, load_design
from mechsim.design.step import HULL_COUNT_LIMIT
from mechsim.library.registry import default_registry
from tests.unit.step_support import l_section, require_cad, write_step

MATERIAL = "aluminium_6063_t5_extrusion"
DENSITY = 2690.0
VOLUME = (40.0 * 40.0 - 30.0 * 30.0) * 10.0 * 1e-9
CENTROID = (400.0 * 0.020 + 300.0 * 0.005) / 700.0
THICKNESS = 0.010
DROP = 0.002
STIFFNESS = 1e5
DAMPING = 1e3
G = 9.81
RUN = """
import json
import sys
sys.modules["OCP"] = None
sys.modules["coacd"] = None
from pathlib import Path
from mechsim import _core as core
from mechsim.builder import build
from mechsim.design.schema import design_materials, load_design
from mechsim.library.registry import default_registry
from mechsim.physics.native.prepare import prepare_model
def blocked():
    names = []
    for name in ("OCP", "coacd"):
        try:
            __import__(name)
        except ImportError:
            names.append(name)
    return names
design = load_design(Path(sys.argv[1]))
built = build(design, default_registry(), design_materials(design))
model = built.physics
physics = core.make_physics_adapter("native")
native = prepare_model(model, None, 1e-3)
physics.load(core.PreparedModel(native.model_json, "", native.version), core.Rate(1000))
for _ in range(1000):
    physics.step()
body = physics.outputs().bodies[0]
print(json.dumps({
    "position": list(body.position),
    "orientation": list(body.orientation),
    "velocity": list(body.linear_velocity),
    "hulls": [[list(vertex) for vertex in shape.vertices] for shape in model.bodies[0].shapes],
    "blocked": blocked(),
    "notes": list(built.notes),
}))
"""


def _import(folder: Path, seed: int) -> dict[str, Any]:
    from mechsim.design.step.document import import_step

    step = folder.parent / "l.step"
    if not step.is_file():
        write_step(l_section(), step)
    import_step(step, folder, "bracket", MATERIAL, process="extrusion", seed=seed)
    entry = YAML(typ="safe", pure=True).load((folder / "bracket.yaml").read_text(encoding="utf-8"))
    assert isinstance(entry, dict)
    return entry


def _drop_design(folder: Path, entry: dict[str, Any], status: str = "release") -> Path:
    """The entry as a free body, its STEP frame turned by nothing and raised `DROP` above the floor (z up, K_n, C_n
    per contact point), written beside the entry so its hull paths resolve."""
    linear = {"friction": "0 N", "damping": "0 N*s/m", "backlash": "0 m"}
    angular = {"friction": "0 N*m", "damping": "0 N*m*s/rad", "backlash": "0 rad"}
    contact = {"stiffness": f"{STIFFNESS!r} N/m", "damping": f"{DAMPING!r} N*s/m", "friction": "0.5"}
    data = {
        "name": "imported_drop",
        "version": "1.0.0",
        "source_hash": "unset",
        "status": status,
        "environment": {
            "gravity": ["0 m/s**2", "0 m/s**2", f"{-G!r} m/s**2"],
            "ambient_temperature": "293.15 K",
            "contact": {"default": contact, "floor": {"normal": [0.0, 0.0, 1.0], "offset": "0 m"}},
        },
        "bodies": [entry],
        "joints": [
            {
                "name": "drop",
                "type": "free",
                "parent": "world",
                "child": "bracket",
                "placement": {"position": ["0 m", "0 m", f"{DROP!r} m"]},
                "linear": [linear, linear, linear],
                "angular": [angular, angular, angular],
            }
        ],
    }
    path = folder / "design.yaml"
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        YAML(typ="safe", pure=True).dump(data, stream)
    return path


def _obj_vertices(path: Path) -> list[tuple[float, float, float]]:
    vertices: list[tuple[float, float, float]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("v "):
            x, y, z = (float(field) for field in line.split()[1:])
            vertices.append((x, y, z))
    return vertices


def _rest(vertices: list[tuple[float, float, float]]) -> tuple[float, list[float]]:
    """Closed-form rest of a rigid body on per-vertex springs (ENG-020 plane contact: one contact per penetrating
    hull vertex, force K_n d at rest, w = 1; the friction law is viscous, so nothing tangential at rest).

    The bottom vertices (z_i on the L face, u_i = x_i - x_c, v_i = y_i - y_c about the closed-form centroid) sink by
    d_i = s - a u_i - b v_i - z_i for a small tilt (a, b) and the sink s under the centre of mass; equilibrium is
    sum K d_i = m g and the two moments sum K d_i u_i = sum K d_i v_i = 0 about the centre of mass, three linear
    equations in (s, a, b). The tilt is about 1e-5 rad, so its second-order change of the centre-of-mass height,
    (T / 2) theta^2 / 2, is about 1e-13 m, far below the 1e-3 relative tolerance on s. Returns s and every d_i."""
    bottom = [vertex for vertex in vertices if vertex[2] < THICKNESS / 2.0]
    u = numpy.array([vertex[0] - CENTROID for vertex in bottom])
    v = numpy.array([vertex[1] - CENTROID for vertex in bottom])
    z = numpy.array([vertex[2] for vertex in bottom])
    n = float(len(bottom))
    matrix = numpy.array(
        [
            [n, -u.sum(), -v.sum()],
            [u.sum(), -(u * u).sum(), -(u * v).sum()],
            [v.sum(), -(u * v).sum(), -(v * v).sum()],
        ]
    )
    weight = DENSITY * VOLUME * G / STIFFNESS
    target = numpy.array([weight + z.sum(), (z * u).sum(), (z * v).sum()])
    sink, tilt_x, tilt_y = numpy.linalg.solve(matrix, target)
    depths = [float(sink - tilt_x * a - tilt_y * b - c) for a, b, c in zip(u, v, z, strict=True)]
    return float(sink), depths


@pytest.mark.cad
@pytest.mark.req("BLD-044")
@pytest.mark.req("DES-019")
def test_imported_body_runs_on_its_hull_files_without_the_extra(tmp_path: Path) -> None:
    """Round 8 ruling 9: the L-section (40 x 40 x 10 mm less a 30 x 30 mm corner, aluminium 2690 kg/m**3, V = 7e-6
    m**3) imported, its entry a free body 2 mm above the floor, built and run 1 s at 1 kHz in a process where OCP and
    coacd cannot be imported. Dropped unturned, the L face (z = 0 in the STEP frame, outward normal -z) meets the
    floor, so the centre of mass rests at T / 2 = 5 mm (the extrusion's mirror plane) less the sink s of `_rest`, and
    the lowest hull vertex at the floor less the largest d_i. Tolerance: PHY-029's 1e-3 relative on the rest
    penetration (the backward Euler fixed point is the static solution; settling: overdamped, slow root K_n / C_n =
    100 1/s, exp(-100) after 1 s). The built model's hull vertices are the files' floats exactly."""
    require_cad()
    folder = tmp_path / "drop"
    entry = _import(folder, 7)
    design = _drop_design(folder, entry)
    done = subprocess.run(
        [sys.executable, "-c", RUN, str(design)], capture_output=True, text=True, timeout=300, check=False
    )
    assert done.returncode == 0, done.stdout + done.stderr
    out = json.loads(done.stdout.splitlines()[-1])
    assert out["blocked"] == ["OCP", "coacd"]
    files = [_obj_vertices(folder / hull["file"]) for hull in entry["geometry"]["hulls"]]
    assert [[tuple(vertex) for vertex in hull] for hull in out["hulls"]] == files
    vertices = [vertex for hull in files for vertex in hull]
    sink, depths = _rest(vertices)
    assert min(depths) > 0.0
    turn = rotation(tuple(out["orientation"]))
    world = [out["position"][2] + apply(turn, vertex)[2] for vertex in vertices]
    centre = out["position"][2] + apply(turn, (CENTROID, CENTROID, THICKNESS / 2.0))[2]
    floor = DENSITY * VOLUME * G / (len(depths) * STIFFNESS)
    print(f"\nhulls {len(files)}, vertices {len(vertices)}, bottom {len(depths)}; mass {DENSITY * VOLUME!r} kg")
    print(f"centre of mass height target {THICKNESS / 2.0 - sink!r} m measured {centre!r} m")
    print(f"lowest vertex target {-max(depths)!r} m measured {min(world)!r} m; m g / (n K_n) {floor!r} m")
    print(
        f"BLD-044 drop at rest: centre height target {THICKNESS / 2.0 - sink!r} m measured {centre!r} m, lowest vertex "
        f"target {-max(depths)!r} m measured {min(world)!r} m, bound 1e-3 relative; speed "
        f"{math.hypot(*out['velocity'])!r} m/s bound 1e-6"
    )
    assert THICKNESS / 2.0 - centre == pytest.approx(sink, rel=1e-3)
    assert -min(world) == pytest.approx(max(depths), rel=1e-3)
    assert math.hypot(*out["velocity"]) < 1e-6
    assert any("bracket" in note and "hull files" in note for note in out["notes"])


@pytest.mark.cad
@pytest.mark.req("BLD-044")
@pytest.mark.req("DES-019")
def test_same_seed_imports_build_byte_identical_neutral_models(tmp_path: Path) -> None:
    """The entry imported twice with seed 7, each into its own folder with its own design file, builds byte-identical
    neutral JSON (invariant 4)."""
    require_cad()
    texts: list[str] = []
    for name in ("one", "two"):
        folder = tmp_path / name
        design = load_design(_drop_design(folder, _import(folder, 7)))
        built = build(design, default_registry(), design_materials(design))
        assert built.physics is not None
        texts.append(built.physics.model_dump_json())
    assert texts[0] == texts[1]
    assert "convex_hull" in texts[0]


@pytest.mark.cad
@pytest.mark.req("DES-020")
@pytest.mark.req("BLD-012")
def test_flagged_import_records_the_flag_and_the_build_refuses_it(tmp_path: Path) -> None:
    """DES-020: the torus (R 50 mm, r 1 mm; flagged, the excess bound in test_des_020) imports with
    `needs_mesh_contact: true` in its entry, and the build refuses the body (BLD-012)."""
    require_cad()
    from mechsim.design.step.document import import_step
    from tests.unit.step_support import torus

    folder = tmp_path / "ring"
    step = write_step(torus(50.0, 1.0), tmp_path / "ring.step")
    import_step(step, folder, "bracket", MATERIAL, process="extrusion")
    entry = YAML(typ="safe", pure=True).load((folder / "bracket.yaml").read_text(encoding="utf-8"))
    assert entry["geometry"]["needs_mesh_contact"] is True
    design = load_design(_drop_design(folder, entry))
    with pytest.raises(BuildError) as caught:
        build(design, default_registry(), design_materials(design))
    assert any("body 'bracket'" in failure and "(BLD-012)" in failure for failure in caught.value.failures)


TETRA = (
    "# mechsim hull, unit: m\n"
    "v 0.0 0.0 0.0\nv 0.01 0.0 0.0\nv 0.0 0.01 0.0\nv 0.0 0.0 0.01\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n"
)
STEP_TEXT = "ISO-10303-21;\nstand-in\n"


def _hand_entry(folder: Path, **record: Any) -> dict[str, Any]:
    """A hand-written step entry (no OCP): a stand-in STEP file and the declared mass properties beside it."""
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "bracket.step").write_bytes(STEP_TEXT.encode())
    inertia = {"ixx": "1e-6 kg*m**2", "iyy": "1e-6 kg*m**2", "izz": "2e-6 kg*m**2"}
    return {
        "name": "bracket",
        "material": MATERIAL,
        "process": {"kind": "extrusion"},
        "geometry": {"kind": "step", "file": "bracket.step", "mass_check_tolerance": "5 percent", **record},
        "mass_properties": {"mass": "0.01883 kg", "com": ["0.0135 m", "0.0135 m", "0.005 m"], "inertia": inertia},
    }


def _build_folder(folder: Path, entry: dict[str, Any], status: str = "release") -> Any:
    design = load_design(_drop_design(folder, entry, status))
    return build(design, default_registry(), design_materials(design))


@pytest.mark.req("BLD-012", "DES-020")
@pytest.mark.parametrize("count", [HULL_COUNT_LIMIT, HULL_COUNT_LIMIT + 1])
def test_hull_count_limit_checked_again_at_build(tmp_path: Path, count: int) -> None:
    """DES-020's hull limit on an entry whose flag does not say so (written by hand, or by an importer with another
    limit): at the limit the body builds with every hull, one over it is refused by name before a file is read."""
    folder = tmp_path / str(count)
    digest = hashlib.sha256(TETRA.encode()).hexdigest()
    hulls = [{"file": f"bracket_hull_{number}.obj", "sha256": digest} for number in range(count)]
    entry = _hand_entry(folder, hulls=hulls, seed=0, threshold=0.05)
    if count <= HULL_COUNT_LIMIT:
        for hull in hulls:
            (folder / hull["file"]).write_text(TETRA, encoding="utf-8", newline="\n")
        assert len(_build_folder(folder, entry).physics.bodies[0].shapes) == count
        return
    with pytest.raises(BuildError) as caught:
        _build_folder(folder, entry)
    (failure,) = caught.value.failures
    assert failure.startswith(f"body 'bracket': lists {count} hull files, over DES-020's limit of {HULL_COUNT_LIMIT}")


@pytest.mark.req("BLD-044")
@pytest.mark.parametrize("status", ["release", "draft"])
def test_step_body_without_hulls_or_importer(tmp_path: Path, status: str) -> None:
    """Coordinator ruling 10: no hull files and no importer means no collision shapes; a release design refuses the
    body, a draft builds it with a note naming it."""
    folder = tmp_path / status
    entry = _hand_entry(folder)
    if status == "release":
        with pytest.raises(BuildError) as caught:
            _build_folder(folder, entry, status)
        assert any("body 'bracket'" in item and "ruling 10" in item for item in caught.value.failures)
        return
    built = _build_folder(folder, entry, status)
    assert built.physics.bodies[0].shapes == ()
    assert any("body 'bracket'" in note and "no hull files and no importer" in note for note in built.notes)


@pytest.mark.req("BLD-044")
@pytest.mark.parametrize("case", ["match", "mismatch", "missing", "absent"])
def test_step_file_hash_checked_at_build(tmp_path: Path, case: str) -> None:
    """Coordinator ruling 11: the entry's SHA-256 of the STEP file is checked by hashing the file (no OCP). The digest
    of the stand-in's bytes matches; one byte appended to the STEP file after the import is a failure naming the body
    and the file (stale hulls); the STEP file removed after loading (the loader refuses a missing CAD file itself) is
    a failure naming the body and the file; no recorded digest (an older entry) builds with a note."""
    folder = tmp_path / case
    hull = {"file": "bracket_hull_0.obj", "sha256": hashlib.sha256(TETRA.encode()).hexdigest()}
    record: dict[str, Any] = {"hulls": [hull], "seed": 0, "threshold": 0.05}
    if case != "absent":
        record["sha256"] = hashlib.sha256(STEP_TEXT.encode()).hexdigest()
    entry = _hand_entry(folder, **record)
    (folder / "bracket_hull_0.obj").write_text(TETRA, encoding="utf-8", newline="\n")
    if case == "mismatch":
        with (folder / "bracket.step").open("a", encoding="utf-8", newline="\n") as stream:
            stream.write("x")
        with pytest.raises(BuildError) as caught:
            _build_folder(folder, entry)
        stale = [item for item in caught.value.failures if "body 'bracket'" in item and "'bracket.step'" in item]
        assert len(stale) == 1
        assert "stale" in stale[0]
        return
    if case == "missing":
        design = load_design(_drop_design(folder, entry))
        (folder / "bracket.step").unlink()
        with pytest.raises(BuildError) as missing:
            build(design, default_registry(), design_materials(design))
        named = [item for item in missing.value.failures if "body 'bracket'" in item and "'bracket.step'" in item]
        assert len(named) == 1
        assert "is missing" in named[0]
        assert str(tmp_path) not in named[0]
        return
    built = _build_folder(folder, entry)
    assert len(built.physics.bodies[0].shapes) == 1
    recorded = [note for note in built.notes if "body 'bracket'" in note and "no SHA-256" in note]
    if case == "absent":
        assert len(recorded) == 1
    else:
        assert recorded == []


@pytest.mark.req("BLD-044")
@pytest.mark.req("DES-017")
def test_build_failures_never_carry_the_folder_path(tmp_path: Path) -> None:
    """Build failures from a design under a temporary folder name its files relative to the design file's folder: a
    missing hull file, a malformed one in a subfolder, a hull file that is a folder, a stale STEP file; the reader,
    called without a shown name, names the file by its name."""
    from mechsim.design.step import StepError
    from mechsim.design.step.obj import read_hull

    folder = tmp_path / "deep" / "design"
    record: dict[str, Any] = {
        "hulls": [
            {"file": "missing.obj", "sha256": "0" * 64},
            {"file": "cad/bad.obj", "sha256": hashlib.sha256(b"v 0 0\n").hexdigest()},
            {"file": "cad/folder.obj", "sha256": "0" * 64},
        ],
        "seed": 0,
        "threshold": 0.05,
        "sha256": hashlib.sha256(b"another file").hexdigest(),
    }
    entry = _hand_entry(folder, **record)
    (folder / "cad").mkdir()
    (folder / "cad" / "bad.obj").write_text("v 0 0\n", encoding="utf-8", newline="\n")
    (folder / "cad" / "folder.obj").mkdir()
    with pytest.raises(BuildError) as caught:
        _build_folder(folder, entry)
    failures = caught.value.failures
    for name in ("'bracket.step'", "missing.obj: no such hull file", "cad/bad.obj: line 1", "cad/folder.obj: cannot"):
        assert any(name in item for item in failures), (name, failures)
    assert all(str(tmp_path) not in item for item in failures)
    with pytest.raises(StepError) as raised:
        read_hull(folder / "cad" / "bad.obj")
    assert str(raised.value).startswith("bad.obj: line 1")
    assert str(tmp_path) not in str(raised.value)


@pytest.mark.cad
@pytest.mark.req("BLD-044")
@pytest.mark.parametrize("case", ["unreadable", "missing"])
def test_reimport_step_error_is_a_build_failure(tmp_path: Path, case: str) -> None:
    """BLD-044: on the re-import path (the real importer and a base), a STEP file the reader refuses (the stand-in
    text is not STEP) or one removed after loading is a build failure naming the body and the file relative to the
    design folder, never an escaping StepError or an absolute path."""
    require_cad()
    from mechsim.design.step import step_importer

    folder = tmp_path / "deep" / case
    design = load_design(_drop_design(folder, _hand_entry(folder)))
    if case == "missing":
        (folder / "bracket.step").unlink()
    with pytest.raises(BuildError) as caught:
        build(design, default_registry(), design_materials(design), step_importer=step_importer(), base=folder)
    named = [item for item in caught.value.failures if item.startswith("body 'bracket': STEP file 'bracket.step': ")]
    assert len(named) == 1
    if case == "missing":
        assert "bracket.step: no such STEP file" in named[0]
    else:
        assert "bracket.step: the STEP reader refused the file" in named[0]
    assert all(str(tmp_path) not in item for item in caught.value.failures)
