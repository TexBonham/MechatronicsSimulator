"""STEP import beyond the converted stubs (brief M5-C1): invariant 7 refusals in a subprocess each, the extra's
absence, the arguments, the hull writer, the facade method and the CLI (DES-017 to DES-023, FAC-023)."""

from __future__ import annotations

import hashlib
import io
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim.cli import main
from mechsim.design.cad import ConvexHull, StepImportResult
from mechsim.design.step import CadExtraMissingError, StepError
from mechsim.design.step.document import hull_text, import_step, write_hulls
from mechsim.facade.service import Facade, FacadeError, FacadeServices
from tests.unit.step_support import (
    CAD_MISSING,
    ExactImporter,
    box,
    compound,
    face_only,
    l_section,
    remove_one_face,
    require_cad,
    shell_of,
    write_step,
)

MATERIAL = "aluminium_6063_t5_extrusion"
URDF = """<robot name="arm">
  <link name="base"/>
  <link name="bracket">
    <inertial><origin xyz="{x!r} {y!r} {z!r}"/><mass value="{mass!r}"/>
      <inertia ixx="{ixx!r}" iyy="{iyy!r}" izz="{izz!r}" ixy="{ixy!r}" ixz="{ixz!r}" iyz="{iyz!r}"/></inertial>
  </link>
  <joint name="mount" type="fixed"><parent link="base"/><child link="bracket"/></joint>
</robot>
"""
REFUSE = """
import sys
from pathlib import Path
from mechsim.design.step import StepError, step_importer
try:
    step_importer().import_body(Path(sys.argv[1]), "part", 2700.0)
except StepError as error:
    print("REFUSED " + str(error))
    sys.exit(0)
print("ACCEPTED")
sys.exit(1)
"""
WITHOUT_EXTRA = """
import sys
sys.modules["OCP"] = None
sys.modules["coacd"] = None
import mechsim, mechsim.design, mechsim.facade, mechsim.design.step.document
from mechsim.design.step import CadExtraMissingError, step_importer
try:
    step_importer()
except CadExtraMissingError as error:
    print(error)
    sys.exit(0)
sys.exit(1)
"""


def _refusal_file(tmp_path: Path, case: str) -> Path:
    good = write_step(box(40.0, 20.0, 10.0), tmp_path / "good.step")
    text = good.read_text(encoding="utf-8")
    path = tmp_path / f"{case}.step"
    if case == "truncated_half":
        path.write_bytes(good.read_bytes()[: len(good.read_bytes()) // 2])
    elif case == "truncated_before_end":
        path.write_text(text[: text.index("END-ISO-10303-21")], encoding="utf-8")
    elif case == "garbage":
        path.write_text("this is not a STEP file\n", encoding="utf-8")
    elif case == "empty":
        path.write_bytes(b"")
    elif case == "face_only":
        write_step(face_only(), path)
    elif case == "one_face_removed":
        path.write_text(remove_one_face(text), encoding="utf-8")
    elif case == "overlapping_solids":
        write_step(compound(box(10.0, 10.0, 10.0), box(10.0, 10.0, 10.0, (5.0, 5.0, 5.0))), path)
    elif case == "solid_beside_face":
        write_step(compound(box(10.0, 10.0, 10.0), face_only()), path)
    elif case == "solid_beside_shell":
        write_step(compound(box(10.0, 10.0, 10.0), shell_of(box(5.0, 5.0, 5.0, (50.0, 50.0, 50.0)))), path)
    elif case in ("second_brep_garbled", "second_brep_deleted", "one_point_deleted"):
        two = write_step(
            compound(box(10.0, 10.0, 10.0), box(10.0, 10.0, 10.0, (20.0, 0.0, 0.0))), tmp_path / "two.step"
        )
        lines = two.read_text(encoding="utf-8").splitlines()
        breps = [index for index, line in enumerate(lines) if "MANIFOLD_SOLID_BREP" in line]
        points = [index for index, line in enumerate(lines) if "CARTESIAN_POINT" in line]
        assert len(breps) == 2
        if case == "second_brep_garbled":
            lines[breps[1]] = "#99999 = GARBAGE LINE HERE;"
        elif case == "second_brep_deleted":
            del lines[breps[1]]
        else:
            del lines[points[-1]]
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


@pytest.mark.cad
@pytest.mark.req("DES-017")
@pytest.mark.parametrize(
    ("case", "reason"),
    [
        ("truncated_half", "refused the file"),
        ("truncated_before_end", "refused the file"),
        ("garbage", "refused the file"),
        ("empty", "refused the file"),
        ("missing", "no such STEP file"),
        ("face_only", "holds no solid"),
        ("one_face_removed", "holds no solid"),
        ("overlapping_solids", "share"),
        ("solid_beside_face", "outside every solid"),
        ("solid_beside_shell", "a shell outside every solid"),
        ("second_brep_garbled", "could not load every entity"),
        ("second_brep_deleted", "could not load every entity"),
        ("one_point_deleted", "could not load every entity"),
    ],
)
def test_refused_files_raise_naming_the_file_in_process(tmp_path: Path, case: str, reason: str) -> None:
    """Invariant 7: each refusal is a StepError naming the file by its name (never the folder's absolute path), raised
    in the importing process; the subprocess makes
    a regression to report T's segfault (a transfer after a failed read) fail this test instead of the run. Two 10 mm
    cubes with the second MANIFOLD_SOLID_BREP line garbled or deleted, or one CARTESIAN_POINT deleted, read as done
    and would import one cube (1e-6 m**3 for 2e-6): the load check refuses them (brief M5-C1b)."""
    require_cad()
    path = _refusal_file(tmp_path, case)
    done = subprocess.run(
        [sys.executable, "-c", REFUSE, str(path)], capture_output=True, text=True, timeout=120, check=False
    )
    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.startswith(f"REFUSED {path.name}: ")
    assert str(tmp_path) not in done.stdout
    assert reason in done.stdout


@pytest.mark.req("DES-017")
def test_without_the_extra_the_core_imports_and_step_names_the_extra() -> None:
    """With OCP and coacd unimportable, mechsim, mechsim.design and mechsim.facade import; the entry point raises one
    error naming the extra and both install commands. Runs with or without the extra."""
    done = subprocess.run(
        [sys.executable, "-c", WITHOUT_EXTRA], capture_output=True, text=True, timeout=120, check=False
    )
    assert done.returncode == 0, done.stdout + done.stderr
    assert "mechsim[cad]" in done.stdout
    assert "pip install mechsim[cad]" in done.stdout
    assert "uv sync --extra cad" in done.stdout


@pytest.mark.req("FAC-023")
def test_facade_names_the_missing_extra(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import mechsim.design.step.document as document

    def missing(seed: int, threshold: float) -> None:
        raise CadExtraMissingError("OCP")

    monkeypatch.setattr(document, "step_importer", missing)
    (tmp_path / "part.step").write_bytes(b"stand-in\n")
    facade = Facade(FacadeServices(files_root=tmp_path))
    with pytest.raises(FacadeError) as caught:
        facade.import_step(Path("part.step"), Path("out"), "part", MATERIAL)
    assert caught.value.code == "validation_failed"
    assert caught.value.requirement_id == "FAC-023"
    assert "mechsim[cad]" in caught.value.message
    assert not (tmp_path / "out").exists()


@pytest.mark.req("DES-017")
@pytest.mark.parametrize(
    ("arguments", "message"),
    [
        ({"body": "Link"}, "body name 'Link'"),
        ({"body": "2link"}, "body name '2link'"),
        ({"process": "printed"}, "process 'printed'"),
        ({"material": "unobtainium"}, "material 'unobtainium'"),
        ({"part": "no_such_part"}, "unknown catalog part 'no_such_part'"),
    ],
)
def test_import_arguments_refused_before_anything_is_written(
    tmp_path: Path, arguments: dict[str, str], message: str
) -> None:
    step = tmp_path / "part.step"
    step.write_bytes(b"stand-in\n")
    chosen = {"body": "part", "material": MATERIAL, "process": None, "part": None, **arguments}
    with pytest.raises(StepError, match=message):
        import_step(
            step,
            tmp_path / "out",
            chosen["body"],
            chosen["material"],
            process=chosen["process"],
            part=chosen["part"],
            importer=ExactImporter(),
        )
    assert not (tmp_path / "out").exists()


@pytest.mark.cad
@pytest.mark.req("DES-019")
@pytest.mark.parametrize(
    ("seed", "threshold", "message"),
    [
        (-1, 0.05, "seed must be"),
        (2**32, 0.05, "seed must be"),
        (True, 0.05, "seed must be"),
        (0, 0.0, "threshold must"),
        (0, 1.5, "threshold must"),
        (0, float("nan"), "threshold must"),
    ],
)
def test_seed_and_threshold_bounds(seed: int, threshold: float, message: str) -> None:
    require_cad()
    from mechsim.design.step import step_importer

    with pytest.raises(StepError, match=message):
        step_importer(seed, threshold)


@pytest.mark.cad
@pytest.mark.req("DES-018")
@pytest.mark.parametrize("density", [0.0, -1.0, float("inf"), float("nan")])
def test_density_must_be_positive_and_finite(tmp_path: Path, density: float) -> None:
    require_cad()
    from mechsim.design.step import step_importer

    with pytest.raises(StepError, match="density must be"):
        step_importer().import_body(write_step(box(1.0, 1.0, 1.0), tmp_path / "b.step"), "b", density)


@pytest.mark.req("DES-019")
def test_hull_text_is_obj_and_refuses_a_hull_without_triangles() -> None:
    result = ExactImporter().import_body(Path("x.step"), "part", 1.0)
    tetrahedron = ConvexHull(
        vertices=[(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.0, 0.1, 0.0), (0.0, 0.0, 0.1)],
        faces=[(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)],
    )
    with_hull = result.model_copy(update={"hulls": [tetrahedron]})
    text = hull_text(with_hull, 0)
    assert text.splitlines()[0] == "# mechsim hull, unit: m"
    assert text.splitlines()[2:7] == ["v 0.0 0.0 0.0", "v 0.1 0.0 0.0", "v 0.0 0.1 0.0", "v 0.0 0.0 0.1", "f 1 3 2"]
    points = with_hull.model_copy(update={"hulls": [ConvexHull(vertices=tetrahedron.vertices)]})
    with pytest.raises(StepError, match="hull 0 has no triangles"):
        hull_text(points, 0)


def _facade_folder(tmp_path: Path) -> Facade:
    write_step(l_section(), tmp_path / "bracket.step")
    return Facade(FacadeServices(files_root=tmp_path))


@pytest.mark.cad
@pytest.mark.req("FAC-023")
@pytest.mark.req("DES-022")
def test_facade_import_with_declared_urdf_design(tmp_path: Path) -> None:
    """The URDF importer's design declares the bracket at 6 percent under the L-section's mass, its centre of mass
    and inertia as recomputed: the facade writes the entry (declared mass kept), the STEP copy and two hulls, all LF,
    and reports the mass mismatch alone."""
    require_cad()
    from mechsim.design.step import step_importer
    from mechsim.design.urdf import import_urdf
    from mechsim.materials.database import MaterialSet

    facade = _facade_folder(tmp_path)
    density = MaterialSet.from_files().material(MATERIAL).density.typ
    recomputed = step_importer().import_body(tmp_path / "bracket.step", "bracket", density).mass_properties
    mass = recomputed.mass / 1.06
    x, y, z = recomputed.center_of_mass
    ixx, iyy, izz, ixy, ixz, iyz = recomputed.inertia
    text = URDF.format(mass=mass, x=x, y=y, z=z, ixx=ixx, iyy=iyy, izz=izz, ixy=ixy, ixz=ixz, iyz=iyz)
    (tmp_path / "arm.urdf").write_text(text, encoding="utf-8")
    import_urdf(tmp_path / "arm.urdf", tmp_path / "arm.yaml", MATERIAL, "extrusion")
    summary = facade.import_step(
        Path("bracket.step"), Path("out"), "bracket", MATERIAL, "extrusion", 3, Path("arm.yaml"), None
    )
    assert summary.files == ["out/bracket.yaml", "out/bracket.step", "out/bracket_hull_0.obj", "out/bracket_hull_1.obj"]
    assert summary.mass_mismatches == ["mass"]
    assert summary.hull_count == 2
    assert not summary.needs_mesh_contact
    assert abs(summary.hull_volume_ratio - 1.0) <= 0.01
    for name in summary.files:
        assert b"\r" not in (tmp_path / name).read_bytes() or name.endswith(".step")
    assert (tmp_path / "out" / "bracket.step").read_bytes() == (tmp_path / "bracket.step").read_bytes()
    text = (tmp_path / "out" / "bracket.yaml").read_text(encoding="utf-8")
    entry = YAML(typ="safe", pure=True).load(text)
    assert entry["mass_properties"]["mass"] == f"{mass!r} kg"
    assert entry["geometry"] == {
        "kind": "step",
        "file": "bracket.step",
        "mass_check_tolerance": "5.0 percent",
        "hulls": [
            {"file": name, "sha256": hashlib.sha256((tmp_path / "out" / name).read_bytes()).hexdigest()}
            for name in ("bracket_hull_0.obj", "bracket_hull_1.obj")
        ],
        "seed": 3,
        "threshold": 0.05,
        "file_units": ["millimetre"],
        "needs_mesh_contact": False,
        "sha256": hashlib.sha256((tmp_path / "bracket.step").read_bytes()).hexdigest(),
    }
    assert "seed 3" in text
    assert "length units in the file: millimetre" in text
    assert "# Body frame: the STEP file's own frame" in text


@pytest.mark.cad
@pytest.mark.req("FAC-023")
def test_facade_refusals(tmp_path: Path) -> None:
    require_cad()
    facade = _facade_folder(tmp_path)
    (tmp_path / "junk.step").write_text("junk\n", encoding="utf-8")
    cases = [
        ((Path("missing.step"), Path("out"), "bracket", MATERIAL), "not_found", "FAC-023", "step"),
        ((Path("../bracket.step"), Path("out"), "bracket", MATERIAL), "validation_failed", "FAC-023", "step"),
        ((Path("bracket.step"), Path("../out"), "bracket", MATERIAL), "validation_failed", "FAC-023", "out"),
        ((Path("junk.step"), Path("out"), "bracket", MATERIAL), "validation_failed", "DES-017", "step"),
        ((Path("bracket.step"), Path("out"), "bracket", "unobtainium"), "validation_failed", "DES-017", "step"),
    ]
    for arguments, code, requirement, field in cases:
        with pytest.raises(FacadeError) as caught:
            facade.import_step(*arguments)
        assert (caught.value.code, caught.value.requirement_id, caught.value.field) == (code, requirement, field)
    with pytest.raises(FacadeError) as declared:
        facade.import_step(Path("bracket.step"), Path("out"), "bracket", MATERIAL, declared_path=Path("none.yaml"))
    assert (declared.value.code, declared.value.field) == ("not_found", "declared")
    assert not (tmp_path / "out").exists()


@pytest.mark.cad
@pytest.mark.req("FAC-023")
def test_cli_and_module_entry_write_the_same_files(tmp_path: Path) -> None:
    require_cad()
    write_step(l_section(), tmp_path / "bracket.step")
    out = io.StringIO()
    status = main(
        [
            "import-step",
            str(tmp_path / "bracket.step"),
            "--body",
            "bracket",
            "--material",
            MATERIAL,
            "--out",
            str(tmp_path / "cli"),
            "--process",
            "extrusion",
            "--seed",
            "5",
            "--files-root",
            str(tmp_path),
        ],
        services=FacadeServices(files_root=tmp_path),
        out=out,
    )
    assert status == 0
    assert f"wrote {tmp_path / 'cli' / 'bracket.yaml'}" in out.getvalue()
    assert "inside the v1 contact scope (DES-020)" in out.getvalue()
    done = subprocess.run(
        [
            sys.executable,
            "-m",
            "mechsim.design.step",
            str(tmp_path / "bracket.step"),
            "--body",
            "bracket",
            "--material",
            MATERIAL,
            "--out",
            str(tmp_path / "module"),
            "--process",
            "extrusion",
            "--seed",
            "5",
        ],
        capture_output=True,
        text=True,
        timeout=120,
        check=False,
    )
    assert done.returncode == 0, done.stderr
    names = sorted(path.name for path in (tmp_path / "cli").iterdir())
    assert names == sorted(path.name for path in (tmp_path / "module").iterdir())
    for name in names:
        if name.endswith(".obj"):
            assert (tmp_path / "cli" / name).read_bytes() == (tmp_path / "module" / name).read_bytes()
    refused = io.StringIO()
    status = main(
        [
            "import-step",
            str(tmp_path / "missing.step"),
            "--body",
            "b",
            "--material",
            MATERIAL,
            "--out",
            str(tmp_path / "x"),
            "--files-root",
            str(tmp_path),
        ],
        services=FacadeServices(files_root=tmp_path),
        out=io.StringIO(),
        err=refused,
    )
    assert status == 2
    assert "missing.step" in refused.getvalue()


@pytest.mark.skipif(not CAD_MISSING, reason="the extra is installed; this checks the skip without it")
@pytest.mark.req("DES-017")
def test_step_tests_skip_naming_the_extra_without_it(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("MECHSIM_REQUIRE_CAD", raising=False)
    with pytest.raises(pytest.skip.Exception, match=r"mechsim\[cad\]"):
        require_cad()


class _HullImporter(ExactImporter):
    """The stand-in with `count` tetrahedra, written by the real writer."""

    def __init__(self, count: int) -> None:
        self.count = count

    def import_body(self, path: Path, body: str, density: float) -> StepImportResult:
        tetrahedron = ConvexHull(
            vertices=[(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.0, 0.1, 0.0), (0.0, 0.0, 0.1)],
            faces=[(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)],
        )
        result = super().import_body(path, body, density)
        return result.model_copy(update={"hulls": [tetrahedron] * self.count, "file_units": ["millimetre"]})

    def export_collision_mesh(self, result: StepImportResult, directory: Path) -> list[Path]:
        return write_hulls(result, directory)


@pytest.mark.req("DES-019")
def test_reimport_removes_stale_hull_files_of_that_body_only(tmp_path: Path) -> None:
    """Three hulls, then one: the folder keeps one `part_hull_<n>.obj`, and another body's hulls and a near name stay;
    the entry lists the hull files, the seed and threshold, the file units and the flag as data."""
    step = tmp_path / "part.step"
    step.write_bytes(b"stand-in\n")
    out = tmp_path / "out"
    out.mkdir()
    for name in ("other_hull_0.obj", "part_hull_x.obj", "part_2_hull_0.obj", "part_hull_7.obj.bak"):
        (out / name).write_text("keep\n", encoding="utf-8")
    kept = ["other_hull_0.obj", "part_2_hull_0.obj", "part_hull_7.obj.bak", "part_hull_x.obj"]
    import_step(step, out, "part", MATERIAL, importer=_HullImporter(3))
    hulls = ["part_hull_0.obj", "part_hull_1.obj", "part_hull_2.obj"]
    assert sorted(path.name for path in out.iterdir()) == sorted([*kept, "part.step", "part.yaml", *hulls])
    import_step(step, out, "part", MATERIAL, importer=_HullImporter(1))
    assert sorted(path.name for path in out.iterdir()) == sorted([*kept, "part.step", "part.yaml", "part_hull_0.obj"])
    entry = YAML(typ="safe", pure=True).load((out / "part.yaml").read_text(encoding="utf-8"))
    digest = hashlib.sha256((out / "part_hull_0.obj").read_bytes()).hexdigest()
    assert entry["geometry"]["hulls"] == [{"file": "part_hull_0.obj", "sha256": digest}]
    assert (entry["geometry"]["seed"], entry["geometry"]["threshold"]) == (0, 0.05)
    assert entry["geometry"]["file_units"] == ["millimetre"]
    assert entry["geometry"]["needs_mesh_contact"] is False


@pytest.mark.req("DES-019")
@pytest.mark.req("BLD-044")
def test_hull_files_read_back_exactly(tmp_path: Path) -> None:
    """The builder's reader (no OCP) parses what the writer writes: the same vertices bit for bit and the faces."""
    from mechsim.design.step.obj import read_hull

    result = ExactImporter().import_body(Path("x.step"), "part", 1.0)
    hull = ConvexHull(
        vertices=[(1.0 / 3.0, -2e-17, 0.1), (0.1 + 0.2, 1e300, -0.0), (5e-324, 0.7, 1.0 / 7.0), (0.0, 0.0, 0.1)],
        faces=[(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)],
    )
    path = tmp_path / "part_hull_0.obj"
    path.write_text(hull_text(result.model_copy(update={"hulls": [hull]}), 0), encoding="utf-8", newline="\n")
    read = read_hull(path)
    assert read.vertices == hull.vertices
    assert read.faces == hull.faces


@pytest.mark.req("DES-017")
def test_an_import_error_naming_no_module_is_reported_as_itself(monkeypatch: pytest.MonkeyPatch) -> None:
    """A missing system library raises ImportError without a module name: reported as itself, not as a missing
    package."""
    import builtins

    from mechsim.design.step import step_importer

    real = builtins.__import__

    def failing(name: str, *arguments: Any, **keywords: Any) -> Any:
        if name == "mechsim.design.step.importer":
            raise ImportError("libGL.so.1: cannot open shared object file")
        return real(name, *arguments, **keywords)

    monkeypatch.setattr(builtins, "__import__", failing)
    with pytest.raises(CadExtraMissingError) as caught:
        step_importer()
    assert str(caught.value) == (
        "STEP import could not load the optional extra mechsim[cad]: libGL.so.1: cannot open shared object file"
    )


@pytest.mark.cad
@pytest.mark.req("DES-017")
def test_other_failure_inside_a_read_names_the_file_and_removes_the_printer(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A non-StepError failure inside a read (an OCP or numpy error while meshing) becomes a StepError naming the file,
    and the read's file printer is removed on that exit too."""
    require_cad()
    from OCP.Message import Message

    import mechsim.design.step.occt as occt

    path = write_step(box(10.0, 10.0, 10.0), tmp_path / "cube.step")
    printers = Message.DefaultMessenger_s().Printers().Size()

    def broken(*arguments: Any) -> Any:
        raise RuntimeError("no triangles")

    monkeypatch.setattr(occt, "_mesh", broken)
    with pytest.raises(StepError) as caught:
        occt.read_step(path)
    assert str(caught.value).startswith(f"{path.name}: the STEP read failed: RuntimeError: no triangles")
    assert str(tmp_path) not in str(caught.value)
    assert Message.DefaultMessenger_s().Printers().Size() == printers


@pytest.mark.cad
@pytest.mark.req("DES-019")
def test_entry_is_byte_identical_from_two_folders(tmp_path: Path) -> None:
    """The same STEP bytes read from two folders give the same entry and hull bytes: the reader's messages name the
    file by its name only."""
    require_cad()
    (tmp_path / "a" / "deep").mkdir(parents=True)
    first = write_step(l_section(), tmp_path / "a" / "deep" / "bracket.step")
    second = tmp_path / "b" / "bracket.step"
    second.parent.mkdir()
    second.write_bytes(first.read_bytes())
    import_step(first, tmp_path / "out_a", "bracket", MATERIAL, process="extrusion", seed=7)
    import_step(second, tmp_path / "out_b", "bracket", MATERIAL, process="extrusion", seed=7)
    names = sorted(path.name for path in (tmp_path / "out_a").iterdir())
    assert names == sorted(path.name for path in (tmp_path / "out_b").iterdir())
    for name in names:
        assert (tmp_path / "out_a" / name).read_bytes() == (tmp_path / "out_b" / name).read_bytes(), name
    text = (tmp_path / "out_a" / "bracket.yaml").read_text(encoding="utf-8")
    assert str(tmp_path) not in text
