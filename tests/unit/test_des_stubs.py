"""Unit tier tests for the design spec (DES). Converted: DES-017, DES-019, DES-020, DES-022 and DES-023, STEP import
(brief M5-C1); each skips naming the extra mechsim[cad] without it, except the DES-022 boundary, which needs no OCP.
Fixtures are OCP primitives written to STEP (`step_support`), never the importer's output."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from ruamel.yaml import YAML

from mechsim.builder import build
from mechsim.design.cad import MassPropertiesSI
from mechsim.design.schema import DesignError, StepGeometry, design_materials, load_design, section_part_values
from mechsim.library.registry import default_registry
from mechsim.materials.database import MaterialSet
from mechsim.testing.schema import ROOT
from tests.unit.step_support import ExactImporter, box, compound, l_section, require_cad, torus, write_step

MATERIAL = "aluminium_6063_t5_extrusion"
DENSITY = 2700.0


def _yaml(path: Path) -> object:
    return YAML(typ="safe", pure=True).load(path.read_text(encoding="utf-8"))


@pytest.mark.cad
@pytest.mark.req("DES-017")
@pytest.mark.parametrize(("unit", "names"), [("MM", ["millimetre"]), ("M", ["metre"]), ("INCH", ["INCH"])])
def test_des_017_reads_in_metres_and_keeps_the_file_units(
    tmp_path: Path, capfd: pytest.CaptureFixture[str], unit: str, names: list[str]
) -> None:
    """STEP files shall be read with Open CASCADE through the OCP Python bindings for body geometry.

    A 40 x 20 x 10 mm box in each unit reads as V = 8e-6 m**3 (DES-018's 1e-6) with a 0.04 m body size, the file's unit
    names kept; OCCT's messages land in the result, none on standard output even with a stdout printer re-added."""
    require_cad()
    from OCP.Message import Message, Message_PrinterOStream

    from mechsim.design.step import step_importer

    path = write_step(box(40.0, 20.0, 10.0), tmp_path / "box.step", unit)
    Message.DefaultMessenger_s().AddPrinter(Message_PrinterOStream())
    capfd.readouterr()
    result = step_importer().import_body(path, "plate", DENSITY)
    printed = capfd.readouterr()
    assert printed.out == ""
    volume_error = abs(result.volume - 8.0e-6) / 8.0e-6
    size_error = abs(result.body_size - 0.04) / 0.04
    print(
        f"\nDES-017 box ({unit}): V target 8e-06 m^3 measured {result.volume!r} relative error {volume_error!r} bound "
        f"1e-06; body size target 0.04 m measured {result.body_size!r} relative error {size_error!r} bound 1e-06"
    )
    assert result.file_units == names
    assert result.volume == pytest.approx(8.0e-6, rel=1e-6)
    assert result.body_size == pytest.approx(0.04, rel=1e-6)
    assert result.solids == 1
    assert any("STEP" in message for message in result.messages)


@pytest.mark.cad
@pytest.mark.req("DES-017")
def test_des_017_disjoint_solids_are_one_body(tmp_path: Path) -> None:
    """Two 10 mm cubes, corners at the origin and at (20, 0, 0) mm: V = 2e-6 m**3, centre (0.015, 0.005, 0.005) m by
    symmetry, I_xx = 2 m_c (2 s^2) / 12 (both cubes on the x axis through their centres), body size 0.03 m."""
    require_cad()
    from mechsim.design.step import step_importer

    path = write_step(compound(box(10.0, 10.0, 10.0), box(10.0, 10.0, 10.0, (20.0, 0.0, 0.0))), tmp_path / "two.step")
    result = step_importer().import_body(path, "pair", DENSITY)
    cube = DENSITY * 1.0e-6
    assert result.solids == 2
    assert result.volume == pytest.approx(2.0e-6, rel=1e-6)
    assert result.mass_properties.center_of_mass == pytest.approx((0.015, 0.005, 0.005), rel=1e-6)
    assert result.mass_properties.inertia[0] == pytest.approx(2.0 * cube * 2.0 * 0.01**2 / 12.0, rel=1e-6)
    assert result.body_size == pytest.approx(0.03, rel=1e-6)
    assert len(result.hulls) >= 2


@pytest.mark.cad
@pytest.mark.req("DES-019")
def test_des_019_l_section_two_welded_hulls_byte_identical_per_seed(tmp_path: Path) -> None:
    """STEP import shall export collision meshes by convex decomposition with a library (CoACD), producing convex
    hulls.

    The L-section (7.0e-6 m**3) is not convex and is two boxes exactly, so two hulls; welded, their volume sum lies
    within 1 percent of V (the brief's bound; report T measured +0.009 percent, the unwelded voxel remesh +10 percent).
    The same seed twice writes byte-identical OBJ files, LF only; the seed and threshold are kept."""
    require_cad()
    from mechsim.design.step import step_importer

    path = write_step(l_section(), tmp_path / "l.step")
    first = step_importer(seed=7).import_body(path, "bracket", DENSITY)
    second = step_importer(seed=7).import_body(path, "bracket", DENSITY)
    assert len(first.hulls) == 2
    assert first.volume == pytest.approx(7.0e-6, rel=1e-6)
    assert abs(first.hull_volume - 7.0e-6) <= 0.01 * 7.0e-6
    assert (first.seed, first.threshold) == (7, 0.05)
    one = step_importer(seed=7).export_collision_mesh(first, tmp_path / "one")
    two = step_importer(seed=7).export_collision_mesh(second, tmp_path / "two")
    assert [item.name for item in one] == ["bracket_hull_0.obj", "bracket_hull_1.obj"]
    for left, right in zip(one, two, strict=True):
        assert left.read_bytes() == right.read_bytes()
        assert b"\r" not in left.read_bytes()


@pytest.mark.cad
@pytest.mark.req("DES-019")
def test_des_019_box_mesh_is_welded_to_its_corners(tmp_path: Path) -> None:
    """A box's six planar faces tessellate to 24 face nodes; welded, 8 corners and 12 triangles remain."""
    require_cad()
    from mechsim.design.step.occt import read_step

    read = read_step(write_step(box(40.0, 20.0, 10.0), tmp_path / "box.step"))
    assert read.meshes[0].vertices.shape == (8, 3)
    assert read.meshes[0].faces.shape == (12, 3)


@pytest.mark.req("DES-020")
@pytest.mark.parametrize(
    ("volume", "hull_volume", "count", "flagged"),
    [
        (20.0, 21.0, 2, False),
        (20.0, math.nextafter(21.0, 22.0), 2, True),
        (20.0, 20.0, 32, False),
        (20.0, 20.0, 33, True),
        (20.0, 19.0, 1, False),
        (20.0, 30.0, 40, True),
    ],
)
def test_des_020_flag_rule_limits(volume: float, hull_volume: float, count: int, flagged: bool) -> None:
    """The rule: hull volume more than 5 percent above the solid's (21 / 20 is 5 percent exactly, inside), or more
    than 32 hulls (32 inside). Needs no extra."""
    from mechsim.design.step import needs_mesh_contact

    assert needs_mesh_contact(volume, hull_volume, count) is flagged


@pytest.mark.cad
@pytest.mark.req("DES-020")
def test_des_020_thin_torus_is_flagged_and_still_imports(tmp_path: Path) -> None:
    """An imported body whose collision geometry needs true mesh contact shall be flagged at import as outside the v1
    contact scope.

    Torus R = 50 mm, r = 1 mm. N convex hulls covering the ring each span an arc of about 2 pi / N; the hull of a tube
    arc holds the circular segment of the inner edge, (R - w)^2 (a - sin a) / 2 per slice of half-width w, so the
    excess is at least about 2 pi R / (3 N^2 r): 10 percent at N = 32 (R / r = 50), above 5 percent less the
    tessellation's under 1 percent deficit at 0.2 rad. Fewer hulls exceed it more; more than 32 is flagged by count.
    The L-section (two hulls, +0.009 percent) is not flagged."""
    require_cad()
    from mechsim.design.step import step_importer

    result = step_importer().import_body(write_step(torus(50.0, 1.0), tmp_path / "ring.step"), "ring", DENSITY)
    excess = (result.hull_volume - result.volume) / result.volume
    print(
        f"\nDES-020 torus: measured hull volume excess {excess!r} bound 0.05 (flagged above), "
        f"{len(result.hulls)} hulls bound 32 (flagged above); flagged {result.needs_mesh_contact}"
    )
    assert result.needs_mesh_contact
    assert excess > 0.05 or len(result.hulls) > 32
    assert result.volume == pytest.approx(2.0 * math.pi**2 * 0.05 * 0.001**2, rel=1e-6)
    bracket = step_importer().import_body(write_step(l_section(), tmp_path / "l.step"), "bracket", DENSITY)
    assert not bracket.needs_mesh_contact


@pytest.mark.cad
@pytest.mark.req("DES-022")
def test_des_022_declared_values_checked_and_kept(tmp_path: Path) -> None:
    """Declared mass properties from Fusion or URDF shall be used as the design's values, and the values recomputed
    from STEP shall be compared with them and a mismatch beyond tolerance reported at import.

    Declared = recomputed at the material's density: errors zero, no mismatch. A declared mass 6 percent off
    (recomputed / 1.06): a mass mismatch reported, not an error, and the declared mass written."""
    require_cad()
    from mechsim.design.step import step_importer
    from mechsim.design.step.document import import_step

    path = write_step(box(40.0, 20.0, 10.0), tmp_path / "box.step")
    density = MaterialSet.from_files().material(MATERIAL).density.typ
    recomputed = step_importer().import_body(path, "plate", density).mass_properties
    same = import_step(path, tmp_path / "same", "plate", MATERIAL, process="extrusion", declared=recomputed)
    assert same.mass_check is not None
    assert same.mass_check.mismatches == []
    assert (same.mass_check.mass_error, same.mass_check.center_of_mass_error) == (0.0, 0.0)
    off = recomputed.model_copy(update={"mass": recomputed.mass / 1.06})
    outcome = import_step(path, tmp_path / "off", "plate", MATERIAL, process="extrusion", declared=off)
    assert outcome.mass_check is not None
    assert [item.quantity for item in outcome.mass_check.mismatches] == ["mass"]
    print(
        f"\nDES-022 box: declared mass 6 percent off: measured mass error {outcome.mass_check.mass_error!r} "
        f"target 0.06 tolerance 0.05, reported {[item.quantity for item in outcome.mass_check.mismatches]}; "
        f"declared = recomputed: measured mass error {same.mass_check.mass_error!r} bound 0.05"
    )
    assert outcome.mass_check.mass_error == pytest.approx(0.06, rel=1e-12)
    entry = _yaml(tmp_path / "off" / "plate.yaml")
    assert isinstance(entry, dict)
    assert entry["mass_properties"]["mass"] == f"{off.mass!r} kg"
    assert "mismatch: declared mass" in (tmp_path / "off" / "plate.yaml").read_text(encoding="utf-8")


@pytest.mark.req("DES-022")
@pytest.mark.parametrize(("declared_mass", "mismatched"), [(20.0, []), (20.0 * 21.0 / 21.2, ["mass"])])
def test_des_022_five_percent_exactly_passes(tmp_path: Path, declared_mass: float, mismatched: list[str]) -> None:
    """|21 - 20| / 20 = 0.05, exact in binary floating point: an error equal to the tolerance passes; 21 against
    20 * 21 / 21.2 is 6 percent: reported. Needs no OCP: the importer is a stand-in with exact values."""
    step = tmp_path / "part.step"
    step.write_bytes(b"stand-in\n")
    declared = MassPropertiesSI(
        mass=declared_mass, center_of_mass=(0.0, 0.0, 0.0), inertia=(1.0, 1.0, 1.0, 0.0, 0.0, 0.0)
    )
    from mechsim.design.step.document import import_step

    outcome = import_step(step, tmp_path / "out", "part", MATERIAL, declared=declared, importer=ExactImporter())
    assert outcome.mass_check is not None
    assert [item.quantity for item in outcome.mass_check.mismatches] == mismatched
    if mismatched == []:
        assert outcome.mass_check.mass_error == 0.05


@pytest.mark.cad
@pytest.mark.req("DES-023")
@pytest.mark.req("LIB-028")
def test_des_023_step_body_declared_as_a_catalog_part(tmp_path: Path) -> None:
    """An imported STEP body shall be declarable as a catalog part, and the design shall then take its component type
    and parameters from that part.

    `--part steel_bar_10mm_1m` writes catalog_part with the part's type; the pendulum with its link replaced by the
    entry loads, the body's type and section values are the part's (area 1e-4 m**2, I 8.333e-10 m**4, length 1 m);
    built (a flexible body, rigid build keeping its member, the hull files read), the neutral body names the part and
    its structural member's section is the part's 10 mm square bar, A = a^2 and I = a^4 / 12 at a = 0.01 m, not the
    loaded design's alone; naming another type is refused by the loader; an unknown part is refused at import."""
    require_cad()
    from mechsim.design.step import StepError
    from mechsim.design.step.document import import_step

    path = write_step(l_section(), tmp_path / "l.step")
    folder = tmp_path / "design"
    import_step(path, folder, "link", MATERIAL, process="extrusion", part="steel_bar_10mm_1m")
    entry = _yaml(folder / "link.yaml")
    assert isinstance(entry, dict)
    assert entry["catalog_part"] == {"type": "flexible_beam", "part": "steel_bar_10mm_1m"}
    data = _yaml(ROOT / "designs" / "pendulum" / "design.yaml")
    assert isinstance(data, dict)
    data["bodies"][0] = entry
    yaml = YAML(typ="safe", pure=True)
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(data, stream)
    design = load_design(folder / "design.yaml")
    body = design.bodies[0]
    assert isinstance(body.geometry, StepGeometry)
    assert body.geometry.file == "link.step"
    assert body.catalog_part is not None
    registry = default_registry()
    resolved = registry.resolve_part(body.catalog_part.part, {})
    assert resolved.type == body.catalog_part.type == "flexible_beam"
    values = section_part_values(body, registry)
    assert values is not None
    assert values["area"] == pytest.approx(1e-4)
    assert values["second_moment"] == pytest.approx(8.333333333333334e-10)
    assert values["length"] == pytest.approx(1.0)
    data["bodies"][0]["flexible"] = {"supports": ["clamped", "free"]}
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(data, stream)
    flexible = load_design(folder / "design.yaml")
    built = build(flexible, registry, design_materials(flexible), rigid_members=True)
    assert built.physics is not None
    assert [item.catalog_part for item in built.physics.bodies if item.name == "link"] == ["steel_bar_10mm_1m"]
    section = built.physics.structural_members[0].section
    assert section.area == pytest.approx(0.01**2, rel=1e-12)
    assert section.second_moment_of_area == pytest.approx(0.01**4 / 12.0, rel=1e-12)
    assert section.length == pytest.approx(1.0, rel=1e-12)
    del data["bodies"][0]["flexible"]
    data["bodies"][0]["catalog_part"]["type"] = "payload"
    with (folder / "design.yaml").open("w", encoding="utf-8", newline="\n") as stream:
        yaml.dump(data, stream)
    with pytest.raises(DesignError, match="is not of type 'payload'"):
        load_design(folder / "design.yaml")
    with pytest.raises(StepError, match="unknown catalog part 'no_such_part'"):
        import_step(path, tmp_path / "other", "link", MATERIAL, part="no_such_part")
    assert not (tmp_path / "other").exists()
