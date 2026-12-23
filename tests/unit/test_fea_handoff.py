"""FEA load handoff (ruling M4-1): the load-case export per joint and mount (INT-032, INT-033) and the FEA result
import into a design's calibrations (INT-034, INT-035, DES-035). Rules: `docs/spec/int.md`, section "Load handoff"."""

from __future__ import annotations

import json
import math
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import jsonschema
import numpy as np
import pytest
from ruamel.yaml import YAML

from mechsim.design.schema import blob_hash, load_design
from mechsim.facade.service import Facade, FacadeServices
from mechsim.integrity import fea_import
from mechsim.integrity.export import (
    ALL_JOINTS_NOTE,
    CLOSURES_NOTE,
    NO_JOINTS_NOTE,
    DesignJoints,
    design_joints,
    load_case,
    write_beside,
)
from mechsim.integrity.fea_import import FeaImportError, import_results, main
from mechsim.integrity.plugin import IntegrityError
from mechsim.integrity.table import IntegrityReport
from mechsim.testing.core_driver import CoreDriver, RecordArchiver, RecordArchiveReader, core_builder, core_services
from mechsim.testing.driver import MemberSection
from mechsim.testing.runner import Services, run_case
from mechsim.testing.schema import ROOT

# ===== Load-case export: a native static cantilever ======================
#
# A rigid bar of length L = 1 m along +x, clamped to the world at the origin (mount `bar_mount`), carries a tip block
# (mount `tip_mount` at x = L) under gravity g along -z, released at rest. Both joints are fixed and every body rigid,
# so the run is static from its first step and the root reaction is the equilibrium of the two weights:
#   force on the world  F = (m_bar + m_tip) g along (0, 0, -1),
#   torque on the world M = (m_bar L / 2 + m_tip L) g along (0, 1, 0)   ((x, 0, 0) x (0, 0, -m g) = (0, m g x, 0)),
# and at the tip mount the block's weight P = m_tip g along (0, 0, -1) with zero torque about the block's origin (its
# centre of mass). The masses are the build's (density times box volume); the bound 1e-9 relative is the static
# equilibrium solved to round-off by the fixed-joint solve (INT-032 row).
LENGTH = 1.0
G = 9.81
TIP_DESIGN = """# Rigid cantilever with a tip block (the load-case oracle).
name: tip_cantilever
version: 1.0.0
source_hash: unset
status: draft
description: Rigid bar clamped at the origin carrying a tip block.
environment:
  gravity: [0 m/s**2, 0 m/s**2, -9.81 m/s**2]
  ambient_temperature: 298.15 K
bodies:
  - name: bar
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0.5 m, 0 m, 0 m]
          size: [1 m, 0.01 m, 0.01 m]
  - name: tip
    material: steel_8_8_fastener
    process:
      kind: extrusion
    geometry:
      kind: primitives
      shapes:
        - shape: box
          position: [0 m, 0 m, 0 m]
          size: [0.02 m, 0.02 m, 0.02 m]
joints:
  - name: bar_mount
    type: fixed
    parent: world
    child: bar
    placement:
      position: [0 m, 0 m, 0 m]
  - name: tip_mount
    type: fixed
    parent: bar
    child: tip
    placement:
      position: [1 m, 0 m, 0 m]
"""
TIP_CASE = """id: T1
title: Tip-loaded cantilever at rest
design:
  name: tip_cantilever
  version: 1.0.0
seed: 0
initial_state:
  joints: []
rates:
  physics_step: 1 ms
physics:
  adapter: native
end:
  at: 0.05 s
  max_duration: 1 s
criteria:
  - name: at_rest
    check: value
    quantity: pose:tip.z
    statistic: final
    comparison: at_most
    limit: 1 m
"""


def _write(path: Path, text: str, newline: bytes = b"\n") -> None:
    """A fixture file with the stated line ending on every platform (bytes, no newline translation); the check fails
    at the fixture if anything else came out."""
    assert "\r" not in text
    path.write_bytes(text.encode("utf-8").replace(b"\n", newline))
    written = path.read_bytes()
    assert written.count(b"\n") == text.count("\n")
    if newline == b"\n":
        assert b"\r" not in written
    else:
        assert written.count(b"\r\n") == written.count(b"\n")


def _tip_run(tmp_path: Path) -> tuple[Any, Any, Path, Path]:
    folder = tmp_path / "designs" / "tip_cantilever"
    folder.mkdir(parents=True)
    design = folder / "design.yaml"
    _write(design, TIP_DESIGN)
    case = tmp_path / "T1.yaml"
    _write(case, TIP_CASE)
    designs = tmp_path / "designs"
    driver = CoreDriver(designs_root=designs)
    services = Services(lambda: driver, core_builder, RecordArchiver(designs), designs)
    result: Any = run_case(case, services, None, tmp_path / "runs")
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    build = core_builder(load_design(design))
    return driver.recording(), build, tmp_path / "runs" / "T1-seed0.h5", design


@pytest.fixture(scope="module")
def tip_run(tmp_path_factory: pytest.TempPathFactory) -> tuple[Any, Any, Path, Path]:
    return _tip_run(tmp_path_factory.mktemp("tip"))


@pytest.mark.req("INT-032")
def test_the_root_mount_of_a_static_cantilever_exports_its_weight_and_moment(tip_run: Any) -> None:
    view, build, _archive, _design = tip_run
    masses = {body.name: body.mass for body in build.physics.bodies}
    force = (masses["bar"] + masses["tip"]) * G
    moment = (masses["bar"] * LENGTH / 2.0 + masses["tip"] * LENGTH) * G
    tip_weight = masses["tip"] * G
    case = load_case(view, (), "tip_cantilever", "1.0.0", "T1-seed0", joints=("bar_mount", "tip_mount"))
    root, tip = case.joints
    print(f"root force: closed form {force!r} N, exported {root.force.magnitude!r} N")
    print(f"root torque: closed form {moment!r} N m, exported {root.torque.magnitude!r} N m")
    assert (root.joint, root.kind, root.body, root.child) == ("bar_mount", "mount", "world", "bar")
    assert root.force.magnitude == pytest.approx(force, rel=1e-9)
    assert root.torque.magnitude == pytest.approx(moment, rel=1e-9)
    assert root.force.direction == pytest.approx((0.0, 0.0, -1.0), abs=1e-12)
    assert root.torque.direction == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)
    assert root.force.location == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert (root.force.unit, root.torque.unit) == ("N", "N m")
    assert (tip.joint, tip.kind, tip.body, tip.child) == ("tip_mount", "mount", "bar", "tip")
    assert tip.force.magnitude == pytest.approx(tip_weight, rel=1e-9)
    assert tip.force.direction == pytest.approx((0.0, 0.0, -1.0), abs=1e-12)
    assert tip.force.location == pytest.approx((LENGTH, 0.0, 0.0), abs=1e-12)
    assert tip.torque.magnitude == pytest.approx(0.0, abs=1e-9 * tip_weight * LENGTH)
    assert root.combined is None


@pytest.mark.req("INT-032", "INT-033")
def test_the_files_beside_the_archive_carry_every_design_joint_and_the_design_identity(tip_run: Any) -> None:
    view, _build, archive, design = tip_run
    metadata, _stored = RecordArchiveReader().open(archive)
    report = IntegrityReport(members=(), times=(0.02,))
    written = write_beside(archive, report, view, metadata)
    assert [path.name for path in written] == [
        "T1-seed0.integrity.json",
        "T1-seed0.load_case.json",
        "T1-seed0.load_case.csv",
    ]
    data = json.loads(written[1].read_text(encoding="utf-8"))
    names = [joint["name"] for joint in YAML(typ="safe").load(design.read_text(encoding="utf-8"))["joints"]]
    assert [joint["joint"] for joint in data["joints"]] == names
    assert data["design"] == {"name": "tip_cantilever", "version": "1.0.0"}
    assert data["design_blob"] == blob_hash(design)
    assert data["run_id"] == "T1-seed0"
    assert data["evaluate_from"] == 0.02
    assert data["units"] == {"force": "N", "location": "m", "time": "s", "torque": "N m"}
    assert all(joint["force"]["time"] >= 0.02 for joint in data["joints"])
    csv = written[2].read_text(encoding="utf-8").splitlines()
    assert csv[0].startswith(f"# design tip_cantilever 1.0.0; run T1-seed0; blob {blob_hash(design)};")
    assert "joint,kind,body,child,peak,quantity,unit,time,magnitude,dx,dy,dz,px,py,pz" in csv
    assert sum(1 for line in csv if line.startswith("bar_mount,mount,world,bar,peak,")) == 2


@pytest.mark.req("INT-032")
def test_an_evaluation_start_past_the_run_is_an_error(tip_run: Any) -> None:
    view = tip_run[0]
    with pytest.raises(IntegrityError, match="last sample"):
        load_case(view, (), "d", "1.0.0", "r", evaluate_from=10.0)
    with pytest.raises(IntegrityError, match="joint 'ghost' of the design: no recorded reaction"):
        load_case(view, (), "d", "1.0.0", "r", joints=("bar_mount", "ghost"))


# ===== Load-case export: constructed recordings ===========================


class _Series:
    def __init__(self, values: Any, names: tuple[str, ...] = ()) -> None:
        self.values = np.asarray(values, dtype=np.float64)
        self.names = names
        self.counts: tuple[int, ...] = ()


class _View:
    def __init__(self, times: list[float], series: dict[str, _Series], kinematics: Any) -> None:
        self._times = times
        self.recording = SimpleNamespace(series=series)
        self.kinematics = kinematics

    def times(self) -> list[float]:
        return self._times


def _kinematics() -> Any:
    joint = SimpleNamespace(name="post_mount", kind="fixed", parent=None, child=0)
    slide = SimpleNamespace(name="slide", kind="prismatic", parent=0, child=1)
    return SimpleNamespace(bodies=("post", "carriage"), joints=(joint, slide))


# Reactions parent on child, world-aligned. Rows: t = 0.1, 0.2, 0.3. The mount's force peaks at 0.2 (|(0, 0, 5)|), its
# torque at 0.3 (|(0, 3, 4)| = 5): separate instants. The exported load is the negated reaction.
MOUNT_FORCE = [[0.0, 0.0, 1.0], [0.0, 0.0, 5.0], [0.0, 0.0, 2.0]]
MOUNT_MOMENT = [[0.0, 1.0, 0.0], [0.0, 2.0, 0.0], [0.0, 3.0, 4.0]]
SLIDE_FORCE = [[1.0, 0.0, 0.0], [0.0, -2.0, 0.0], [0.0, 0.0, 0.0]]
SLIDE_MOMENT = [[0.0, 0.0, 0.0]] * 3
POSITIONS = [[[0.0, 0.0, 0.0], [0.1, 0.0, 1.0]], [[0.0, 0.0, 0.0], [0.2, 0.0, 1.0]], [[0.0, 0.0, 0.0], [0.3, 0.0, 1.0]]]


def _view(
    force: list[list[list[float]]] | None = None,
    moment: list[list[list[float]]] | None = None,
    positions: Any = None,
    names: tuple[str, ...] = ("post", "carriage"),
    times: list[float] | None = None,
) -> _View:
    if force is None:
        force = [[a, b] for a, b in zip(MOUNT_FORCE, SLIDE_FORCE, strict=True)]
    if moment is None:
        moment = [[a, b] for a, b in zip(MOUNT_MOMENT, SLIDE_MOMENT, strict=True)]
    if positions is None:
        positions = POSITIONS
    if times is None:
        times = [0.1, 0.2, 0.3]
    series = {
        "physics/joints/reaction_force": _Series(force),
        "physics/joints/reaction_moment": _Series(moment),
        "physics/bodies/position": _Series(positions, names),
    }
    return _View(times, series, _kinematics())


@pytest.mark.req("INT-032")
def test_force_and_torque_peaks_are_taken_separately_with_their_instants_and_locations() -> None:
    case = load_case(_view(), (), "d", "1.0.0", "r")
    mount, slide = case.joints
    assert (mount.kind, mount.body, mount.child) == ("mount", "world", "post")
    assert (mount.force.time, mount.force.magnitude, mount.force.direction) == (0.2, 5.0, (-0.0, -0.0, -1.0))
    assert (mount.torque.time, mount.torque.magnitude) == (0.3, 5.0)
    assert mount.torque.direction == pytest.approx((0.0, -0.6, -0.8))
    assert (slide.kind, slide.body, slide.child) == ("joint", "post", "carriage")
    assert (slide.force.time, slide.force.magnitude) == (0.2, 2.0)
    assert slide.force.location == (0.2, 0.0, 1.0)
    assert slide.torque.magnitude == 0.0
    assert slide.torque.direction == (0.0, 0.0, 0.0)
    assert slide.combined is None
    assert mount.combined is None


@pytest.mark.req("INT-032")
def test_a_mount_holding_a_member_also_gives_its_combined_instant() -> None:
    # Post section A = 1e-4 m^2, I = 1e-8 m^4, c = 0.01 m: mount stress |F| / A + |M| c / I per row is
    # 1e4 + 1e6, 5e4 + 2e6, 2e4 + 5e6 Pa, so the combined instant is 0.3 (F = 2 N, M = 5 N m), neither the force peak
    # alone nor a mix of rows.
    post = MemberSection("post", "steel", 1e-4, 1e-8, 1.0, 1e-8, 0.01, 0.01)
    case = load_case(_view(), (), "d", "1.0.0", "r")
    assert case.joints[0].combined is None
    held = load_case(_with_member_series(_view(), "post"), (post,), "d", "1.0.0", "r")
    mount = held.joints[0]
    assert mount.member == "post"
    assert mount.combined is not None
    force, torque = mount.combined
    assert (force.time, force.magnitude, torque.time, torque.magnitude) == (0.3, 2.0, 0.3, 5.0)
    entry = json.loads(held.to_json())["joints"][0]
    assert entry["combined"]["member"] == "post"
    assert entry["combined"]["time"] == 0.3


def _with_member_series(view: _View, name: str) -> _View:
    for path in (
        "physics/members/start_force",
        "physics/members/start_moment",
        "physics/members/end_force",
        "physics/members/end_moment",
    ):
        view.recording.series[path] = _Series([[[0.0, 0.0, 0.0]]] * 3, (name,))
    return view


@pytest.mark.req("INT-032")
def test_the_window_counts_peaks_from_the_evaluation_start() -> None:
    case = load_case(_view(), (), "d", "1.0.0", "r", evaluate_from=0.25)
    mount = case.joints[0]
    assert (mount.force.time, mount.force.magnitude) == (0.3, 2.0)
    assert case.evaluate_from == 0.25
    exact = load_case(_view(), (), "d", "1.0.0", "r", evaluate_from=0.2)
    assert exact.joints[0].force.time == 0.2


@pytest.mark.req("INT-032")
@pytest.mark.parametrize(
    ("view", "message"),
    [
        (lambda: _view(times=[], force=[], moment=[], positions=[]), "the recording is empty"),
        (lambda: _view(names=("post", "other")), "joint 'slide': no recorded pose of its child body 'carriage'"),
        (
            lambda: _view(force=[[a, b] for a, b in zip(MOUNT_FORCE, [[0.0, math.nan, 0.0]] * 3, strict=True)]),
            "joint 'slide' physics/joints/reaction_force: non-finite value at sample 0",
        ),
        (
            lambda: _view(moment=[[a, b] for a, b in zip(MOUNT_MOMENT, [[0.0, 0.0, math.inf]] * 3, strict=True)]),
            "joint 'slide' physics/joints/reaction_moment: non-finite",
        ),
        (lambda: _view(force=[[row] for row in MOUNT_FORCE]), "joint 'slide': no recorded reaction"),
    ],
)
def test_missing_or_non_finite_loads_are_errors_naming_them(view: Any, message: str) -> None:
    with pytest.raises(IntegrityError, match=message):
        load_case(view(), (), "d", "1.0.0", "r")


@pytest.mark.req("INT-032")
@pytest.mark.parametrize(
    "path", ["physics/joints/reaction_force", "physics/joints/reaction_moment", "physics/bodies/position"]
)
def test_a_missing_series_is_an_error_naming_it(path: str) -> None:
    view = _view()
    del view.recording.series[path]
    with pytest.raises(IntegrityError, match=f"the recording has no {path}"):
        load_case(view, (), "d", "1.0.0", "r")


@pytest.mark.req("INT-032")
def test_a_non_finite_pose_is_an_error_and_unnamed_poses_follow_the_model_order() -> None:
    poses = [[[0.0, 0.0, 0.0], [math.nan, 0.0, 0.0]], *POSITIONS[1:]]
    with pytest.raises(IntegrityError, match="child 'carriage' physics/bodies/position: non-finite"):
        load_case(_view(positions=poses), (), "d", "1.0.0", "r")
    unnamed = load_case(_view(names=()), (), "d", "1.0.0", "r")
    assert unnamed.joints[1].force.location == (0.2, 0.0, 1.0)


@pytest.mark.req("INT-033")
def test_both_files_name_the_design_version_blob_and_run() -> None:
    case = load_case(_view(), (), "machine", "2.1.0", "run-7", design_blob="a" * 40)
    data = json.loads(case.to_json())
    assert (data["design"], data["design_blob"], data["run_id"]) == (
        {"name": "machine", "version": "2.1.0"},
        "a" * 40,
        "run-7",
    )
    lines = case.to_csv().splitlines()
    assert lines[0].startswith(f"# design machine 2.1.0; run run-7; blob {'a' * 40};")
    assert lines[2].startswith("# joints and mounts;")
    assert len(lines) == 4 + 2 * 2


@pytest.mark.req("INT-032")
@pytest.mark.long_run
def test_the_g15_export_has_one_entry_per_joint_and_mount_of_the_design(tmp_path: Path) -> None:
    result: Any = run_case(ROOT / "test_cases" / "gantry" / "G15.yaml", core_services(), None, tmp_path)
    assert result.report is not None, result.score.error
    data = json.loads((tmp_path / "G15-seed15.load_case.json").read_text(encoding="utf-8"))
    design = YAML(typ="safe").load((ROOT / "designs" / "gantry" / "design.yaml").read_text(encoding="utf-8"))
    expected = [(joint["name"], "mount" if joint["type"] == "fixed" else "joint") for joint in design["joints"]]
    assert [(joint["joint"], joint["kind"]) for joint in data["joints"]] == expected
    assert data["design_blob"] == blob_hash(ROOT / "designs" / "gantry" / "design.yaml")
    for joint in data["joints"]:
        for quantity in ("force", "torque"):
            assert math.isfinite(joint[quantity]["magnitude"])
            assert joint[quantity]["time"] >= data["evaluate_from"]


# ===== FEA result import =================================================
#
# The reference cantilever (designs/cantilever_beam, second moment b^4 / 12): E = 205 GPa,
# rho = 7850 kg/m^3 (the build's member section), A = 1e-4 m^2, I = 8.3333e-10 m^4, L = 1 m, N = 8 segments,
# clamped-free. The FEA file carries the closed forms of the continuous beam under a tip load P = 10 N:
#   deflection d = P L^3 / (3 E I), frequency f = (1.8751^2 / (2 pi)) sqrt(E I / (rho A L^4)).
# The builder scales E by chain deflection / d and rho by (chain omega / 2 pi f)^2 (BLD row "Calibration scheme").
# The chain: hinges at (j + 1/2) s (s = L / N), springs E I / s, so its tip deflection is
#   P s^3 / (E I) sum_{m=0}^{N-1} (m + 1/2)^2 = P L^3 / (3 E I) (1 - 1 / (4 N^2)),
# giving stiffness_scale = 1 - 1 / (4 N^2) = 0.99609375 at N = 8. Its frequency is the lowest root of K phi =
# omega^2 M phi in the hinge angles (rigid segments of mass rho A span, rotary inertia m span^2 / 12, the last a
# half segment), solved below from that statement; with E I scaled by stiffness_scale the chain's omega scales by
# sqrt(stiffness_scale), so mass_scale = stiffness_scale (omega_chain / (2 pi f))^2. Both to 1e-9; the BLD 2 percent
# row bounds the chain's own errors (|stiffness_scale - 1| and |omega_chain / (2 pi f) - 1| within 0.02).
MODULUS = 205e9
DENSITY = 7850.0
AREA = 1e-4
SECOND_MOMENT = 8.333333333333334e-10
SEGMENTS = 8
TIP_LOAD = 10.0
BETA = 1.8751


def _chain_omega(segments: int) -> float:
    s = LENGTH / segments
    rigidity = MODULUS * SECOND_MOMENT
    hinges = [(j + 0.5) * s for j in range(segments)]
    spans = [s] * (segments - 1) + [s / 2.0]
    stiffness = np.diag([rigidity / s] * segments)
    mass = np.zeros((segments, segments))
    for index in range(segments):
        start = hinges[index]
        span = spans[index]
        body = DENSITY * AREA * span
        lever = np.array([start + span / 2.0 - hinges[j] if j <= index else 0.0 for j in range(segments)])
        turn = np.array([1.0 if j <= index else 0.0 for j in range(segments)])
        mass += body * np.outer(lever, lever) + body * span * span / 12.0 * np.outer(turn, turn)
    values = np.linalg.eigvals(np.linalg.solve(mass, stiffness))
    return math.sqrt(float(min(values.real)))


def _cantilever(tmp_path: Path) -> Path:
    text = (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8")
    path = tmp_path / "design.yaml"
    _write(path, text)
    return path


def _result(tmp_path: Path, body: str, version: str = "1.0.0") -> Path:
    path = tmp_path / "result.yaml"
    _write(path, f"schema_version: 1\ndesign_version: {version}\nmembers:\n{body}")
    return path


def _closed_form_member() -> str:
    deflection = TIP_LOAD * LENGTH**3 / (3.0 * MODULUS * SECOND_MOMENT)
    frequency = BETA**2 / (2.0 * math.pi) * math.sqrt(MODULUS * SECOND_MOMENT / (DENSITY * AREA * LENGTH**4))
    return (
        f"  - member: bar\n    load: {TIP_LOAD!r} N\n    deflection: {deflection!r} m\n"
        f"    first_natural_frequency: {frequency!r} Hz\n    stiffness: {TIP_LOAD / deflection!r} N/m\n"
    )


@pytest.mark.req("INT-034", "INT-035", "DES-035")
def test_imported_closed_forms_calibrate_the_built_chain_at_its_known_discretisation_error(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    assert import_results(_result(tmp_path, _closed_form_member()), design) == ("bar",)
    loaded = load_design(design)
    calibration = loaded.bodies[0].flexible.calibration  # type: ignore[union-attr]
    assert (calibration.source, calibration.design_version) == ("fea", "1.0.0")  # type: ignore[union-attr]
    build = core_builder(loaded)
    section = build.members[0].section
    assert (section.elastic_modulus, section.density) == (MODULUS, DENSITY)
    record = build.lumped[0]
    target = 2.0 * math.pi * BETA**2 / (2.0 * math.pi) * math.sqrt(MODULUS * SECOND_MOMENT / (DENSITY * AREA))
    stiffness_scale = 1.0 - 1.0 / (4.0 * SEGMENTS**2)
    mass_scale = stiffness_scale * (_chain_omega(SEGMENTS) / target) ** 2
    print(f"stiffness_scale: expected {stiffness_scale!r}, built {record.stiffness_scale!r}")
    print(f"mass_scale: expected {mass_scale!r}, built {record.mass_scale!r}")
    assert record.calibration_source == "fea"
    assert record.stiffness_scale == pytest.approx(stiffness_scale, rel=1e-9)
    assert record.mass_scale == pytest.approx(mass_scale, rel=1e-9)
    assert abs(stiffness_scale - 1.0) <= 0.02
    assert abs(_chain_omega(SEGMENTS) / target - 1.0) <= 0.02


@pytest.mark.req("INT-034")
def test_the_import_keeps_the_rest_of_the_file_and_is_idempotent(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    original = design.read_bytes()
    assert b"\r" not in original
    result = _result(tmp_path, _closed_form_member())
    import_results(result, design)
    once = design.read_bytes()
    import_results(result, design)
    assert design.read_bytes() == once
    assert once.replace(once[once.index(b"      calibration:\n") : once.index(b"joints:\n")], b"") == original
    text = once.decode("utf-8")
    block = text[text.index("      calibration:\n") :].split("joints:\n")[0]
    assert block.splitlines()[1:] == [
        "        source: fea",
        f"        load: {TIP_LOAD!r} N",
        f"        deflection: {TIP_LOAD * LENGTH**3 / (3.0 * MODULUS * SECOND_MOMENT)!r} m",
        block.splitlines()[4],
        "        design_version: 1.0.0",
    ]
    assert block.splitlines()[4].startswith("        first_natural_frequency: ")


@pytest.mark.req("INT-034", "DES-035")
def test_an_existing_calibration_is_replaced_in_place(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    hand = (
        "      calibration:\n        source: hand\n        load: 1 N\n        deflection: 1 mm\n"
        "        first_natural_frequency: 9 Hz\n"
    )
    text = design.read_text(encoding="utf-8").replace("      supports:", hand + "      supports:")
    _write(design, text)
    import_results(_result(tmp_path, _closed_form_member()), design)
    after = design.read_text(encoding="utf-8")
    assert after.index("calibration:") < after.index("supports:")
    assert "source: hand" not in after
    assert load_design(design).bodies[0].flexible.calibration.source == "fea"  # type: ignore[union-attr]


@pytest.mark.req("INT-035")
def test_a_version_mismatch_names_both_and_writes_nothing(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    before = design.read_bytes()
    with pytest.raises(FeaImportError, match=r"design version 1\.1\.0, but .* is version 1\.0\.0"):
        import_results(_result(tmp_path, _closed_form_member(), "1.1.0"), design)
    assert design.read_bytes() == before


OPEN_CALIBRATION = """  - name: bar_calibration
    dimension: choice
    owed_by: test
    note: the design decides.
"""


@pytest.mark.req("INT-034")
@pytest.mark.parametrize(
    ("edit", "member", "message"),
    [
        (None, "ghost", "member 'ghost' is not a body of"),
        (
            lambda text: text.replace("    flexible:", "    rigid_was:").split("    rigid_was:")[0] + JOINTS,
            "bar",
            "member 'bar' is not flexible in",
        ),
        (
            lambda text: (
                text.replace("status: release\n", "status: draft\n")
                .replace("environment:\n", "open_parameters:\n" + OPEN_CALIBRATION + "environment:\n", 1)
                .replace("      supports:", "      calibration: ${bar_calibration}\n      supports:")
            ),
            "bar",
            r"open calibration \$\{bar_calibration\}",
        ),
    ],
)
def test_members_the_design_cannot_take_are_errors_naming_them(
    tmp_path: Path, edit: Any, member: str, message: str
) -> None:
    design = _cantilever(tmp_path)
    if edit is not None:
        _write(design, edit(design.read_text(encoding="utf-8")))
    before = design.read_bytes()
    body = _closed_form_member().replace("member: bar", f"member: {member}")
    with pytest.raises(FeaImportError, match=message):
        import_results(_result(tmp_path, body), design)
    assert design.read_bytes() == before


JOINTS = """joints:
  - name: bar_mount
    type: fixed
    parent: world
    child: bar
    placement:
      position: [0 m, 0 m, 0 m]
"""


@pytest.mark.req("INT-034")
@pytest.mark.parametrize(
    ("body", "message"),
    [
        (
            "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"
            "    stiffness: 2000.01 N/m\n",
            "differs from load / deflection",
        ),
        ("  - member: bar\n    load: 10\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n", "load"),
        ("  - member: bar\n    load: 0 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n", "positive"),
        ("  - member: bar\n    load: 10 N\n    deflection: 5 s\n    first_natural_frequency: 8 Hz\n", "deflection"),
        ("  - member: bar\n    load: 10 N\n    deflection: 5 mm\n", "first_natural_frequency"),
        (
            "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"
            "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n",
            "listed more than once",
        ),
        ("  []\n", "members"),
    ],
)
def test_invalid_result_files_are_rejected(tmp_path: Path, body: str, message: str) -> None:
    design = _cantilever(tmp_path)
    before = design.read_bytes()
    with pytest.raises(FeaImportError, match=message):
        import_results(_result(tmp_path, body), design)
    assert design.read_bytes() == before


@pytest.mark.req("INT-034")
def test_a_stiffness_within_the_cross_check_is_accepted_and_the_version_is_required(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    good = "  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: 8 Hz\n"
    import_results(_result(tmp_path, good + "    stiffness: 2000.001 N/m\n"), design)
    missing = tmp_path / "missing.yaml"
    _write(missing, "schema_version: 1\nmembers:\n" + good)
    with pytest.raises(FeaImportError, match="design_version"):
        import_results(missing, design)


@pytest.mark.req("INT-034")
def test_the_committed_schema_is_fresh_and_takes_a_result_file(tmp_path: Path) -> None:
    assert fea_import.SCHEMA_PATH == ROOT / "schemas" / "fea_result.json"
    assert fea_import.SCHEMA_PATH.read_text(encoding="utf-8") == fea_import.schema_text(), (
        "schemas/fea_result.json is stale: run uv run python -m mechsim.integrity.fea_import --write-schema"
    )
    schema = json.loads(fea_import.SCHEMA_PATH.read_text(encoding="utf-8"))
    jsonschema.Draft202012Validator.check_schema(schema)
    jsonschema.validate(YAML(typ="safe").load(_result(tmp_path, _closed_form_member()).read_text()), schema)
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate({"schema_version": 1, "members": []}, schema)


@pytest.mark.req("INT-034", "INT-035")
def test_the_module_entry_point_imports_and_refuses_a_mismatched_version(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    out, err = StringIO(), StringIO()
    status = main([str(_result(tmp_path, _closed_form_member())), "--design", str(design)], out=out, err=err)
    assert (status, err.getvalue()) == (0, "")
    assert "calibrated bar" in out.getvalue()
    before = design.read_bytes()
    out, err = StringIO(), StringIO()
    status = main([str(_result(tmp_path, _closed_form_member(), "2.0.0")), "--design", str(design)], out=out, err=err)
    assert status == 2
    assert err.getvalue().startswith("error: ")
    assert "design version 2.0.0" in err.getvalue()
    assert "version 1.0.0" in err.getvalue()
    assert design.read_bytes() == before
    assert main([str(tmp_path / "none.yaml"), "--design", str(design)], out=out, err=err) == 2
    assert main([str(tmp_path / "none.yaml")], out=out, err=err) == 2
    assert main(["--bogus"], out=out, err=err) == 2
    printed = StringIO()
    assert main([], out=printed, err=err) == 0
    assert printed.getvalue() == fea_import.schema_text()


@pytest.mark.req("INT-034")
@pytest.mark.parametrize("frequency", ["8 rad/s", "8 rpm", "8 rad / s", "8 1/s", "8 / s", "8 hertz", "8 kilohertz"])
def test_a_frequency_outside_hz_is_refused_by_unit(tmp_path: Path, frequency: str) -> None:
    # 8 rad/s would read as 8 Hz (pint takes the radian as 1) and 8 rpm as 0.133 Hz: a 2 pi or 60 error, so only Hz
    # and its prefixes are taken.
    design = _cantilever(tmp_path)
    body = f"  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: {frequency}\n"
    with pytest.raises(FeaImportError, match="is refused; give the frequency in Hz"):
        import_results(_result(tmp_path, body), design)


@pytest.mark.req("INT-034")
@pytest.mark.parametrize(("frequency", "unit"), [("8Hz", "Hz"), ("8kHz", "kHz"), ("8e-1MHz", "MHz"), ("8Hz ", "Hz")])
def test_a_hertz_value_without_a_space_is_told_to_add_one(tmp_path: Path, frequency: str, unit: str) -> None:
    design = _cantilever(tmp_path)
    before = design.read_bytes()
    body = f"  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: '{frequency}'\n"
    with pytest.raises(FeaImportError, match=f"put a space between the number and the unit '{unit}'") as caught:
        import_results(_result(tmp_path, body), design)
    assert "is refused" not in str(caught.value)
    assert design.read_bytes() == before


@pytest.mark.req("INT-034")
@pytest.mark.parametrize("frequency", ["Hz", "8 Hzz", "8Hzz"])
def test_a_unit_without_a_number_or_a_misspelt_hertz_is_refused_by_unit(tmp_path: Path, frequency: str) -> None:
    design = _cantilever(tmp_path)
    body = f"  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: '{frequency}'\n"
    with pytest.raises(FeaImportError, match="is refused; give the frequency in Hz"):
        import_results(_result(tmp_path, body), design)


@pytest.mark.req("INT-034")
@pytest.mark.parametrize(("frequency", "hertz"), [("8 Hz", 8.0), ("8 kHz", 8e3), ("8 mHz", 8e-3), ("8e-1 MHz", 8e5)])
def test_hz_and_its_prefixes_are_taken(tmp_path: Path, frequency: str, hertz: float) -> None:
    design = _cantilever(tmp_path)
    body = f"  - member: bar\n    load: 10 N\n    deflection: 5 mm\n    first_natural_frequency: {frequency}\n"
    import_results(_result(tmp_path, body), design)
    calibration = load_design(design).bodies[0].flexible.calibration  # type: ignore[union-attr]
    assert calibration.first_natural_frequency == pytest.approx(hertz, rel=1e-15)  # type: ignore[union-attr]


# ===== Export states and the combined instant ============================


@pytest.mark.req("INT-032")
def test_a_view_without_kinematics_says_its_joints_were_not_exported() -> None:
    view = _with_member_series(_view(), "post")
    view.kinematics = None
    post = MemberSection("post", "steel", 1e-4, 1e-8, 1.0)
    case = load_case(view, (post,), "d", "1.0.0", "r")
    assert case.joints == ()
    assert json.loads(case.to_json())["notes"] == [NO_JOINTS_NOTE]
    assert f"note: {NO_JOINTS_NOTE};" in case.to_csv().splitlines()[0]
    every = load_case(_view(), (), "d", "1.0.0", "r")
    assert every.notes == (ALL_JOINTS_NOTE,)
    named = load_case(_view(), (), "d", "1.0.0", "r", joints=("slide",))
    assert ([joint.joint for joint in named.joints], named.notes) == (["slide"], ())


# ===== Loop closures, which have no entry =================================


@pytest.mark.req("INT-032", "DES-056")
def test_the_files_of_a_looped_design_name_the_closure_they_lack(tmp_path: Path) -> None:
    """The shipped four-bar, run and archived: the joints of the tree are listed, the closing pin is not, and both files
    say so by name; the facade's text is the files' (FAC-013), from the same archived design file."""
    services = core_services()
    result: Any = run_case(ROOT / "test_cases" / "four_bar" / "F1_release.yaml", services, None, tmp_path)
    assert result.score.status == "pass", result.score
    archive = tmp_path / "F1-seed0.h5"
    assert design_joints(archive) == DesignJoints(("crank_pivot", "crank_pin", "rocker_pivot"), ("rocker_pin",))
    metadata, stored = RecordArchiveReader().open(archive)
    written = write_beside(archive, IntegrityReport(members=(), times=(0.001,)), stored, metadata)
    text = written[1].read_text(encoding="utf-8")
    data = json.loads(text)
    note = f"{CLOSURES_NOTE}: 'rocker_pin'"
    assert [joint["joint"] for joint in data["joints"]] == ["crank_pivot", "crank_pin", "rocker_pivot"]
    assert data["notes"] == [note]
    table = written[2].read_text(encoding="utf-8")
    assert f"note: {note}; " in table.splitlines()[0]
    facade = Facade(FacadeServices(reader=RecordArchiveReader()))
    facade.replay_open(archive)
    assert facade.load_case("F1-seed0", "json").text == text
    assert facade.load_case("F1-seed0", "csv").text == table


@pytest.mark.req("INT-032", "DES-056")
def test_every_closure_is_named_or_counted_and_a_design_without_one_gets_no_note() -> None:
    names = ("post_mount", "slide")
    plain = load_case(_view(), (), "d", "1.0.0", "r", joints=DesignJoints(names))
    assert plain.notes == ()
    assert plain == load_case(_view(), (), "d", "1.0.0", "r", joints=names)
    two = load_case(_view(), (), "d", "1.0.0", "r", joints=DesignJoints(names, ("left_pin", "right_pin")))
    assert two.notes == (f"{CLOSURES_NOTE}: 'left_pin', 'right_pin'",)
    assert two.joints == plain.joints
    view = _view()
    series = _Series([[0.0] * 8] * 3)
    series.counts = (5, 3)
    view.recording.series["physics/constraints/force"] = series
    unnamed = f"{CLOSURES_NOTE}: 2, not named (no design file names them)"
    assert load_case(view, (), "d", "1.0.0", "r").notes == (ALL_JOINTS_NOTE, unnamed)
    empty = _Series([[]] * 3)
    empty.counts = ()
    view.recording.series["physics/constraints/force"] = empty
    assert load_case(view, (), "d", "1.0.0", "r").notes == (ALL_JOINTS_NOTE,)


@pytest.mark.req("INT-032")
def test_a_file_another_archiver_wrote_names_no_design_joints(tmp_path: Path) -> None:
    stand_in = tmp_path / "run.h5"
    _write(stand_in, "{}")
    assert design_joints(stand_in) is None
    assert design_joints(tmp_path / "absent.h5") is None


@pytest.mark.req("INT-032")
def test_an_hdf5_file_that_is_no_run_archive_is_an_error_naming_it(tmp_path: Path) -> None:
    import h5py

    # Tagged as a format 2 run archive but missing every identity attribute: the archive reader cannot read it.
    other = tmp_path / "other.h5"
    with h5py.File(other, "w") as handle:
        handle.attrs["format"] = "mechsim-run-archive"
        handle.attrs["format_version"] = np.int64(2)
    assert h5py.is_hdf5(other)
    with pytest.raises(IntegrityError, match=r"other\.h5: cannot read the design file the archive records: "):
        design_joints(other)
    # An HDF5 file of another kind (no run-archive format tag) is the same error, not a record-module exception.
    foreign = tmp_path / "foreign.h5"
    with h5py.File(foreign, "w") as handle:
        handle.create_dataset("unrelated", data=np.zeros(3))
    with pytest.raises(IntegrityError, match=r"foreign\.h5: cannot read the design file the archive records: .*not a"):
        design_joints(foreign)


@pytest.mark.req("INT-032")
def test_the_reference_cantilever_root_mount_gives_its_combined_instant(tmp_path: Path) -> None:
    # The B1 bar (designs/cantilever_beam, flexible, clamped by the mount `bar_mount`) released under its own weight
    # for 0.3 s. The combined instant is the row where the strength check's mount stress |F| / A + |M| c / I_min
    # (A = 1e-4 m^2, I = 8.3333e-10 m^4 both axes, c = 5 mm, the design's section) peaks, computed here from the
    # recorded reactions; the release overshoot makes it a real peak, not the first row.
    folder = tmp_path / "designs" / "cantilever_beam"
    folder.mkdir(parents=True)
    _write(folder / "design.yaml", (ROOT / "designs" / "cantilever_beam" / "design.yaml").read_text(encoding="utf-8"))
    case = tmp_path / "B1.yaml"
    text = (ROOT / "test_cases" / "cantilever_beam" / "B1_cantilever.yaml").read_text(encoding="utf-8")
    _write(case, text.replace("  at: 6 s", "  at: 0.3 s"))
    designs = tmp_path / "designs"
    driver = CoreDriver(designs_root=designs)
    services = Services(lambda: driver, core_builder, RecordArchiver(designs), designs)
    result: Any = run_case(case, services, None, tmp_path / "runs")
    assert result.report is not None, result.score.error
    metadata, _stored = RecordArchiveReader().open(tmp_path / "runs" / "B1-seed0.h5")
    view = driver.recording()
    exported = load_case(view, metadata.members, "cantilever_beam", "1.0.0", "B1-seed0", joints=("bar_mount",))
    mount = exported.joints[0]
    assert (mount.kind, mount.member) == ("mount", "bar")
    assert mount.combined is not None
    series = view.recording.series
    force = -np.asarray(series["physics/joints/reaction_force"].values, dtype=np.float64)[:, 0, :]
    moment = -np.asarray(series["physics/joints/reaction_moment"].values, dtype=np.float64)[:, 0, :]
    stress = np.linalg.norm(force, axis=1) / 1e-4 + np.linalg.norm(moment, axis=1) * 5e-3 / 8.333333333333334e-10
    row = int(np.argmax(stress))
    assert row > 0
    times = view.times()
    combined_force, combined_torque = mount.combined
    assert (combined_force.time, combined_torque.time) == (times[row], times[row])
    assert combined_force.magnitude == float(np.linalg.norm(force[row]))
    assert combined_torque.magnitude == float(np.linalg.norm(moment[row]))
    assert mount.torque.magnitude >= combined_torque.magnitude


@pytest.mark.req("INT-034")
@pytest.mark.parametrize("newline", [b"\n", b"\r\n"])
def test_the_write_back_keeps_the_design_files_line_endings(tmp_path: Path, newline: bytes) -> None:
    design = _cantilever(tmp_path)
    lf = design.read_bytes()
    assert b"\r" not in lf
    _write(design, lf.decode("utf-8"), newline)
    original = design.read_bytes()
    assert original == lf.replace(b"\n", newline)
    result = _result(tmp_path, _closed_form_member())
    import_results(result, design)
    once = design.read_bytes()
    import_results(result, design)
    assert design.read_bytes() == once
    assert once.count(b"\r\n") == once.count(b"\n") * (newline == b"\r\n")
    start = once.index(b"      calibration:" + newline)
    end = once.index(b"joints:" + newline, start)
    assert once[:start] + once[end:] == original
    assert once[start:end].count(newline) == 6


@pytest.mark.req("INT-034")
def test_a_mixed_ending_file_is_written_back_in_its_first_lines_style(tmp_path: Path) -> None:
    design = _cantilever(tmp_path)
    lf = design.read_bytes()
    first = lf.index(b"\n")
    design.write_bytes(lf[:first] + b"\r\n" + lf[first + 1 :])
    import_results(_result(tmp_path, _closed_form_member()), design)
    written = design.read_bytes()
    assert written.count(b"\r\n") == written.count(b"\n")


@pytest.mark.req("INT-033")
def test_the_files_beside_the_archive_use_lf(tip_run: Any) -> None:
    view, _build, archive, _design = tip_run
    metadata, _stored = RecordArchiveReader().open(archive)
    for path in write_beside(archive, IntegrityReport(members=()), view, metadata):
        assert b"\r" not in path.read_bytes()
