"""Line endings of every file writer (round 6 ruling 18, INV-021): a file written fresh is LF on every platform, even
from a CRLF template; a write-back keeps the existing file's endings byte for byte. Each writer is given CRLF text so
the test fails on Linux too when a writer passes its text through unchanged."""

from __future__ import annotations

import importlib
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any
from unittest.mock import MagicMock

import numpy as np
import pytest

from mechsim.design import urdf
from mechsim.facade import service
from mechsim.facade.service import Facade, FacadeServices
from mechsim.integrity import export as integrity_export
from mechsim.record import export as record_export
from mechsim.testing import baseline as baseline_module
from mechsim.testing import core_wiring
from mechsim.testing.schema import ROOT
from mechsim.textfiles import lf_text, newline_style, write_back, write_fresh

CRLF = '{\r\n  "a": 1,\r\n  "b": "two"\r\n}\r\n'
LF = '{\n  "a": 1,\n  "b": "two"\n}\n'

SCHEMA_WRITERS: list[tuple[str, tuple[tuple[str, str], ...]]] = [
    ("mechsim.materials.schema", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.materials.overrides", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.design.chip", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.design.schema", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.library.schema", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.integrity.config", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.integrity.fea_import", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.facade.protocol", (("SCHEMA_PATH", "render_schema"),)),
    ("mechsim.physics.neutral", (("SCHEMA_PATH", "schema_text"),)),
    ("mechsim.testing.schema", (("SCHEMA_PATH", "schema_text"), ("SUITE_SCHEMA_PATH", "suite_schema_text"))),
    ("mechsim.testing.baseline", (("SCHEMA_PATH", "schema_text"),)),
]


def _main(module: ModuleType) -> Any:
    return module.main


@pytest.mark.req("INV-021")
def test_the_helper_writes_fresh_files_lf_and_write_backs_in_the_file_s_own_endings(tmp_path: Path) -> None:
    assert lf_text("a\r\nb\rc\n") == "a\nb\nc\n"
    fresh = tmp_path / "fresh.txt"
    write_fresh(fresh, CRLF)
    assert fresh.read_bytes() == LF.encode("utf-8")
    absent = tmp_path / "absent.txt"
    write_back(absent, CRLF)
    assert absent.read_bytes() == LF.encode("utf-8")
    crlf = tmp_path / "crlf.txt"
    crlf.write_bytes(b"old\r\n")
    write_back(crlf, LF)
    assert crlf.read_bytes() == CRLF.encode("utf-8")
    lf = tmp_path / "lf.txt"
    lf.write_bytes(b"old\n")
    write_back(lf, CRLF)
    assert lf.read_bytes() == LF.encode("utf-8")
    assert newline_style(b"") == "\n"
    assert newline_style(b"\n") == "\n"
    assert newline_style(b"no newline") == "\n"
    assert newline_style(b"a\r\nb\n") == "\r\n"
    assert newline_style(b"a\nb\r\n") == "\n"


@pytest.mark.req("INV-021")
@pytest.mark.parametrize(("name", "targets"), SCHEMA_WRITERS, ids=[name for name, _ in SCHEMA_WRITERS])
def test_every_schema_generator_writes_lf_from_a_crlf_template(
    name: str, targets: tuple[tuple[str, str], ...], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    module = importlib.import_module(name)
    for path_name, text_name in targets:
        monkeypatch.setattr(module, path_name, tmp_path / f"{path_name}.json")
        monkeypatch.setattr(module, text_name, lambda: CRLF)
    arguments = ["--write-schema"]
    if hasattr(module, "SUITE_SCHEMA_PATH"):
        arguments.append("--write-suite-schema")
    assert _main(module)(arguments) == 0
    for path_name, _ in targets:
        assert (tmp_path / f"{path_name}.json").read_bytes() == LF.encode("utf-8")


@pytest.mark.req("INV-021", "REC-016")
def test_the_json_export_writes_lf_from_crlf_text(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(record_export, "series_set", lambda archive, names: {})
    monkeypatch.setattr(record_export, "json", SimpleNamespace(dumps=lambda *arguments, **options: CRLF))
    out = tmp_path / "run.json"
    record_export.export_json(MagicMock(), out, [])
    assert out.read_bytes() == LF.encode("utf-8")


@pytest.mark.req("INV-021", "REC-015")
def test_the_csv_export_writes_lf_rows(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(record_export, "series_set", lambda archive, names: {"x": None})
    monkeypatch.setattr(record_export, "columns", lambda name, series: [("x", "m", np.array([1.0, 2.0]))])
    out = tmp_path / "run.csv"
    record_export.export_csv(MagicMock(), out, ["x"])
    assert out.read_bytes() == b"x [m]\n1.0\n2.0\n"


def _baseline() -> baseline_module.Baseline:
    return baseline_module.load_baseline(ROOT / "test_cases" / "gantry" / "baseline.yaml")


@pytest.mark.req("INV-021", "TST-027")
def test_a_new_baseline_is_lf_even_from_a_crlf_template(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    expected = baseline_module.baseline_text(_baseline())
    monkeypatch.setattr(baseline_module, "baseline_text", lambda baseline: expected.replace("\n", "\r\n"))
    target = tmp_path / "baseline.yaml"
    baseline_module.write_baseline(target, _baseline())
    assert target.read_bytes() == expected.encode("utf-8")


@pytest.mark.req("INV-021", "TST-027")
@pytest.mark.parametrize("newline", ["\n", "\r\n"], ids=["lf", "crlf"])
def test_writing_onto_an_existing_baseline_keeps_its_line_endings(tmp_path: Path, newline: str) -> None:
    baseline = _baseline()
    lf = baseline_module.baseline_text(baseline.model_copy(update={"note": "kept\nacross lines"}))
    target = tmp_path / "baseline.yaml"
    target.write_bytes(lf.replace("\n", newline).encode("utf-8"))
    baseline_module.write_baseline(target, baseline.model_copy(update={"note": None}))
    assert target.read_bytes() == lf.replace("\n", newline).encode("utf-8")


@pytest.mark.req("INV-021", "TST-045")
def test_the_host_build_stamp_is_lf(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(core_wiring, "_BUILD_SESSION", ["session"])
    directory = tmp_path / "build"
    library = str(tmp_path / "lib.so")
    assert core_wiring.shared_build(directory, lambda: library) == library
    assert (tmp_path / "build.done").read_bytes() == f"session\n{library}\n".encode()


@pytest.mark.req("INV-021", "DES-021")
def test_the_urdf_import_writes_lf_from_crlf_text(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    importer = SimpleNamespace(import_file=lambda path: SimpleNamespace())
    monkeypatch.setattr(urdf, "XmlUrdfImporter", lambda: importer)
    monkeypatch.setattr(urdf, "design_text", lambda result, out, material, process: CRLF)
    out = tmp_path / "design.yaml"
    urdf.import_urdf(tmp_path / "robot.urdf", out)
    assert out.read_bytes() == LF.encode("utf-8")


@pytest.mark.req("INV-021", "INT-022")
def test_the_integrity_files_beside_an_archive_are_lf_from_crlf_text(tmp_path: Path) -> None:
    results = SimpleNamespace(to_json=lambda: CRLF.rstrip("\n").rstrip("\r"), members=())
    written = integrity_export.write_beside(
        tmp_path / "run.h5",
        results,
        SimpleNamespace(),
        SimpleNamespace(members=()),  # type: ignore[arg-type]
    )
    assert [path.name for path in written] == ["run.integrity.json"]
    assert written[0].read_bytes() == LF.encode("utf-8")


@pytest.mark.req("INV-021", "INT-034")
def test_the_load_case_files_are_lf_from_crlf_text(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    case = SimpleNamespace(to_json=lambda: CRLF, to_csv=lambda: "a,b\r\n1,2\r\n")
    monkeypatch.setattr(integrity_export, "load_case", lambda *arguments, **options: case)
    results = SimpleNamespace(to_json=lambda: "{}", members=())
    metadata = SimpleNamespace(
        members=(SimpleNamespace(name="rail"),), design_name="machine", design_version="1.0.0", run_id="run"
    )
    written = integrity_export.write_beside(tmp_path / "run.h5", results, SimpleNamespace(), metadata)  # type: ignore[arg-type]
    assert [path.name for path in written] == ["run.integrity.json", "run.load_case.json", "run.load_case.csv"]
    assert written[1].read_bytes() == LF.encode("utf-8")
    assert written[2].read_bytes() == b"a,b\n1,2\n"


@pytest.mark.req("INV-021", "FAC-021")
def test_the_facade_s_urdf_import_is_lf_from_crlf_text(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    original = service.design_text
    monkeypatch.setattr(service, "design_text", lambda *arguments: original(*arguments).replace("\n", "\r\n"))
    (tmp_path / "pendulum.urdf").write_bytes((ROOT / "tests" / "fixtures" / "urdf" / "pendulum.urdf").read_bytes())
    facade = Facade(FacadeServices(files_root=tmp_path))
    facade.import_urdf(Path("pendulum.urdf"), Path("pendulum.yaml"), "aluminium_6063_t5_extrusion", "extrusion")
    urdf.import_urdf(tmp_path / "pendulum.urdf", tmp_path / "module.yaml", "aluminium_6063_t5_extrusion", "extrusion")
    written = (tmp_path / "pendulum.yaml").read_bytes()
    assert b"\r" not in written
    assert written == (tmp_path / "module.yaml").read_bytes()


@pytest.mark.req("INV-021", "FAC-012", "SCO-012")
def test_the_facade_s_suite_reports_are_lf_from_crlf_text(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    score = SimpleNamespace(name="suite", status="passed")
    run = SimpleNamespace(score=score, diff=None, runs=(), errors=())
    monkeypatch.setattr(service, "run_suite", lambda *arguments: run)
    monkeypatch.setattr(service, "_for_run", lambda *arguments: None)
    monkeypatch.setattr(service, "_suite_case_files", lambda suite: ())
    monkeypatch.setattr(Facade, "_runner", lambda self, design, cases: None)
    monkeypatch.setattr(service, "report_text", lambda score: CRLF)
    monkeypatch.setattr(service, "report_markdown", lambda score, diff: CRLF)
    facade = Facade(FacadeServices(files_root=tmp_path))
    facade.run_suite(tmp_path / "suite.yaml", out_dir=tmp_path / "out", report_path=tmp_path / "report.md")
    assert (tmp_path / "out" / "suite_report.txt").read_bytes() == LF.encode("utf-8")
    assert (tmp_path / "report.md").read_bytes() == LF.encode("utf-8")
