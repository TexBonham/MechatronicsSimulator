"""Integrity through the facade and the runner (FAC-013, INT-022)."""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest

from mechsim.facade.protocol import parse_message
from mechsim.facade.service import Facade, FacadeError, FacadeServices
from mechsim.integrity.plugin import IntegrityError
from mechsim.testing.driver import IntegrityResults, MemberIntegrity, RunMetadata
from mechsim.testing.runner import run_case
from tests.unit.test_facade_service import SECTIONS, _OverlayReader
from tests.unit.test_runner import BIND, fake, machine, services
from tests.unit.test_runner_fakes import FakeArchiver

TABLE = IntegrityResults(
    (
        MemberIntegrity("rail_x", 2.0e6, 0.003, 0.004, 0.003, 12.5, 0.003, ()),
        MemberIntegrity(
            "rail_y", 3.0e7, 0.005, 0.02, 0.005, 1.2, 0.005, ("deflection_over_target", "safety_factor_below_minimum")
        ),
    )
)


class _IntegrityReader(_OverlayReader):
    def __init__(self, integrity: IntegrityResults | None) -> None:
        super().__init__(SECTIONS)
        self.integrity = integrity

    def open(self, path: Path) -> tuple[RunMetadata, Any]:
        metadata, view = super().open(path)
        return replace(metadata, integrity=self.integrity), view


def _facade(tmp_path: Path, integrity: IntegrityResults | None = TABLE) -> Facade:
    archive = tmp_path / "S1-seed0.h5"
    archive.write_bytes(b"not an hdf5 file")
    facade = Facade(FacadeServices(reader=_IntegrityReader(integrity)))
    facade.replay_open(archive)
    return facade


@pytest.mark.req("FAC-013")
def test_the_facade_serves_the_integrity_table(tmp_path: Path) -> None:
    result = _facade(tmp_path).integrity_results("S1-seed0")
    assert result.run_id == "S1-seed0"
    assert [entry.member for entry in result.members] == ["rail_x", "rail_y"]
    assert result.members[1].flags == ["deflection_over_target", "safety_factor_below_minimum"]
    assert (result.members[0].peak_stress, result.members[0].safety_factor) == (2.0e6, 12.5)
    assert (result.members[0].deflection, result.members[0].deflection_evaluated) == (0.004, True)
    bare = tmp_path / "bare"
    bare.mkdir()
    with pytest.raises(FacadeError) as raised:
        _facade(bare, None).integrity_results("S1-seed0")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "FAC-013")


@pytest.mark.req("FAC-013", "INT-006")
def test_a_quantity_integrity_did_not_evaluate_is_an_explicit_state_not_a_nan(tmp_path: Path) -> None:
    # A member built rigid has no node poses: its deflection is NaN in the table (INT-006); through the facade it is
    # None with its flag false, so no client reads a NaN as a number (invariant 7). An evaluated zero stays a number.
    rigid = MemberIntegrity("bridge", 0.0, 0.0, math.nan, 0.0, math.nan, 0.0, ("deflection_not_evaluated",))
    result = _facade(tmp_path, IntegrityResults((rigid,))).integrity_results("S1-seed0")
    (row,) = result.members
    assert (row.deflection, row.deflection_evaluated) == (None, False)
    assert (row.safety_factor, row.safety_factor_evaluated) == (None, False)
    assert (row.peak_stress, row.peak_stress_evaluated) == (0.0, True)
    assert row.flags == ["deflection_not_evaluated"]
    assert "NaN" not in row.model_dump_json()


@pytest.mark.req("FAC-013")
def test_the_facade_serves_the_load_case_export(tmp_path: Path) -> None:
    facade = _facade(tmp_path)
    result = facade.load_case("S1-seed0", "json")
    data = json.loads(result.text)
    assert (result.format, result.design_version, data["design"]) == (
        "json",
        "0.1.0",
        {"name": "machine", "version": "0.1.0"},
    )
    loads = {(entry["member"], entry["end"], entry["quantity"]): entry for entry in data["loads"]}
    # Start force of member k at tick t is (10 k, t, 0.5): member 1 peaks at t = 5, |(10, 5, 0.5)|.
    peak = loads[("rail_y", "start", "force")]
    assert peak["magnitude"] == pytest.approx(math.sqrt(100.0 + 25.0 + 0.25))
    assert (peak["time"], peak["x"]) == (0.005, 0.0)
    assert loads[("rail_y", "end", "force")]["x"] == 0.5
    text = facade.load_case("S1-seed0", "csv").text
    assert text.splitlines()[1].startswith("member,end,x,quantity")
    with pytest.raises(FacadeError) as raised:
        facade.load_case("S1-seed0", "xml")
    assert (raised.value.code, raised.value.field) == ("invalid_message", "format")


@pytest.mark.req("FAC-013")
def test_the_load_case_of_an_archive_missing_a_member_is_not_found(tmp_path: Path) -> None:
    class _Ghost(_IntegrityReader):
        def open(self, path: Path) -> tuple[RunMetadata, Any]:
            metadata, view = super().open(path)
            return replace(metadata, members=(replace(SECTIONS[0], name="ghost"),)), view

    archive = tmp_path / "S1-seed0.h5"
    archive.write_bytes(b"x")
    facade = Facade(FacadeServices(reader=_Ghost(TABLE)))
    facade.replay_open(archive)
    with pytest.raises(FacadeError) as raised:
        facade.load_case("S1-seed0", "json")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "FAC-013")


@pytest.mark.req("FAC-013")
def test_the_protocol_carries_the_integrity_requests() -> None:
    table = parse_message(
        json.dumps({"version": 1, "message_id": "a", "kind": "integrity_results", "payload": {"run_id": "S1-seed0"}})
    )
    case = parse_message(
        json.dumps(
            {"version": 1, "message_id": "b", "kind": "load_case", "payload": {"run_id": "S1-seed0", "format": "csv"}}
        )
    )
    assert (table.kind, case.kind) == ("integrity_results", "load_case")
    with pytest.raises(Exception, match="format"):
        parse_message(
            json.dumps(
                {
                    "version": 1,
                    "message_id": "c",
                    "kind": "load_case",
                    "payload": {"run_id": "S1-seed0", "format": "xml"},
                }
            )
        )


@pytest.mark.req("INT-022")
def test_the_runner_attaches_the_table_and_writes_it_beside_the_archive(tmp_path: Path) -> None:
    designs, case = machine(tmp_path)
    archiver = FakeArchiver()
    seen: list[Any] = []

    def integrity(build: Any, case: Any, recording: Any) -> IntegrityResults:
        seen.append(build)
        return TABLE

    result = run_case(case, services(designs, fake(), archiver=archiver, integrity=integrity), BIND, tmp_path / "runs")
    assert result.metadata is not None
    assert result.metadata.integrity == TABLE
    assert result.archive is not None
    beside = result.archive.with_name(f"{result.archive.stem}.integrity.json")
    assert json.loads(beside.read_text(encoding="utf-8")) == json.loads(TABLE.to_json())
    assert len(seen) == 1


@pytest.mark.req("INT-022")
def test_an_integrity_error_fails_the_run_with_a_report(tmp_path: Path) -> None:
    designs, case = machine(tmp_path)

    def integrity(build: Any, case: Any, recording: Any) -> IntegrityResults:
        raise IntegrityError("member 'rail': no recorded end-loads")

    result = run_case(case, services(designs, fake(), integrity=integrity), BIND, tmp_path / "runs")
    assert result.score.status == "error"
    assert result.score.error == "run error: member 'rail': no recorded end-loads"


# ===== The facade's load case equals the files beside the archive (FAC-013) ==


def _archived(tmp_path: Path, case_text: str, design_text: str = "name: synthetic\nversion: 1.2.3\n") -> Facade:
    """A real HDF5 archive recording `case_text` as its test case; the reader serves the structural view (times 0 to
    5 ms at 1 ms, the samples of `_OverlayReader`)."""
    from fractions import Fraction

    from mechsim.record.archive import write_archive
    from mechsim.record.stream import Recorder
    from tests.unit.test_record_support import finished, identity

    archive = tmp_path / "S1-seed0.h5"
    stored = identity(design_file=design_text.encode(), test_case_file=case_text.encode())
    write_archive(archive, stored, finished(6), Recorder(Fraction(1000)).recording())
    facade = Facade(FacadeServices(reader=_IntegrityReader(TABLE)))
    facade.replay_open(archive)
    return facade


def _case(integrity: str) -> str:
    return (ROOT / "test_cases" / "pendulum" / "P1_period.yaml").read_text(encoding="utf-8") + integrity


ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.req("FAC-013", "INT-032", "INT-033", "TST-044")
@pytest.mark.parametrize(
    ("integrity", "start"),
    [
        # The integrity report's first sample is the first recorded sample at or after the case's start (TST-044,
        # `RunInputs.windowed`), which `write_beside` passes as `evaluate_from`: 2.5 ms lands on the 3 ms sample, an
        # exact sample time on itself, and no start (or 0) on the first sample.
        ("integrity:\n  evaluate_from: 2.5 ms\n", 0.003),
        ("integrity:\n  evaluate_from: 4 ms\n", 0.004),
        ("integrity:\n  evaluate_from: 0 s\n", 0.0),
        ("", 0.0),
    ],
)
def test_the_load_case_counts_from_the_archived_case_evaluation_start(
    tmp_path: Path, integrity: str, start: float
) -> None:
    facade = _archived(tmp_path, _case(integrity))
    data = json.loads(facade.load_case("S1-seed0", "json").text)
    assert data["evaluate_from"] == start
    assert data["design_blob"] == "a"
    assert data["joints"] == []
    assert data["notes"] == []
    assert all(entry["time"] >= start for entry in data["loads"])


@pytest.mark.req("FAC-013", "TST-044")
def test_an_archived_evaluation_start_past_the_run_or_left_open_is_not_found(tmp_path: Path) -> None:
    facade = _archived(tmp_path, _case("integrity:\n  evaluate_from: 10 ms\n"))
    with pytest.raises(FacadeError, match="last sample") as raised:
        facade.load_case("S1-seed0", "csv")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "FAC-013")
    other = tmp_path / "open"
    other.mkdir()
    facade = _archived(other, _case("integrity:\n  evaluate_from: ${start}\n"))
    with pytest.raises(FacadeError, match="the archived test case does not load") as raised:
        facade.load_case("S1-seed0", "json")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "FAC-013")
    broken = tmp_path / "broken"
    broken.mkdir()
    facade = _archived(broken, "id: S1\n")
    with pytest.raises(FacadeError, match="the archived test case does not load") as raised:
        facade.load_case("S1-seed0", "json")
    assert raised.value.code == "not_found"


@pytest.mark.req("FAC-013", "INT-032")
def test_the_load_case_lists_the_archived_design_joints_and_leaves_rigid_members_out(tmp_path: Path) -> None:
    # A design file naming a joint the fake recording has no reaction for: the export's own rule makes that an error
    # naming the joint (never a row of zeros), so the facade lists exactly the archived design's joints.
    facade = _archived(tmp_path, _case(""), "name: synthetic\nversion: 1.2.3\njoints:\n  - name: ghost_mount\n")
    with pytest.raises(FacadeError, match="ghost_mount"):
        facade.load_case("S1-seed0", "json")
    rigid = MemberIntegrity("rail_y", math.nan, 0.0, math.nan, 0.0, math.nan, 0.0, ("end_loads_not_evaluated",))
    stand_in = tmp_path / "stand_in"
    stand_in.mkdir()
    (stand_in / "S1-seed0.h5").write_bytes(b"not an hdf5 file")
    facade = Facade(FacadeServices(reader=_IntegrityReader(IntegrityResults((TABLE.members[0], rigid)))))
    facade.replay_open(stand_in / "S1-seed0.h5")
    facade_text = facade.load_case("S1-seed0", "json").text
    assert facade_text.endswith("}\n")
    assert {entry["member"] for entry in json.loads(facade_text)["loads"]} == {"rail_x"}
    assert facade.load_case("S1-seed0", "csv").text.endswith("\n")


@pytest.mark.req("FAC-013", "TST-044")
def test_an_archive_recording_no_test_case_is_not_found_never_a_guessed_start(tmp_path: Path) -> None:
    with pytest.raises(FacadeError, match="records no test case file") as raised:
        _archived(tmp_path, "").load_case("S1-seed0", "json")
    assert (raised.value.code, raised.value.requirement_id) == ("not_found", "FAC-013")
