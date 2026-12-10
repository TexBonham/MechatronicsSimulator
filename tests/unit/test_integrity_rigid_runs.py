"""A gantry milestone 2 case with `designs/gantry/integrity.yaml` present, end to end through the CLI: the native
adapter evaluates every member (the bridge's rigid-member run was retired with it, ADR 0004)."""

from __future__ import annotations

import io
import json
import math
import re
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from ruamel.yaml import YAML

import mechsim.integrity.service as integrity_service
from mechsim.cli import default_services, main
from mechsim.integrity.beam import COUPLE_FLOOR, STUB, carried_at
from mechsim.integrity.plugin import RunInputs
from mechsim.testing.schema import ROOT

G8 = ROOT / "test_cases" / "gantry" / "G8.yaml"
GANTRY = ROOT / "designs" / "gantry" / "design.yaml"


def _evaluate_from() -> str:
    """G8's `integrity.evaluate_from` as the case states it (the suite's derived start, ruling 99 (a))."""
    return str(YAML(typ="safe", pure=True).load(G8.read_text(encoding="utf-8"))["integrity"]["evaluate_from"])


def _run(case: Path, out: Path) -> str:
    stdout = io.StringIO()
    main(["run", str(case), "--design", str(GANTRY), "--out", str(out)], default_services(), stdout, io.StringIO())
    return stdout.getvalue()


def _report(out: Path) -> dict[str, object]:
    (path,) = out.glob("*.integrity.json")
    data: dict[str, object] = json.loads(path.read_text(encoding="utf-8"))
    return data


def _stub_bound(inputs: RunInputs, member: str) -> float:
    """The stub bound by hand (INT-005, `beam.py` header): one carried load by a clamped root with o = 1, at s in the
    half segment [0, l / 2) (k = 0), or a couple above the floor at s in [0, l) (station 0, the parent, keeps the
    share v_0 C, brief M4-E16b), has no clean sample left of it; the bracketing samples are a = 0 and b = x_2 =
    3 l / 2, so U = abs(F) (b - a) / 4 + abs(C) plus the stub's abs(F) l / 8 + abs(C) = abs(F) l / 2 + 2 abs(C), at the
    design load; the largest over the rows whose load sits in the stub."""
    chosen = inputs.member(member)
    assert chosen.nodes is not None
    assert inputs.bodies is not None
    assert chosen.nodes.root == "clamped"
    assert len(chosen.carried) == 1
    segment = chosen.nodes.segment_length
    s, force, couple = carried_at(chosen, inputs.bodies)
    at = np.clip(s[:, 0], 0.0, chosen.section.length)
    coupled = np.abs(couple[:, 0]) > COUPLE_FLOOR * np.abs(force[:, 0]) * chosen.section.length
    stub = (at < segment / 2.0) | (coupled & (at < segment))
    bound = inputs.load_factor * (np.abs(force[:, 0]) * segment / 2.0 + 2.0 * np.abs(couple[:, 0]))
    return float(bound[stub].max())


@pytest.mark.req("INT-005", "INT-006")
def test_the_same_case_on_the_native_adapter_evaluates_every_member(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The stub note needs a carried load inside rail_x's clamped root half segment, which G8 reaches only while
    # homing; the suite's evaluation start (`test_cases/gantry/README.md`, read from the case) may exclude it, so this
    # copy judges from the earliest start the case's static start allows, two physics steps (TST-048).
    text = G8.read_text(encoding="utf-8").replace(f"  evaluate_from: {_evaluate_from()}\n", "  evaluate_from: 2 ms\n")
    assert "  evaluate_from: 2 ms\n" in text
    case = tmp_path / "G8.yaml"
    case.write_text(text, encoding="utf-8")
    seen: list[RunInputs] = []
    original = integrity_service.evaluate

    def capture(config: Any, inputs: RunInputs, *rest: Any) -> Any:
        seen.append(inputs)
        return original(config, inputs, *rest)

    monkeypatch.setattr(integrity_service, "evaluate", capture)
    out = _run(case, tmp_path)
    assert "Case G8: PASS" in out
    report = _report(tmp_path)
    notes = report["notes"]
    assert isinstance(notes, list)
    stubs = [note for note in notes if STUB in note]
    assert len(stubs) == 1
    (note,) = stubs
    match = re.fullmatch(
        r"strength of 'rail_x': conservative, each sample's read adds the bound of what the carried-load rule does "
        r"not resolve, (.+): up to (\S+) N m at the design load \(INT-005, ruling 75\)",
        note,
    )
    assert match is not None
    assert match.group(1) == STUB
    (inputs,) = seen
    assert float(match.group(2)) == pytest.approx(_stub_bound(inputs, "rail_x"), rel=1e-5)
    assert all("not evaluated" not in line for line in notes)
    table = report["table"]["members"]  # type: ignore[index]
    for row in table:
        assert row["flags"] in ([], ["safety_factor_below_minimum"])
        assert math.isfinite(row["safety_factor"])
        assert math.isfinite(row["peak_stress"])
        assert math.isfinite(row["deflection"])
    assert len(list(tmp_path.glob("*.load_case.json"))) == 1
