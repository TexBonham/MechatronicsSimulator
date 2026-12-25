"""PreparedModel assembly for the native adapter (PHY-020): the engine model document goes in the model JSON field,
the engine artifact is empty, and every approximation line rides along (ADR 0003, SCO-013)."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from mechsim.physics.native.translate import translate
from mechsim.physics.neutral import PhysicsModel
from mechsim.run_lines import Approximation


@dataclass(frozen=True)
class NativeArtifacts:
    """What `PreparedModel(model_json, "", version)` takes for the native adapter, plus the approximation report."""

    model_json: str
    version: str
    report: tuple[Approximation, ...]


def prepare_model(
    model: PhysicsModel,
    starts: Mapping[str, float] | None = None,
    step: float | None = None,
    payloads: Mapping[str, str] | None = None,
    substeps: int = 1,
    evaluation_start: float = 0.0,
    static_start: bool = False,
    integrator: str = "backward_euler",
    rho_inf: float | None = None,
) -> NativeArtifacts:
    """The native adapter's prepared model; arguments as the bridge's `prepare_model` (start coordinates of single-DOF
    joints, the run's physics step, payload body to carrier); a payload starts where its carrier's start moves it;
    `substeps` engine steps per adapter step (h / substeps each); `evaluation_start` (s) the carried-load validity
    flag's evaluation start (ENG-052, PHY-035); `static_start` the run's static start request (ENG-054, PHY-038);
    `integrator` and `rho_inf` the run's integrator tier (TST-051, PHY-038)."""
    translation = translate(
        model, step, payloads, starts, substeps, evaluation_start, static_start, integrator, rho_inf
    )
    return NativeArtifacts(translation.text, model.design.version, translation.report)
