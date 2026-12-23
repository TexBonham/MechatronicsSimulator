"""KER-020: the kernel routes physics outputs only to the signal layer and other non-controller parties, and the
controller party consumes pin inputs and power rail state only. The kernel's refusals are
`core/kernel/tests/test_physics_party.cpp`'s [KER-020] cases; here every party of a real run is asked what it reads,
and the shipped controller party is offered something else."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest
from ruamel.yaml import YAML

from mechsim import _core as core
from mechsim.testing.core_driver import core_services
from mechsim.testing.runner import run_case
from mechsim.testing.schema import ROOT

PINS = "signals.pin_inputs"
RAILS = "signals.rails"
# The first case of each design with firmware, cut to its first 20 ms.
CASES = {"gantry": "G1", "arm": "A1"}


def _short_case(design: str, directory: Path) -> Path:
    yaml = YAML()
    case = yaml.load((ROOT / "test_cases" / design / f"{CASES[design]}.yaml").read_text(encoding="utf-8"))
    case["end"] = {"at": "0.02 s", "max_duration": "0.02 s"}
    path = directory / f"{CASES[design]}.yaml"
    yaml.dump(case, path)
    return path


@dataclass(frozen=True)
class Registered:
    name: str
    role: Any
    published: tuple[str, ...]
    consumed: tuple[str, ...]


def reads_of_physics(parties: list[Registered]) -> dict[str, list[str]]:
    """For every variable a physics-role party publishes, the parties that read it."""
    physics = {name for party in parties if party.role == core.PartyRole.physics for name in party.published}
    return {name: [party.name for party in parties if name in party.consumed] for name in sorted(physics)}


@pytest.mark.req("KER-020")
@pytest.mark.parametrize("design", sorted(CASES))
def test_ker_020_a_shipped_controller_reads_its_pins_and_rails_and_no_physics(
    design: str, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    parties: list[Registered] = []
    kinds: list[type] = []
    make_kernel: Callable[[Any], Any] = core.make_kernel

    class Watched:
        """The kernel, with each party noted as it is registered and the pin and rail values' types after the run."""

        def __init__(self, kernel: Any) -> None:
            self._kernel = kernel

        def __getattr__(self, name: str) -> Any:
            return getattr(self._kernel, name)

        def register_party(self, party: Any) -> None:
            parties.append(Registered(party.name(), party.role(), tuple(party.published()), tuple(party.consumed())))
            self._kernel.register_party(party)

        def run(self, *arguments: Any) -> Any:
            report = self._kernel.run(*arguments)
            kinds.append(type(self._kernel.coupling.value(PINS)))
            kinds.extend(type(rail) for rail in self._kernel.coupling.value(RAILS))
            return report

    monkeypatch.setattr(core, "make_kernel", lambda config: Watched(make_kernel(config)), raising=False)
    result = run_case(_short_case(design, tmp_path), core_services(), None, tmp_path)
    assert result.report is not None, result.score
    assert not result.report.errored, result.report.error
    controllers = [party for party in parties if party.role == core.PartyRole.controller]
    assert [list(party.consumed) for party in controllers] == [[PINS, RAILS]]
    readers = reads_of_physics(parties)
    assert "signals" in readers["physics.outputs"]
    names = {party.name for party in controllers}
    assert not names & {reader for found in readers.values() for reader in found}
    assert kinds[0] is core.PinInputs
    assert set(kinds[1:]) == {core.PowerRail}
    print(f"KER-020 {design}: {readers}")


class Source(core.Party):  # type: ignore[misc]
    """A party of role other that publishes one value under one name."""

    def __init__(self, name: str, value: Any) -> None:
        super().__init__()
        self._published = name
        self._value = value

    def name(self) -> str:
        return "source"

    def nominal_rate(self) -> Any:
        return core.Rate(1000)

    def published(self) -> list[str]:
        return [self._published]

    def consumed(self) -> list[str]:
        return []

    def start(self, base_rate: Any) -> None:
        return None

    def step(self, t: Any, dt: Any) -> None:
        return None

    def write_outputs(self, outputs: Any) -> None:
        outputs.set(self._published, self._value)

    def on_fault(self, fault: Any) -> None:
        return None


@pytest.mark.req("KER-020")
@pytest.mark.parametrize("field", ["pin_inputs", "rails"])
@pytest.mark.parametrize("kind", ["PhysicsOutputs", "PhysicsInputs"])
def test_ker_020_the_controller_party_refuses_physical_state_under_a_pin_or_rail_name(field: str, kind: str) -> None:
    """The kernel tells a physics party's variables by their publisher, so a party between them could offer the same
    value under another name; the controller party takes the pin and rail types only and ends the run."""
    config = core.ControllerPartyConfig()
    config.rail = "logic"
    setattr(config, field, "relay.state")
    kernel = core.make_kernel(core.RunConfig())
    kernel.register_party(Source("relay.state", getattr(core, kind)()))
    other = {"pin_inputs": "rails", "rails": "pin_inputs"}[field]
    values = {"rails": [core.PowerRail("logic", 3.3, True)], "pin_inputs": core.PinInputs()}
    filler = Source(getattr(config, other), values[other])
    filler.name = lambda: "filler"  # type: ignore[method-assign]
    kernel.register_party(filler)
    kernel.register_party(core.ControllerParty(core.NullControllerRuntime(core.Rate(1000)), config))
    report = kernel.run(core.EndCondition(core.Seconds(3, 1000)), core.InMemoryRecorderSink())
    assert report.outcome == core.RunOutcome.run_error
    assert report.fault.party == "controller"
    assert kind in report.fault.cause, report.fault.cause


@pytest.mark.req("KER-020")
def test_ker_020_a_controller_among_the_readers_is_found() -> None:
    physics = Registered("physics", core.PartyRole.physics, ("physics.outputs",), ())
    controller = Registered("controller", core.PartyRole.controller, (), ("physics.outputs",))
    assert reads_of_physics([physics, controller]) == {"physics.outputs": ["controller"]}


@pytest.mark.req("KER-020")
def test_ker_020_the_controller_party_sources_name_no_physical_state() -> None:
    """The party reads through two typed calls, one for the pins and one for the rails, and names no physics type."""
    source = (ROOT / "core" / "controller" / "src" / "controller_party.cpp").read_text(encoding="utf-8")
    header = ROOT / "core" / "controller" / "include" / "mechsim" / "controller" / "controller_party.hpp"
    assert source.count("inputs.payload<") == 2
    assert "inputs.payload<PinInputs>(config_.pin_inputs)" in source
    assert "inputs.payload<std::vector<pins::PowerRail>>(config_.rails)" in source
    for text in (source, header.read_text(encoding="utf-8")):
        for forbidden in ("PhysicsOutputs", "PhysicsInputs", "physics_types.hpp", "physics_party.hpp"):
            assert forbidden not in text, forbidden
