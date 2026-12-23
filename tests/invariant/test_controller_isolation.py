"""INV-001: the controller never sees true state. What a static check and a short run can show: no source of the
controller library, the emulated runtime included, names a type of physical state (the kernel's, the engine's or
another physics library's) or, one helper's header aside, reaches a header with one, however the include is spelled;
the controller party consumes only the signal layer's pin inputs and rails; every signal bound to a pin is an
electrical pin of a signal-layer component; the board interface hands the firmware pins and nothing else (INV-008 keeps
the firmware to that header). CTL-014 checks the runtime interface's signatures. What stays review: that a sensor model
puts on its pin what the part would measure and not the true value it was given, and a function declared by hand
(`extern`) in place of an include."""

from __future__ import annotations

import re
import shutil
from collections.abc import Sequence
from functools import cache
from pathlib import Path
from typing import Any, NamedTuple

import pytest

from check_imports import INCLUDE_DIRECTIVE
from mechsim.builder.result import BuildResult
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import default_registry
from mechsim.testing import core_driver
from mechsim.testing.core_driver import CoreDriver, core_builder, core_services
from mechsim.testing.driver import EndSpec, RunReport
from mechsim.testing.runner import Services, prepare, run_case
from mechsim.testing.schema import ROOT
from tests.invariant.test_ctl_stubs import PHYSICAL_STATE_HEADERS
from tests.invariant.test_design_names import braced_code
from tests.invariant.test_import_boundaries_cpp import included_files

CONTROLLER = ROOT / "core" / "controller"
BOARD_HEADER = ROOT / "board_interface" / "mechsim_board.h"
# The libraries that hold or compute true state; the kernel's own headers with it are PHYSICAL_STATE_HEADERS.
PHYSICS_LIBRARIES = ("engine", "integrity", "physics", "structure")
# The party is the runtime's kernel side: it reads the coupling table by the names it declares, checked on a run below.
PARTY = ("controller_party.hpp", "controller_party.cpp")
# Source -> the headers with physical state it reaches all the same, and why. Such a source still names none of their
# types (`state_types`).
REACHED = {
    # `signals::derive_child_seed` is declared in the signal components' base header, which carries the physics types.
    "renode_controller_runtime.cpp": ["mechsim/kernel/physics_types.hpp"],
}
CASES = ("gantry/G1", "arm/A1")
TICKS = 5


# ===== The controller library's includes ====================================


def physical_state(source: Path, core: Path) -> list[str]:
    """The headers with physical state reached from `source`, directly or through the headers of `core`, by the name
    the kernel or the library gives them: the files are compared, so a relative or an angled include is the same
    header. An include of a header that is not there is compared by its spelled name."""
    libraries = [(core / name).resolve() for name in PHYSICS_LIBRARIES]
    kernel = {(core / "kernel" / "include" / name).resolve(): name for name in PHYSICAL_STATE_HEADERS}
    found: set[str] = set()
    seen: set[Path] = set()
    pending = [source.resolve()]
    while pending:
        current = pending.pop()
        if current in seen:
            continue
        seen.add(current)
        if current in kernel:
            found.add(kernel[current])
        elif any(current.is_relative_to(library) for library in libraries):
            found.add(current.as_posix().rpartition("/include/")[2])
        for spelled in INCLUDE_DIRECTIVE.findall(current.read_text(encoding="utf-8")):
            files = included_files(spelled.strip(), current, core)
            pending += files
            named = re.search(rf"(?:^|/)(mechsim/(?:{'|'.join(PHYSICS_LIBRARIES)})/.+)", spelled.strip())
            if len(files) == 0 and named is not None:
                found.add(named.group(1))
    return sorted(found)


@cache
def state_types() -> frozenset[str]:
    """The structures and classes declared by the kernel's headers with physical state and by every header of the
    engine and the other libraries that hold or compute it."""
    core = ROOT / "core"
    headers = [core / "kernel" / "include" / name for name in PHYSICAL_STATE_HEADERS]
    headers += [path for name in PHYSICS_LIBRARIES for path in (core / name).rglob("include/**/*.hpp")]
    texts = [path.read_text(encoding="utf-8") for path in headers]
    return frozenset(name for text in texts for name in re.findall(r"^(?:struct|class) (\w+)", text, re.MULTILINE))


def named_types(source: Path) -> list[str]:
    return sorted(state_types() & set(re.findall(r"\w+", braced_code(source.read_text(encoding="utf-8")))))


def controller_sources() -> list[Path]:
    folders = ("include", "src", "renode/include", "renode/src")
    found = [path for folder in folders for path in (CONTROLLER / folder).rglob("*") if path.suffix in (".hpp", ".cpp")]
    return sorted(path for path in found if path.name not in PARTY)


@pytest.mark.req("INV-001")
def test_no_controller_source_reaches_a_header_with_physical_state() -> None:
    sources = controller_sources()
    names = {path.name for path in sources}
    assert names >= {"controller_runtime.hpp", "native_controller_runtime.cpp", "renode_controller_runtime.cpp"}
    found = {path.name: physical_state(path, ROOT / "core") for path in sources}
    assert {name: headers for name, headers in found.items() if len(headers) > 0} == REACHED
    assert {"BodyState", "CouplingReader", "MultibodyModel", "PhysicsOutputs", "TickRecord"} <= state_types()
    assert {path.name: named_types(path) for path in sources if len(named_types(path)) > 0} == {}
    # The one source left out does reach them, through its own header.
    party = physical_state(CONTROLLER / "src" / "controller_party.cpp", ROOT / "core")
    assert "mechsim/kernel/coupling.hpp" in party


@pytest.mark.req("INV-001")
@pytest.mark.parametrize(
    ("spelled", "header"),
    [
        ('"mechsim/kernel/physics_types.hpp"', "mechsim/kernel/physics_types.hpp"),
        ('"mechsim/kernel/tick_record.hpp"', "mechsim/kernel/tick_record.hpp"),
        ('"mechsim/engine/multibody_model.hpp"', "mechsim/engine/multibody_model.hpp"),
        ("<mechsim/kernel/physics_types.hpp>", "mechsim/kernel/physics_types.hpp"),
        ("<mechsim/engine/multibody_model.hpp>", "mechsim/engine/multibody_model.hpp"),
        ('"../../kernel/include/mechsim/kernel/physics_types.hpp"', "mechsim/kernel/physics_types.hpp"),
        ('"../../engine/include/mechsim/engine/multibody_model.hpp"', "mechsim/engine/multibody_model.hpp"),
        ('"mechsim/engine/not_there.hpp"', "mechsim/engine/not_there.hpp"),
        ('"../elsewhere/mechsim/engine/not_there.hpp"', "mechsim/engine/not_there.hpp"),
    ],
)
@pytest.mark.parametrize("through", [False, True])
def test_a_physics_include_in_a_runtime_is_found(spelled: str, header: str, through: bool, tmp_path: Path) -> None:
    core = tmp_path / "core"
    for name in ("controller", "engine", "kernel", "signals"):
        for path in (ROOT / "core" / name).rglob("*.[ch]pp"):
            place = core / path.relative_to(ROOT / "core")
            if not {"tests", "third_party"} & set(place.parts):
                place.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(path, place)
    source = core / "controller" / "src" / "native_controller_runtime.cpp"
    assert physical_state(source, core) == []
    text = source.read_text(encoding="utf-8")
    directive = f"#include {spelled}\n"
    if through:
        (core / "controller" / "include" / "shortcut.hpp").write_text(directive, encoding="utf-8")
        directive = "#  include <shortcut.hpp>\n"
    source.write_text(directive + text, encoding="utf-8")
    assert header in physical_state(source, core)


@pytest.mark.req("INV-001")
def test_a_physics_type_named_in_a_runtime_is_found_and_one_in_a_comment_is_not(tmp_path: Path) -> None:
    source = tmp_path / "renode_controller_runtime.cpp"
    text = (CONTROLLER / "renode/src/renode_controller_runtime.cpp").read_text(encoding="utf-8")
    source.write_text(text + "// BodyState\n", encoding="utf-8")
    assert named_types(source) == []
    source.write_text(text + "kernel::BodyState seen;\n", encoding="utf-8")
    assert named_types(source) == ["BodyState"]
    source.write_text(text + "static mechsim::engine::MultibodyModel* peek;\n", encoding="utf-8")
    assert named_types(source) == ["MultibodyModel"]


# ===== The coupling the controller party takes part in ======================


class PartyRecord(NamedTuple):
    name: str
    published: tuple[str, ...]
    consumed: tuple[str, ...]


def crossings(parties: Sequence[PartyRecord]) -> list[str]:
    """How the controller party reaches past the signal layer: a coupling variable it consumes that the signal layer
    does not publish, or that is not its pin inputs or its rails."""
    publisher = {name: party.name for party in parties for name in party.published}
    (controller,) = [party for party in parties if party.name == "controller"]
    found = [f"{name} from {publisher.get(name)}" for name in controller.consumed if publisher.get(name) != "signals"]
    allowed = ("signals.pin_inputs", "signals.rails")
    return found + [f"{name}: not pins or rails" for name in controller.consumed if name not in allowed]


class _Kernel:
    """The kernel with a note of every party registered."""

    def __init__(self, kernel: Any, parties: list[PartyRecord]) -> None:
        self._kernel = kernel
        self._parties = parties

    def register_party(self, party: Any) -> None:
        self._parties.append(PartyRecord(str(party.name()), tuple(party.published()), tuple(party.consumed())))
        self._kernel.register_party(party)

    def __getattr__(self, name: str) -> Any:
        return getattr(self._kernel, name)


class _ShortDriver(CoreDriver):
    def run(self, end: EndSpec) -> RunReport:
        return super().run(EndSpec(max_tick=TICKS, at_tick=TICKS))


@pytest.mark.req("INV-001")
@pytest.mark.parametrize("name", CASES)
def test_the_controller_party_consumes_the_signal_layers_pins_and_rails_only(
    name: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The parties a shipped case registers with the kernel, natively; emulated mode registers the same party over
    another runtime (`controller_party`), whose sources the include check covers."""
    parties: list[PartyRecord] = []
    make = core_driver.core.make_kernel
    monkeypatch.setattr(core_driver.core, "make_kernel", lambda config: _Kernel(make(config), parties))
    result = run_case(ROOT / "test_cases" / f"{name}.yaml", Services(_ShortDriver, core_services().builder))
    assert result.report is not None, result.score.error
    assert not result.report.errored, result.report.error
    consumers = {party.name for party in parties if "physics.outputs" in party.consumed}
    assert "signals" in consumers
    assert "controller" not in consumers
    assert crossings(parties) == []
    (controller,) = [party for party in parties if party.name == "controller"]
    leaky = controller._replace(consumed=(*controller.consumed, "physics.outputs"))
    others = [party for party in parties if party.name != "controller"]
    assert crossings([*others, leaky]) == ["physics.outputs from physics", "physics.outputs: not pins or rails"]


# ===== The pin-binding table ================================================


def not_electrical(build: BuildResult) -> list[str]:
    """The bound signals that are not an electrical pin of a signal-layer component."""
    registry = default_registry()
    assert build.chip is not None
    types = {str(item.name): registry.component_type(str(item.type)) for item in build.wiring.instances}
    found = []
    for binding in build.chip.bindings:
        instance, _, pin = str(binding.signal).partition(".")
        kind = types.get(instance)
        if (
            kind is None
            or kind.category not in SIGNAL_CATEGORIES
            or pin not in [item.name for item in kind.electrical.pins]
        ):
            found.append(str(binding.signal))
    return found


@pytest.mark.req("INV-001")
@pytest.mark.parametrize("name", CASES)
def test_every_bound_signal_is_an_electrical_pin_of_a_signal_layer_component(name: str) -> None:
    prepared = prepare(ROOT / "test_cases" / f"{name}.yaml")
    build = core_builder(prepared.design)
    assert build.chip is not None
    assert {str(item.signal) for item in build.chip.bindings} == {str(i.signal) for i in prepared.design.pin_bindings}
    assert len(build.chip.bindings) > 0
    assert not_electrical(build) == []
    joint = str(prepared.design.joints[0].name)
    first = build.chip.bindings[0].model_copy(update={"signal": f"{joint}.position"})
    chip = build.chip.model_copy(update={"bindings": (first, *build.chip.bindings[1:])})
    assert not_electrical(build.model_copy(update={"chip": chip})) == [f"{joint}.position"]


# ===== The board interface ==================================================

BOARD_INPUTS = (
    "digital_in",
    "counter_delta",
    "adc_sample",
    "uart_rx",
    "uart_rx_count",
    "bus_reply",
    "bus_reply_count",
    "bus_refused_tag",
    "bus_refused_count",
    "frame_ready",
    "frame_value",
    "frame_read_done",
)


def board_inputs(text: str) -> list[str]:
    body = re.search(r"typedef struct mechsim_board_inputs \{(.*?)\n\} mechsim_board_inputs;", text, re.DOTALL)
    assert body is not None
    plain = re.sub(r"/\*.*?\*/", "", body.group(1), flags=re.DOTALL)
    declarations = [item.strip() for item in plain.split(";") if item.strip() != ""]
    return [re.sub(r"\[[^\]]*\]", "", item).split()[-1] for item in declarations]


@pytest.mark.req("INV-001")
def test_the_board_interface_hands_the_firmware_pins_and_nothing_else() -> None:
    """The one structure the firmware reads holds levels, counts, codes and bytes of the chip's peripherals; a new
    field is read against this row before it joins the list."""
    text = BOARD_HEADER.read_text(encoding="utf-8")
    assert tuple(board_inputs(text)) == BOARD_INPUTS
    assert set(re.findall(r'^#\s*include\s*[<"]([^>"]+)', text, re.MULTILINE)) == {"stddef.h", "stdint.h"}
    shortcut = text.replace("} mechsim_board_inputs;", "    double true_position;\n} mechsim_board_inputs;")
    assert board_inputs(shortcut)[-1] == "true_position"
