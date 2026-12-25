"""What a run would refuse, found in the design alone (DES-058): `design_problems(design, registry)`.

Every line names the instance or the field, says what is missing and what to add, in the words of the design file.
`mechsim validate` tells these lines and a run is refused with them (`run_case`), so the words are these alone. The
check needs no compiled core, no CMake and no firmware build. An open value is never a problem: a case closes it. A
condition the wiring of a build by hand asks as well stands in `mechsim/builder/run_rules.py`, once for both. What the
core's signal layer asks of a built-in (one source per input) is data, `BUILT_INS` in `mechsim/library/registry.py`,
since the core may not be built; `tests/unit/test_preflight.py` compares it with the core's own components."""

from __future__ import annotations

import re
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from mechsim.builder.application import application_problems, design_channels_header
from mechsim.builder.build import build
from mechsim.builder.held_back import held_back
from mechsim.builder.physics import Collector
from mechsim.builder.result import BuildError
from mechsim.builder.run_rules import (
    FRAME_BITS,
    brake_fault,
    broken_rate,
    carried_selections,
    carried_words,
    has_curve,
    imu_rates,
    modelled,
    moves_nothing,
    readable_joint,
    shaft_joint,
    turns_several,
    whole_hertz,
)
from mechsim.builder.wiring import _rail
from mechsim.design.schema import (
    ComponentInstance,
    Design,
    DesignError,
    OpenValue,
    Rail,
    design_materials,
    open_name,
)
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import (
    BRAKE,
    BUILT_INS,
    ESTOP_RELAY,
    INCREMENTAL_ENCODER,
    LIMIT_SWITCH,
    LOAD_CELL,
    LOAD_CELL_AMPLIFIER,
    POWER_SUPPLY,
    SERIAL_IMU,
    STEP_DIR_DRIVER,
    STEPPER,
    UART_LINK,
    WATCHDOG,
    BuiltIn,
    Registry,
)
from mechsim.library.schema import CatalogPart, ComponentType, QuantityParameter, TransmissionForm
from mechsim.materials.schema import MaterialError
from mechsim.physics.neutral import DRIVEN_JOINT_TYPES
from mechsim.units import dimensions_equal

ROOT = Path(__file__).resolve().parents[2]
SHIPPED_TREE = "firmware"

MOTOR = STEPPER
DRIVER = STEP_DIR_DRIVER
LINK = UART_LINK
IMU = SERIAL_IMU
AMPLIFIER = LOAD_CELL_AMPLIFIER
ENCODER = INCREMENTAL_ENCODER
POWER_KINDS = ("power", "ground")


# Channels per pin mode of the board interface (`board_interface/mechsim_board.h`).
CHANNELS: dict[str, int] = {
    "digital_input": 32,
    "counter_input": 8,
    "adc_input": 16,
    "pulse_output": 8,
    "digital_output": 32,
}
LINK_MODES = ("uart_tx", "uart_rx")
WORDS: dict[str, str] = {
    MOTOR: "motor",
    DRIVER: "driver",
    BRAKE: "brake",
    WATCHDOG: "watchdog",
    ESTOP_RELAY: "e-stop relay",
    AMPLIFIER: "amplifier",
    LOAD_CELL: "load cell",
    LIMIT_SWITCH: "limit switch",
    ENCODER: "encoder",
    IMU: "IMU",
    POWER_SUPPLY: "supply",
    LINK: "operator link",
}
FORM_WORDS: dict[TransmissionForm, str] = {"belt_pulley": "belt", "lead_screw": "lead screw", "gear_pair": "gear"}
BIND_MODES: dict[str, str] = {"step": "pulse_output", "uart_tx": "uart_tx", "uart_rx": "uart_rx"}
# What to do about a builder failure that says only what is wrong.
ADVICE: tuple[tuple[str, str], ...] = (
    (
        "overlapping bodies",
        "move one of them, or list the pair under 'exclusions' of 'environment.contact' if they may overlap",
    ),
    ("one actuator per shaft joint", "give each motor a shaft body and a shaft joint of its own"),
    ("declares its own mass properties", "remove the body's 'mass_properties', its shapes give the rest"),
    ("share the macro", "rename one of them"),
)


@dataclass
class _Found:
    """The lines, and the openings of the builder's own failures they restate (left out, said once)."""

    lines: list[str] = field(default_factory=list)
    restated: list[str] = field(default_factory=list)

    def add(self, line: str, *restates: str) -> None:
        self.lines.append(line)
        self.restated.extend(restates)


@dataclass(frozen=True)
class _Drive:
    """A transmission instance: the joints its mounts reach, None where an open value may decide it."""

    name: str
    transmission: TransmissionForm | None
    shaft: str | None
    driven: str | None
    shaft_mounts: tuple[str, ...]
    other_mounts: tuple[str, ...]
    open_shaft: bool
    open_driven: bool


def _is_open(value: object) -> bool:
    return isinstance(value, OpenValue) or open_name(value) is not None


class _View:
    """The design by name: component types, built-ins, joints and transmissions."""

    def __init__(self, design: Design, registry: Registry) -> None:
        self.design = design
        self.registry = registry
        self.components = {component.name: component for component in design.components}
        self.kinds: dict[str, ComponentType] = {
            component.name: registry.component_type(component.type) for component in design.components
        }
        self.joints = {joint.name: joint.type for joint in design.joints}
        self.child_joints = {joint.child: joint.name for joint in design.joints}
        self.drives = [self._drive(item) for item in design.components if self.category(item.name) == "transmission"]

    def category(self, name: str) -> str:
        return self.kinds[name].category

    def built_in(self, name: str) -> str | None:
        return self.kinds[name].plugin.cpp

    def pins(self, name: str) -> BuiltIn | None:
        """What the signal layer asks of the instance's pins, where its type names a built-in."""
        return BUILT_INS.get(self.built_in(name) or "")

    def of(self, built_in: str) -> list[ComponentInstance]:
        return [component for component in self.design.components if self.built_in(component.name) == built_in]

    def label(self, name: str) -> str:
        """The instance as a reader knows it: `motor 'x'`, by its type's built-in or transmission form, else by its
        category."""
        word = WORDS.get(self.built_in(name) or "", self.category(name))
        transmission = self.kinds[name].transmission
        if transmission is not None:
            word = FORM_WORDS[transmission]
        return f"{word} '{name}'"

    def labels(self, names: Iterable[str]) -> str:
        return " and ".join(self.label(name) for name in names)

    def pin(self, name: str, port: str) -> tuple[str, str] | None:
        """The (direction, signal kind) of a pin of the instance's type."""
        for pin in self.kinds[name].electrical.pins:
            if pin.name == port:
                return pin.direction, pin.signal_kind
        return None

    def part(self, name: str) -> CatalogPart:
        return self.registry.part(self.components[name].part)

    def drives_on(self, joint: str) -> list[str]:
        return [drive.name for drive in self.drives if drive.shaft == joint]

    def _drive(self, component: ComponentInstance) -> _Drive:
        mounts = {mount.name: mount.kind for mount in self.kinds[component.name].mechanical.mounts}
        shaft: str | None = None
        driven: str | None = None
        open_shaft = False
        open_driven = False
        for binding in component.mechanical:
            on_shaft = mounts.get(binding.mount) == "shaft"
            open_shaft = open_shaft or (on_shaft and _is_open(binding.joint))
            open_driven = open_driven or _is_open(binding.body)
            if on_shaft and isinstance(binding.joint, str):
                shaft = binding.joint
            elif isinstance(binding.body, str):
                driven = self.child_joints.get(binding.body, driven)
        # The model takes the last mount that names one, which the open one may come to be.
        if open_shaft:
            shaft = None
        if open_driven:
            driven = None
        return _Drive(
            component.name,
            self.kinds[component.name].transmission,
            shaft,
            driven,
            tuple(name for name, kind in mounts.items() if kind == "shaft"),
            tuple(name for name, kind in mounts.items() if kind != "shaft"),
            open_shaft,
            open_driven,
        )


def design_problems(
    design: Design,
    registry: Registry,
    root: Path | None = None,
    *,
    failures: Sequence[str] | None = None,
    builds: bool = False,
) -> list[str]:
    """Every reason, at once, for which a run of `design` as written is refused whatever the case (DES-058); empty for
    a design that starts. `registry` is the run's catalog; `root` is the folder `firmware.path` is relative to, the
    repository's by default, as the run reads it. With `builds` the caller builds the firmware next: whether the tree
    has the design's application is then the build's to say, which reads the tree's CMake files and does not only look
    for the name.

    A design whose bodies are flexible is built with rigid members here: solving a member needs the compiled core, so a
    member that cannot be solved is found by the run alone (BLD-019). `failures` are the builder's when the caller has
    built the design itself."""
    found = _Found()
    try:
        view = _View(design, registry)
    except Exception as error:
        return [failed_check(error)]
    rules: tuple[Callable[[], None], ...] = (
        lambda: _check_firmware(view, found, root or ROOT, builds),
        lambda: _check_models(view, found),
        lambda: _check_rails(view, found),
        lambda: _check_transmissions(view, found),
        lambda: _check_motors(view, found),
        lambda: _check_brakes(view, found),
        lambda: _check_sensors(view, found),
        lambda: _check_links(view, found),
        lambda: _check_signals(view, found),
        lambda: _check_inputs(view, found),
        lambda: _check_builder(view, found, failures),
    )
    for rule in rules:
        try:
            rule()
        except Exception as error:
            found.lines.append(failed_check(error))
    return found.lines


CHECK_FAILED = "the check of the design failed: "


def failed_check(error: Exception) -> str:
    """An error of the check itself, as a line beside those of the rules that did not fail (invariant 7)."""
    return f"{CHECK_FAILED}{type(error).__name__}: {error}"


# ===== Firmware =========================================================


def app_target(design: Design) -> str:
    """The firmware application a design runs (DES-040)."""
    return f"mechsim_fw_{design.name}"


def _check_firmware(view: _View, found: _Found, root: Path, builds: bool) -> None:
    firmware = view.design.firmware
    if firmware is None:
        electrical = [name for name in view.components if view.category(name) in SIGNAL_CATEGORIES]
        electrical.sort(key=lambda name: view.built_in(name) != MOTOR)
        if len(electrical) > 0:
            verb = _agree(len(electrical), "runs", "run")
            found.add(
                f"firmware: missing, and {_some([view.label(name) for name in electrical])} {verb} only with a "
                "controller: add a 'firmware' block with 'path', 'chip' and 'tick_rate'"
            )
        return
    rate = firmware.tick_rate
    if isinstance(rate, float) and not whole_hertz(rate):
        found.add(broken_rate("firmware.tick_rate", rate))
    if len(firmware.state_codes) == 0:
        found.add(
            "firmware.state_codes: missing, and a run names the state the firmware reports at power on: add "
            "'state_codes' with a name for each state_code value the firmware sets, such as '\"1\": ready'"
        )
    tree = root / str(firmware.path)
    if firmware.application is not None:
        try:
            header = design_channels_header(view.design, view.registry)
        except BuildError:
            header = None  # What the builder refuses is said below, and makes no header to compare.
        found.lines.extend(application_problems(view.design, header, tree))
    if not tree.is_dir():
        found.add(
            f"firmware.path: '{firmware.path}' is no folder under {root}, which the path is relative to: name the "
            "folder that holds the firmware's CMakeLists.txt ('firmware' is the shipped one)"
        )
        return
    for needed in ("CMakeLists.txt", "CMakePresets.json"):
        if not (tree / needed).is_file():
            found.add(
                f"firmware.path: '{firmware.path}' has no {needed}, which the build of the firmware needs: add it "
                f"(the shipped one is 'firmware/{needed}')"
            )
    if firmware.application is not None or builds:
        return
    # Another tree's applications are its own: the build of a run says which target it lacks.
    if tree.resolve() == (root / SHIPPED_TREE).resolve() and not names_target(tree, app_target(view.design)):
        name = view.design.name
        found.add(
            f"firmware: '{firmware.path}/CMakeLists.txt' builds no application for design '{name}': add 'application' "
            "to 'firmware', naming the folder beside the design file that holds its C files, or give the design the "
            "name of an application it builds"
        )


# A quoted or bracket argument, an escaped character: none of them opens a comment. Then a block or a line comment.
_COMMENT = re.compile(r'\\.|"(?:\\.|[^"\\])*"|\[(=*)\[.*?\]\1\]|#\[(=*)\[.*?\]\2\]|#[^\n]*', re.DOTALL)


def _without_comments(text: str) -> str:
    def keep(match: re.Match[str]) -> str:
        if match.group(0).startswith("#"):
            return " "
        return match.group(0)

    return _COMMENT.sub(keep, text)


def names_target(tree: Path, target: str) -> bool:
    """Whether a CMake file of the firmware tree, its build output aside, holds `target` as a word outside a comment."""
    word = re.compile(rf"(?<![\w-]){re.escape(target)}(?![\w-])")
    for path in [*tree.rglob("CMakeLists.txt"), *tree.rglob("*.cmake")]:
        if path.relative_to(tree).parts[0] == "build":
            continue
        if word.search(_without_comments(path.read_text(encoding="utf-8", errors="replace"))) is not None:
            return True
    return False


def _check_models(view: _View, found: _Found) -> None:
    """A type of the signal layer names a C++ built-in there is, or a Python class alone."""
    for name, component in view.components.items():
        built_in = view.built_in(name)
        if view.category(name) in SIGNAL_CATEGORIES and built_in is not None and not modelled(built_in):
            found.add(
                f"{view.label(name)}: its type '{component.type}' names '{built_in}' under 'plugin.cpp', and there is "
                f"no C++ built-in of that name: write one of {', '.join(sorted(BUILT_INS))} there in its catalog file, "
                "or leave 'cpp' out and name a Python class under 'plugin.python'"
            )


# ===== Power ============================================================


def _outlet(view: _View, name: str) -> str:
    """`<instance>.<its power output pin>`, for a line that says what to wire."""
    for pin in view.kinds[name].electrical.pins:
        if pin.direction == "power_out":
            return f"{name}.{pin.name}"
    return name


def _inlet(view: _View, name: str) -> str:
    for pin in view.kinds[name].electrical.pins:
        if pin.direction == "power_in":
            return f"{name}.{pin.name}"
    return name


def _supplies(view: _View, rail: Rail) -> tuple[list[str], str | None]:
    """The supplies the rail may have, and the one to go by among them: its own, or an open value's default."""
    if isinstance(rail.supply, str):
        return [rail.supply], rail.supply
    defaults = {item.name: item.default for item in view.design.open_parameters}
    supplies = [name for name in view.components if view.category(name) == "power"]
    default = defaults.get(rail.supply.name)
    if isinstance(default, str) and default in supplies:
        return supplies, default
    return supplies, None


def _check_supplied(view: _View, found: _Found, rail: Rail, index: int, supply: str) -> tuple[str, ...]:
    """What the wires and the rail's `gated_by` and `consumers` disagree on when `supply` feeds it; whom it feeds."""
    given = rail.model_copy(update={"supply": supply})
    wired, _ = _rail(given, index, view.design, view.registry, Collector())
    if wired.derived is None:
        return ()
    label = f"rail '{rail.name}'"
    chain = list(wired.gates)
    if _gated_otherwise(rail, chain):
        gates = _listed([str(gate) for gate in rail.gated_by])
        found.add(
            f"{label}: its wires pass through {_listed(chain)}, its 'gated_by' says {gates}: write "
            f"'gated_by: [{', '.join(chain)}]', or wire the power through the gates in the order it names",
            f"{label}: the wiring gates it",
        )
    source = _outlet(view, [supply, *chain][-1])
    for name in rail.consumers:
        if name not in wired.derived:
            found.add(
                f"{view.label(name)}: {label} lists it as a consumer and no wire brings it that power: wire "
                f"'{source}' to '{_inlet(view, name)}' under 'wiring'",
                f"{label}: declared consumers",
            )
    for name in wired.derived:
        if name not in rail.consumers:
            found.add(
                f"{view.label(name)}: wired to {label} but not listed there: add '{name}' to that rail's "
                "'consumers' under 'power.rails'",
                f"{label}: declared consumers",
            )
    return tuple(wired.derived)


def _gated_otherwise(rail: Rail, chain: Sequence[str]) -> bool:
    """Whether the wires pass through other gates than the rail says; an open one may be any, but takes one place."""
    if len(rail.gated_by) != len(chain):
        return True
    return any(isinstance(gate, str) and gate != at for gate, at in zip(rail.gated_by, chain, strict=True))


def _check_rails(view: _View, found: _Found) -> None:
    """The controller's rail, each rail's declared gates and consumers against the wires (BLD-007), and one rail for
    each instance that needs power to run."""
    design = view.design
    powered = [name for name in view.components if _power_pin(view, name) is not None]
    if design.power is None:
        users = [view.label(name) for name in powered]
        if design.firmware is not None:
            users.insert(0, "the controller")
        if len(users) > 0:
            verb = _agree(len(users), "has", "have")
            found.add(
                f"power: missing, so {_some(users)} {verb} no supply: add 'power' with a rail (its 'name', 'supply' "
                "and 'consumers') and name the controller's rail as 'controller_rail'"
            )
        return
    reached: set[str] = set()
    for index, rail in enumerate(design.power.rails):
        supplies, stands = _supplies(view, rail)
        if len(supplies) == 0:
            found.add(
                f"rail '{rail.name}': its 'supply' is left open, and the design has no power component to give it: add "
                "one to 'components', such as of type 'power_supply', and wire its power pin to what the rail feeds"
            )
        tried: list[tuple[tuple[bool, bool, int], _Found, tuple[str, ...]]] = []
        for supply in supplies:
            said = _Found()
            fed = _check_supplied(view, said, rail, index, supply)
            tried.append(((len(said.lines) > 0, supply != stands, len(said.lines)), said, fed))
        # An open supply that some instance makes right is no problem. When none does the rail is wrong whichever it
        # comes to be, and is told as the default leaves it, else as the supply with the least to mend does.
        for _, said, fed in sorted(tried, key=lambda item: item[0])[:1]:
            found.lines.extend(said.lines)
            found.restated.extend(said.restated)
            reached.update(fed)
    for name in powered:
        pin = _power_pin(view, name)
        named = [rail.name for rail in design.power.rails if name in rail.consumers]
        if len(named) == 0 and name not in reached:
            found.add(
                f"{view.label(name)}: no supply reaches its pin '{pin}': wire a supply's power pin, or the last safety "
                f"gate's, to '{name}.{pin}' under 'wiring', and add '{name}' to that rail's 'consumers' under "
                "'power.rails'"
            )
        elif len(named) > 1:
            found.add(
                f"{view.label(name)}: powered by {len(named)} rails ({_listed(named)}): keep one, in 'wiring' and in "
                "the rails' 'consumers'"
            )


def _power_pin(view: _View, name: str) -> str | None:
    """The pin a rail must feed for the instance to run, where its built-in has one."""
    pins = view.pins(name)
    if pins is None:
        return None
    return pins.rail()


def _agree(count: int, one: str, more: str) -> str:
    if count == 1:
        return one
    return more


def _some(names: Sequence[str], limit: int = 3) -> str:
    if len(names) > limit:
        return f"{', '.join(names[:limit])} and {len(names) - limit} more"
    return " and ".join(names)


def _listed(names: Sequence[str]) -> str:
    if len(names) == 0:
        return "none"
    return ", ".join(f"'{name}'" for name in names)


# ===== Motor chain ======================================================


def _check_transmissions(view: _View, found: _Found) -> None:
    for drive in view.drives:
        label = view.label(drive.name)
        builder = f"transmission '{drive.name}'"
        if drive.transmission is None:
            kind = view.components[drive.name].type
            found.add(
                f"{label}: its type '{kind}' has no 'transmission' in its catalog file, so no run builds it: write the "
                f"form it moves in there, one of {', '.join(FORM_WORDS)}",
                f"{builder}: type '{kind}' has no neutral transmission model",
            )
        if drive.shaft is None and not drive.open_shaft:
            found.add(
                f"{label}: no shaft turns it: add 'mount: {_first(drive.shaft_mounts)}' with 'joint: <the motor's "
                "shaft joint>' under its 'mechanical'",
                f"{builder}: needs a shaft joint",
            )
        elif drive.shaft is not None and view.joints.get(drive.shaft) != "revolute":
            found.add(
                f"{label}: its shaft joint '{drive.shaft}' is {view.joints.get(drive.shaft)}, and a shaft turns: make "
                "that joint 'type: revolute', or name the motor's shaft joint",
                f"{builder}: shaft joint",
            )
        if drive.driven is None and drive.open_driven:
            continue
        if drive.driven is None:
            found.add(
                f"{label}: it moves nothing: add 'mount: {_first(drive.other_mounts)}' with 'body: <the body it "
                "moves>' under its 'mechanical'",
                f"{builder}: needs a shaft joint",
            )
            continue
        if drive.transmission is not None and view.joints[drive.driven] != DRIVEN_JOINT_TYPES[drive.transmission]:
            expected = DRIVEN_JOINT_TYPES[drive.transmission]
            found.add(
                f"{label}: it moves joint '{drive.driven}', which is {view.joints[drive.driven]}, and a "
                f"{FORM_WORDS[drive.transmission]} moves a {expected} one: make that joint {expected}, or use a "
                "transmission for the joint it has (a gear for a revolute joint, a belt or lead screw for a "
                "prismatic one)",
                f"{builder}: driven joint",
            )
        if drive.shaft == drive.driven:
            found.add(
                f"{label}: its shaft and the body it moves are on one joint, '{drive.shaft}': give the motor's shaft "
                "a small body and a revolute joint of its own",
                f"{builder}: shaft and driven joint",
            )
    for joint in view.joints:
        names = view.drives_on(joint)
        if turns_several(names):
            found.add(
                f"{view.labels(names)}: all on shaft joint '{joint}', which turns one: remove one, or give each its "
                "own motor and shaft joint"
            )


def _first(names: Sequence[str]) -> str:
    if len(names) == 0:
        return "<mount>"
    return names[0]


def _shaft_of(view: _View, motor: ComponentInstance) -> tuple[str | None, bool]:
    """The joint the motor's shaft mount names, and whether it is an open value."""
    kinds = {mount.name: mount.kind for mount in view.kinds[motor.name].mechanical.mounts}
    joint = shaft_joint((kinds.get(binding.mount), binding.joint) for binding in motor.mechanical)
    if isinstance(joint, str):
        return joint, False
    return None, _is_open(joint)


def _check_motors(view: _View, found: _Found) -> None:
    drivers = _coil_drivers(view)
    for motor in view.of(MOTOR):
        label = view.label(motor.name)
        shaft, unset = _shaft_of(view, motor)
        if shaft is None and not unset:
            mounts = tuple(item.name for item in view.kinds[motor.name].mechanical.mounts if item.kind == "shaft")
            found.add(
                f"{label}: its shaft is on no joint: add 'mount: {_first(mounts)}' with 'joint: <a revolute joint of "
                "its own>' under its 'mechanical'"
            )
        elif (
            shaft is not None
            and moves_nothing(view.drives_on(shaft))
            and not any(drive.open_shaft for drive in view.drives)
        ):
            found.add(
                f"{label}: no belt, screw or gear is on its shaft joint '{shaft}', and a motor moves nothing by "
                f"itself: add a transmission whose shaft mount names joint '{shaft}' and whose other mount names the "
                "body to move (if that joint is the one to move, first give the motor a small shaft body on a "
                "revolute joint of its own)"
            )
        if not has_curve(view.part(motor.name).torque_speed_curve):
            found.add(
                f"{label}: its part '{motor.part}' states no torque-speed curve: add 'torque_speed_curve' to the part "
                "in its catalog file, or choose a part that has one"
            )
        named = drivers[motor.name]
        if len(named) == 0:
            coils = [pin.name for pin in view.kinds[motor.name].electrical.pins if pin.signal_kind == "coil"]
            found.add(
                f"{label}: nothing drives it: add a stepper driver and wire its coil pins, as 'source', to "
                f"{_some([f"'{motor.name}.{coil}'" for coil in coils])}, as 'destination', under 'wiring'"
            )
        elif len(named) > 1:
            found.add(
                f"{label}: its coils are wired to {view.labels(named)}: wire both coils to one driver under 'wiring'"
            )


def _coil_drivers(view: _View) -> dict[str, list[str]]:
    """Each motor's drivers: the instances a wire joins it to, as the signal layer pairs them."""
    drivers: dict[str, list[str]] = {motor.name: [] for motor in view.of(MOTOR)}
    for wire in view.design.wiring:
        source, target = wire.source.split(".")[0], wire.destination.split(".")[0]
        if target in drivers and view.built_in(source) == DRIVER and source not in drivers[target]:
            drivers[target].append(source)
    return drivers


def _check_brakes(view: _View, found: _Found) -> None:
    driven = {drive.driven: drive for drive in view.drives if drive.driven is not None}
    for brake in view.of(BRAKE):
        if brake.acts_on is None or not isinstance(brake.acts_on.joint, str):
            continue
        joint = brake.acts_on.joint
        label = view.label(brake.name)
        fault = brake_fault(joint, view.joints[joint], driven)
        if fault == "moved":
            drive = driven[joint]
            shaft = drive.shaft or "<the motor's shaft joint>"
            found.add(
                f"{label}: it cannot hold joint '{joint}', which {view.label(drive.name)} moves: a brake grips the "
                f"motor's side, so write 'acts_on: {{joint: {shaft}}}'"
            )
        elif fault == "type":
            found.add(
                f"{label}: it cannot hold joint '{joint}', which is {view.joints[joint]}: a brake grips a shaft, so "
                "name a revolute joint under its 'acts_on'"
            )


# ===== Sensors, links and signals =======================================


def _length_reading(kind: ComponentType) -> bool:
    return any(
        isinstance(item, QuantityParameter)
        and item.name == "resolution"
        and dimensions_equal(item.dimension, "[length]")
        for item in kind.parameters
    )


def _check_sensors(view: _View, found: _Found) -> None:
    """A sensor of a joint reads a revolute or prismatic one, an encoder one of its own dimension; an IMU's part and a
    frame device's part carry what the bus reads."""
    for name, component in view.components.items():
        built_in = view.built_in(name)
        if built_in == IMU:
            _check_imu(view, component, found)
        if built_in not in (ENCODER, LIMIT_SWITCH) or component.senses is None:
            continue
        joint = component.senses.joint
        if not isinstance(joint, str) or joint not in view.joints:
            continue
        kind = view.joints[joint]
        if not readable_joint(kind):
            found.add(
                f"{view.label(name)}: it cannot read joint '{joint}', which is {kind}: name a revolute or prismatic "
                "joint under its 'senses'"
            )
            continue
        expected = "revolute"
        if _length_reading(view.kinds[name]):
            expected = "prismatic"
        if built_in == ENCODER and kind != expected:
            others = [
                item.name
                for item in (view.registry.component_type(found_name) for found_name in view.registry.type_names())
                if item.plugin.cpp == ENCODER and _length_reading(item) is not _length_reading(view.kinds[name])
            ]
            found.add(
                f"{view.label(name)}: type '{component.type}' reads a {expected} joint, and joint '{joint}' is "
                f"{kind}: use a type for a {kind} joint ({_listed(others)}), or name another joint under its 'senses'"
            )
    for frame in view.design.frame_devices:
        facet = view.part(frame.component).frame_device
        if facet is None:
            continue
        if not carried_words(facet) or not carried_selections(facet):
            found.add(
                f"{view.label(frame.component)}: its part '{view.components[frame.component].part}' cannot be read "
                f"over 'frame_devices', which carries signed {FRAME_BITS}-bit words selected by 25, 26 or 27 clock "
                "pulses: choose a part that has them"
            )


def _check_imu(view: _View, imu: ComponentInstance, found: _Found) -> None:
    if imu_rates(view.part(imu.name)) is None:
        found.add(
            f"{view.label(imu.name)}: its part '{imu.part}' has no data registers for accel_x and gyro_x, which a run "
            "reads it by: choose a part whose 'serial_device' lists them, or add them in its catalog file"
        )


def _check_links(view: _View, found: _Found) -> None:
    links = view.of(LINK)
    for extra in links[1:]:
        found.add(
            f"{view.label(extra.name)}: a design has one operator link, here '{links[0].name}': remove one of them",
            f"operator link '{extra.name}': needs both",
        )
    declared = {signal.name for component in links for signal in component.signals}
    for index, binding in enumerate(view.design.pin_bindings):
        if binding.mode in LINK_MODES and binding.signal not in declared:
            found.add(
                f"pin_bindings[{index}]: signal '{binding.signal}' is bound in mode {binding.mode}, which only an "
                "operator link's signals use: give it the mode of the pin it is on"
            )


def _bind_advice(name: str, port: str, direction: str) -> str:
    mode = BIND_MODES.get(port, "digital_output")
    return (
        f"add the signal '{name}.{port}' (pin {port}, direction {direction}) under its 'signals' and bind it to a "
        f"chip pin under 'pin_bindings' (mode {mode})"
    )


def _check_signals(view: _View, found: _Found) -> None:
    """A controller-facing signal is named after its pin and sits on a pin the run carries; a wire between signal pins
    joins two of those; no pin mode is bound more often than the controller has channels."""
    for name, component in view.components.items():
        pins = view.pins(name)
        if pins is None:
            continue
        carried = (*pins.inputs(), *pins.driven(), *pins.runner)
        for signal in component.signals:
            if signal.pin not in carried:
                found.add(
                    f"{view.label(name)}: the controller cannot use its pin '{signal.pin}' (signal '{signal.name}'): "
                    f"remove the signal and its binding{_other_way(view, name, signal.pin)}"
                )
            elif signal.name != f"{name}.{signal.pin}":
                found.add(
                    f"{view.label(name)}: signal '{signal.name}' is on pin '{signal.pin}', and a signal is named after "
                    f"its pin: name it '{name}.{signal.pin}' under 'signals' and 'pin_bindings'"
                )
    for index, wire in enumerate(view.design.wiring):
        (source, out), (target, into) = wire.source.split("."), wire.destination.split(".")
        out_pin, into_pin = view.pin(source, out), view.pin(target, into)
        if out_pin is None or into_pin is None or not _signal_wire(view, source, out_pin, target, into_pin):
            continue
        sending, taking = view.pins(source), view.pins(target)
        ends: list[tuple[str, str]] = []
        if sending is not None and out not in sending.driven():
            ends.append((source, out))
        if taking is not None and into not in (*taking.inputs(), *taking.runner):
            ends.append((target, into))
        for name, port in ends[:1]:
            found.add(
                f"wiring[{index}]: '{wire.source}' to '{wire.destination}' carries nothing, since pin '{port}' of "
                f"{view.label(name)} takes no such wire: remove it{_other_way(view, name, port)}"
            )
    counts: dict[str, int] = {}
    for binding in view.design.pin_bindings:
        counts[binding.mode] = counts.get(binding.mode, 0) + 1
    for mode, limit in CHANNELS.items():
        if counts.get(mode, 0) > limit:
            found.add(
                f"pin_bindings: {counts[mode]} signals in mode {mode}, and the controller has {limit} such "
                f"{_agree(limit, 'channel', 'channels')}: remove {counts[mode] - limit}"
            )


def _other_way(view: _View, name: str, port: str) -> str:
    """How the pin is really connected, where the catalog says."""
    pin = view.pin(name, port)
    if pin is not None and pin[1] == "coil":
        return " and wire a driver's coil pins to a motor's coil pins"
    if view.part(name).serial_device is not None:
        return f" and list '{name}' as a device under 'buses'"
    return ""


def _signal_wire(view: _View, source: str, out: tuple[str, str], target: str, into: tuple[str, str]) -> bool:
    """A wire the signal layer carries: neither power nor ground, between two of its components, no driver's coil on a
    motor (that pair is one connection of its own)."""
    if view.category(source) not in SIGNAL_CATEGORIES or view.category(target) not in SIGNAL_CATEGORIES:
        return False
    if view.built_in(source) == DRIVER and view.built_in(target) == MOTOR:
        return False
    return out[1] not in POWER_KINDS and into[1] not in POWER_KINDS


def _check_inputs(view: _View, found: _Found) -> None:
    """Each input of a built-in has a source, but for those the run itself works, which have none. Two sources on one
    input are the schema's to refuse."""
    sources: dict[str, list[str]] = {}
    for signal in (item for component in view.design.components for item in component.signals):
        if signal.direction == "consumes":
            owner = signal.name.split(".")[0]
            sources.setdefault(f"{owner}.{signal.pin}", []).append("the controller")
    for wire in view.design.wiring:
        (source, out), (target, into) = wire.source.split("."), wire.destination.split(".")
        out_pin, into_pin = view.pin(source, out), view.pin(target, into)
        if out_pin is not None and into_pin is not None and _signal_wire(view, source, out_pin, target, into_pin):
            sources.setdefault(wire.destination, []).append(f"'{wire.source}'")
    extra_links = [link.name for link in view.of(LINK)[1:]]
    for name in view.components:
        pins = view.pins(name)
        if pins is None or name in extra_links:
            continue
        label = view.label(name)
        for port in pins.inputs():
            if len(sources.get(f"{name}.{port}", [])) == 0:
                found.add(f"{label}: {_unfed(view, name, port)}", f"operator link '{name}'")
        if view.built_in(name) == LINK:
            bound = {signal.pin for signal in view.components[name].signals}
            if "uart_rx" not in bound:
                found.add(
                    f"{label}: the controller does not hear it: {_bind_advice(name, 'uart_rx', 'emits')}",
                    f"operator link '{name}'",
                )
        for port in pins.runner:
            if len(sources.get(f"{name}.{port}", [])) > 0:
                found.add(
                    f"{label}: its pin '{port}' is worked by the run itself (a case's 'estop_press' fault): remove "
                    f"the signal or wire on '{name}.{port}'"
                )


def _unfed(view: _View, name: str, port: str) -> str:
    if view.built_in(name) == AMPLIFIER:
        return (
            f"nothing feeds its pin '{port}': wire a load cell's output pin, as 'source', to '{name}.{port}', as "
            "'destination', under 'wiring'"
        )
    return f"the controller does not reach its pin '{port}': {_bind_advice(name, port, 'consumes')}"


# ===== The builder's own failures =======================================


def _check_builder(view: _View, found: _Found, failures: Sequence[str] | None) -> None:
    """What the model builder refuses (BLD-025), but for what a line above already says. It stops short of the model
    while a value is open or once it has refused an item: what it would then have refused of the others follows."""
    whole = False
    if failures is None:
        failures = []
        try:
            built = build(view.design, view.registry, design_materials(view.design), rigid_members=True)
            whole = built.physics is not None
        except BuildError as error:
            failures = error.failures
        except (DesignError, MaterialError) as error:
            failures = [str(error)]
    if not whole:
        failures = list(dict.fromkeys([*failures, *held_back(view.design, view.registry)]))
    for failure in failures:
        pieces = [failure]
        if failure.startswith("physics model: "):
            pieces = failure.split("; ")
        rest = [piece for piece in pieces if not any(said in piece for said in found.restated)]
        if len(rest) == 0:
            continue
        line = "; ".join(rest)
        for opening, advice in ADVICE:
            if opening in line:
                line = f"{line}: {advice}"
                break
        found.lines.append(line)
