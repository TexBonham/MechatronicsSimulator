"""What a run would refuse, found in the design alone (DES-058): `design_problems(design, registry)`.

Every line names the instance or the field, says what is missing and what to add, in the words of the design file. The
check needs no compiled core, no CMake and no firmware build. An open value is never a problem: a case closes it. What
the core's signal layer asks of a built-in (one source per input) stands here as data (`PORTS`), since the core may not
be built; `tests/unit/test_preflight.py` compares it with the core's own components."""

from __future__ import annotations

import json
import re
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

from mechsim.builder.application import application_problems, design_channels_header
from mechsim.builder.build import build
from mechsim.builder.physics import Collector
from mechsim.builder.result import BuildError
from mechsim.builder.wiring import build_wiring
from mechsim.design.chip import shipped_chips
from mechsim.design.schema import (
    ComponentInstance,
    Design,
    DesignError,
    OpenValue,
    design_materials,
    iter_open_values,
    open_name,
)
from mechsim.library.plugin import SIGNAL_CATEGORIES
from mechsim.library.registry import Registry
from mechsim.library.schema import CatalogPart, ComponentType, DataRegister, QuantityParameter
from mechsim.materials.schema import MaterialError
from mechsim.physics.neutral import DRIVEN_JOINT_TYPES
from mechsim.units import dimensions_equal

ROOT = Path(__file__).resolve().parents[2]

MOTOR = "stepper_behavioral"
DRIVER = "step_dir_driver"
BRAKE = "brake"
LINK = "uart_link"
IMU = "serial_imu"
LOAD_CELL = "load_cell"
AMPLIFIER = "load_cell_amplifier"
ENCODER = "incremental_encoder"
POWER_KINDS = ("power", "ground")


@dataclass(frozen=True)
class Ports:
    """The pins of a core built-in that the signal layer resolves. Each input needs exactly one source: `inputs` from
    the firmware through a pin binding or from a wire, `rail` from the power rail that lists the instance, `runner`
    from the run itself (never wired, never bound). `outputs` are the pins a wire or a binding may read."""

    inputs: tuple[str, ...] = ()
    outputs: tuple[str, ...] = ()
    rail: str | None = None
    runner: tuple[str, ...] = ()


PORTS: dict[str, Ports] = {
    MOTOR: Ports(),
    DRIVER: Ports(inputs=("step", "dir", "enable"), rail="vmot"),
    BRAKE: Ports(inputs=("release",), rail="vcc"),
    "watchdog": Ports(inputs=("heartbeat",), outputs=("tripped",)),
    "estop_relay": Ports(outputs=("status",), runner=("estop_loop", "reset")),
    AMPLIFIER: Ports(inputs=("signal_in",), outputs=("out",)),
    LOAD_CELL: Ports(outputs=("signal",)),
    "limit_switch": Ports(outputs=("out",)),
    ENCODER: Ports(outputs=("channel_a", "channel_b")),
    IMU: Ports(),
    "power_supply": Ports(),
    LINK: Ports(inputs=("uart_tx",), outputs=("uart_rx",)),
}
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
    "watchdog": "watchdog",
    "estop_relay": "e-stop relay",
    AMPLIFIER: "amplifier",
    LOAD_CELL: "load cell",
    "limit_switch": "limit switch",
    ENCODER: "encoder",
    IMU: "IMU",
    "power_supply": "supply",
    LINK: "operator link",
    "belt_pulley": "belt",
    "lead_screw": "lead screw",
    "gear_pair": "gear",
}
BIND_MODES: dict[str, str] = {"step": "pulse_output", "uart_tx": "uart_tx", "uart_rx": "uart_rx"}
# The native frame channel's words and selections (ADR 0018), as `mechsim/testing/core_wiring.py` refuses others.
FRAME_BITS = 24
FRAME_PULSES = (25, 26, 27)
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
    """A transmission instance: the joints its mounts reach, and whether its shaft's, or any mount's, is an open
    value."""

    name: str
    built_in: str | None
    shaft: str | None
    driven: str | None
    shaft_mounts: tuple[str, ...]
    other_mounts: tuple[str, ...]
    open_shaft: bool
    open: bool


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

    def of(self, built_in: str) -> list[ComponentInstance]:
        return [component for component in self.design.components if self.built_in(component.name) == built_in]

    def label(self, name: str) -> str:
        """The instance as a reader knows it: `motor 'x'`, by its type's built-in, else by its category."""
        word = WORDS.get(self.built_in(name) or "", self.category(name))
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
        unset = False
        for binding in component.mechanical:
            open_shaft = open_shaft or _is_open(binding.joint)
            unset = unset or open_shaft or _is_open(binding.body)
            if mounts.get(binding.mount) == "shaft" and isinstance(binding.joint, str):
                shaft = binding.joint
            elif isinstance(binding.body, str):
                driven = self.child_joints.get(binding.body, driven)
        return _Drive(
            component.name,
            self.built_in(component.name),
            shaft,
            driven,
            tuple(name for name, kind in mounts.items() if kind == "shaft"),
            tuple(name for name, kind in mounts.items() if kind != "shaft"),
            open_shaft,
            unset,
        )


def design_problems(design: Design, registry: Registry, root: Path | None = None) -> list[str]:
    """Every reason, at once, for which a run of `design` as written is refused whatever the case (DES-058); empty for
    a design that starts. `registry` is the run's catalog; `root` is the folder `firmware.path` is relative to, the
    repository's by default, as the run reads it.

    A design whose bodies are flexible is built with rigid members here: solving a member needs the compiled core, so a
    member that cannot be solved is found by the run alone (BLD-019)."""
    found = _Found()
    view = _View(design, registry)
    _check_firmware(view, found, root or ROOT)
    _check_rails(view, found)
    _check_transmissions(view, found)
    _check_motors(view, found)
    _check_brakes(view, found)
    _check_sensors(view, found)
    _check_links(view, found)
    _check_signals(view, found)
    _check_inputs(view, found)
    _check_builder(view, found)
    return found.lines


# ===== Firmware =========================================================


def app_target(design: Design) -> str:
    """The firmware application a design runs (DES-040)."""
    return f"mechsim_fw_{design.name}"


def _check_firmware(view: _View, found: _Found, root: Path) -> None:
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
    if isinstance(rate, float) and not rate.is_integer():
        found.add(f"firmware.tick_rate: {rate!r} Hz is not a whole number of hertz: give one, such as '1 kHz'")
    if len(firmware.state_codes) == 0:
        found.add(
            "firmware.state_codes: missing, and a run names the state the firmware reports at power on: add "
            "'state_codes' with a name for each state_code value the firmware sets, such as '\"1\": ready'"
        )
    if firmware.application is not None:
        try:
            header = design_channels_header(view.design, view.registry)
        except BuildError:
            header = None  # What the builder refuses is said below, and makes no header to compare.
        found.lines.extend(application_problems(view.design, header))
    tree = root / str(firmware.path)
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
    if firmware.application is not None:
        return
    if (tree / "CMakeLists.txt").is_file() and not builds_application(tree, app_target(view.design)):
        name = view.design.name
        found.add(
            f"firmware: '{firmware.path}/CMakeLists.txt' builds no application for design '{name}': add 'application' "
            "to 'firmware', naming the folder beside the design file that holds its C files, or give the design the "
            "name of an application it builds"
        )


# A quoted or bracket argument, an escaped character: none of them opens a comment. Then a block or a line comment.
_COMMENT = re.compile(r'\\.|"(?:\\.|[^"\\])*"|\[(=*)\[.*?\]\1\]|#\[(=*)\[.*?\]\2\]|#[^\n]*', re.DOTALL)
_DEFINITION = re.compile(
    r"\b(function|macro)\s*\(\s*([\w.-]+)([^)]*)\)(.*?)\bend\1\s*\([^)]*\)", re.DOTALL | re.IGNORECASE
)
_READ_ON = re.compile(r"\b(include|add_subdirectory)\s*\(\s*(\"[^\"]*\"|[^\s)]+)", re.IGNORECASE)
_SET = re.compile(r"\bset\s*\(\s*(\w+)\s+(\"[^\"]*\"|[^\s)]+)", re.IGNORECASE)
_CONDITION = re.compile(r"\b(?:if|elseif|while)\s*\((?:[^()]|\([^()]*\))*\)", re.IGNORECASE)
# The settings by which CMake reads a file or a folder of modules that no CMakeLists.txt names, and those the run gives
# itself (`mechsim/testing/core_wiring.py`), whatever their default and the presets say.
_READS_BY_ITSELF = re.compile(r"CMAKE_PROJECT_\w*INCLUDE\w*|CMAKE_MODULE_PATH")
_TESTS = "MECHSIM_FW_BUILD_TESTS"
_RUN_SETTINGS = ("MECHSIM_APP_TICK_HZ", _TESTS)
_TESTS_OPTION = re.compile(rf"\boption\s*\(\s*{_TESTS}\b", re.IGNORECASE)
_BRANCH = re.compile(r"\b(if|elseif|else|endif)\s*\(([^()]*)", re.IGNORECASE)
_VARIABLE = re.compile(r"\$\{(\w+)\}")
# The commands that make a target of their first argument; a tree's own functions that call one join them.
_MAKES_TARGET = ("add_library", "add_executable", "add_custom_target", "mechsim_fw_add_app")
# Modules CMake or Catch2 ships, none of which adds an application. Any other `include(<name>)`, and any
# `find_package`, may run a file of the user's own.
_KNOWN_MODULES = frozenset(
    {
        "Catch",
        "CheckCCompilerFlag",
        "CheckCSourceCompiles",
        "CheckCXXCompilerFlag",
        "CheckIPOSupported",
        "CheckIncludeFile",
        "CheckLinkerFlag",
        "CheckSymbolExists",
        "CMakeDependentOption",
        "CMakePackageConfigHelpers",
        "CMakeParseArguments",
        "CMakePrintHelpers",
        "CPack",
        "CTest",
        "ExternalProject",
        "FetchContent",
        "GNUInstallDirs",
        "GenerateExportHeader",
    }
)


@dataclass(frozen=True)
class _Definition:
    """A function or macro a CMake text defines."""

    name: str
    parameters: tuple[str, ...]
    body: str


def _cmake_text(path: Path) -> str:
    """A CMake file without its comments."""

    def keep(match: re.Match[str]) -> str:
        if match.group(0).startswith("#"):
            return " "
        return match.group(0)

    return _COMMENT.sub(keep, path.read_text(encoding="utf-8", errors="replace"))


def builds_application(tree: Path, target: str) -> bool:
    """Whether the firmware tree builds `target`, read from its CMakeLists.txt and the files that one includes, nothing
    configured. True as well when the reading cannot tell, since a design that runs is never refused: a target named
    from a variable, but for a function that names it after its own first argument, as the shipped `mechsim_fw_add_app`
    does; a file or folder read by a path it cannot resolve or where it finds none, or a module that is not CMake's own;
    code CMake writes itself (`cmake_language`); a module folder or a package of the tree's own; presets it cannot read
    or that have CMake read a file by itself. A name found only in a comment does not count; a condition around the
    call is not evaluated, but what the tree reads for its tests alone is left unread: the run builds without them."""
    named = re.compile(rf"(?<!\w){re.escape(target)}(?:_native)?(?!\w)")
    presets = _preset_values(tree)
    if presets is None or any(_READS_BY_ITSELF.fullmatch(name) for name in presets):
        return True
    variables: dict[str, str | None] = {}
    settings: dict[str, list[str]] = {}
    queue = [(tree / "CMakeLists.txt", tree)]
    read: dict[Path, str] = {}
    while len(queue) > 0:
        path, folder = queue.pop(0)
        if path.resolve() in read or not path.is_file():
            continue
        text = _cmake_text(path)
        read[path.resolve()] = text
        if named.search(text) is not None:
            return True
        unread = _behind_tests(text)
        lowered = text.lower()
        own = path.resolve().is_relative_to(tree.resolve())
        if "cmake_language" in lowered or (own and ("cmake_module_path" in lowered or "find_package" in lowered)):
            return True
        for match in _SET.finditer(text):
            value = match.group(2).strip('"')
            if variables.setdefault(match.group(1), value) != value:
                variables[match.group(1)] = None
        for name in variables:
            changed, cached = _changes(text, name)
            if changed or cached is not None:
                variables[name] = None
            if changed or name in _RUN_SETTINGS:
                settings[name] = []
            elif cached is not None:
                values = {cached, *presets.get(name, ())} - {""}
                settings.setdefault(name, sorted(values))
        known = {
            **variables,
            "CMAKE_CURRENT_SOURCE_DIR": str(folder),
            "CMAKE_CURRENT_LIST_DIR": str(path.parent),
            "CMAKE_SOURCE_DIR": str(tree),
            "PROJECT_SOURCE_DIR": str(tree),
        }
        for match in _READ_ON.finditer(text):
            if any(start < match.start() < end for start, end in unread):
                continue
            for named_path in _paths(match.group(2).strip('"'), known, settings):
                if named_path is None:
                    return True
                found = (folder / named_path, folder)
                if match.group(1).lower() == "add_subdirectory":
                    found = (folder / named_path / "CMakeLists.txt", folder / named_path)
                elif "/" not in named_path and "." not in named_path:
                    if named_path not in _KNOWN_MODULES:
                        return True
                    continue
                if not found[0].is_file():
                    return True
                queue.append(found)
    texts = list(read.values())
    if any(len(_behind_tests(text)) > 0 for text in texts) and any(_sets_tests(text) for text in texts):
        return True
    return _names_from_variables(texts, target)


def _sets_tests(text: str) -> bool:
    """Whether `text` names the tests' setting in any other way than as an `option` or in a condition: that could turn
    it on, whatever the run gives."""
    return _TESTS in _TESTS_OPTION.sub(" ", _CONDITION.sub(" ", text))


def _behind_tests(text: str) -> list[tuple[int, int]]:
    """Where `text` holds a block `if(MECHSIM_FW_BUILD_TESTS)` without an `else`: every run configures the tree without
    its tests, so what is read on from there is never built."""
    blocks: list[tuple[int, int]] = []
    opened: list[tuple[int, bool]] = []
    for match in _BRANCH.finditer(text):
        word = match.group(1).lower()
        if word == "if":
            opened.append((match.end(), match.group(2).strip() == _TESTS))
        elif len(opened) == 0:
            return []
        elif word == "endif":
            start, plain = opened.pop()
            if plain:
                blocks.append((start, match.start()))
        else:
            opened[-1] = (opened[-1][0], False)
    return blocks


def _changes(text: str, name: str) -> tuple[bool, str | None]:
    """Whether `text` names the variable in another way than by one `set` and in conditions (`string(APPEND`,
    `foreach(`, `cmake_path(`, a `set` of several values), so that it may hold something else, and its default when
    that `set` makes it a setting of the build (`CACHE`)."""
    alone = rf"\bset\s*\(\s*{re.escape(name)}\s+(\"[^\"]*\"|[^\s)]+)\s*(\)|CACHE\b)"
    sets = list(re.finditer(alone, text, re.IGNORECASE))
    named = re.findall(rf"(?<![\w{{]){re.escape(name)}(?!\w)", _CONDITION.sub(" ", text))
    cached = [match.group(1).strip('"') for match in sets if match.group(2) != ")"]
    if len(named) > len(sets) or len(set(cached)) > 1:
        return True, None
    return False, next(iter(cached), None)


def _preset_values(tree: Path) -> dict[str, set[str]] | None:
    """What the tree's `CMakePresets.json` gives each setting of the build, none without that file; None when the file
    is not as CMake reads it, or keeps presets in another one."""
    path = tree / "CMakePresets.json"
    if not path.is_file():
        return {}
    try:
        held = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(held, dict) or "include" in held:
        return None
    presets = held.get("configurePresets", [])
    if not isinstance(presets, list) or not all(isinstance(preset, dict) for preset in presets):
        return None
    values: dict[str, set[str]] = {}
    for preset in presets:
        given = preset.get("cacheVariables", {})
        if not isinstance(given, dict):
            return None
        for name, value in given.items():
            if isinstance(value, dict):
                value = value.get("value")
            if isinstance(value, bool):
                value = str(value).upper()
            if value is None:
                continue
            if not isinstance(value, str):
                return None
            values.setdefault(name, set()).add(value)
    return values


def _paths(text: str, variables: Mapping[str, str | None], settings: Mapping[str, Sequence[str]]) -> list[str | None]:
    """Each path `text` may be, by the values its settings of the build may have; None for one that is not known."""
    for name in _VARIABLE.findall(text):
        if variables.get(name) is None and len(settings.get(name, ())) > 0:
            return [
                path
                for value in settings[name]
                for path in _paths(text.replace(f"${{{name}}}", value), variables, settings)
            ]
    return [_expanded(text, variables)]


def _names_from_variables(texts: Sequence[str], target: str) -> bool:
    """Whether a target anywhere in the texts is named from a variable in a way that may make `target`, which stands
    nowhere in them as written. A function is understood when each target it makes is its first argument, alone or with
    an ending `target` does not have (`<name>_native` is known, DES-040): its calls then show the names it makes."""
    definitions = [
        _Definition(match.group(2).lower(), tuple(match.group(3).split()), match.group(4))
        for text in texts
        for match in _DEFINITION.finditer(text)
    ]
    makers = set(_MAKES_TARGET)
    while True:
        more = {item.name for item in definitions if len(_made(item.body, makers)) > 0} - makers
        if len(more) == 0:
            break
        makers |= more
    for item in definitions:
        if item.name in makers and not _understood(item, makers, target):
            return True
    outside = [_DEFINITION.sub(" ", text) for text in texts]
    return any("$" in name for text in outside for name in _made(text, makers))


def _made(text: str, makers: Iterable[str]) -> list[str]:
    """The first argument of each call that makes a target, as written; empty for a call without one."""
    call = rf"(?<![\w${{])(?:{'|'.join(sorted(map(re.escape, makers)))})\s*\(\s*(\"[^\"]*\"|[^\s()]*)"
    return [match.group(1).strip('"') for match in re.finditer(call, text, re.IGNORECASE)]


def _understood(item: _Definition, makers: Iterable[str], target: str) -> bool:
    if re.search(r"\b(function|macro)\s*\(", item.body, re.IGNORECASE) is not None:
        return False
    for name in _made(item.body, makers):
        if name != "" and "$" not in name:
            continue
        if len(item.parameters) == 0:
            return False
        first = item.parameters[0]
        ending = name.removeprefix(f"${{{first}}}")
        if ending == name or "$" in ending:
            return False
        if ending not in ("", "_native") and any(built.endswith(ending) for built in (target, f"{target}_native")):
            return False
        if re.search(rf"(?<![\w{{]){re.escape(first)}(?![\w}}])", item.body) is not None:
            return False
    return True


def _expanded(text: str, variables: Mapping[str, str | None]) -> str | None:
    """`text` with its variables replaced, or None when one has no single value the reading knows."""
    for _ in range(8):
        names = _VARIABLE.findall(text)
        if len(names) == 0:
            break
        for name in names:
            value = variables.get(name)
            if value is None:
                return None
            text = text.replace(f"${{{name}}}", value)
    if "$" in text:
        return None
    return text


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
    table, _ = build_wiring(design, view.registry, shipped_chips(), Collector())
    for rail, wired in zip(design.power.rails, table.rails, strict=True):
        if wired.derived is None or not isinstance(rail.supply, str):
            continue
        label = f"rail '{rail.name}'"
        gates = [gate for gate in rail.gated_by if isinstance(gate, str)]
        chain = list(wired.gates)
        if len(gates) == len(rail.gated_by) and gates != chain:
            found.add(
                f"{label}: its wires pass through {_listed(chain)}, its 'gated_by' says {_listed(gates)}: write "
                f"'gated_by: [{', '.join(chain)}]', or wire the power through the gates in the order it names",
                f"{label}: the wiring gates it",
            )
        source = _outlet(view, [rail.supply, *chain][-1])
        reached.update(wired.derived)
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
    for name in powered:
        pin = _power_pin(view, name)
        named = [rail.name for rail in design.power.rails if name in rail.consumers]
        unset = any(not isinstance(rail.supply, str) for rail in design.power.rails)
        if len(named) == 0 and name not in reached and not unset:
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
    ports = PORTS.get(view.built_in(name) or "")
    if ports is None:
        return None
    return ports.rail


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
        if drive.open:
            continue
        label = view.label(drive.name)
        builder = f"transmission '{drive.name}'"
        if drive.shaft is None:
            found.add(
                f"{label}: no shaft turns it: add 'mount: {_first(drive.shaft_mounts)}' with 'joint: <the motor's "
                "shaft joint>' under its 'mechanical'",
                f"{builder}: needs a shaft joint",
            )
        elif view.joints.get(drive.shaft) != "revolute":
            found.add(
                f"{label}: its shaft joint '{drive.shaft}' is {view.joints.get(drive.shaft)}, and a shaft turns: make "
                "that joint 'type: revolute', or name the motor's shaft joint",
                f"{builder}: shaft joint",
            )
        if drive.driven is None:
            found.add(
                f"{label}: it moves nothing: add 'mount: {_first(drive.other_mounts)}' with 'body: <the body it "
                "moves>' under its 'mechanical'",
                f"{builder}: needs a shaft joint",
            )
            continue
        expected = DRIVEN_JOINT_TYPES.get(drive.built_in or "")
        if expected is not None and view.joints[drive.driven] != expected:
            found.add(
                f"{label}: it moves joint '{drive.driven}', which is {view.joints[drive.driven]}, and a "
                f"{WORDS[drive.built_in or '']} moves a {expected} one: make that joint {expected}, or use a "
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
        if len(names) > 1:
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
    shafts = {mount.name for mount in view.kinds[motor.name].mechanical.mounts if mount.kind == "shaft"}
    for binding in motor.mechanical:
        if binding.mount in shafts:
            if isinstance(binding.joint, str):
                return binding.joint, False
            return None, _is_open(binding.joint)
    return None, False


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
        elif shaft is not None and len(view.drives_on(shaft)) == 0 and not any(d.open_shaft for d in view.drives):
            found.add(
                f"{label}: no belt, screw or gear is on its shaft joint '{shaft}', and a motor moves nothing by "
                f"itself: add a transmission whose shaft mount names joint '{shaft}' and whose other mount names the "
                "body to move (if that joint is the one to move, first give the motor a small shaft body on a "
                "revolute joint of its own)"
            )
        if not _has_curve(view.part(motor.name)):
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


def _has_curve(part: CatalogPart) -> bool:
    return part.torque_speed_curve is not None and len(part.torque_speed_curve) > 0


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
        if joint in driven:
            drive = driven[joint]
            shaft = drive.shaft or "<the motor's shaft joint>"
            found.add(
                f"{label}: it cannot hold joint '{joint}', which {view.label(drive.name)} moves: a brake grips the "
                f"motor's side, so write 'acts_on: {{joint: {shaft}}}'"
            )
        elif view.joints[joint] != "revolute":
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
        if built_in not in (ENCODER, "limit_switch") or component.senses is None:
            continue
        joint = component.senses.joint
        if not isinstance(joint, str) or joint not in view.joints:
            continue
        kind = view.joints[joint]
        if kind not in ("revolute", "prismatic"):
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
        pulses = tuple(sorted(item.pulses for item in facet.selections))
        if facet.word_bits != FRAME_BITS or not facet.signed or pulses != FRAME_PULSES:
            found.add(
                f"{view.label(frame.component)}: its part '{view.components[frame.component].part}' cannot be read "
                f"over 'frame_devices', which carries signed {FRAME_BITS}-bit words selected by 25, 26 or 27 clock "
                "pulses: choose a part that has them"
            )


def _check_imu(view: _View, imu: ComponentInstance, found: _Found) -> None:
    device = view.part(imu.name).serial_device
    outputs: set[str] = set()
    if device is not None:
        outputs = {register.output for register in device.registers if isinstance(register, DataRegister)}
    if not {"accel_x", "gyro_x"} <= outputs:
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
        ports = PORTS.get(view.built_in(name) or "")
        if ports is None:
            continue
        carried = (*ports.inputs, *ports.outputs, *ports.runner)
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
        sending, taking = PORTS.get(view.built_in(source) or ""), PORTS.get(view.built_in(target) or "")
        ends: list[tuple[str, str]] = []
        if sending is not None and out not in sending.outputs:
            ends.append((source, out))
        if taking is not None and into not in (*taking.inputs, *taking.runner):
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
        ports = PORTS.get(view.built_in(name) or "")
        if ports is None or name in extra_links:
            continue
        label = view.label(name)
        for port in ports.inputs:
            if len(sources.get(f"{name}.{port}", [])) == 0:
                found.add(f"{label}: {_unfed(view, name, port)}", f"operator link '{name}'")
        if view.built_in(name) == LINK:
            bound = {signal.pin for signal in view.components[name].signals}
            if "uart_rx" not in bound:
                found.add(
                    f"{label}: the controller does not hear it: {_bind_advice(name, 'uart_rx', 'emits')}",
                    f"operator link '{name}'",
                )
        for port in ports.runner:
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


def _check_builder(view: _View, found: _Found) -> None:
    """What the model builder refuses (BLD-025), but for what a line above already says. Nothing for a design with an
    open coordinate in a rope's end: the builder takes every other open value, and ends on that one."""
    points = [end.point for rope in view.design.ropes for end in (rope.from_end, rope.to_end)]
    if any(True for _ in iter_open_values(points, "ropes")):
        return
    try:
        build(view.design, view.registry, design_materials(view.design), rigid_members=True)
    except BuildError as error:
        failures = error.failures
    except (DesignError, MaterialError) as error:
        failures = [str(error)]
    else:
        return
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
