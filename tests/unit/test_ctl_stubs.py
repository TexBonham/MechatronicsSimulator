"""CTL stubs, unit tier (T3); Catch2 tests replace them with the C++ code (CTL-008, CTL-016, CTL-019 and CTL-031 by
core/controller/renode/tests/test_renode_runtime.cpp, label renode), CTL-009's refusals by the wiring here, and
CTL-010's native half by the static checks here (its emulated half is that file's [CTL-010] case)."""

import io
import re
from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any, get_args

import pytest

from mechsim import _core as core
from mechsim.builder.result import BuildError
from mechsim.cli import EXIT_FAIL, EXIT_PASS, main
from mechsim.design.chip import PeripheralMode, shipped_chips
from mechsim.facade import files
from mechsim.testing import core_wiring
from mechsim.testing.core_driver import core_builder, core_services
from mechsim.testing.core_wiring import UNREFUSED_EMULATED_MODES, WiringError, emulated_refusals, target_settings
from mechsim.testing.runner import prepare, run_case
from mechsim.testing.schema import ROOT

# CTL-009's Python half: what the wiring refuses by name before a Renode child starts (ADR 0019 decision 3); the C++
# half (the pin map itself) is core/controller/renode/tests/test_renode_runtime.cpp's [CTL-009] cases.
SERVED = ("digital_input", "digital_output", "counter_input", "adc_input", "pulse_output", "uart_rx", "uart_tx")
# Each served mode's channel 0 on the H7 (chips/stm32h7/chip.yaml, emulation.channels).
FIRST_LINE = {
    "digital_input": "PF0",
    "digital_output": "PJ0",
    "counter_input": "PA15",
    "adc_input": "PC0",
    "pulse_output": "PK0",
    "uart_rx": "PA10",
    "uart_tx": "PA9",
}


def _binding(mode: str, pin: str = "PF0", signal: str = "part.signal", channel: int = 0) -> SimpleNamespace:
    return SimpleNamespace(signal=signal, pin=pin, mode=mode, channel=channel)


def _bus(index: int = 0, kind: str = "i2c", name: str = "sensor_bus") -> SimpleNamespace:
    pins = (SimpleNamespace(pin="PB8", mode="i2c_scl"), SimpleNamespace(pin="PB9", mode="i2c_sda"))
    return SimpleNamespace(name=name, kind=kind, index=index, peripheral="I2C1", pins=pins)


def _build(bindings: list[Any], buses: Sequence[Any] = (), frames: int = 0, chip: str = "stm32h7") -> Any:
    frame_devices = [
        SimpleNamespace(component=f"amp{channel}", channel=channel, clock_pin="PE2", data_pin="PE3")
        for channel in range(frames)
    ]
    return SimpleNamespace(
        chip=SimpleNamespace(name=chip, bindings=bindings),
        wiring=SimpleNamespace(buses=list(buses), frame_devices=frame_devices),
    )


def _fault(kind: str, target: str) -> Any:
    return SimpleNamespace(kind=kind, target=target)


@pytest.mark.req("CTL-009")
def test_ctl_009_served_modes_one_bus_and_one_frame_channel_are_not_refused() -> None:
    bindings = [_binding(mode, FIRST_LINE[mode], f"part.s{index}") for index, mode in enumerate(SERVED)]
    bindings += [_binding("counter_input", "PB3", "part.line_b", 1)]
    bindings += [_binding("i2c_scl", "PB8"), _binding("i2c_sda", "PB9")]
    faults = [_fault("bus_nack", "imu"), _fault("controller_freeze", "controller"), _fault("sensor_stuck", "enc")]
    assert emulated_refusals(_build(bindings, [_bus(0), _bus(0, name="same_bus")], 1), faults) == []
    assert emulated_refusals(_build([]), []) == []


@pytest.mark.req("CTL-009")
def test_ctl_009_the_binding_vocabulary_has_no_duty_cycle_or_can_mode() -> None:
    """A duty-cycle PWM or CAN binding cannot reach either runtime: the design's peripheral modes (DES-052) and the
    core's are the served ones plus the bus modes, so such a binding is refused when the design loads."""
    modes = set(get_args(PeripheralMode))
    assert modes == set(SERVED) | {"i2c_scl", "i2c_sda", "spi_sck", "spi_mosi", "spi_miso", "spi_cs"}
    assert set(core.PeripheralMode.__members__) == modes
    assert set(SERVED) | {"i2c_scl", "i2c_sda"} == UNREFUSED_EMULATED_MODES


@pytest.mark.req("CTL-009")
@pytest.mark.parametrize("mode", ["spi_sck", "spi_mosi", "spi_miso", "spi_cs"])
def test_ctl_009_an_spi_binding_is_refused_by_name(mode: str) -> None:
    problems = emulated_refusals(_build([_binding("digital_input"), _binding(mode, "PA5", "flash.sck")]), [])
    assert problems == [
        f"emulated mode: flash.sck on PA5 in mode {mode} is not served (duty-cycle PWM, CAN and SPI are refused by "
        "name, ADR 0019 decision 3)"
    ]


@pytest.mark.req("CTL-009")
def test_ctl_009_an_spi_bus_a_second_bus_and_a_second_frame_channel_are_refused() -> None:
    assert emulated_refusals(_build([], [_bus(0, "spi", "flash_bus")]), []) == [
        "emulated mode: bus 'flash_bus' is spi; the overlay serves I2C only"
    ]
    assert emulated_refusals(_build([], [_bus(1), _bus(0)]), []) == [
        "emulated mode: devices on buses [0, 1]; the overlay's I2C target serves one bus"
    ]
    assert emulated_refusals(_build([], [], 2), []) == ["emulated mode: 2 frame channels; the overlay serves one"]


@pytest.mark.req("CTL-009")
@pytest.mark.parametrize(
    ("kind", "reason"),
    [
        (
            "bus_stuck",
            "a stuck bus cannot be held for a write, since Renode's I2C controller completes a write in one call; a "
            "read can be held, FW-051",
        ),
        ("bus_corrupt", "Renode's I2C controller cannot corrupt per transaction"),
    ],
)
def test_ctl_009_bus_stuck_and_bus_corrupt_windows_are_refused_by_name(kind: str, reason: str) -> None:
    problems = emulated_refusals(_build([]), [_fault("bus_nack", "imu"), _fault(kind, "imu")])
    assert problems == [f"emulated mode: fault {kind!r} on 'imu' is refused by name (ADR 0019 decision 3: {reason})"]


@pytest.mark.req("CTL-009")
def test_ctl_009_every_refusal_is_listed_and_a_design_without_a_chip_is_refused() -> None:
    build = _build([_binding("spi_cs", "PA4", "flash.cs")], [_bus(0, "spi", "flash_bus"), _bus(2)], 3)
    problems = emulated_refusals(build, [_fault("bus_stuck", "flash_bus"), _fault("bus_corrupt", "imu")])
    assert len(problems) == 6
    assert emulated_refusals(SimpleNamespace(chip=None), []) == ["emulated mode: the design binds no chip"]


@pytest.mark.req("TST-030", "CTL-009")
def test_validate_tells_what_emulated_mode_refuses_of_a_case_and_nothing_of_it_natively(tmp_path: Path) -> None:
    """The gantry's G1 with its sensor bus stuck: a fault native mode serves, and the driver refuses in emulated mode
    before it starts the emulator, in the same words."""
    path = tmp_path / "G1.yaml"
    text = (ROOT / "test_cases" / "gantry" / "G1.yaml").read_text(encoding="utf-8")
    text = text.replace("\nbaseline: baseline.yaml\n", "\n")
    fault = "faults:\n  - {kind: %s, target: %s, start: 100 ms, duration: 100 ms}\n"
    stuck, nack = text + fault % ("bus_stuck", "sensor_i2c"), text + fault % ("bus_nack", "imu")
    for written, mode, said in ((stuck, "native", False), (nack, "emulated", False), (stuck, "emulated", True)):
        path.write_text(written.replace("controller_mode: native", f"controller_mode: {mode}"), encoding="utf-8")
        err = io.StringIO()
        code = main(["validate", str(path)], None, io.StringIO(), err)
        wanted: list[str] = []
        if said:
            build = core_builder(prepare(path).design)
            wanted = [f"{path}: {line}" for line in emulated_refusals(build, [_fault("bus_stuck", "sensor_i2c")])]
            assert len(wanted) == 1
        assert err.getvalue().splitlines() == wanted
        assert code == {False: EXIT_PASS, True: EXIT_FAIL}[said]


@pytest.mark.req("TST-030", "CTL-009")
def test_validate_of_an_emulated_case_whose_design_does_not_build_says_so_in_a_line() -> None:
    """What the preflight cannot tell (DES-058), such as a flexible member that cannot be solved."""

    def failing(*_: Any) -> Any:
        raise BuildError(["flexible member 'x' cannot be solved"])

    runner = replace(core_services(), builder=failing)
    case = ROOT / "test_cases" / "arm" / "A3.yaml"
    written = prepare(case)
    emulated = replace(written, case=written.case.model_copy(update={"controller_mode": "emulated"}))
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(files, "prepare", lambda *_, **__: emulated)
        told = files._case_errors(case, runner.designs_root, runner, True, files.DesignLines())
    assert told == [f"{case}: design 'arm' does not build: build failed: flexible member 'x' cannot be solved"]


# CTL-010's native half (ADR 0011, C3: "Native mode is polled: accumulated counts, latched levels, no interrupts.
# Interrupt semantics exist only in emulated mode."), read from the sources beside the host build's include rule
# (FW-005): the board interface offers no interrupt registration, no application source names an interrupt, and the
# native shim calls the tick from its own `tick` with no thread, signal or timer.
BOARD_HEADER = ROOT / "board_interface" / "mechsim_board.h"
APP_ROOT = ROOT / "firmware" / "app"
SHIM = ROOT / "core" / "controller" / "src" / "native_controller_runtime.cpp"
SHIM_HEADER = ROOT / "core" / "controller" / "include" / "mechsim" / "controller" / "native_controller_runtime.hpp"
ENTRY_POINTS = {"mechsim_app_init", "mechsim_app_tick", "mechsim_app_tick_hz", "mechsim_app_board_interface_version"}
COMMENTS_AND_LITERALS = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.DOTALL)
IDENTIFIER = re.compile(r"[A-Za-z_]\w*")
# A backslash ending a line, spaces or tabs after it included (GCC splices those too, with a warning).
LINE_SPLICE = re.compile(r"\\[ \t]*\r?\n")
INTERRUPT_PARTS = (
    "irq",
    "nvic",
    "systick",
    "vtor",
    "primask",
    "basepri",
    "faultmask",
    "interrupt",
    "vector",
    "handler",
)
INTERRUPT_WORDS = {"isr", "asm", "__asm", "__asm__", "__wfi", "__wfe", "cpsie", "cpsid"}
CALLED_OR_DECLARED = re.compile(r"\b([A-Za-z_]\w*)\s*\)?\s*\(")
# An object-like macro's name: `#define NAME` followed by white space or the line's end (a function-like macro's name
# touches its `(`), so `#define NAME (value)` defines a value, not a function.
OBJECT_LIKE_MACRO = re.compile(r"^[ \t]*#[ \t]*define[ \t]+[A-Za-z_]\w*(?=\s|$)", re.MULTILINE)
# A directive's keyword (`#endif`, `#if`, `#define`) is never a function, though the next line may start with `(`.
DIRECTIVE = re.compile(r"^[ \t]*#[ \t]*\w+", re.MULTILINE)
HEADER_ALLOWED = {
    "sizeof",
    "offsetof",
    "static_assert",
    "_Static_assert",
    "MECHSIM_BOARD_STATIC_ASSERT",
    "defined",
    "_Alignof",
    "alignof",
    "__attribute__",
}
FUNCTION_POINTER = re.compile(r"\(\s*\*\s*\w*\s*\)\s*\(")
SHIM_CONCURRENCY = re.compile(
    r"#\s*include\s*<(?:thread|future|condition_variable|csignal|signal\.h|pthread\.h|sys/timerfd\.h)>|"
    r"\bstd::(?:thread|jthread|async|condition_variable)\b|\bboost::thread\b|"
    r"\b(?:sigaction|signal|setitimer|timer_create|timer_settime|timerfd_create|timerfd_settime|alarm|pthread_create|"
    r"CreateThread|_beginthreadex?|SetTimer|CreateTimerQueueTimer)\s*\("
)


def _code(text: str) -> str:
    """C or C++ source with its backslash-newlines joined (translation phase 2, before comments are found), without its
    comments and string or character literals."""
    joined = LINE_SPLICE.sub("", text)
    return COMMENTS_AND_LITERALS.sub(" ", joined)


def interrupt_names(text: str) -> list[str]:
    """The identifiers in C source that name an interrupt: a vector, a handler or ISR, an IRQ or the NVIC, SysTick, an
    interrupt mask or wait, or inline assembly (which could enable one)."""
    found: list[str] = []
    for name in IDENTIFIER.findall(_code(text)):
        lower = name.lower()
        parts = set(lower.strip("_").split("_"))
        if lower in INTERRUPT_WORDS or "isr" in parts or any(part in lower for part in INTERRUPT_PARTS):
            found.append(name)
    return found


def called_or_declared(header: str) -> set[str]:
    """Every identifier in a header's code directly followed by `(`, or by `)` and then `(`: each declared, called or
    macro-defined function, a parenthesised declarator included, less a directive's keyword, an object-like macro's
    name and the allow-list: the layout checks' operators, `defined`, `__attribute__` and the header's static-assert
    macro."""
    code = DIRECTIVE.sub(" ", OBJECT_LIKE_MACRO.sub(" ", _code(header)))
    return {name for name in CALLED_OR_DECLARED.findall(code) if name not in HEADER_ALLOWED}


def interrupt_registration(header: str) -> list[str]:
    """What a board interface header offers beyond the four entry points: any other identifier used as a function, and
    any function pointer."""
    code = _code(header)
    problems = [f"declares {name}" for name in sorted(called_or_declared(header) - ENTRY_POINTS)]
    problems += [f"function pointer {match.group(0)!r}" for match in FUNCTION_POINTER.finditer(code)]
    return problems


@pytest.mark.req("CTL-010")
def test_ctl_010_the_board_interface_declares_the_entry_points_and_no_interrupt_registration() -> None:
    header = BOARD_HEADER.read_text(encoding="utf-8")
    assert called_or_declared(header) == ENTRY_POINTS
    assert interrupt_registration(header) == []


@pytest.mark.req("CTL-010")
@pytest.mark.parametrize(
    "added",
    [
        "void mechsim_board_on_tick(void (*callback)(void));",
        "typedef void mechsim_isr(void);",
        "extern void (* const mechsim_vectors[])(void);",
        "void mechsim_board_enable_irq(uint32_t number);",
        "MECHSIM_API void mechsim_board_attach(void *callback);",
        "__attribute__((weak)) void mechsim_board_attach(void *cb);",
        "void (mechsim_board_attach)(void *callback);",
        "#define MECHSIM_ON_IRQ(fn) mechsim_register(fn)",
        "void mechsim_board_attach \\\n    (void *callback);",
        "void mechsim_board_attach \\ \t\n    (void *callback);",
        "#define MECHSIM_HOOK \\\n    (mechsim_register(0))",
        "#define MECHSIM_ON_TICK(fn) \\\n    mechsim_register(fn)",
        "#if defined(MECHSIM_X)\nvoid mechsim_board_attach(void *cb);\n#endif",
    ],
)
def test_ctl_010_a_registration_added_to_the_board_interface_is_caught(added: str) -> None:
    header = BOARD_HEADER.read_text(encoding="utf-8").replace("#ifdef __cplusplus", f"{added}\n#ifdef __cplusplus", 1)
    assert interrupt_registration(header) != []


# K5b re-review note A: forms that declare no function and must not be flagged.
@pytest.mark.req("CTL-010")
@pytest.mark.parametrize(
    "added",
    [
        "#define MECHSIM_LEVEL_SPARE (2u)",
        "#define MECHSIM_LEVEL_SPARE\t(2u)",
        "#define MECHSIM_SPARE_MASK \\\n    (0xFFu)",
        "#define MECHSIM_SPARE\n",
        "#if defined(MECHSIM_BOARD_INTERFACE_VERSION)\n#endif",
        "#if defined (MECHSIM_BOARD_INTERFACE_VERSION) && !defined(MECHSIM_SPARE)\n#endif",
        '_Static_assert(_Alignof(mechsim_board_inputs) >= 1u, "aligned");',
        'static_assert(alignof(mechsim_board_outputs) >= 1u, "aligned");',
        "typedef struct __attribute__((packed)) { uint8_t spare; } mechsim_board_spare;",
    ],
)
def test_ctl_010_a_form_that_declares_no_function_is_not_flagged(added: str) -> None:
    header = BOARD_HEADER.read_text(encoding="utf-8").replace("#ifdef __cplusplus", f"{added}\n#ifdef __cplusplus", 1)
    assert called_or_declared(header) == ENTRY_POINTS
    assert interrupt_registration(header) == []


@pytest.mark.req("CTL-010")
def test_ctl_010_no_application_source_names_an_interrupt() -> None:
    sources = sorted([*APP_ROOT.rglob("*.c"), *APP_ROOT.rglob("*.h")])
    assert len(sources) >= 7
    named = {str(path.relative_to(ROOT)): interrupt_names(path.read_text(encoding="utf-8")) for path in sources}
    assert {path: names for path, names in named.items() if names} == {}


@pytest.mark.req("CTL-010")
@pytest.mark.parametrize(
    ("source", "names"),
    [
        ("void SysTick_Handler(void) { tick(); }", ["SysTick_Handler"]),
        ("NVIC_EnableIRQ(TIM2_IRQn);", ["NVIC_EnableIRQ", "TIM2_IRQn"]),
        ("__enable_irq();", ["__enable_irq"]),
        ("__disable_irq();", ["__disable_irq"]),
        ('__asm volatile("cpsie i");', ["__asm"]),
        ("__WFI();", ["__WFI"]),
        ("void tim2_isr(void);", ["tim2_isr"]),
        ("__attribute__((interrupt)) void timer(void);", ["interrupt"]),
        ("extern const uint32_t vector_table[];", ["vector_table"]),
        ("SCB->VTOR = 0u;", ["VTOR"]),
        ("__set_PRIMASK(1u);", ["__set_PRIMASK"]),
        ("/* no interrupts: SysTick_Handler is the board layer's */ uint32_t isqrt64(uint64_t value);", []),
        ('const char *line = "IRQ";', []),
    ],
)
def test_ctl_010_the_interrupt_name_check_catches_each_form(source: str, names: list[str]) -> None:
    assert interrupt_names(source) == names


@pytest.mark.req("CTL-010")
def test_ctl_010_the_native_shim_calls_the_tick_once_from_its_tick_with_no_thread_signal_or_timer() -> None:
    text = SHIM.read_text(encoding="utf-8")
    code = _code(text)
    assert code.count("application_->tick(") == 1
    start = code.index("void NativeControllerRuntime::tick(")
    end = code.index("\n}\n", start)
    assert start < code.index("application_->tick(") < end
    for path in (SHIM, SHIM_HEADER):
        assert SHIM_CONCURRENCY.findall(path.read_text(encoding="utf-8")) == [], path


@pytest.mark.req("CTL-010")
@pytest.mark.parametrize(
    "line",
    [
        "#include <thread>",
        "std::thread worker(run);",
        "sigaction(SIGALRM, &action, nullptr);",
        "setitimer(ITIMER_REAL, &t, 0);",
        "timer_create(CLOCK_MONOTONIC, &event, &timer);",
        "timer_settime(timer, 0, &spec, nullptr);",
        "const int fd = timerfd_create(CLOCK_MONOTONIC, 0);",
        "#include <condition_variable>",
        "boost::thread worker(run);",
    ],
)
def test_ctl_010_the_shim_concurrency_check_catches_each_form(line: str) -> None:
    assert SHIM_CONCURRENCY.findall(line) != []


@pytest.mark.req("CTL-023")
@pytest.mark.xfail(strict=True, reason="stub")
def test_ctl_023() -> None:
    """The runtime interface shall admit a further implementation, such as hardware in the loop, without a change to
    its callers.
    """
    raise NotImplementedError


# ===== CTL-039: an emulated binding off its pin's line ======================
# The builder counts channels per mode in binding order (`mechsim/builder/wiring.py`); the H7 board layer serves
# channel n of a mode on one fixed pin, the chip file's `emulation.channels` line map. The arm's first emulated run
# bound its heartbeat out of line and failed silently (heartbeat 0, estop latched; round 8 K5c review F2).
GANTRY_G1 = ROOT / "test_cases" / "gantry" / "G1.yaml"
ARM_A3 = ROOT / "test_cases" / "arm" / "A3.yaml"


def _arm_rebound(pins: dict[str, str]) -> Any:
    """The arm's build with the named signals bound to other pins, its binding order kept."""
    design = prepare(ARM_A3).design
    bindings = [
        binding.model_copy(update={"pin": pins[binding.signal]}) if binding.signal in pins else binding
        for binding in design.pin_bindings
    ]
    return core_builder(design.model_copy(update={"pin_bindings": bindings}))


@pytest.mark.req("CTL-039")
@pytest.mark.parametrize("case", [GANTRY_G1, ARM_A3])
def test_ctl_039_the_shipped_gantry_and_arm_designs_are_accepted(case: Path) -> None:
    build = core_builder(prepare(case).design)
    assert build.chip is not None
    assert build.chip.name == "stm32h7"
    assert len(build.chip.bindings) > 10
    assert emulated_refusals(build, []) == []


@pytest.mark.req("CTL-039")
def test_ctl_039_a_digital_output_with_a_gap_is_refused_by_name() -> None:
    """The heartbeat on PJ7 is the arm's fifth digital output, channel 4, which the board layer drives on PJ4."""
    assert emulated_refusals(_arm_rebound({"watchdog.heartbeat": "PJ7"}), []) == [
        "emulated mode: pin binding 'watchdog.heartbeat' on PJ7 is digital_output channel 4, which chip stm32h7 "
        "uses on PJ4"
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_digital_inputs_out_of_order_are_refused_by_name() -> None:
    build = _arm_rebound({"shoulder_home.out": "PF1", "elbow_home.out": "PF0"})
    assert emulated_refusals(build, []) == [
        "emulated mode: pin binding 'shoulder_home.out' on PF1 is digital_input channel 0, which chip stm32h7 "
        "uses on PF0",
        "emulated mode: pin binding 'elbow_home.out' on PF0 is digital_input channel 1, which chip stm32h7 uses on PF1",
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_an_encoder_line_b_on_the_wrong_channel_is_refused_by_name() -> None:
    """PB7 is TIM4's line B, counter channel 5; the shoulder encoder's line B is counter channel 1, TIM2's PB3."""
    assert emulated_refusals(_arm_rebound({"shoulder_encoder.channel_b": "PB7"}), []) == [
        "emulated mode: pin binding 'shoulder_encoder.channel_b' on PB7 is counter_input channel 1, which chip "
        "stm32h7 uses on PB3"
    ]


@pytest.mark.req("CTL-039")
@pytest.mark.parametrize(
    ("mode", "pin", "channel", "count"),
    [
        ("digital_output", "PJ15", 16, 16),
        ("adc_input", "PC3", 4, 4),
        ("pulse_output", "PK7", 8, 8),
        ("counter_input", "PH11", 8, 8),
        ("uart_tx", "PA9", 1, 1),
        ("uart_rx", "PA10", 1, 1),
        ("digital_input", "PF15", 16, 16),
    ],
)
def test_ctl_039_a_channel_past_the_line_map_is_refused_by_name(mode: str, pin: str, channel: int, count: int) -> None:
    problems = emulated_refusals(_build([_binding(mode, pin, "part.extra", channel)]), [])
    assert problems == [
        f"emulated mode: pin binding 'part.extra' on {pin} is {mode} channel {channel}, which chip stm32h7 has no "
        f"pin for ({count} {mode} channels)"
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_every_served_mode_is_checked_on_its_line_and_bus_modes_are_not() -> None:
    bindings = [_binding(mode, FIRST_LINE[mode], f"part.{mode}", 1) for mode in SERVED]
    bindings += [_binding("counter_input", "PA15", "part.line_a", 0)]
    bindings += [_binding("i2c_scl", "PB8", "imu.scl", 5), _binding("i2c_sda", "PB9", "imu.sda", 5)]
    problems = emulated_refusals(_build(bindings), [])
    second = {
        "digital_input": "PF1",
        "digital_output": "PJ1",
        "counter_input": "PB3",
        "adc_input": "PC1",
        "pulse_output": "PK1",
    }
    expected = [
        f"emulated mode: pin binding 'part.{mode}' on {FIRST_LINE[mode]} is {mode} channel 1, which chip stm32h7 "
        f"uses on {second[mode]}"
        for mode in SERVED
        if mode in second
    ]
    expected += [
        f"emulated mode: pin binding 'part.{mode}' on {FIRST_LINE[mode]} is {mode} channel 1, which chip stm32h7 "
        f"has no pin for (1 {mode} channels)"
        for mode in ("uart_rx", "uart_tx")
    ]
    assert problems == expected


def _h7_emulation(monkeypatch: pytest.MonkeyPatch, **changes: Any) -> None:
    """The H7 with its emulation block's named fields replaced (None for the whole block when nothing is named)."""
    chips = dict(shipped_chips())
    block = chips["stm32h7"].emulation
    assert block is not None
    replaced = block.model_copy(update=changes) if changes else None
    chips["stm32h7"] = chips["stm32h7"].model_copy(update={"emulation": replaced})
    monkeypatch.setattr(core_wiring, "shipped_chips", lambda: chips)


@pytest.mark.req("CTL-039")
def test_ctl_039_a_frame_device_on_other_pins_is_refused_by_name() -> None:
    """The gantry's load amplifier on PJ15 and PF15, pins DES-053 accepts; the board layer clocks PE2, reads PE3."""
    design = prepare(GANTRY_G1).design
    frame = design.frame_devices[0]
    pins = frame.pins.model_copy(update={"clock": "PJ15", "data": "PF15"})
    moved = design.model_copy(update={"frame_devices": [frame.model_copy(update={"pins": pins})]})
    assert emulated_refusals(core_builder(moved), []) == [
        "emulated mode: frame device 'load_amp' has its clock on PJ15, which chip stm32h7 uses on PE2",
        "emulated mode: frame device 'load_amp' has its data on PF15, which chip stm32h7 uses on PE3",
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_a_bus_on_another_peripheral_or_pins_is_refused_by_name() -> None:
    bus = _bus()
    bus.peripheral = "I2C4"
    bus.pins = (SimpleNamespace(pin="PF14", mode="i2c_scl"), SimpleNamespace(pin="PF15", mode="i2c_sda"))
    assert emulated_refusals(_build([], [bus]), []) == [
        "emulated mode: bus 'sensor_bus' is on I2C4, where chip stm32h7 opens I2C1",
        "emulated mode: bus 'sensor_bus' has i2c_scl on PF14, which chip stm32h7 uses on PB8",
        "emulated mode: bus 'sensor_bus' has i2c_sda on PF15, which chip stm32h7 uses on PB9",
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_an_encoder_on_a_chip_without_encoder_timers_is_refused_by_name(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _h7_emulation(monkeypatch, encoders=[])
    lines = (
        ("shoulder_encoder.channel_a", "PA15"),
        ("shoulder_encoder.channel_b", "PB3"),
        ("elbow_encoder.channel_a", "PA6"),
        ("elbow_encoder.channel_b", "PA7"),
    )
    assert emulated_refusals(_arm_rebound({}), []) == [
        f"emulated mode: pin binding '{signal}' on {pin} is counter_input channel {channel}, which is in no encoder "
        "timer of chip stm32h7: it would never count"
        for channel, (signal, pin) in enumerate(lines)
    ]


@pytest.mark.req("CTL-039")
@pytest.mark.parametrize(("pin", "channel", "other", "other_pin"), [("PA15", 0, 1, "PB3"), ("PB3", 1, 0, "PA15")])
def test_ctl_039_an_encoder_timer_with_one_line_bound_is_refused_by_name(
    pin: str, channel: int, other: int, other_pin: str
) -> None:
    assert emulated_refusals(_build([_binding("counter_input", pin, "enc.line", channel)]), []) == [
        f"emulated mode: pin binding 'enc.line' on {pin} is counter_input channel {channel}, whose encoder timer's "
        f"other line, channel {other} on {other_pin} of chip stm32h7, is not bound: it would never count"
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_encoder_lines_bound_in_the_other_order_on_their_pins_are_accepted() -> None:
    lines = [
        _binding("counter_input", "PA15", "enc.channel_b", 0),
        _binding("counter_input", "PB3", "enc.channel_a", 1),
    ]
    assert emulated_refusals(_build(lines), []) == []


@pytest.mark.req("CTL-039")
def test_ctl_039_a_chip_without_the_emulation_block_is_refused_for_emulated_mode() -> None:
    """The shipped placeholder chip has no block; its refusal stands beside the others, and no line is checked."""
    assert shipped_chips()["stm32_placeholder"].emulation is None
    build = _build(
        [_binding("digital_output", "PA0", "lamp.on")], [_bus(0, "spi", "flash_bus")], chip="stm32_placeholder"
    )
    assert emulated_refusals(build, []) == [
        "emulated mode: chip 'stm32_placeholder' has no emulation block (DES-052): it runs native only",
        "emulated mode: bus 'flash_bus' is spi; the overlay serves I2C only",
    ]


@pytest.mark.req("CTL-039")
def test_ctl_039_the_gantry_on_a_chip_without_the_block_is_refused_emulated_and_runs_native(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Native mode never reads the block: G1 passes native with the H7's block taken away, which emulated mode
    refuses by name, as does every emulated step that would read it."""
    _h7_emulation(monkeypatch)
    build = core_builder(prepare(GANTRY_G1).design)
    assert emulated_refusals(build, []) == [
        "emulated mode: chip 'stm32h7' has no emulation block (DES-052): it runs native only"
    ]
    with pytest.raises(WiringError, match="chip 'stm32h7' has no emulation block"):
        target_settings(build)
    result = run_case(GANTRY_G1, core_services(), None, tmp_path / "native")
    assert result.score.status == "pass", result.score
