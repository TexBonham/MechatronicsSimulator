#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "mechsim/controller/channel_map.hpp"
#include "mechsim/controller/controller_runtime.hpp"
#include "mechsim/kernel/time.hpp"
#include "mechsim/pins/pins.hpp"

namespace mechsim::controller {

// Whether this build carries the emulated runtime (ADR 0019 decision 7: Linux only).
[[nodiscard]] bool renode_runtime_available() noexcept;

// The pinned Renode release (tools/renode.lock, ADR 0019 decision 1): `version` and `build` as the lock states them.
struct RenodeLock {
    std::string version;
    std::string build;
};

// Reads `version = "..."` and `build = "..."` from the lock file; throws ControllerConfigError naming the file and
// the missing key.
[[nodiscard]] RenodeLock read_renode_lock(const std::filesystem::path& lock_file);

// The build string a Renode binary reports for `--version` (its `build:` line); throws ControllerConfigError naming
// the path when the binary is missing, not executable, or reports no build.
[[nodiscard]] std::string renode_reported_build(const std::filesystem::path& renode_path);

// A symbol's address in an ELF32 little-endian image (the target build); std::nullopt when the image has no such
// symbol. Throws ControllerConfigError naming the file when it is not such an image.
[[nodiscard]] std::optional<std::uint64_t> elf_symbol_address(const std::filesystem::path& elf, const std::string& name);

// One board interface channel's Renode handle from the chip file (chips/README.md, Emulated mode): the peripheral's
// name in the platform (under sysbus) and the line or channel index. A counter_delta channel has two, the encoder's A
// line then its B line; a step_count channel names the axis's step line; a UART names the USART (index unused).
struct RenodePinHandle {
    PinSlot slot = PinSlot::digital_in;
    std::size_t channel = 0;
    std::string peripheral;
    std::int32_t index = 0;
};

// The address a platform description or overlay places a peripheral at on the system bus (`<name>: <type> @ sysbus
// <0x..., +0x...>` or `@ sysbus 0x...`); std::nullopt when the file names no such peripheral on sysbus. Throws
// ControllerConfigError naming the file when it cannot be read.
[[nodiscard]] std::optional<std::uint64_t> repl_peripheral_address(const std::filesystem::path& repl,
                                                                   const std::string& peripheral);

// The overlay's I2C target (ADR 0019 decision 3, route 2) and the board interface bus index the board layer serves on
// the controller it answers on (MECHSIM_H7_I2C_BUS).
struct RenodeBusTarget {
    std::string peripheral;
    std::uint8_t bus = 0;
};

// The overlay's HX711 frame source and the board interface frame channel the board layer serves on its lines
// (MECHSIM_H7_FRAME_CHANNEL).
struct RenodeFrameSource {
    std::string peripheral;
    std::size_t channel = 0;
};

struct RenodeRuntimeConfig {
    kernel::Rate control_rate;                 // RunConfig::control_rate; the period T is its inverse
    std::filesystem::path renode_path;         // controller.renode.path: the portable package's `renode` launcher
    std::string pinned_build;                  // read_renode_lock(tools/renode.lock).build
    std::filesystem::path work_dir;            // the run's working directory; the session goes to renode-controller/
    std::filesystem::path platform_description;  // chips/<part>/<platform_description>
    std::filesystem::path platform_overlay;      // chips/<part>/<platform_overlay>; empty for none
    std::vector<std::filesystem::path> peripheral_models;  // the overlay's models (chips/<part>/models/*.cs)
    std::vector<std::string> unregister_peripherals;       // platform peripherals the start-up script removes
    std::string machine_name = "mcu";
    std::optional<std::uint64_t> vector_table_offset;  // `cpu VectorTableOffset`, when the platform needs it
    // Renode's synchronisation quantum in microseconds: at most T/10 and dividing T (ADR 0019 decision 2).
    std::uint32_t quantum_us = 100;
    std::uint32_t startup_limit_periods = 100;  // periods allowed before the firmware's first application tick
    double connect_timeout_s = 60.0;            // wall clock: Renode's start, the platform, the models, the server
    double run_for_timeout_s = 10.0;            // wall clock per period
    // Wall clock: the longest wait for any one reply from Renode, run_for's included; past it the connection is
    // failed and the run ends (round 7 ruling 19). Every timeout is positive and at most an hour.
    double reply_timeout_s = 10.0;
    // Wall clock: the wait after run_for for the step and direction callbacks of the period (decision 3's barrier).
    double callback_timeout_s = 1.0;
    std::uint64_t run_seed = 0;                 // Renode's seed is derived from it (invariant 4)
    // The board layer's blocks (board interface 3.0); unset: the ELF's symbols mechsim_board_constants and
    // mechsim_board_debug.
    std::optional<std::uint64_t> constant_block_address;
    std::optional<std::uint64_t> debug_block_address;
    std::optional<double> brownout_threshold_v;  // chip's brownout_threshold; unset is a ControllerConfigError
    std::uint32_t adc_resolution_bits = 16;      // chip's adc.resolution_bits
    std::optional<double> adc_reference_v;       // chip's adc.reference_voltage; needed when an ADC channel is bound
    ChannelMap channels;                         // builder's channel table (CTL-006), direction and enable per axis
    std::vector<RenodePinHandle> pins;           // every bound channel's handle; a bound channel without one is refused
    // Route 2 (decision 3): the bus target's and frame source's addresses come from the overlay. Without a bus target,
    // a register image or a bus request in the inputs or outputs ends the run; without a frame source, a frame
    // channel's data does.
    std::optional<RenodeBusTarget> bus_target;
    std::optional<RenodeFrameSource> frame_source;
};

// The largest tick and burst-end cycle counts (timer cycles after the SysTick expiry) the board layer's debug block has
// shown since load, each with the period it was read after (run_for calls since load, from 1); zeros before the first
// read. The session directory's `worst-tick.txt` holds the same values, written at load and rewritten when one grows,
// for a caller that cannot reach the runtime (brief M4-K4d, ADR 0019 decision 2's e <= T/10); a write that fails ends
// no run: it is reported once on stderr and the file removed (brief M5-K5c).
struct RenodeWorstTick {
    std::uint32_t tick_cycles = 0;
    std::uint64_t tick_period = 0;
    std::uint32_t burst_end_cycles = 0;
    std::uint64_t burst_period = 0;
};

class RenodeSession;

// The target build of the firmware on Renode in lockstep (CTL-008, ADR 0019): one Renode child per runtime, started at
// load and terminated with the runtime on every path; each tick applies the inputs, runs Renode for one control
// period and reads the outputs and the board layer's debug block. Every emulator fault is a ControllerError carrying
// the cause and Renode's log tail (CTL-019, invariant 7); none is retried.
class RenodeControllerRuntime final : public ControllerRuntime {
public:
    explicit RenodeControllerRuntime(RenodeRuntimeConfig config);
    ~RenodeControllerRuntime() override;
    RenodeControllerRuntime(const RenodeControllerRuntime&) = delete;
    RenodeControllerRuntime& operator=(const RenodeControllerRuntime&) = delete;
    RenodeControllerRuntime(RenodeControllerRuntime&&) = delete;
    RenodeControllerRuntime& operator=(RenodeControllerRuntime&&) = delete;

    void load(const FirmwareImage& firmware) override;
    void reset(const pins::PowerRail& rail) override;
    void tick(const PinInputs& inputs, PinOutputs& outputs) override;
    void freeze(bool frozen) override;
    void brownout(double voltage) override;
    [[nodiscard]] bool held_in_reset() const noexcept override;

    [[nodiscard]] const std::filesystem::path& session_dir() const noexcept;  // <work_dir>/renode-controller/<pid>-<n>
    [[nodiscard]] std::uint16_t port() const noexcept;
    [[nodiscard]] std::int32_t renode_seed() const noexcept;
    [[nodiscard]] std::uint64_t virtual_time_us() const;     // Renode's current virtual time
    [[nodiscard]] std::int64_t renode_pid() const noexcept;    // the Renode child's process (group) id; -1 unloaded
    [[nodiscard]] std::uint64_t periods_run() const noexcept;  // run_for calls
    [[nodiscard]] std::uint32_t firmware_ticks() const noexcept;  // the debug block's tick counter as last read
    [[nodiscard]] std::uint32_t firmware_skipped_ticks() const noexcept;  // its skipped expiries as last read
    [[nodiscard]] RenodeWorstTick worst_tick() const noexcept;
    [[nodiscard]] bool armed() const noexcept;  // the first application tick since the last reset has been seen
    [[nodiscard]] bool frozen() const noexcept;
    [[nodiscard]] double supply_voltage() const noexcept;
    [[nodiscard]] std::string log_tail() const;  // Renode's log, last lines

private:
    void start_firmware();

    RenodeRuntimeConfig config_;
    double brownout_threshold_v_ = 0.0;
    std::unique_ptr<RenodeSession> session_;
    PinOutputs last_outputs_{};
    bool was_reset_ = false;
    bool fresh_ = false;  // loaded and not yet run: the first reset needs no machine reset
    bool held_ = true;
    bool frozen_ = false;
    double supply_voltage_ = 0.0;
};

}  // namespace mechsim::controller
