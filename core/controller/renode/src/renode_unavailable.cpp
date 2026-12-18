#include "mechsim/controller/renode_controller_runtime.hpp"

#include <string>

namespace mechsim::controller {

namespace {

[[noreturn]] void refuse() {
    throw ControllerConfigError(std::string("emulated mode is not built on this host (") + MECHSIM_HOST_SYSTEM +
                                "): the Renode runtime is Linux only (ADR 0019 decision 7)");
}

}  // namespace

class RenodeSession {};

bool renode_runtime_available() noexcept {
    return false;
}

RenodeLock read_renode_lock(const std::filesystem::path& /*lock_file*/) {
    refuse();
}

std::string renode_reported_build(const std::filesystem::path& /*renode_path*/) {
    refuse();
}

std::optional<std::uint64_t> elf_symbol_address(const std::filesystem::path& /*elf*/, const std::string& /*name*/) {
    refuse();
}

std::optional<std::uint64_t> repl_peripheral_address(const std::filesystem::path& /*repl*/,
                                                     const std::string& /*peripheral*/) {
    refuse();
}

// MSVC returns `this` from a constructor and reports that return unreachable after the refusal (C4702); a
// code-generation warning, so its state is set outside the definition.
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4702)
#endif
RenodeControllerRuntime::RenodeControllerRuntime(RenodeRuntimeConfig config) : config_(std::move(config)) {
    refuse();
}
#if defined(_MSC_VER)
#pragma warning(pop)
#endif

RenodeControllerRuntime::~RenodeControllerRuntime() = default;

void RenodeControllerRuntime::load(const FirmwareImage& /*firmware*/) {
    refuse();
}
void RenodeControllerRuntime::reset(const pins::PowerRail& /*rail*/) {
    refuse();
}
void RenodeControllerRuntime::tick(const PinInputs& /*inputs*/, PinOutputs& /*outputs*/) {
    refuse();
}
void RenodeControllerRuntime::freeze(bool /*frozen*/) {
    refuse();
}
void RenodeControllerRuntime::brownout(double /*voltage*/) {
    refuse();
}
bool RenodeControllerRuntime::held_in_reset() const noexcept {
    return held_;
}
// These define the Linux runtime's members for the refusing build, so they keep the interface's signatures though
// none reads the object (clang-tidy since this file builds on Linux too, brief M5-K5c).
// NOLINTBEGIN(readability-convert-member-functions-to-static)
const std::filesystem::path& RenodeControllerRuntime::session_dir() const noexcept {
    static const std::filesystem::path none;
    return none;
}
std::uint16_t RenodeControllerRuntime::port() const noexcept {
    return 0;
}
std::int32_t RenodeControllerRuntime::renode_seed() const noexcept {
    return 0;
}
std::uint64_t RenodeControllerRuntime::virtual_time_us() const {
    refuse();
}
std::int64_t RenodeControllerRuntime::renode_pid() const noexcept {
    return -1;
}
std::uint64_t RenodeControllerRuntime::periods_run() const noexcept {
    return 0;
}
std::uint32_t RenodeControllerRuntime::firmware_ticks() const noexcept {
    return 0;
}
RenodeWorstTick RenodeControllerRuntime::worst_tick() const noexcept {
    return {};
}
bool RenodeControllerRuntime::armed() const noexcept {
    return false;
}
bool RenodeControllerRuntime::frozen() const noexcept {
    return frozen_;
}
double RenodeControllerRuntime::supply_voltage() const noexcept {
    return supply_voltage_;
}
std::string RenodeControllerRuntime::log_tail() const {
    return {};
}
void RenodeControllerRuntime::start_firmware() {
    refuse();
}
// NOLINTEND(readability-convert-member-functions-to-static)

}  // namespace mechsim::controller
