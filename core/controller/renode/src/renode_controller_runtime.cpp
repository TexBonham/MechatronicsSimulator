#include "mechsim/controller/renode_controller_runtime.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>

#include "mechsim/signals/component_base.hpp"
#include "mechsim_board.h"
#include "callback_table.hpp"
#include "renode_api.h"
#include "step_tally.hpp"

extern char** environ;  // NOLINT(readability-redundant-declaration): POSIX declares it nowhere else portably

namespace mechsim::controller {

namespace fs = std::filesystem;

namespace {

constexpr std::size_t log_tail_lines = 40;
constexpr std::size_t debug_block_words = sizeof(mechsim_board_debug_block) / sizeof(std::uint32_t);
constexpr const char* worst_tick_file = "worst-tick.txt";
constexpr std::size_t constant_block_words = sizeof(mechsim_board_constant_block) / sizeof(std::uint32_t);
constexpr std::int64_t microseconds_per_second = 1000000;
constexpr std::uint64_t seed_mask = 0x7FFFFFFFULL;
constexpr int terminate_grace_ms = 2000;
constexpr int poll_interval_ms = 50;
constexpr double max_timeout_s = 3600.0;
constexpr double version_timeout_s = 120.0;  // wall clock for `renode --version`, a .NET start
// A 16-bit encoder timer tells a count change apart from its wrap only within half its range (FW-039).
constexpr std::int32_t encoder_delta_limit = 32767;
// The board layer starts each 16-bit encoder timer at mid-scale 0x8000 (FW-039, round 7 ruling 22) and Renode 1.17.1's
// timer ends Renode when a count leaves [0, 0xFFFF], so the net count since reset must stay in [-32768, 32767].
constexpr std::int64_t encoder_net_low = -32768;
constexpr std::int64_t encoder_net_high = 32767;
// The overlay models' register layouts (chips/<part>/models/MechsimI2CTarget.cs and MechsimHX711.cs, header comments).
constexpr std::size_t target_slots = 4;
constexpr std::uint64_t target_slot_stride = 0x200;
constexpr std::size_t target_slot_words = target_slot_stride / 4;
constexpr std::size_t target_register_word = 0x100 / 4;
constexpr std::uint64_t target_log = 0x800;
constexpr std::uint64_t target_log_entries = 0x810;
constexpr std::size_t target_log_entry_bytes = 0x20;
constexpr std::uint32_t target_log_capacity = 63;
constexpr std::uint32_t target_flag_present = 0x1;
constexpr std::uint32_t target_flag_nack = 0x2;
constexpr std::uint32_t target_flag_hold = 0x4;
constexpr std::uint8_t target_kind_read = 1;
constexpr std::uint64_t source_word = 0x00;
constexpr std::uint64_t source_ready = 0x04;
constexpr std::uint64_t source_log_count = 0x08;
constexpr std::uint64_t source_log_entries = 0x10;
constexpr std::uint32_t source_log_capacity = 60;
constexpr std::uint32_t source_word_mask = 0xFFFFFFU;
constexpr std::uint32_t source_pulse_mask = 0xFFU;
constexpr std::uint32_t frame_pulses_low = 25;
constexpr std::uint32_t frame_pulses_high = 27;
// One I2C target slot as words: the address and flags in word 0, the register file from word 0x40.
using TargetSlot = std::array<std::uint32_t, target_slot_words>;
// UART bytes received over one run: each byte is one Monitor WriteChar, about 0.85 ms of wall time (ADR 0019
// decision 3, R2's measurement).
constexpr std::size_t uart_rx_bytes_per_run = 512;
constexpr std::uint32_t adc_max_bits = 16;
constexpr double microvolts_per_millivolt = 1000.0;

void check_voltage(double voltage) {
    if (!std::isfinite(voltage) || voltage < 0.0) {
        throw std::invalid_argument("supply voltage must be finite and non-negative");
    }
}

std::string trim(const std::string& text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

std::string hex(std::uint64_t value) {
    std::ostringstream out;
    out << "0x" << std::hex << value;
    return out.str();
}

std::string read_tail(const fs::path& path, std::size_t lines) {
    std::ifstream in(path);
    if (!in) {
        return "(no Renode log at " + path.string() + ")";
    }
    std::deque<std::string> kept;
    std::string line;
    while (std::getline(in, line)) {
        kept.push_back(line);
        if (kept.size() > lines) {
            kept.pop_front();
        }
    }
    std::string text;
    for (const std::string& kept_line : kept) {
        text += kept_line;
        text += '\n';
    }
    return text;
}

// A Renode path is spliced into Monitor commands as @path, which ends at whitespace and has no escape.
void check_script_path(const fs::path& path, const std::string& what) {
    const std::string text = path.string();
    if (text.find_first_of(" \t\r\n\"'`") != std::string::npos) {
        throw ControllerConfigError("emulated mode: the " + what + " path " + text +
                                    " holds whitespace or a quote, which a Renode script cannot carry");
    }
}

void check_file(const fs::path& path, const std::string& what) {
    std::error_code error;
    if (!fs::is_regular_file(path, error)) {
        throw ControllerConfigError("emulated mode: the " + what + " " + path.string() + " is not a file");
    }
    check_script_path(path, what);
}

struct Captured {
    int exit_code = -1;
    std::string output;
    bool timed_out = false;
};

std::vector<char*> argv_of(std::vector<std::string>& args) {
    std::vector<char*> argv;
    argv.reserve(args.size() + 1);
    for (std::string& arg : args) {
        argv.push_back(arg.data());
    }
    argv.push_back(nullptr);
    return argv;
}

// Runs a program to completion with stdout and stderr captured on one pipe.
Captured run_captured(std::vector<std::string> args, double timeout_s) {
    std::array<int, 2> pipe_ends{-1, -1};
    if (pipe(pipe_ends.data()) != 0) {
        throw ControllerConfigError(std::string("emulated mode: pipe failed: ") + std::strerror(errno));
    }
    posix_spawn_file_actions_t actions{};
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, pipe_ends[1], STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions, pipe_ends[1], STDERR_FILENO);
    posix_spawn_file_actions_addclose(&actions, pipe_ends[0]);
    posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    std::vector<char*> argv = argv_of(args);
    pid_t pid = 0;
    const int spawned = posix_spawn(&pid, argv[0], &actions, nullptr, argv.data(), environ);
    posix_spawn_file_actions_destroy(&actions);
    close(pipe_ends[1]);
    Captured result;
    if (spawned != 0) {
        close(pipe_ends[0]);
        result.output = std::strerror(spawned);
        return result;
    }
    std::array<char, 4096> buffer{};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
    while (true) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        pollfd ready{pipe_ends[0], POLLIN, 0};
        if (left.count() <= 0 || poll(&ready, 1, static_cast<int>(left.count())) == 0) {
            kill(pid, SIGKILL);
            result.timed_out = true;
            break;
        }
        const ssize_t got = read(pipe_ends[0], buffer.data(), buffer.size());
        if (got <= 0) {
            break;
        }
        result.output.append(buffer.data(), static_cast<std::size_t>(got));
    }
    close(pipe_ends[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    if (WIFEXITED(status)) {
        result.exit_code = WEXITSTATUS(status);
    }
    return result;
}

std::uint16_t free_port() {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        throw ControllerConfigError(std::string("emulated mode: socket failed: ") + std::strerror(errno));
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    socklen_t length = sizeof(address);
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the sockets API takes the generic address type
    auto* generic = reinterpret_cast<sockaddr*>(&address);
    if (bind(fd, generic, length) != 0 || getsockname(fd, generic, &length) != 0) {
        close(fd);
        throw ControllerConfigError(std::string("emulated mode: no free port: ") + std::strerror(errno));
    }
    close(fd);
    return ntohs(address.sin_port);
}

// Whether a local TCP socket listens on the port, from the kernel's tables: a failed renode_connect leaves the client's
// receive thread on a closed descriptor, which later exits the process, so the runtime connects only once Renode
// listens, and never probes the server with a connection of its own (it accepts one client).
bool port_listening(std::uint16_t port) {
    std::ostringstream wanted;
    wanted << ":" << std::uppercase << std::hex;
    wanted.width(4);
    wanted.fill('0');
    wanted << port;
    const std::string local = wanted.str();
    constexpr std::size_t local_field = 1;
    constexpr std::size_t state_field = 3;
    for (const char* table : {"/proc/net/tcp", "/proc/net/tcp6"}) {
        std::ifstream in(table);
        std::string line;
        std::getline(in, line);
        while (std::getline(in, line)) {
            std::istringstream fields(line);
            std::vector<std::string> field;
            std::string item;
            while (fields >> item && field.size() <= state_field) {
                field.push_back(item);
            }
            if (field.size() <= state_field) {
                continue;
            }
            const std::string& address = field[local_field];
            const bool on_port = address.size() >= local.size() &&
                                 address.compare(address.size() - local.size(), local.size(), local) == 0;
            if (on_port && field[state_field] == "0A") {
                return true;
            }
        }
    }
    return false;
}

std::string signal_text(int status) {
    if (WIFEXITED(status)) {
        return "exited with code " + std::to_string(WEXITSTATUS(status));
    }
    if (WIFSIGNALED(status)) {
        return "killed by signal " + std::to_string(WTERMSIG(status));
    }
    return "ended";
}

// Renode as a child in its own process group, so the launcher and everything it starts end together.
class ChildProcess {
public:
    ChildProcess(const fs::path& program, std::vector<std::string> args, const fs::path& log) {
        args.insert(args.begin(), program.string());
        posix_spawn_file_actions_t actions{};
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, log.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
        posix_spawn_file_actions_adddup2(&actions, STDOUT_FILENO, STDERR_FILENO);
        // Renode must not inherit the host's descriptors: an orphaned child holding, say, a build lock's descriptor
        // keeps that lock for as long as it lives.
        posix_spawn_file_actions_addclosefrom_np(&actions, STDERR_FILENO + 1);
        posix_spawnattr_t attributes{};
        posix_spawnattr_init(&attributes);
        posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
        posix_spawnattr_setpgroup(&attributes, 0);
        std::vector<char*> argv = argv_of(args);
        const int spawned = posix_spawn(&pid_, argv[0], &actions, &attributes, argv.data(), environ);
        posix_spawn_file_actions_destroy(&actions);
        posix_spawnattr_destroy(&attributes);
        if (spawned != 0) {
            pid_ = -1;
            throw ControllerConfigError("emulated mode: cannot start Renode at " + program.string() + ": " +
                                        std::strerror(spawned));
        }
    }

    ~ChildProcess() {
        if (pid_ <= 0) {
            return;
        }
        if (reaped_) {
            // The leader is gone; anything it left in its group goes with it.
            kill(-pid_, SIGKILL);
            return;
        }
        kill(-pid_, SIGTERM);
        // A stopped Renode (a stall) acts on SIGTERM only once continued.
        kill(-pid_, SIGCONT);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(terminate_grace_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            if (poll_exit()) {
                kill(-pid_, SIGKILL);
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(poll_interval_ms));
        }
        kill(-pid_, SIGKILL);
        int status = 0;
        waitpid(pid_, &status, 0);
    }

    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;
    ChildProcess(ChildProcess&&) = delete;
    ChildProcess& operator=(ChildProcess&&) = delete;

    // Whether the child has ended; its status text is kept.
    bool poll_exit() {
        if (reaped_) {
            return true;
        }
        int status = 0;
        const pid_t done = waitpid(pid_, &status, WNOHANG);
        if (done == pid_) {
            reaped_ = true;
            exit_text_ = signal_text(status);
        }
        return reaped_;
    }

    [[nodiscard]] const std::string& exit_text() const noexcept {
        return exit_text_;
    }

    [[nodiscard]] pid_t pid() const noexcept {
        return pid_;
    }

private:
    pid_t pid_ = -1;
    bool reaped_ = false;
    std::string exit_text_;
};

std::string pin_name(PinSlot slot) {
    switch (slot) {
        case PinSlot::digital_in:
            return "digital_in";
        case PinSlot::counter_delta:
            return "counter_delta";
        case PinSlot::adc_sample:
            return "adc_sample";
        case PinSlot::uart_rx:
            return "uart_rx";
        case PinSlot::step_count:
            return "step_count";
        case PinSlot::digital_out:
            return "digital_out";
        case PinSlot::uart_tx:
            return "uart_tx";
    }
    return "unknown";
}

std::string fault_kind_name(std::uint32_t kind) {
    switch (kind) {
        case MECHSIM_BOARD_FAULT_HARD:
            return "HardFault";
        case MECHSIM_BOARD_FAULT_MEMMANAGE:
            return "MemManage";
        case MECHSIM_BOARD_FAULT_BUS:
            return "BusFault";
        case MECHSIM_BOARD_FAULT_USAGE:
            return "UsageFault";
        case MECHSIM_BOARD_FAULT_NMI:
            return "NMI";
        case MECHSIM_BOARD_FAULT_UNEXPECTED_IRQ:
            return "unexpected interrupt";
        default:
            return "fault kind " + std::to_string(kind);
    }
}

std::string flag_names(std::uint32_t flags) {
    const std::array<std::pair<std::uint32_t, const char*>, 6> names{{
        {MECHSIM_BOARD_FLAG_TICK_OVER_BOUND, "TICK_OVER_BOUND"},
        {MECHSIM_BOARD_FLAG_BURST_OVER_WINDOW, "BURST_OVER_WINDOW"},
        {MECHSIM_BOARD_FLAG_STEPS_CAPPED, "STEPS_CAPPED"},
        {MECHSIM_BOARD_FLAG_PERIPHERAL_TIMEOUT, "PERIPHERAL_TIMEOUT"},
        {MECHSIM_BOARD_FLAG_UART_OVERRUN, "UART_OVERRUN"},
        {MECHSIM_BOARD_FLAG_CONTRACT_ERROR, "CONTRACT_ERROR"},
    }};
    std::string text;
    std::uint32_t known = 0;
    for (const auto& [bit, name] : names) {
        known |= bit;
        if ((flags & bit) != 0U) {
            if (!text.empty()) {
                text += ", ";
            }
            text += name;
        }
    }
    if ((flags & ~known) != 0U) {
        if (!text.empty()) {
            text += ", ";
        }
        text += "unknown " + hex(flags & ~known);
    }
    return text;
}

// One control period T in whole microseconds, or a ControllerConfigError.
std::int64_t period_us_of(const kernel::Rate& rate) {
    const std::int64_t scaled = microseconds_per_second * rate.denominator();
    if (scaled % rate.numerator() != 0) {
        throw ControllerConfigError("emulated mode: the control period of rate " + std::to_string(rate.numerator()) +
                                    "/" + std::to_string(rate.denominator()) +
                                    " Hz is not a whole number of microseconds");
    }
    return scaled / rate.numerator();
}

std::atomic<std::uint64_t> session_counter{0};

struct AxisPulses {
    std::uint32_t count = 0;
    bool high = false;  // the direction level the callbacks signed the pulses with
};

}  // namespace

// ===== Free functions ==================================================================================================

bool renode_runtime_available() noexcept {
    return true;
}

RenodeLock read_renode_lock(const fs::path& lock_file) {
    std::ifstream in(lock_file);
    if (!in) {
        throw ControllerConfigError("emulated mode: cannot read the Renode lock file " + lock_file.string());
    }
    std::map<std::string, std::string> values;
    std::string line;
    while (std::getline(in, line)) {
        const std::string text = trim(line);
        if (text.empty() || text.front() == '#') {
            continue;
        }
        const auto equals = text.find('=');
        if (equals == std::string::npos) {
            continue;
        }
        const std::string key = trim(text.substr(0, equals));
        std::string value = trim(text.substr(equals + 1));
        if (value.size() >= 2 && value.front() == '"' && value.back() == '"') {
            value = value.substr(1, value.size() - 2);
        }
        values[key] = value;
    }
    RenodeLock lock;
    for (const auto& [key, target] : {std::pair<std::string, std::string*>{"version", &lock.version},
                                      std::pair<std::string, std::string*>{"build", &lock.build}}) {
        const auto found = values.find(key);
        if (found == values.end() || found->second.empty()) {
            throw ControllerConfigError("emulated mode: the Renode lock file " + lock_file.string() + " has no " +
                                        key);
        }
        *target = found->second;
    }
    return lock;
}

std::string renode_reported_build(const fs::path& renode_path) {
    std::error_code error;
    if (!fs::is_regular_file(renode_path, error)) {
        throw ControllerConfigError("emulated mode: no Renode binary at " + renode_path.string() +
                                    " (controller.renode.path)");
    }
    if (access(renode_path.c_str(), X_OK) != 0) {
        throw ControllerConfigError("emulated mode: the Renode binary " + renode_path.string() +
                                    " is not executable (controller.renode.path)");
    }
    const Captured captured = run_captured({renode_path.string(), "--version"}, version_timeout_s);
    if (captured.timed_out) {
        throw ControllerConfigError("emulated mode: " + renode_path.string() + " --version gave no answer within " +
                                    std::to_string(version_timeout_s) + " s of wall time (controller.renode.path)");
    }
    std::istringstream lines(captured.output);
    std::string line;
    while (std::getline(lines, line)) {
        const std::string text = trim(line);
        const std::string key = "build:";
        if (text.starts_with(key)) {
            return trim(text.substr(key.size()));
        }
    }
    throw ControllerConfigError("emulated mode: " + renode_path.string() +
                                " --version reported no build (exit code " + std::to_string(captured.exit_code) +
                                "): " + trim(captured.output));
}

std::optional<std::uint64_t> elf_symbol_address(const fs::path& elf, const std::string& name) {
    std::ifstream in(elf, std::ios::binary);
    if (!in) {
        throw ControllerConfigError("emulated mode: cannot read the firmware image " + elf.string());
    }
    const std::vector<unsigned char> data{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    const auto fail = [&elf](const std::string& why) {
        return ControllerConfigError("emulated mode: " + elf.string() + " is not an ELF32 little-endian image: " + why);
    };
    const auto u16 = [&data, &fail](std::size_t at) {
        if (at + 2 > data.size()) {
            throw fail("truncated");
        }
        return static_cast<std::uint32_t>(data[at]) | (static_cast<std::uint32_t>(data[at + 1]) << 8U);
    };
    const auto u32 = [&u16](std::size_t at) { return u16(at) | (u16(at + 2) << 16U); };
    constexpr std::array<unsigned char, 4> magic{0x7F, 'E', 'L', 'F'};
    if (data.size() < 52 || !std::equal(magic.begin(), magic.end(), data.begin())) {
        throw fail("no ELF magic");
    }
    if (data[4] != 1 || data[5] != 1) {
        throw fail("class " + std::to_string(data[4]) + ", data encoding " + std::to_string(data[5]));
    }
    constexpr std::uint32_t symtab_type = 2;
    constexpr std::size_t section_header_size = 40;
    constexpr std::size_t symbol_size = 16;
    const std::size_t section_offset = u32(0x20);
    const std::size_t section_count = u16(0x30);
    for (std::size_t section = 0; section < section_count; ++section) {
        const std::size_t header = section_offset + section * section_header_size;
        if (u32(header + 4) != symtab_type) {
            continue;
        }
        const std::size_t symbols = u32(header + 16);
        const std::size_t symbols_size = u32(header + 20);
        const std::size_t strings_header = section_offset + u32(header + 24) * section_header_size;
        const std::size_t strings = u32(strings_header + 16);
        const std::size_t strings_size = u32(strings_header + 20);
        if (strings + strings_size > data.size() || symbols + symbols_size > data.size()) {
            throw fail("a symbol table runs past the end of the file");
        }
        for (std::size_t at = symbols; at + symbol_size <= symbols + symbols_size; at += symbol_size) {
            const std::size_t name_at = strings + u32(at);
            if (name_at >= strings + strings_size) {
                continue;
            }
            std::size_t end = name_at;
            while (end < strings + strings_size && data[end] != 0) {
                ++end;
            }
            if (std::string(data.begin() + static_cast<std::ptrdiff_t>(name_at),
                            data.begin() + static_cast<std::ptrdiff_t>(end)) == name) {
                return u32(at + 4);
            }
        }
    }
    return std::nullopt;
}

std::optional<std::uint64_t> repl_peripheral_address(const fs::path& repl, const std::string& peripheral) {
    std::ifstream in(repl);
    if (!in) {
        throw ControllerConfigError("emulated mode: cannot read the platform file " + repl.string());
    }
    const std::string head = peripheral + ":";
    std::string line;
    while (std::getline(in, line)) {
        const std::string text = trim(line);
        if (!text.starts_with(head)) {
            continue;
        }
        const std::size_t at = text.find("@ sysbus", head.size());
        if (at == std::string::npos) {
            continue;
        }
        const std::size_t begin = text.find_first_not_of(" <", at + std::string("@ sysbus").size());
        if (begin == std::string::npos) {
            continue;
        }
        const std::size_t end = text.find_first_of(" ,>", begin);
        const std::string number = text.substr(begin, end - begin);
        std::uint64_t address = 0;
        std::size_t used = 0;
        try {
            address = std::stoull(number, &used, 0);
        } catch (const std::exception&) {
            used = 0;
        }
        if (used == 0 || used != number.size()) {
            std::string message = "emulated mode: ";
            message += repl.string();
            message += " places ";
            message += peripheral;
            message += " at an address that is not a number: '";
            message += number;
            message += "'";
            throw ControllerConfigError(message);
        }
        return address;
    }
    return std::nullopt;
}

// ===== Session =========================================================================================================

// One Renode child and its External Control connection; every client type stays in this file (CTL-017).
class RenodeSession {
public:
    RenodeSession(const RenodeRuntimeConfig& config, const fs::path& elf, std::uint32_t tick_hz)
        : config_(config), period_us_(period_us_of(config.control_rate)),
          reply_timeout_ms_(static_cast<std::uint32_t>(std::ceil(config.reply_timeout_s * 1000.0))) {
        session_dir_ = config.work_dir / "renode-controller" /
                       (std::to_string(getpid()) + "-" + std::to_string(session_counter.fetch_add(1)));
        fs::create_directories(session_dir_);
        log_path_ = session_dir_ / "renode.log";
        check_script_path(session_dir_, "session directory");
        write_worst();
        resolve_blocks(elf);
        resolve_overlay();
        seed_ = static_cast<std::int32_t>(signals::derive_child_seed(config.run_seed, "controller/renode") & seed_mask);
        port_ = free_port();
        write_scripts(elf);
        child_ = std::make_unique<ChildProcess>(
            config.renode_path,
            std::vector<std::string>{"--disable-gui", "--plain", "--port", "-1", "-e",
                                     "include @" + (session_dir_ / "start.resc").string()},
            log_path_);
        connect();
        check_constants(tick_hz);
        check(renode_create_time(static_cast<std::uint64_t>(period_us_), TU_MICROSECONDS, &period_), "create time");
        expected_us_ = now_us();
        bind_pins();
    }

    ~RenodeSession() = default;

    RenodeSession(const RenodeSession&) = delete;
    RenodeSession& operator=(const RenodeSession&) = delete;
    RenodeSession(RenodeSession&&) = delete;
    RenodeSession& operator=(RenodeSession&&) = delete;

    // ===== Reset ===========================================================================================================

    // Reset with the reload macro while paused (ADR 0019 decision 4): inputs re-applied, the startup rule re-armed, the
    // offset rebased if Renode's virtual time went back.
    void reset_machine() {
        const std::uint64_t before = now_us();
        check(renode_run_script(renode_, (session_dir_ / "reset.resc").c_str()), "machine reset");
        const std::uint64_t after = now_us();
        if (after < before) {
            ++rebases_;
            expected_us_ = after;
        }
        const std::array<std::uint32_t, debug_block_words> zero{};
        check(renode_sysbus_write(sysbus_, debug_address_, AW_DOUBLE_WORD, zero.data(),
                                  static_cast<std::uint32_t>(zero.size())),
              "debug block clear");
        restart();
    }

    // Forget what was applied and seen, so the next period starts as after a cold start.
    void restart() {
        applied_.clear();
        applied_adc_.clear();
        for (Encoder& encoder : encoders_) {
            encoder.quadrature = detail::Quadrature{};
            encoder.redrive = true;
            encoder.net = 0;
        }
        {
            const std::lock_guard<std::mutex> lock(tally_lock_);
            for (detail::StepTally& tally : tallies_) {
                tally.restart();
            }
        }
        armed_ = false;
        startup_periods_ = 0;
        last_tick_ = 0;
        last_skipped_ = 0;
        held_rx_.clear();
        held_counts_.fill(0);
        for (std::optional<TargetSlot>& slot : target_image_) {
            slot.reset();
        }
        source_word_.reset();
        source_ready_.reset();
        source_read_ = false;
    }

    // ===== Period ==========================================================================================================

    // One control period: inputs before run_for, outputs and the debug block after it (decision 2).
    void period(const PinInputs& inputs, PinOutputs& outputs) {
        check_alive();
        PinInputs applied = inputs;
        const std::vector<std::uint8_t> received = hold_until_armed(applied);
        apply_inputs(applied);
        apply_counts(applied);
        apply_adc(applied);
        apply_uart_rx(received);
        apply_bus_images(applied);
        apply_frame(applied);
        const auto started = std::chrono::steady_clock::now();
        check(renode_run_for(renode_, period_), "run_for");
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        ++periods_;
        expected_us_ += static_cast<std::uint64_t>(period_us_);
        check_alive();
        if (wall > config_.run_for_timeout_s) {
            fail("run_for of one period took " + std::to_string(wall) + " s of wall time, over the limit of " +
                 std::to_string(config_.run_for_timeout_s) + " s");
        }
        const std::uint64_t now = now_us();
        if (now != expected_us_) {
            fail("virtual time drift: Renode at " + std::to_string(now) + " us, expected " +
                 std::to_string(expected_us_) + " us");
        }
        std::array<std::uint32_t, debug_block_words> words{};
        check(renode_sysbus_read(sysbus_, debug_address_, AW_DOUBLE_WORD, words.data(),
                                 static_cast<std::uint32_t>(words.size())),
              "debug block read");
        mechsim_board_debug_block debug{};
        std::memcpy(&debug, words.data(), sizeof(debug));
        check_debug(debug);
        const std::array<AxisPulses, stepper_channels> pulses = await_steps(debug);
        const std::string transmitted = read_uart_tx();
        const std::vector<pins::BusLogEntry> bus_log = read_bus_log();
        const std::optional<std::uint8_t> frame_read = read_frame_log();
        outputs = PinOutputs{};
        if (!armed_) {
            return;
        }
        std::ranges::copy(bus_log, outputs.bus_log.begin());
        outputs.bus_log_count = static_cast<std::uint8_t>(bus_log.size());
        if (frame_read.has_value()) {
            outputs.frame_read.at(source_channel_) = *frame_read;
        }
        read_levels(outputs);
        publish_steps(pulses, outputs);
        if (transmitted.size() > uart_buffer_bytes) {
            fail("UART transmit: " + std::to_string(transmitted.size()) + " bytes in one period, above " +
                 std::to_string(uart_buffer_bytes));
        }
        std::memcpy(outputs.uart_tx.data(), transmitted.data(), transmitted.size());
        outputs.uart_tx_count = static_cast<std::uint16_t>(transmitted.size());
        outputs.state_code = debug.state_code;
        outputs.fault_code = debug.fault_code;
        outputs.event_count = debug.event_count;
        for (std::size_t i = 0; i < debug.event_count; ++i) {
            outputs.event_log.at(i).code = debug.event_code[i];
            outputs.event_log.at(i).arg = debug.event_arg[i];
        }
    }

    [[nodiscard]] std::uint64_t now_us() {
        renode_time_t now = 0;
        check(renode_get_current_time(renode_, &now), "current time");
        return renode_time_to_time_unit(now, TU_MICROSECONDS);
    }

    [[nodiscard]] std::string log_tail() const {
        return read_tail(log_path_, log_tail_lines);
    }

    [[nodiscard]] const fs::path& session_dir() const noexcept {
        return session_dir_;
    }
    [[nodiscard]] std::uint16_t port() const noexcept {
        return port_;
    }
    [[nodiscard]] std::int32_t seed() const noexcept {
        return seed_;
    }
    [[nodiscard]] std::uint64_t periods() const noexcept {
        return periods_;
    }
    [[nodiscard]] std::uint32_t last_tick() const noexcept {
        return last_tick_;
    }
    [[nodiscard]] std::uint32_t last_skipped() const noexcept {
        return last_skipped_;
    }
    [[nodiscard]] RenodeWorstTick worst_tick() const noexcept {
        return worst_;
    }
    [[nodiscard]] bool armed() const noexcept {
        return armed_;
    }
    [[nodiscard]] std::int64_t child_pid() const noexcept {
        return child_->pid();
    }

private:
    // ===== Start-up ========================================================================================================

    void resolve_blocks(const fs::path& elf) {
        const auto resolve = [&elf](const std::optional<std::uint64_t>& given, const std::string& symbol) {
            if (given.has_value()) {
                return *given;
            }
            const std::optional<std::uint64_t> found = elf_symbol_address(elf, symbol);
            if (!found.has_value()) {
                throw ControllerConfigError("emulated mode: the firmware image " + elf.string() + " has no symbol " +
                                            symbol + " (board interface 3.0 block)");
            }
            return *found;
        };
        constant_address_ = resolve(config_.constant_block_address, "mechsim_board_constants");
        debug_address_ = resolve(config_.debug_block_address, "mechsim_board_debug");
    }

    // The bus target's and frame source's addresses from the overlay that places them (route 2, decision 3).
    void resolve_overlay() {
        const auto locate = [this](const std::string& peripheral, const std::string& what) {
            if (config_.platform_overlay.empty()) {
                throw ControllerConfigError("emulated mode: the " + what + " '" + peripheral +
                                           "' needs the chip's platform overlay, and the run configures none");
            }
            const std::optional<std::uint64_t> found = repl_peripheral_address(config_.platform_overlay, peripheral);
            if (!found.has_value()) {
                throw ControllerConfigError("emulated mode: the overlay " + config_.platform_overlay.string() +
                                            " places no " + what + " '" + peripheral + "' on sysbus");
            }
            return *found;
        };
        if (config_.bus_target.has_value()) {
            const RenodeBusTarget& target = *config_.bus_target;
            target_base_ = locate(target.peripheral, "I2C target");
            target_bus_ = target.bus;
            has_target_ = true;
        }
        if (config_.frame_source.has_value()) {
            const RenodeFrameSource& source = *config_.frame_source;
            if (source.channel >= pins::frame_channels) {
                throw ControllerConfigError("emulated mode: frame channel " + std::to_string(source.channel) +
                                            " is beyond the " + std::to_string(pins::frame_channels) +
                                            " the board interface has");
            }
            source_base_ = locate(source.peripheral, "HX711 frame source");
            source_channel_ = source.channel;
            has_source_ = true;
        }
    }

    void write_scripts(const fs::path& elf) {
        std::ofstream start(session_dir_ / "start.resc");
        start << "emulation SetSeed " << seed_ << "\n";
        start << "mach create \"" << config_.machine_name << "\"\n";
        start << "machine LoadPlatformDescription @" << config_.platform_description.string() << "\n";
        for (const fs::path& model : config_.peripheral_models) {
            start << "include @" << model.string() << "\n";
        }
        if (!config_.platform_overlay.empty()) {
            start << "machine LoadPlatformDescription @" << config_.platform_overlay.string() << "\n";
        }
        for (const std::string& name : config_.unregister_peripherals) {
            start << "machine UnregisterFromParent " << name << "\n";
        }
        for (const RenodePinHandle& pin : config_.pins) {
            if (pin.slot == PinSlot::uart_tx) {
                uart_tx_file_ = session_dir_ / ("uart-" + pin.peripheral + ".tx");
                start << "sysbus." << pin.peripheral << " CreateFileBackend @" << uart_tx_file_.string() << " true\n";
            }
        }
        start << "macro reset\n\"\"\"\n    sysbus LoadELF @" << elf.string() << "\n";
        if (config_.vector_table_offset.has_value()) {
            start << "    cpu VectorTableOffset " << hex(*config_.vector_table_offset) << "\n";
        }
        start << "\"\"\"\nrunMacro $reset\n";
        const double quantum_s = static_cast<double>(config_.quantum_us) / static_cast<double>(microseconds_per_second);
        start << "emulation SetGlobalQuantum \"" << std::to_string(quantum_s) << "\"\n";
        start << "emulation CreateExternalControlServer \"mechsim\" " << port_ << "\n";
        start.close();
        std::ofstream reset(session_dir_ / "reset.resc");
        reset << "mach set \"" << config_.machine_name << "\"\nmachine Reset\n";
    }

    void connect() {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(config_.connect_timeout_s);
        const std::string port = std::to_string(port_);
        std::string last_error;
        while (true) {
            if (child_->poll_exit()) {
                throw ControllerConfigError("emulated mode: Renode " + child_->exit_text() + " before its server " +
                                            "accepted a connection; Renode log tail:\n" + log_tail());
            }
            if (!port_listening(port_)) {
                if (std::chrono::steady_clock::now() > deadline) {
                    throw ControllerConfigError("emulated mode: Renode's server did not listen on port " + port +
                                                " within " + std::to_string(config_.connect_timeout_s) +
                                                " s; Renode log tail:\n" + log_tail());
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(poll_interval_ms * 2));
                continue;
            }
            renode_t* renode = nullptr;
            renode_error_t* error = renode_connect_with_timeout(port.c_str(), reply_timeout_ms_, &renode);
            if (error == NO_ERROR) {
                renode_ = renode;
                break;
            }
            last_error = error->message;
            renode_free_error(error);
            if (std::chrono::steady_clock::now() > deadline) {
                std::string message = "emulated mode: no connection to Renode on port " + port + " within ";
                message += std::to_string(config_.connect_timeout_s) + " s (" + last_error + "); Renode log tail:\n";
                message += log_tail();
                throw ControllerConfigError(message);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(poll_interval_ms * 2));
        }
        renode_set_fatal_error_callback(renode_, this, &RenodeSession::on_fatal);
        configured(renode_get_machine(renode_, config_.machine_name.c_str(), &machine_), "machine");
        configured(renode_get_sysbus(machine_, &sysbus_), "system bus");
    }

    // Load checks (ADR 0019 decision 1): the board layer's constant block as built.
    void check_constants(std::uint32_t tick_hz) {
        std::array<std::uint32_t, constant_block_words> words{};
        configured(renode_sysbus_read(sysbus_, constant_address_, AW_DOUBLE_WORD, words.data(),
                                      static_cast<std::uint32_t>(words.size())),
                   "constant block read");
        mechsim_board_constant_block constants{};
        std::memcpy(&constants, words.data(), sizeof(constants));
        const auto mismatch = [this](const std::string& what, std::uint64_t found, std::uint64_t expected) {
            throw ControllerConfigError("emulated mode: the image's " + what + " is " + hex(found) + ", expected " +
                                        hex(expected) + " (constant block at " + hex(constant_address_) + ")");
        };
        if (constants.magic != MECHSIM_BOARD_CONSTANT_MAGIC) {
            mismatch("constant block magic", constants.magic, MECHSIM_BOARD_CONSTANT_MAGIC);
        }
        if (constants.layout_version != MECHSIM_BOARD_BLOCK_LAYOUT_VERSION) {
            mismatch("block layout version", constants.layout_version, MECHSIM_BOARD_BLOCK_LAYOUT_VERSION);
        }
        if (constants.board_interface_version != MECHSIM_BOARD_INTERFACE_VERSION) {
            mismatch("board interface version", constants.board_interface_version, MECHSIM_BOARD_INTERFACE_VERSION);
        }
        if (constants.tick_hz != tick_hz) {
            throw ControllerConfigError("emulated mode: the image was built for " + std::to_string(constants.tick_hz) +
                                        " Hz, the control rate is " + std::to_string(tick_hz) + " Hz");
        }
    }

    renode_gpio_t* gpio(const std::string& peripheral) {
        const auto found = gpios_.find(peripheral);
        if (found != gpios_.end()) {
            return found->second;
        }
        renode_gpio_t* handle = nullptr;
        configured(renode_get_gpio(machine_, ("sysbus." + peripheral).c_str(), &handle),
                   "GPIO peripheral " + peripheral);
        gpios_.emplace(peripheral, handle);
        return handle;
    }

    renode_adc_t* adc(const std::string& peripheral) {
        const auto found = adcs_.find(peripheral);
        if (found != adcs_.end()) {
            return found->second;
        }
        renode_adc_t* handle = nullptr;
        configured(renode_get_adc(machine_, ("sysbus." + peripheral).c_str(), &handle), "ADC peripheral " + peripheral);
        adcs_.emplace(peripheral, handle);
        return handle;
    }

    void bind_pins() {
        std::map<std::size_t, std::vector<const RenodePinHandle*>> counters;
        for (const RenodePinHandle& pin : config_.pins) {
            if (pin.slot == PinSlot::digital_in) {
                digital_in_.emplace_back(pin.channel, gpio(pin.peripheral), pin.index);
            } else if (pin.slot == PinSlot::digital_out) {
                digital_out_.emplace_back(pin.channel, gpio(pin.peripheral), pin.index);
            } else if (pin.slot == PinSlot::counter_delta) {
                counters[pin.channel].push_back(&pin);
            } else if (pin.slot == PinSlot::adc_sample) {
                adc_in_.push_back(AdcInput{pin.channel, adc(pin.peripheral), pin.index});
            } else if (pin.slot == PinSlot::uart_rx) {
                uart_rx_peripheral_ = pin.peripheral;
            } else if (pin.slot == PinSlot::step_count) {
                watch_line(pin, pin.channel, false);
                step_axes_.push_back(pin.channel);
            }
        }
        for (const auto& [channel, lines] : counters) {
            if (lines.size() != 2) {
                continue;
            }
            Encoder encoder;
            encoder.channel = channel;
            encoder.a = Line{gpio(lines.at(0)->peripheral), lines.at(0)->index};
            encoder.b = Line{gpio(lines.at(1)->peripheral), lines.at(1)->index};
            for (const auto& [other, handle] : counters) {
                if (handle.size() == 1 && handle.at(0)->peripheral == lines.at(1)->peripheral &&
                    handle.at(0)->index == lines.at(1)->index) {
                    encoder.partners.push_back(other);
                }
            }
            encoders_.push_back(encoder);
        }
        for (const std::size_t axis : step_axes_) {
            const std::optional<AxisChannels> channels = config_.channels.axis(axis);
            if (!channels.has_value()) {
                continue;
            }
            for (const RenodePinHandle& pin : config_.pins) {
                if (pin.slot == PinSlot::digital_out && pin.channel == channels->dir_channel) {
                    watch_line(pin, axis, true);
                    direction_channels_[axis] = pin.channel;
                }
            }
        }
    }

    void watch_line(const RenodePinHandle& pin, std::size_t axis, bool direction) {
        watches_.push_back(LineWatch{this, axis, direction});
        configured(renode_register_gpio_state_change_callback(gpio(pin.peripheral), pin.index, &watches_.back(),
                                                              &RenodeSession::on_line),
                   "change callback on " + pin.peripheral + " line " + std::to_string(pin.index));
    }

    // Runs on the client's handler thread, in the order Renode queued the changes.
    static void on_line(void* user, renode_gpio_event_data_t* event) {
        auto* watch = static_cast<LineWatch*>(user);
        RenodeSession& session = *watch->session;
        {
            const std::lock_guard<std::mutex> lock(session.tally_lock_);
            detail::StepTally& tally = session.tallies_.at(watch->axis);
            if (watch->direction) {
                tally.direction(event->state);
            } else {
                tally.step(event->state);
            }
        }
        session.tally_changed_.notify_all();
    }

    // ===== Pins ============================================================================================================

    void apply_inputs(const PinInputs& inputs) {
        for (const auto& [channel, handle, index] : digital_in_) {
            const bool level = inputs.digital_in.at(channel) != 0;
            const auto applied = applied_.find(channel);
            if (applied != applied_.end() && applied->second == level) {
                continue;
            }
            check(renode_set_gpio_state(handle, index, level), "digital input");
            applied_[channel] = level;
        }
    }

    // Quadrature edges in Gray-code order, one line change per count, before run_for (decision 3, FW-039).
    void apply_counts(const PinInputs& inputs) {
        for (Encoder& encoder : encoders_) {
            if (encoder.redrive) {
                check(renode_set_gpio_state(encoder.a.gpio, encoder.a.index, encoder.quadrature.a()), "encoder line A");
                check(renode_set_gpio_state(encoder.b.gpio, encoder.b.index, encoder.quadrature.b()), "encoder line B");
                encoder.redrive = false;
            }
            std::int64_t sum = inputs.counter_delta.at(encoder.channel);
            for (const std::size_t partner : encoder.partners) {
                sum += inputs.counter_delta.at(partner);
            }
            if (sum > encoder_delta_limit || sum < -encoder_delta_limit) {
                fail("counter_delta channel " + std::to_string(encoder.channel) + " with its B line's channels: " +
                     std::to_string(sum) + " counts in one tick, beyond the 16-bit encoder timer's " +
                     std::to_string(encoder_delta_limit) + " (FW-039)");
            }
            const auto delta = static_cast<std::int32_t>(sum);
            if (delta > encoder_delta_limit || delta < -encoder_delta_limit) {
                fail("counter_delta channel " + std::to_string(encoder.channel) + ": " + std::to_string(delta) +
                     " counts in one tick, beyond the 16-bit encoder timer's " + std::to_string(encoder_delta_limit) +
                     " (FW-039)");
            }
            const std::int64_t net = encoder.net + delta;
            if (net < encoder_net_low || net > encoder_net_high) {
                fail("counter_delta channel " + std::to_string(encoder.channel) + ": the net count since reset would be " +
                     std::to_string(net) + ", outside [" + std::to_string(encoder_net_low) + ", " +
                     std::to_string(encoder_net_high) +
                     "] from the encoder timer's mid-scale start: Renode 1.17.1's timer cannot wrap (FW-039, round 7 "
                     "ruling 22)");
            }
            encoder.net = net;
            const bool forward = delta > 0;
            for (std::int64_t left = std::abs(static_cast<std::int64_t>(delta)); left > 0; --left) {
                const bool toggles_a = encoder.quadrature.next_toggles_a(forward);
                encoder.quadrature.advance(forward);
                if (toggles_a) {
                    check(renode_set_gpio_state(encoder.a.gpio, encoder.a.index, encoder.quadrature.a()),
                          "encoder line A");
                } else {
                    check(renode_set_gpio_state(encoder.b.gpio, encoder.b.index, encoder.quadrature.b()),
                          "encoder line B");
                }
            }
        }
    }

    // The voltage at the code's centre, k * Vref / (2^n - 1), rounded to whole millivolts: Renode's ADC path takes
    // microvolts and keeps whole millivolts (VoltageSample / 1000 in integers), so a code lands within
    // (2^n - 1) / (2 Vref in mV) + 1/2 codes of k (CTL-035).
    void apply_adc(const PinInputs& inputs) {
        for (const AdcInput& input : adc_in_) {
            const std::uint16_t code = inputs.adc_sample.at(input.channel);
            const auto applied = applied_adc_.find(input.channel);
            if (applied != applied_adc_.end() && applied->second == code) {
                continue;
            }
            const std::uint32_t full_scale = (1U << config_.adc_resolution_bits) - 1U;
            if (code > full_scale) {
                fail("adc_sample channel " + std::to_string(input.channel) + ": code " + std::to_string(code) +
                     " above the " + std::to_string(config_.adc_resolution_bits) + "-bit full scale " +
                     std::to_string(full_scale));
            }
            const double reference_mv = config_.adc_reference_v.value_or(0.0) * microvolts_per_millivolt;
            const double millivolts = std::round(static_cast<double>(code) * reference_mv / static_cast<double>(full_scale));
            check(renode_set_adc_channel_value(input.adc, input.index,
                                               static_cast<std::uint32_t>(millivolts * microvolts_per_millivolt)),
                  "ADC input");
            applied_adc_[input.channel] = code;
        }
    }

    // Received bytes through the USART's WriteChar while paused (decision 3).
    // Before the firmware's first application tick (the startup rule) its peripherals are not set up: the USART drops
    // what arrives and the board layer's encoder start value overwrites edges. So a startup period's UART bytes and
    // counter deltas wait, and reach the firmware in the first period after its first tick, at most the startup
    // periods later than native (ADR 0019 "Latency against native"; brief M4-R2d). Returns the bytes to write now.
    std::vector<std::uint8_t> hold_until_armed(PinInputs& inputs) {
        const std::size_t count = std::min<std::size_t>(inputs.uart_rx_count, inputs.uart_rx.size());
        held_rx_.insert(held_rx_.end(), inputs.uart_rx.begin(), inputs.uart_rx.begin() + static_cast<std::ptrdiff_t>(count));
        for (std::size_t channel = 0; channel < held_counts_.size(); ++channel) {
            held_counts_.at(channel) += inputs.counter_delta.at(channel);
        }
        inputs.uart_rx_count = 0;
        inputs.counter_delta = {};
        if (!armed_) {
            return {};
        }
        for (std::size_t channel = 0; channel < held_counts_.size(); ++channel) {
            const std::int64_t held = held_counts_.at(channel);
            if (held > encoder_delta_limit || held < -encoder_delta_limit) {
                fail("counter_delta channel " + std::to_string(channel) + ": " + std::to_string(held) +
                     " counts held over the startup periods, beyond the 16-bit encoder timer's " +
                     std::to_string(encoder_delta_limit) + " in one tick (FW-039)");
            }
            inputs.counter_delta.at(channel) = static_cast<std::int32_t>(held);
        }
        held_counts_.fill(0);
        std::vector<std::uint8_t> received;
        received.swap(held_rx_);
        return received;
    }

    void apply_uart_rx(const std::vector<std::uint8_t>& received) {
        if (received.empty()) {
            return;
        }
        if (uart_rx_peripheral_.empty()) {
            fail("UART receive: " + std::to_string(received.size()) + " bytes for a USART with no Renode handle");
        }
        uart_rx_total_ += received.size();
        if (uart_rx_total_ > uart_rx_bytes_per_run) {
            fail("UART receive: " + std::to_string(uart_rx_total_) + " bytes in this run, above the emulated runtime's " +
                 std::to_string(uart_rx_bytes_per_run) + " per run (ADR 0019 decision 3)");
        }
        const fs::path script = session_dir_ / "uart-rx.resc";
        {
            std::ofstream out(script, std::ios::trunc);
            out << "mach set \"" << config_.machine_name << "\"\n";
            for (const std::uint8_t byte : received) {
                out << "sysbus." << uart_rx_peripheral_ << " WriteChar " << hex(byte) << "\n";
            }
        }
        check(renode_run_script(renode_, script.c_str()), "UART receive");
    }

    // Bytes the USART sent during the period, from its file backend.
    // ===== Buses and frames ================================================================================================

    // Route 2 (decision 3): each served device's register image and acknowledge flag into its I2C target slot before
    // run_for, only the words that changed; after a reset every slot is written whole.
    void apply_bus_images(const PinInputs& inputs) {
        const std::size_t count = inputs.bus_image_count;
        if (count > 0 && !has_target_) {
            fail("the signal layer serves " + std::to_string(count) +
                 " bus devices' register images, but the run configures no emulated I2C target");
        }
        if (!has_target_) {
            return;
        }
        if (count > target_slots) {
            fail(std::to_string(count) + " bus devices' register images, above the I2C target's " +
                 std::to_string(target_slots) + " slots");
        }
        for (std::size_t slot = 0; slot < target_slots; ++slot) {
            TargetSlot wanted{};
            if (slot < count) {
                const pins::BusImage& image = inputs.bus_image.at(slot);
                if (image.bus != target_bus_) {
                    fail("a register image for bus " + std::to_string(image.bus) + " device " +
                         std::to_string(image.device) + ": the emulated I2C target answers bus " +
                         std::to_string(target_bus_) + " only");
                }
                std::uint32_t flags = target_flag_present;
                if (image.nack != 0U) {
                    flags |= target_flag_nack;
                }
                if (image.hold != 0U) {
                    flags |= target_flag_hold;
                }
                wanted.at(0) = image.device | (flags << 8U);
                std::memcpy(&wanted.at(target_register_word), image.registers.data(), image.registers.size());
            }
            write_target_slot(slot, wanted);
        }
    }

    void write_target_slot(std::size_t slot, const TargetSlot& wanted) {
        const std::uint64_t base = target_base_ + (slot * target_slot_stride);
        std::optional<TargetSlot>& known = target_image_.at(slot);
        if (!known.has_value()) {
            check(renode_sysbus_write(sysbus_, base, AW_DOUBLE_WORD, wanted.data(),
                                      static_cast<std::uint32_t>(wanted.size())),
                  "I2C target image write");
            known = wanted;
            return;
        }
        std::size_t word = 0;
        while (word < wanted.size()) {
            if (wanted.at(word) == known->at(word)) {
                ++word;
                continue;
            }
            std::size_t end = word;
            while (end < wanted.size() && wanted.at(end) != known->at(end)) {
                ++end;
            }
            check(renode_sysbus_write(sysbus_, base + (word * 4U), AW_DOUBLE_WORD, &wanted.at(word),
                                      static_cast<std::uint32_t>(end - word)),
                  "I2C target image write");
            word = end;
        }
        known = wanted;
    }

    // The frame source's unread word and ready flag before run_for (FW-052's DOUT): the word when it changed, the
    // flag when it changed or after a read consumed the word inside Renode.
    void apply_frame(const PinInputs& inputs) {
        if (!has_source_) {
            for (std::size_t channel = 0; channel < pins::frame_channels; ++channel) {
                if (inputs.frame_ready.at(channel) != 0U) {
                    fail("frame channel " + std::to_string(channel) +
                         " has a conversion ready, but the run configures no emulated HX711 frame source");
                }
            }
            return;
        }
        const std::size_t channel = source_channel_;
        const std::uint32_t word = static_cast<std::uint32_t>(inputs.frame_word.at(channel)) & source_word_mask;
        std::uint32_t ready = 0;
        if (inputs.frame_ready.at(channel) != 0U) {
            ready = 1;
        }
        if (source_word_ != word) {
            check(renode_sysbus_write(sysbus_, source_base_ + source_word, AW_DOUBLE_WORD, &word, 1),
                  "frame source word write");
            source_word_ = word;
        }
        if (source_ready_ != ready || source_read_) {
            check(renode_sysbus_write(sysbus_, source_base_ + source_ready, AW_DOUBLE_WORD, &ready, 1),
                  "frame source ready write");
            source_ready_ = ready;
            source_read_ = false;
        }
    }

    // The I2C target's log after run_for, cleared once read: the firmware's writes and reads in order (route 2).
    std::vector<pins::BusLogEntry> read_bus_log() {
        std::vector<pins::BusLogEntry> entries;
        if (!has_target_) {
            return entries;
        }
        std::array<std::uint32_t, 2> header{};
        check(renode_sysbus_read(sysbus_, target_base_ + target_log, AW_DOUBLE_WORD, header.data(),
                                 static_cast<std::uint32_t>(header.size())),
              "I2C target log read");
        if (header[1] != 0U || header[0] > target_log_capacity) {
            fail("the I2C target's log overflowed: more than " + std::to_string(target_log_capacity) +
                 " bus accesses in one period");
        }
        if (header[0] == 0U) {
            return entries;
        }
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(header[0]) * target_log_entry_bytes);
        check(renode_sysbus_read(sysbus_, target_base_ + target_log_entries, AW_DOUBLE_WORD, bytes.data(),
                                 static_cast<std::uint32_t>(bytes.size() / 4U)),
              "I2C target log read");
        const std::uint32_t zero = 0;
        check(renode_sysbus_write(sysbus_, target_base_ + target_log, AW_DOUBLE_WORD, &zero, 1),
              "I2C target log clear");
        for (std::size_t index = 0; index < header[0]; ++index) {
            const std::uint8_t* entry = bytes.data() + (index * target_log_entry_bytes);
            pins::BusLogEntry out;
            out.bus = target_bus_;
            out.device = entry[0];
            out.reg = entry[1];
            out.count = entry[2];
            if (entry[3] > target_kind_read) {
                fail("the I2C target's log entry " + std::to_string(index) + " has kind " +
                     std::to_string(entry[3]) + ", neither a write (0) nor a read (1)");
            }
            out.read = entry[3];
            const std::size_t data = std::min<std::size_t>(out.count, pins::bus_log_data_bytes);
            std::memcpy(out.data.data(), entry + 4, data);
            entries.push_back(out);
        }
        return entries;
    }

    // The frame source's log after run_for: at most one read per period, of 25 to 27 PD_SCK pulses (FW-052), handed
    // to the signal layer as that period's frame_read code.
    std::optional<std::uint8_t> read_frame_log() {
        std::optional<std::uint8_t> code;
        if (!has_source_) {
            return code;
        }
        std::array<std::uint32_t, 2> header{};
        check(renode_sysbus_read(sysbus_, source_base_ + source_log_count, AW_DOUBLE_WORD, header.data(),
                                 static_cast<std::uint32_t>(header.size())),
              "frame source log read");
        const std::size_t channel = source_channel_;
        if (header[1] != 0U || header[0] > source_log_capacity) {
            fail("frame channel " + std::to_string(channel) + ": the HX711 frame source's log overflowed (more than " +
                 std::to_string(source_log_capacity) + " reads in one period)");
        }
        if (header[0] == 0U) {
            return code;
        }
        std::vector<std::uint32_t> words(header[0]);
        check(renode_sysbus_read(sysbus_, source_base_ + source_log_entries, AW_DOUBLE_WORD, words.data(),
                                 static_cast<std::uint32_t>(words.size())),
              "frame source log read");
        const std::uint32_t zero = 0;
        check(renode_sysbus_write(sysbus_, source_base_ + source_log_count, AW_DOUBLE_WORD, &zero, 1),
              "frame source log clear");
        source_read_ = true;
        if (words.size() > 1) {
            fail("frame channel " + std::to_string(channel) + ": " + std::to_string(words.size()) +
                 " reads in one period; the board interface carries one frame_read per tick (FW-052)");
        }
        const std::uint32_t pulses = words.front() & source_pulse_mask;
        if (pulses < frame_pulses_low || pulses > frame_pulses_high) {
            fail("frame channel " + std::to_string(channel) + ": a read of " + std::to_string(pulses) +
                 " PD_SCK pulses, not 25, 26 or 27 (FW-052)");
        }
        code = static_cast<std::uint8_t>(pulses);
        return code;
    }

    std::string read_uart_tx() {
        if (uart_tx_file_.empty()) {
            return {};
        }
        std::ifstream in(uart_tx_file_, std::ios::binary);
        if (!in) {
            return {};
        }
        in.seekg(static_cast<std::streamoff>(uart_tx_offset_));
        std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        uart_tx_offset_ += bytes.size();
        return bytes;
    }

    // The barrier (decision 3): callbacks have no ordering against run_for's return, so wait, bounded in wall time,
    // until each bound axis has counted the rising edges the debug block says the board layer emitted.
    std::array<AxisPulses, stepper_channels> await_steps(const mechsim_board_debug_block& debug) {
        std::array<AxisPulses, stepper_channels> pulses{};
        if (step_axes_.empty()) {
            return pulses;
        }
        std::unique_lock<std::mutex> lock(tally_lock_);
        const auto counted = [this, &debug] {
            return std::all_of(step_axes_.begin(), step_axes_.end(), [this, &debug](std::size_t axis) {
                return tallies_.at(axis).edges() >= debug.emitted_pulses[axis];
            });
        };
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(config_.callback_timeout_s));
        if (!tally_changed_.wait_until(lock, deadline, counted)) {
            std::string missing;
            for (const std::size_t axis : step_axes_) {
                missing += " axis " + std::to_string(axis) + ": " + std::to_string(tallies_.at(axis).edges()) + " of " +
                           std::to_string(debug.emitted_pulses[axis]) + ";";
            }
            fail("step pulse callbacks incomplete after " + std::to_string(config_.callback_timeout_s) + " s:" + missing);
        }
        for (const std::size_t axis : step_axes_) {
            detail::StepTally& tally = tallies_.at(axis);
            if (tally.edges() != debug.emitted_pulses[axis]) {
                fail("axis " + std::to_string(axis) + ": " + std::to_string(tally.edges()) +
                     " rising step edges counted, the board layer emitted " +
                     std::to_string(debug.emitted_pulses[axis]) + " in this period");
            }
            if (tally.mixed()) {
                fail("axis " + std::to_string(axis) + " stepped both ways in one period: " + std::to_string(tally.high()) +
                     " pulses with direction high, " + std::to_string(tally.low()) + " low");
            }
            pulses.at(axis) = AxisPulses{tally.edges(), tally.high() > 0U};
            tally.next_period();
        }
        return pulses;
    }

    // Pulses with the direction their callbacks signed them with, which must be the level the period ends at.
    void publish_steps(const std::array<AxisPulses, stepper_channels>& pulses, PinOutputs& outputs) const {
        for (const std::size_t axis : step_axes_) {
            const AxisPulses& axis_pulses = pulses.at(axis);
            outputs.step_count.at(axis) = axis_pulses.count;
            const auto direction = direction_channels_.find(axis);
            if (axis_pulses.count == 0 || direction == direction_channels_.end()) {
                continue;
            }
            const bool level = outputs.digital_out.at(direction->second) != 0;
            if (level != axis_pulses.high) {
                fail("axis " + std::to_string(axis) + ": pulses signed by direction level " +
                     std::to_string(static_cast<int>(axis_pulses.high)) + ", the period ends at level " +
                     std::to_string(static_cast<int>(level)));
            }
        }
    }

    // Levels at the period's end. Read, not taken from change callbacks: over the socket the client runs callbacks on
    // its own handler thread with no ordering against run_for's return.
    void read_levels(PinOutputs& outputs) {
        for (const auto& [channel, handle, index] : digital_out_) {
            bool level = false;
            check(renode_get_gpio_state(handle, index, &level), "digital output");
            outputs.digital_out.at(channel) = static_cast<std::uint8_t>(level);
        }
    }

    // ===== Debug block =====================================================================================================

    void check_debug(const mechsim_board_debug_block& debug) {
        // The reset handler writes the magic before init, so it is set after every period; a wrong block address
        // names itself here before its other words are read as a fault or flags.
        if (debug.magic != MECHSIM_BOARD_DEBUG_MAGIC) {
            fail("debug block magic " + hex(debug.magic) + " at " + hex(debug_address_) + ", expected " +
                 hex(MECHSIM_BOARD_DEBUG_MAGIC));
        }
        if (debug.fault.kind != MECHSIM_BOARD_FAULT_NONE) {
            fail("firmware " + fault_kind_name(debug.fault.kind) + ": CFSR " + hex(debug.fault.cfsr) + ", HFSR " +
                 hex(debug.fault.hfsr) + ", MMFAR " + hex(debug.fault.mmfar) + ", BFAR " + hex(debug.fault.bfar) +
                 ", stacked PC " + hex(debug.fault.stacked_pc) + ", LR " + hex(debug.fault.stacked_lr) + ", xPSR " +
                 hex(debug.fault.stacked_xpsr));
        }
        record_worst(debug);
        if (debug.board_flags != 0U) {
            fail("board flags set: " + flag_names(debug.board_flags) + " (tick " + std::to_string(debug.tick_count) +
                 ", tick cycles " + std::to_string(debug.tick_cycles) + ", burst end " +
                 std::to_string(debug.burst_end_cycles) + ")");
        }
        if (!armed_) {
            if (debug.tick_count == 0U) {
                ++startup_periods_;
                if (startup_periods_ > config_.startup_limit_periods) {
                    fail("no application tick within the startup limit of " +
                         std::to_string(config_.startup_limit_periods) + " periods");
                }
                return;
            }
            if (debug.tick_count != 1U) {
                fail("the firmware ran " + std::to_string(debug.tick_count) +
                     " application ticks in its first period after reset, expected 1");
            }
            armed_ = true;
        } else if (debug.tick_count != last_tick_ + 1U) {
            fail("the firmware's tick counter went from " + std::to_string(last_tick_) + " to " +
                 std::to_string(debug.tick_count) + " in one period, expected one tick per period");
        }
        if (debug.event_count > MECHSIM_EVENT_LOG_COUNT) {
            fail("debug block event count " + std::to_string(debug.event_count) + " above " +
                 std::to_string(MECHSIM_EVENT_LOG_COUNT));
        }
        last_tick_ = debug.tick_count;
        last_skipped_ = debug.skipped_ticks;
    }

    // Read before the board flags are judged, so a tick over the bound is the worst one the file shows.
    void record_worst(const mechsim_board_debug_block& debug) {
        bool grown = false;
        if (debug.tick_cycles > worst_.tick_cycles) {
            worst_.tick_cycles = debug.tick_cycles;
            worst_.tick_period = periods_;
            grown = true;
        }
        if (debug.burst_end_cycles > worst_.burst_end_cycles) {
            worst_.burst_end_cycles = debug.burst_end_cycles;
            worst_.burst_period = periods_;
            grown = true;
        }
        if (!grown) {
            return;
        }
        write_worst();
    }

    // Written at load (zeros) and when a value grows. The file serves callers without the runtime, so a failed write
    // ends no run: it is reported once on stderr and the file removed, never left stale (brief M5-K5c).
    void write_worst() {
        const fs::path path = session_dir_ / worst_tick_file;
        {
            std::ofstream file(path, std::ios::trunc);
            file << "tick_cycles " << worst_.tick_cycles << "\ntick_period " << worst_.tick_period
                 << "\nburst_end_cycles " << worst_.burst_end_cycles << "\nburst_period " << worst_.burst_period << "\n";
            file.close();
            if (file) {
                return;
            }
        }
        std::error_code ignored;
        fs::remove(path, ignored);
        if (!worst_write_reported_) {
            worst_write_reported_ = true;
            std::cerr << "emulated controller: cannot write " << path.string()
                      << "; the run goes on and worst_tick() keeps the values\n";
        }
    }

    // ===== Errors ==========================================================================================================

    // Runs on the client's receiver thread when the connection fails (patch 0001): every later call returns the
    // failure, and the next period names it.
    static void on_fatal(void* user, renode_error_t* error) {
        auto* session = static_cast<RenodeSession*>(user);
        const std::lock_guard<std::mutex> lock(session->connection_lock_);
        if (error->message != nullptr) {
            session->connection_failure_ = error->message;
        } else {
            session->connection_failure_ = "unknown error";
        }
    }

    void check_alive() {
        if (child_->poll_exit()) {
            fail("Renode " + child_->exit_text());
        }
        std::string lost;
        {
            const std::lock_guard<std::mutex> lock(connection_lock_);
            lost = connection_failure_;
        }
        if (!lost.empty()) {
            fail("connection to Renode lost: " + lost);
        }
    }

    [[noreturn]] void fail(const std::string& cause) const {
        throw ControllerError("emulated controller: " + cause + " (after " + std::to_string(periods_) +
                              " periods, Renode virtual time " + std::to_string(expected_us_) +
                              " us expected); Renode log tail:\n" + log_tail());
    }

    void check(renode_error_t* error, const std::string& what) {
        if (error == NO_ERROR) {
            return;
        }
        const std::string message = error->message;
        const int code = static_cast<int>(error->code);
        renode_free_error(error);
        if (child_->poll_exit()) {
            fail("Renode error in " + what + " (code " + std::to_string(code) + "): " + message + "; Renode " +
                 child_->exit_text());
        }
        fail("Renode error in " + what + " (code " + std::to_string(code) + "): " + message);
    }

    void configured(renode_error_t* error, const std::string& what) const {
        if (error == NO_ERROR) {
            return;
        }
        const std::string message = error->message;
        renode_free_error(error);
        throw ControllerConfigError("emulated mode: Renode refused the " + what + ": " + message +
                                    "; Renode log tail:\n" + log_tail());
    }

    RenodeRuntimeConfig config_;
    std::int64_t period_us_ = 0;
    std::uint32_t reply_timeout_ms_ = 0;
    fs::path session_dir_;
    fs::path log_path_;
    std::uint64_t constant_address_ = 0;
    std::uint64_t debug_address_ = 0;
    std::int32_t seed_ = 0;
    std::uint16_t port_ = 0;
    std::mutex connection_lock_;
    std::string connection_failure_;
    // Step and direction callbacks (the client's handler thread) and the barrier; kept until the connection is closed.
    struct LineWatch {
        RenodeSession* session = nullptr;
        std::size_t axis = 0;
        bool direction = false;
    };
    std::mutex tally_lock_;
    std::condition_variable tally_changed_;
    std::array<detail::StepTally, stepper_channels> tallies_{};
    std::deque<LineWatch> watches_;
    // The client's handles, freed and the connection closed before the child ends (members go in reverse order);
    // closing a failed connection returns at once (patch 0001).
    struct Handles {
        renode_t* renode = nullptr;
        renode_machine_t* machine = nullptr;
        renode_bus_context_t* sysbus = nullptr;
        std::map<std::string, renode_gpio_t*> gpios;
        std::map<std::string, renode_adc_t*> adcs;

        Handles() = default;
        Handles(const Handles&) = delete;
        Handles& operator=(const Handles&) = delete;
        Handles(Handles&&) = delete;
        Handles& operator=(Handles&&) = delete;
        ~Handles() {
            for (auto& entry : adcs) {
                std::free(entry.second);  // NOLINT(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory): malloc'd by the client
            }
            for (auto& entry : gpios) {
                std::free(entry.second);  // NOLINT(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory): malloc'd by the client
            }
            std::free(sysbus);   // NOLINT(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
            std::free(machine);  // NOLINT(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
            if (renode != nullptr) {
                renode_error_t* error = renode_disconnect(&renode);
                if (error != NO_ERROR) {
                    renode_free_error(error);
                }
            }
        }
    };

    std::unique_ptr<ChildProcess> child_;
    Handles handles_;
    renode_t*& renode_ = handles_.renode;
    renode_machine_t*& machine_ = handles_.machine;
    renode_bus_context_t*& sysbus_ = handles_.sysbus;
    std::map<std::string, renode_gpio_t*>& gpios_ = handles_.gpios;
    std::map<std::string, renode_adc_t*>& adcs_ = handles_.adcs;
    renode_time_t period_ = 0;
    std::vector<std::tuple<std::size_t, renode_gpio_t*, std::int32_t>> digital_in_;
    std::vector<std::tuple<std::size_t, renode_gpio_t*, std::int32_t>> digital_out_;
    std::map<std::size_t, bool> applied_;
    struct Line {
        renode_gpio_t* gpio = nullptr;
        std::int32_t index = 0;
    };
    struct Encoder {
        std::size_t channel = 0;
        Line a;
        Line b;
        detail::Quadrature quadrature;
        bool redrive = true;  // after a reset, drive both lines to the phase before the next edge
        std::int64_t net = 0;  // counts applied since the last reset
        // Channels bound to the B line alone (a design counting A and B edges apart): the x4 timer counts both, so
        // their counts are driven on this encoder's lines too.
        std::vector<std::size_t> partners;
    };
    struct AdcInput {
        std::size_t channel = 0;
        renode_adc_t* adc = nullptr;
        std::int32_t index = 0;
    };
    std::vector<Encoder> encoders_;
    bool has_target_ = false;
    bool has_source_ = false;
    std::uint64_t target_base_ = 0;
    std::uint64_t source_base_ = 0;
    std::uint8_t target_bus_ = 0;
    std::size_t source_channel_ = 0;
    std::array<std::optional<TargetSlot>, target_slots> target_image_{};  // unset: the slot's model state unknown
    std::optional<std::uint32_t> source_word_;
    std::optional<std::uint32_t> source_ready_;
    bool source_read_ = false;
    std::vector<AdcInput> adc_in_;
    std::map<std::size_t, std::uint16_t> applied_adc_;
    std::vector<std::size_t> step_axes_;
    std::map<std::size_t, std::size_t> direction_channels_;  // axis -> digital_out channel
    std::string uart_rx_peripheral_;
    std::size_t uart_rx_total_ = 0;
    fs::path uart_tx_file_;
    std::uint64_t uart_tx_offset_ = 0;
    std::uint64_t expected_us_ = 0;
    std::uint64_t periods_ = 0;
    std::uint64_t rebases_ = 0;
    std::uint32_t startup_periods_ = 0;
    std::uint32_t last_tick_ = 0;
    std::uint32_t last_skipped_ = 0;
    RenodeWorstTick worst_{};
    bool worst_write_reported_ = false;
    bool armed_ = false;
    std::vector<std::uint8_t> held_rx_;
    std::array<std::int64_t, pins::counter_channels> held_counts_{};
};

// ===== Runtime =========================================================================================================

namespace {

void check_config(const RenodeRuntimeConfig& config) {
    if (!config.brownout_threshold_v.has_value()) {
        throw ControllerConfigError("emulated mode: no brownout threshold (the chip's brownout_threshold)");
    }
    const std::int64_t period_us = period_us_of(config.control_rate);
    const std::int64_t quantum = config.quantum_us;
    if (quantum <= 0 || quantum * 10 > period_us || period_us % quantum != 0) {
        throw ControllerConfigError("emulated mode: the quantum " + std::to_string(quantum) +
                                    " us must be positive, at most T/10 and divide the period T = " +
                                    std::to_string(period_us) + " us (ADR 0019 decision 2)");
    }
    if (config.pinned_build.empty()) {
        throw ControllerConfigError("emulated mode: no pinned Renode build (tools/renode.lock)");
    }
    const std::array<std::pair<double, const char*>, 4> timeouts{{
        {config.connect_timeout_s, "connect timeout"},
        {config.run_for_timeout_s, "run_for timeout"},
        {config.reply_timeout_s, "reply timeout"},
        {config.callback_timeout_s, "callback timeout"},
    }};
    for (const auto& [seconds, name] : timeouts) {
        if (!std::isfinite(seconds) || seconds <= 0.0 || seconds > max_timeout_s) {
            throw ControllerConfigError("emulated mode: the " + std::string(name) + " " + std::to_string(seconds) +
                                        " s must be positive and at most " + std::to_string(max_timeout_s) + " s");
        }
    }
    check_file(config.platform_description, "platform description");
    if (!config.platform_overlay.empty()) {
        check_file(config.platform_overlay, "platform overlay");
    }
    for (const fs::path& model : config.peripheral_models) {
        check_file(model, "peripheral model");
    }
    check_script_path(config.work_dir, "work directory");
    for (const RenodePinHandle& pin : config.pins) {
        if (pin.channel >= slot_capacity(pin.slot)) {
            throw ControllerConfigError("emulated mode: Renode handle for " + pin_name(pin.slot) + " channel " +
                                        std::to_string(pin.channel) + " beyond the slot");
        }
    }
    for (const ChannelAssignment& entry : config.channels.entries()) {
        const bool handled = std::any_of(config.pins.begin(), config.pins.end(), [&entry](const RenodePinHandle& pin) {
            return pin.slot == entry.slot && pin.channel == entry.channel;
        });
        if (!handled) {
            throw ControllerConfigError("emulated mode: signal " + entry.signal + " on " + pin_name(entry.slot) +
                                        " channel " + std::to_string(entry.channel) +
                                        " has no Renode handle in the chip file");
        }
        const auto handles = std::count_if(config.pins.begin(), config.pins.end(), [&entry](const RenodePinHandle& pin) {
            return pin.slot == entry.slot && pin.channel == entry.channel;
        });
        const bool b_line_alone =
            handles == 1 && std::any_of(config.pins.begin(), config.pins.end(), [&entry, &config](const RenodePinHandle& b) {
                if (b.slot != PinSlot::counter_delta || b.channel == entry.channel) {
                    return false;
                }
                const auto own = std::find_if(config.pins.begin(), config.pins.end(), [&entry](const RenodePinHandle& pin) {
                    return pin.slot == entry.slot && pin.channel == entry.channel;
                });
                const auto lines = std::count_if(config.pins.begin(), config.pins.end(), [&b](const RenodePinHandle& pin) {
                    return pin.slot == PinSlot::counter_delta && pin.channel == b.channel;
                });
                const auto last = std::find_if(config.pins.rbegin(), config.pins.rend(), [&b](const RenodePinHandle& pin) {
                    return pin.slot == PinSlot::counter_delta && pin.channel == b.channel;
                });
                return lines == 2 && &*last == &b && b.peripheral == own->peripheral && b.index == own->index;
            });
        if (entry.slot == PinSlot::counter_delta && handles != 2 && !b_line_alone) {
            throw ControllerConfigError("emulated mode: signal " + entry.signal + " on counter_delta channel " +
                                        std::to_string(entry.channel) + " needs the encoder's A and B lines, " +
                                        std::to_string(handles) + " Renode handle(s) given");
        }
        if (entry.slot == PinSlot::adc_sample) {
            const bool reference = config.adc_reference_v.has_value() && std::isfinite(*config.adc_reference_v) &&
                                   *config.adc_reference_v > 0.0;
            if (!reference || config.adc_resolution_bits == 0 || config.adc_resolution_bits > adc_max_bits) {
                throw ControllerConfigError("emulated mode: signal " + entry.signal +
                                            " on adc_sample needs the chip's ADC reference voltage and a resolution "
                                            "of 1 to 16 bits");
            }
        }
    }
}

fs::path elf_of(const FirmwareImage& firmware) {
    const fs::path path = firmware.path;
    std::error_code error;
    if (fs::is_directory(path, error)) {
        throw ControllerConfigError("emulated mode: building a firmware tree for the target (" + path.string() +
                                    ") is not wired yet (brief R2b); give the .elf the stm32h7 preset built");
    }
    check_file(path, "firmware image");
    return path;
}

}  // namespace

RenodeControllerRuntime::RenodeControllerRuntime(RenodeRuntimeConfig config) : config_(std::move(config)) {
    if (config_.brownout_threshold_v.has_value()) {
        brownout_threshold_v_ = *config_.brownout_threshold_v;
    }
}

RenodeControllerRuntime::~RenodeControllerRuntime() = default;

void RenodeControllerRuntime::load(const FirmwareImage& firmware) {
    check_config(config_);
    if (firmware.tick_hz == 0 || !(kernel::Rate(firmware.tick_hz) == config_.control_rate)) {
        throw ControllerConfigError("emulated mode: the firmware is built for " + std::to_string(firmware.tick_hz) +
                                    " Hz, the control rate is " + std::to_string(config_.control_rate.numerator()) +
                                    "/" + std::to_string(config_.control_rate.denominator()) + " Hz");
    }
    const std::string found = renode_reported_build(config_.renode_path);
    if (found != config_.pinned_build) {
        throw ControllerConfigError("emulated mode: Renode at " + config_.renode_path.string() + " is build " + found +
                                    ", the pinned build is " + config_.pinned_build + " (tools/renode.lock)");
    }
    const fs::path elf = elf_of(firmware);
    session_.reset();
    session_ = std::make_unique<RenodeSession>(config_, elf, firmware.tick_hz);
    was_reset_ = false;
    held_ = true;
    fresh_ = true;
    last_outputs_ = PinOutputs{};
}

void RenodeControllerRuntime::reset(const pins::PowerRail& rail) {
    if (!session_) {
        throw ControllerError("reset() before load()");
    }
    double voltage = 0.0;
    if (rail.on) {
        voltage = rail.voltage;
    }
    check_voltage(voltage);
    was_reset_ = true;
    supply_voltage_ = voltage;
    last_outputs_ = PinOutputs{};
    held_ = true;
    if (voltage >= brownout_threshold_v_) {
        start_firmware();
    }
}

void RenodeControllerRuntime::tick(const PinInputs& inputs, PinOutputs& outputs) {
    if (!was_reset_) {
        throw ControllerError("tick() before reset()");
    }
    if (inputs.uart_rx_count > uart_buffer_bytes) {
        throw ControllerError("UART overflow: " + std::to_string(inputs.uart_rx_count) + " bytes in one tick, limit " +
                              std::to_string(uart_buffer_bytes));
    }
    if (held_) {
        outputs = PinOutputs{};
        return;
    }
    if (frozen_) {
        outputs = held_levels(last_outputs_);
        return;
    }
    PinOutputs published;
    session_->period(inputs, published);
    derive_axis_levels(config_.channels, published);
    last_outputs_ = published;
    outputs = published;
}

void RenodeControllerRuntime::freeze(bool frozen) {
    frozen_ = frozen;
}

void RenodeControllerRuntime::brownout(double voltage) {
    check_voltage(voltage);
    supply_voltage_ = voltage;
    if (voltage < brownout_threshold_v_) {
        held_ = true;
        last_outputs_ = PinOutputs{};
        return;
    }
    if (held_ && was_reset_) {
        start_firmware();
    }
}

bool RenodeControllerRuntime::held_in_reset() const noexcept {
    return held_;
}

void RenodeControllerRuntime::start_firmware() {
    if (fresh_) {
        fresh_ = false;
        session_->restart();
    } else {
        session_->reset_machine();
    }
    held_ = false;
}

const fs::path& RenodeControllerRuntime::session_dir() const noexcept {
    static const fs::path none;
    if (!session_) {
        return none;
    }
    return session_->session_dir();
}

std::uint16_t RenodeControllerRuntime::port() const noexcept {
    if (!session_) {
        return 0;
    }
    return session_->port();
}

std::int32_t RenodeControllerRuntime::renode_seed() const noexcept {
    if (!session_) {
        return 0;
    }
    return session_->seed();
}

std::uint64_t RenodeControllerRuntime::virtual_time_us() const {
    if (!session_) {
        throw ControllerError("virtual_time_us() before load()");
    }
    return session_->now_us();
}

detail::CallbackTableUse detail::renode_callback_table_use() {
    CallbackTableUse use;
    renode_callback_table_usage(&use.in_use, &use.capacity);
    return use;
}

std::int64_t RenodeControllerRuntime::renode_pid() const noexcept {
    if (!session_) {
        return -1;
    }
    return session_->child_pid();
}

std::uint64_t RenodeControllerRuntime::periods_run() const noexcept {
    if (!session_) {
        return 0;
    }
    return session_->periods();
}

std::uint32_t RenodeControllerRuntime::firmware_ticks() const noexcept {
    if (!session_) {
        return 0;
    }
    return session_->last_tick();
}

std::uint32_t RenodeControllerRuntime::firmware_skipped_ticks() const noexcept {
    if (!session_) {
        return 0;
    }
    return session_->last_skipped();
}

RenodeWorstTick RenodeControllerRuntime::worst_tick() const noexcept {
    if (!session_) {
        return {};
    }
    return session_->worst_tick();
}

bool RenodeControllerRuntime::armed() const noexcept {
    if (!session_) {
        return false;
    }
    return session_->armed();
}

bool RenodeControllerRuntime::frozen() const noexcept {
    return frozen_;
}

double RenodeControllerRuntime::supply_voltage() const noexcept {
    return supply_voltage_;
}

std::string RenodeControllerRuntime::log_tail() const {
    if (!session_) {
        return {};
    }
    return session_->log_tail();
}

}  // namespace mechsim::controller
