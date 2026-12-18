#include "mechsim/signals/frame_channel.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include "mechsim/signals/component_base.hpp"

namespace mechsim::signals {

FrameChannel::FrameChannel(std::int64_t rate_num, std::int64_t rate_den, std::int64_t tick_hz,
                           std::uint8_t power_up_selection)
    : rate_num_(rate_num), rate_den_(rate_den), tick_hz_(tick_hz), power_up_(power_up_selection),
      selection_(power_up_selection) {
    if (rate_num_ <= 0 || rate_den_ <= 0 || tick_hz_ <= 0) {
        throw SignalConfigError("frame channel: data rate and tick rate must be positive");
    }
    if (power_up_ < frame_selection_first || power_up_ > frame_selection_last) {
        throw SignalConfigError("frame channel: power-up selection " + std::to_string(power_up_) +
                                " is not 25, 26 or 27");
    }
}

void FrameChannel::step(std::int64_t tick, std::uint8_t read_code, const FrameWords& previous,
                        const FrameWords& current) {
    read_done_ = 0;
    if (!powered_) {
        return;
    }
    if (restarted_) {
        restarted_ = false;
        anchor_ = tick;
        completed_ = 0;
    }
    if (read_code != 0U) {
        if (unread_) {
            value_ = pending_word_;
            unread_ = false;
        }
        read_done_ = 1;
        selection_ = read_code;
    }
    // Conversions completed by t_tick: the largest m with m * tick_hz * rate_den <= (tick - anchor) * rate_num.
    const std::int64_t elapsed = tick - anchor_;
    const std::int64_t due = (elapsed * rate_num_) / (tick_hz_ * rate_den_);
    if (due > completed_) {
        const bool on_boundary = due * tick_hz_ * rate_den_ == elapsed * rate_num_;
        const auto slot = static_cast<std::size_t>(selection_ - frame_selection_first);
        if (on_boundary) {
            pending_word_ = current.at(slot);
        } else {
            pending_word_ = previous.at(slot);
        }
        unread_ = true;
        completed_ = due;
    }
}

std::uint8_t FrameChannel::ready() const noexcept {
    if (unread_ && powered_) {
        return 1;
    }
    return 0;
}

std::int32_t FrameChannel::pending_word() const noexcept {
    return pending_word_;
}

std::int32_t FrameChannel::value() const noexcept {
    return value_;
}

std::uint8_t FrameChannel::read_done() const noexcept {
    return read_done_;
}

std::uint8_t FrameChannel::selection() const noexcept {
    return selection_;
}

std::int64_t FrameChannel::conversions() const noexcept {
    return completed_;
}

void FrameChannel::controller_reset() {
    value_ = 0;
    read_done_ = 0;
}

void FrameChannel::power(bool on) {
    if (!on && powered_) {
        selection_ = power_up_;
        unread_ = false;
        pending_word_ = 0;
        restarted_ = true;
    }
    powered_ = on;
}

std::int32_t hx711_code(double converter_volts, double avdd) {
    constexpr double full = 8388608.0;
    const double scaled = std::round(converter_volts / (0.5 * avdd) * full);
    return static_cast<std::int32_t>(std::clamp(scaled, -full, full - 1.0));
}

std::int32_t hx711_word(double volts, double gain, double avdd) {
    return hx711_code(volts * gain, avdd);
}

}  // namespace mechsim::signals
