#pragma once

#include <array>
#include <cstdint>

// The frame channel of a clocked serial converter such as the HX711 (ADR 0018 "HX711 representation", SIG-043).
namespace mechsim::signals {

// Selections are the part's pulse counts: 25 channel A gain 128, 26 channel B gain 32, 27 channel A gain 64.
inline constexpr std::uint8_t frame_selection_first = 25;
inline constexpr std::uint8_t frame_selection_last = 27;

// Words per selection, indexed selection - 25.
using FrameWords = std::array<std::int32_t, 3>;

// Conversions complete at m / rate (m >= 1) from t = 0, rate = rate_num / rate_den samples per second; at controller
// tick k, conversion m is complete when m * tick_hz * rate_den <= (k - k0) * rate_num (integers), k0 = 0 at power-up
// and, after the rail drops, the first tick the channel steps powered again (its first conversion then completes one
// conversion period after the rail's return). frame_ready is the data-ready level
// latched at the start of the tick: 1 while a completed conversion is unread. A read at tick k clocks out the unread
// conversion (or, while not ready, the last word again), which arrives in tick k + 1's frame_value with read_done 1,
// and selects the next conversion's channel and gain. An unread conversion is overwritten by the next. The selection
// and the unread conversion are device state: they survive a controller reset (which clears only the controller's
// held word) and return to power-up (selection 25, nothing unread) when the device's rail drops. Settling after
// power-up or a selection change is not modelled: conversions are delivered at the new selection from the first
// (ruling 6).
class FrameChannel {
public:
    // Throws SignalConfigError on a non-positive rate or tick rate, or a power-up selection outside 25 to 27.
    FrameChannel(std::int64_t rate_num, std::int64_t rate_den, std::int64_t tick_hz,
                 std::uint8_t power_up_selection = frame_selection_first);

    // Processing for controller tick `tick` (tick >= 1): first the read issued at tick - 1 (code 0, or 25 to 27),
    // then the conversions completed in (t_{tick-1}, t_tick], each the word of its selection: `previous` (the
    // sample at t_{tick-1}) for a completion strictly before t_tick, `current` for one exactly at t_tick.
    void step(std::int64_t tick, std::uint8_t read_code, const FrameWords& previous, const FrameWords& current);
    [[nodiscard]] std::uint8_t ready() const noexcept;
    [[nodiscard]] std::int32_t value() const noexcept;
    // The unread conversion's word, which a read now would clock out (emulated mode's frame source, ADR 0019).
    [[nodiscard]] std::int32_t pending_word() const noexcept;
    [[nodiscard]] std::uint8_t read_done() const noexcept;
    [[nodiscard]] std::uint8_t selection() const noexcept;
    [[nodiscard]] std::int64_t conversions() const noexcept;
    void controller_reset();
    void power(bool on);

private:
    std::int64_t rate_num_;
    std::int64_t rate_den_;
    std::int64_t tick_hz_;
    std::uint8_t power_up_;
    std::uint8_t selection_;
    bool unread_ = false;
    std::int32_t pending_word_ = 0;
    std::int32_t value_ = 0;
    std::uint8_t read_done_ = 0;
    std::int64_t completed_ = 0;
    std::int64_t anchor_ = 0;
    bool restarted_ = false;
    bool powered_ = true;
};

// The HX711's 24-bit two's complement word for the converter's input x (the amplified differential input, offset
// included), full scale +-0.5 avdd: round(x / (0.5 avdd) 2^23), clamped to [-2^23, 2^23 - 1].
[[nodiscard]] std::int32_t hx711_code(double converter_volts, double avdd);
// The word for a differential input v at a gain, full scale +-0.5 avdd / gain: hx711_code(v gain, avdd).
[[nodiscard]] std::int32_t hx711_word(double volts, double gain, double avdd);

}  // namespace mechsim::signals
