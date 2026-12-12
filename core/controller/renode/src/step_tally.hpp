#pragma once

#include <cstdint>

namespace mechsim::controller::detail {

// One axis's step edges within one control period, each signed by the direction line's level as its last change
// callback left it (ADR 0019 decision 3). Callbacks arrive in the order Renode queued the changes.
class StepTally {
public:
    void direction(bool level) noexcept {
        direction_ = level;
    }

    void step(bool level) noexcept {
        if (!level) {
            return;
        }
        if (direction_) {
            ++high_;
        } else {
            ++low_;
        }
    }

    [[nodiscard]] std::uint32_t edges() const noexcept {
        return high_ + low_;
    }
    [[nodiscard]] std::uint32_t high() const noexcept {
        return high_;
    }
    [[nodiscard]] std::uint32_t low() const noexcept {
        return low_;
    }
    // Edges with both direction levels in one period: both signs on one axis.
    [[nodiscard]] bool mixed() const noexcept {
        return high_ > 0U && low_ > 0U;
    }

    void next_period() noexcept {
        high_ = 0;
        low_ = 0;
    }

    // After a machine reset the direction line is low again.
    void restart() noexcept {
        next_period();
        direction_ = false;
    }

private:
    bool direction_ = false;
    std::uint32_t high_ = 0;
    std::uint32_t low_ = 0;
};

// Quadrature position of one encoder's A and B lines in Gray-code order: 0 (both low), 1 (A high), 2 (both high),
// 3 (B high). Renode's STM32 timer in x4 encoder mode counts up on A rising while B is low, so stepping 0, 1, 2, 3
// counts up one per edge and the reverse order counts down (ADR 0019 decision 3, FW-039).
class Quadrature {
public:
    // The line the next edge toggles (true: A, false: B) and the new phase.
    [[nodiscard]] bool next_toggles_a(bool forward) const noexcept {
        const bool even = (phase_ % 2U) == 0U;
        if (forward) {
            return even;
        }
        return !even;
    }

    void advance(bool forward) noexcept {
        if (forward) {
            phase_ = (phase_ + 1U) % 4U;
        } else {
            phase_ = (phase_ + 3U) % 4U;
        }
    }

    [[nodiscard]] bool a() const noexcept {
        return phase_ == 1U || phase_ == 2U;
    }
    [[nodiscard]] bool b() const noexcept {
        return phase_ == 2U || phase_ == 3U;
    }
    [[nodiscard]] std::uint32_t phase() const noexcept {
        return phase_;
    }

private:
    std::uint32_t phase_ = 0;
};

}  // namespace mechsim::controller::detail
