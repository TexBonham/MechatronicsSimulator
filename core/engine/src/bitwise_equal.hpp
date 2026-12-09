#pragma once

#include <cstddef>
#include <cstring>

namespace mechsim::engine::detail {

// Equal shapes and equal bytes (brief M4-P2b): the key of every bit-identical reuse in the step. Stricter than ==:
// 0.0 and -0.0 differ, a NaN equals itself bit for bit; either way an equal key gives the same arithmetic.
template <typename Matrix>
bool bitwise_equal(const Matrix& a, const Matrix& b) {
    if (a.rows() != b.rows() || a.cols() != b.cols()) {
        return false;
    }
    if (a.size() == 0) {
        return true;
    }
    return std::memcmp(a.data(), b.data(), static_cast<std::size_t>(a.size()) * sizeof(typename Matrix::Scalar)) == 0;
}

}  // namespace mechsim::engine::detail
