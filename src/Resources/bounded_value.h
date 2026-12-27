#pragma once

#include <algorithm>
#include <cmath>

#include "godot_cpp/core/defs.hpp"

namespace godot {

/// Keep an authored resource value inside the range the simulation can use.
/// Non-finite input falls back to the property's default.
inline real_t bounded(real_t value, real_t low, real_t high, real_t fallback) {
    return std::isfinite(value) ? std::clamp(value, low, high) : fallback;
}

} // namespace godot
