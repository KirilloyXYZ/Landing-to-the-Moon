#pragma once

#include "math/Vector3.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace lunar::tests {

inline void requireClose(double actual, double expected, double tolerance, const std::string& name) {
    if (std::abs(actual - expected) > tolerance) {
        throw std::runtime_error(
            name + ": expected " + std::to_string(expected) +
            ", got " + std::to_string(actual));
    }
}

inline void requireVectorClose(
    const math::Vector3& actual,
    const math::Vector3& expected,
    double tolerance,
    const std::string& name) {

    requireClose(actual.x, expected.x, tolerance, name + ".x");
    requireClose(actual.y, expected.y, tolerance, name + ".y");
    requireClose(actual.z, expected.z, tolerance, name + ".z");
}

} // namespace lunar::tests
