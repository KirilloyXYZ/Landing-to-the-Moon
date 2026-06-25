#pragma once

#include <algorithm>
#include <cmath>

namespace lunar::math {

inline const double pi = 3.141592653589793238462643383279502884;

inline double degToRad(double degrees) {
    return degrees * pi / 180.0;
}

inline double clamp(double value, double low, double high) {
    return std::max(low, std::min(value, high));
}

inline double clampUnit(double value) {
    return clamp(value, -1.0, 1.0);
}

} // namespace lunar::math
