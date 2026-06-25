#include "math/QuinticPolynomial.hpp"

#include "math/MathUtils.hpp"

#include <stdexcept>

namespace lunar::math {

QuinticPolynomial::QuinticPolynomial(
    double p0,
    double v0,
    double startAcceleration,
    double p1,
    double v1,
    double endAcceleration,
    double duration)
    : mDuration(duration) {
    if (duration <= 0.0) {
        throw std::runtime_error("QuinticPolynomial duration must be positive.");
    }

    const double t = duration;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;

    mA0 = p0;
    mA1 = v0;
    mA2 = 0.5 * startAcceleration;

    const double c0 = p1 - (mA0 + mA1 * t + mA2 * t2);
    const double c1 = v1 - (mA1 + 2.0 * mA2 * t);
    const double c2 = endAcceleration - 2.0 * mA2;

    mA3 = (10.0 * c0 / t3) - (4.0 * c1 / t2) + (0.5 * c2 / t);
    mA4 = (-15.0 * c0 / t4) + (7.0 * c1 / t3) - (c2 / t2);
    mA5 = (6.0 * c0 / t5) - (3.0 * c1 / t4) + (0.5 * c2 / t3);
}

double QuinticPolynomial::position(double time) const {
    const double t = clamp(time, 0.0, mDuration);
    return (((mA5 * t + mA4) * t + mA3) * t + mA2) * t * t + mA1 * t + mA0;
}

double QuinticPolynomial::velocity(double time) const {
    const double t = clamp(time, 0.0, mDuration);
    return ((((5.0 * mA5) * t + 4.0 * mA4) * t + 3.0 * mA3) * t + 2.0 * mA2) * t + mA1;
}

double QuinticPolynomial::acceleration(double time) const {
    const double t = clamp(time, 0.0, mDuration);
    return (((20.0 * mA5) * t + 12.0 * mA4) * t + 6.0 * mA3) * t + 2.0 * mA2;
}

double QuinticPolynomial::duration() const {
    return mDuration;
}

} // namespace lunar::math
