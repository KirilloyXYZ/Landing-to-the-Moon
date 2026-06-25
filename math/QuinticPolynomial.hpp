#pragma once

namespace lunar::math {

class QuinticPolynomial {
public:
    QuinticPolynomial() = default;

    QuinticPolynomial(
        double p0,
        double v0,
        double a0,
        double p1,
        double v1,
        double a1,
        double duration);

    double position(double time) const;
    double velocity(double time) const;
    double acceleration(double time) const;
    double duration() const;

private:
    double mA0 = 0.0;
    double mA1 = 0.0;
    double mA2 = 0.0;
    double mA3 = 0.0;
    double mA4 = 0.0;
    double mA5 = 0.0;
    double mDuration = 1.0;
};

} // namespace lunar::math
