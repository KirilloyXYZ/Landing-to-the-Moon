#pragma once

#include <cmath>
#include <stdexcept>

namespace lunar::math {

struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vector3() = default;

    Vector3(double xValue, double yValue, double zValue)
        : x(xValue), y(yValue), z(zValue) {}

    static Vector3 zero() {
        return Vector3{0.0, 0.0, 0.0};
    }

    static Vector3 unitX() {
        return Vector3{1.0, 0.0, 0.0};
    }

    static Vector3 unitY() {
        return Vector3{0.0, 1.0, 0.0};
    }

    static Vector3 unitZ() {
        return Vector3{0.0, 0.0, 1.0};
    }

    double normSquared() const {
        return x * x + y * y + z * z;
    }

    double norm() const {
        return std::sqrt(normSquared());
    }

    Vector3 normalized(double epsilon = 1.0e-12) const {
        const double length = norm();
        if (length <= epsilon) {
            throw std::runtime_error("Cannot normalize near-zero Vector3.");
        }
        return Vector3{x / length, y / length, z / length};
    }

    bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }

    Vector3& operator+=(const Vector3& other) {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }

    Vector3& operator-=(const Vector3& other) {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }

    Vector3& operator*=(double scalar) {
        x *= scalar;
        y *= scalar;
        z *= scalar;
        return *this;
    }

    Vector3& operator/=(double scalar) {
        if (scalar == 0.0) {
            throw std::runtime_error("Division of Vector3 by zero.");
        }
        x /= scalar;
        y /= scalar;
        z /= scalar;
        return *this;
    }
};

inline Vector3 operator+(Vector3 left, const Vector3& right) {
    left += right;
    return left;
}

inline Vector3 operator-(Vector3 left, const Vector3& right) {
    left -= right;
    return left;
}

inline Vector3 operator-(const Vector3& value) {
    return Vector3{-value.x, -value.y, -value.z};
}

inline Vector3 operator*(Vector3 value, double scalar) {
    value *= scalar;
    return value;
}

inline Vector3 operator*(double scalar, Vector3 value) {
    value *= scalar;
    return value;
}

inline Vector3 operator/(Vector3 value, double scalar) {
    value /= scalar;
    return value;
}

inline double dot(const Vector3& left, const Vector3& right) {
    return left.x * right.x + left.y * right.y + left.z * right.z;
}

inline Vector3 cross(const Vector3& left, const Vector3& right) {
    return Vector3{
        left.y * right.z - left.z * right.y,
        left.z * right.x - left.x * right.z,
        left.x * right.y - left.y * right.x
    };
}

} // namespace lunar::math
