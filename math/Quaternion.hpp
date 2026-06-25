#pragma once

#include "math/Matrix3.hpp"
#include "math/Vector3.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lunar::math {

struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Quaternion() = default;

    Quaternion(double wValue, double xValue, double yValue, double zValue)
        : w(wValue), x(xValue), y(yValue), z(zValue) {}

    static Quaternion identity() {
        return Quaternion{1.0, 0.0, 0.0, 0.0};
    }

    Quaternion multipliedBy(const Quaternion& right) const {
        return Quaternion{
            w * right.w - x * right.x - y * right.y - z * right.z,
            w * right.x + x * right.w + y * right.z - z * right.y,
            w * right.y - x * right.z + y * right.w + z * right.x,
            w * right.z + x * right.y - y * right.x + z * right.w
        };
    }

    static Quaternion fromAxisAngle(const Vector3& axis, double radians) {
        const Vector3 unitAxis = axis.normalized();
        const double half = 0.5 * radians;
        const double s = std::sin(half);
        return Quaternion{std::cos(half), unitAxis.x * s, unitAxis.y * s, unitAxis.z * s};
    }

    static Quaternion fromRotationMatrix(const Matrix3& matrix) {
        const double trace = matrix.m[0][0] + matrix.m[1][1] + matrix.m[2][2];

        if (trace > 0.0) {
            const double s = 2.0 * std::sqrt(trace + 1.0);
            return Quaternion{
                0.25 * s,
                (matrix.m[2][1] - matrix.m[1][2]) / s,
                (matrix.m[0][2] - matrix.m[2][0]) / s,
                (matrix.m[1][0] - matrix.m[0][1]) / s
            }.normalized();
        }

        if (matrix.m[0][0] > matrix.m[1][1] && matrix.m[0][0] > matrix.m[2][2]) {
            const double s = 2.0 * std::sqrt(
                std::max(0.0, 1.0 + matrix.m[0][0] - matrix.m[1][1] - matrix.m[2][2]));
            if (s <= 1.0e-12) {
                throw std::runtime_error(
                    "Cannot build quaternion from a degenerate rotation matrix.");
            }

            return Quaternion{
                (matrix.m[2][1] - matrix.m[1][2]) / s,
                0.25 * s,
                (matrix.m[0][1] + matrix.m[1][0]) / s,
                (matrix.m[0][2] + matrix.m[2][0]) / s
            }.normalized();
        }

        if (matrix.m[1][1] > matrix.m[2][2]) {
            const double s = 2.0 * std::sqrt(
                std::max(0.0, 1.0 + matrix.m[1][1] - matrix.m[0][0] - matrix.m[2][2]));
            if (s <= 1.0e-12) {
                throw std::runtime_error(
                    "Cannot build quaternion from a degenerate rotation matrix.");
            }

            return Quaternion{
                (matrix.m[0][2] - matrix.m[2][0]) / s,
                (matrix.m[0][1] + matrix.m[1][0]) / s,
                0.25 * s,
                (matrix.m[1][2] + matrix.m[2][1]) / s
            }.normalized();
        }

        const double s = 2.0 * std::sqrt(
            std::max(0.0, 1.0 + matrix.m[2][2] - matrix.m[0][0] - matrix.m[1][1]));
        if (s <= 1.0e-12) {
            throw std::runtime_error("Cannot build quaternion from a degenerate rotation matrix.");
        }

        return Quaternion{
            (matrix.m[1][0] - matrix.m[0][1]) / s,
            (matrix.m[0][2] + matrix.m[2][0]) / s,
            (matrix.m[1][2] + matrix.m[2][1]) / s,
            0.25 * s
        }.normalized();
    }

    double normSquared() const {
        return w * w + x * x + y * y + z * z;
    }

    double norm() const {
        return std::sqrt(normSquared());
    }

    Quaternion normalized(double epsilon = 1.0e-12) const {
        const double length = norm();
        if (length <= epsilon) {
            throw std::runtime_error("Cannot normalize near-zero Quaternion.");
        }
        return Quaternion{w / length, x / length, y / length, z / length};
    }

    void normalize(double epsilon = 1.0e-12) {
        *this = normalized(epsilon);
    }

    Quaternion conjugate() const {
        return Quaternion{w, -x, -y, -z};
    }

    Vector3 vectorPart() const {
        return Vector3{x, y, z};
    }

    Vector3 rotateBodyToWorld(const Vector3& bodyVector) const {
        const Quaternion unit = normalized();
        const Quaternion pure{0.0, bodyVector.x, bodyVector.y, bodyVector.z};
        const Quaternion rotated = unit.multipliedBy(pure).multipliedBy(unit.conjugate());
        return Vector3{rotated.x, rotated.y, rotated.z};
    }

    Vector3 rotateWorldToBody(const Vector3& worldVector) const {
        const Quaternion unit = normalized();
        const Quaternion pure{0.0, worldVector.x, worldVector.y, worldVector.z};
        const Quaternion rotated = unit.conjugate().multipliedBy(pure).multipliedBy(unit);
        return Vector3{rotated.x, rotated.y, rotated.z};
    }

    Matrix3 toRotationMatrixBodyToWorld() const {
        const Quaternion q = normalized();
        const double ww = q.w * q.w;
        const double xx = q.x * q.x;
        const double yy = q.y * q.y;
        const double zz = q.z * q.z;

        const double wx = q.w * q.x;
        const double wy = q.w * q.y;
        const double wz = q.w * q.z;
        const double xy = q.x * q.y;
        const double xz = q.x * q.z;
        const double yz = q.y * q.z;

        return Matrix3{
            ww + xx - yy - zz, 2.0 * (xy - wz),     2.0 * (xz + wy),
            2.0 * (xy + wz),   ww - xx + yy - zz,   2.0 * (yz - wx),
            2.0 * (xz - wy),   2.0 * (yz + wx),     ww - xx - yy + zz
        };
    }

    bool isFinite() const {
        return std::isfinite(w) && std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }

    Quaternion& operator+=(const Quaternion& other) {
        w += other.w;
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }

    Quaternion& operator*=(double scalar) {
        w *= scalar;
        x *= scalar;
        y *= scalar;
        z *= scalar;
        return *this;
    }
};

inline Quaternion operator+(Quaternion left, const Quaternion& right) {
    left += right;
    return left;
}

inline Quaternion operator*(Quaternion value, double scalar) {
    value *= scalar;
    return value;
}

inline Quaternion operator*(double scalar, Quaternion value) {
    value *= scalar;
    return value;
}

inline Quaternion operator*(const Quaternion& left, const Quaternion& right) {
    return left.multipliedBy(right);
}

inline Quaternion angularVelocityQuaternion(const Vector3& omegaBody) {
    return Quaternion{0.0, omegaBody.x, omegaBody.y, omegaBody.z};
}

} // namespace lunar::math
