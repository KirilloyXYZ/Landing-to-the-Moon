#pragma once

#include "math/Vector3.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::math {

struct Matrix3 {
    double m[3][3] = {
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}
    };

    Matrix3() = default;

    Matrix3(
        double m00, double m01, double m02,
        double m10, double m11, double m12,
        double m20, double m21, double m22)
        : m{{m00, m01, m02}, {m10, m11, m12}, {m20, m21, m22}} {}

    static Matrix3 diagonal(double xx, double yy, double zz) {
        return Matrix3{
            xx, 0.0, 0.0,
            0.0, yy, 0.0,
            0.0, 0.0, zz
        };
    }

    double determinant() const {
        return
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
            m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
            m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    }

    Matrix3 inverse(double epsilon = 1.0e-12) const {
        const double det = determinant();
        if (std::abs(det) <= epsilon) {
            throw std::runtime_error("Cannot invert singular Matrix3.");
        }

        const double invDet = 1.0 / det;

        return Matrix3{
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * invDet,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * invDet,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet,

            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * invDet,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * invDet,

            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * invDet,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * invDet,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet
        };
    }
};

inline Vector3 operator*(const Matrix3& matrix, const Vector3& vector) {
    return Vector3{
        matrix.m[0][0] * vector.x + matrix.m[0][1] * vector.y + matrix.m[0][2] * vector.z,
        matrix.m[1][0] * vector.x + matrix.m[1][1] * vector.y + matrix.m[1][2] * vector.z,
        matrix.m[2][0] * vector.x + matrix.m[2][1] * vector.y + matrix.m[2][2] * vector.z
    };
}

inline Matrix3 operator*(const Matrix3& left, const Matrix3& right) {
    Matrix3 result{};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            result.m[row][column] =
                left.m[row][0] * right.m[0][column] +
                left.m[row][1] * right.m[1][column] +
                left.m[row][2] * right.m[2][column];
        }
    }
    return result;
}

} // namespace lunar::math
