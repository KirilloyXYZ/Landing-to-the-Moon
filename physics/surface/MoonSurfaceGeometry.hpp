#pragma once

#include "math/Vector3.hpp"
#include "physics/surface/LocalSurfaceFrame.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::physics {

// Чистая сферическая геометрия Луны без рельефа: дает radial up, высоту
// над сферой и локальные оси восток/север.
// Используется: physics Environment.cpp sphericalMoonSurfaceFrame, scenarios LandingSiteFrame.cpp makeSphericalLandingSiteFrame.
class MoonSurfaceGeometry {
public:
    MoonSurfaceGeometry(
        double radiusM,
        const math::Vector3& centerWorld = math::Vector3::zero())
        : mRadiusM(radiusM),
          mCenterWorld(centerWorld) {
        if (mRadiusM <= 0.0) {
            throw std::runtime_error("MoonSurfaceGeometry requires a positive radius.");
        }
    }

    double radiusM() const {
        return mRadiusM;
    }

    const math::Vector3& centerWorld() const {
        return mCenterWorld;
    }

    math::Vector3 radialUpAt(const math::Vector3& positionWorld) const {
        const math::Vector3 radiusVector = positionWorld - mCenterWorld;
        const double distance = radiusVector.norm();
        if (distance <= kMinimumRadiusVectorNorm) {
            throw std::runtime_error("Moon surface frame is undefined at the Moon center.");
        }
        return radiusVector / distance;
    }

    double altitudeAt(const math::Vector3& positionWorld) const {
        return (positionWorld - mCenterWorld).norm() - mRadiusM;
    }

    // Строит surface frame на гладкой сфере по позиции и скорости аппарата.
    // Используется: physics Environment.cpp sphericalMoonSurfaceFrame.
    LocalSurfaceFrame localFrame(
        const math::Vector3& positionWorld,
        const math::Vector3& velocityWorld) const {
        const math::Vector3 radiusVector = positionWorld - mCenterWorld;
        const double distance = radiusVector.norm();
        if (distance <= kMinimumRadiusVectorNorm) {
            throw std::runtime_error("Moon surface frame is undefined at the Moon center.");
        }

        LocalSurfaceFrame frame;
        frame.up = radiusVector / distance;
        frame.height = distance - mRadiusM;
        frame.verticalSpeed = math::dot(velocityWorld, frame.up);
        frame.horizontalVelocity = velocityWorld - frame.verticalSpeed * frame.up;
        frame.horizontalSpeed = frame.horizontalVelocity.norm();

        math::Vector3 reference = math::Vector3::unitY();
        if (std::abs(math::dot(reference, frame.up)) > 0.95) {
            reference = math::Vector3::unitX();
        }

        frame.east = math::cross(frame.up, reference).normalized();
        frame.north = math::cross(frame.east, frame.up).normalized();
        return frame;
    }

private:
    inline static const double kMinimumRadiusVectorNorm = 1.0e-6;

    double mRadiusM = 1.0;
    math::Vector3 mCenterWorld;
};

} // namespace lunar::physics
