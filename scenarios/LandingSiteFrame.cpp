#include "scenarios/LandingSiteFrame.hpp"

#include "math/Matrix3.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::scenarios {
namespace {

math::Matrix3 localToWorldMatrix(const LandingSiteFrame& frame)
{
    return math::Matrix3{
        frame.east.x, frame.up.x, frame.north.x,
        frame.east.y, frame.up.y, frame.north.y,
        frame.east.z, frame.up.z, frame.north.z
    };
}

} // namespace

LandingSiteFrame makeSphericalLandingSiteFrame(
    const physics::EnvironmentConfig& environmentConfig,
    const math::Vector3& landingSiteDirectionWorld)
{
    // landingSiteDirectionWorld задает точку на сфере Луны направлением от центра.
    // От нее строим origin на поверхности и касательные оси для локального PDI.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentScenario.
    if (!environmentConfig.moonBody.isFinite()) {
        throw std::runtime_error("Landing site frame requires a positive lunar radius.");
    }
    if (!environmentConfig.moonTransform.isFinite()) {
        throw std::runtime_error("Landing site frame requires a finite Moon transform.");
    }

    const double directionNorm = landingSiteDirectionWorld.norm();
    if (directionNorm <= 1.0e-12) {
        throw std::runtime_error("Landing site direction must not be near zero.");
    }

    LandingSiteFrame frame;
    frame.up = landingSiteDirectionWorld / directionNorm;
    frame.originWorld =
        environmentConfig.moonTransform.positionWorld + environmentConfig.moonBody.radiusM * frame.up;

    math::Vector3 reference = math::Vector3::unitY();
    if (std::abs(math::dot(reference, frame.up)) > 0.95) {
        reference = math::Vector3::unitX();
    }

    frame.east = math::cross(frame.up, reference).normalized();
    frame.north = math::cross(frame.east, frame.up).normalized();

    return frame;
}

math::Vector3 localToWorldPosition(
    const LandingSiteFrame& frame,
    const math::Vector3& localPosition)
{
    return frame.originWorld
        + localPosition.x * frame.east
        + localPosition.y * frame.up
        + localPosition.z * frame.north;
}

math::Vector3 localToWorldVector(
    const LandingSiteFrame& frame,
    const math::Vector3& localVector)
{
    return localVector.x * frame.east
        + localVector.y * frame.up
        + localVector.z * frame.north;
}

math::Vector3 worldToLocalPosition(
    const LandingSiteFrame& frame,
    const math::Vector3& worldPosition)
{
    const math::Vector3 delta = worldPosition - frame.originWorld;
    return math::Vector3{
        math::dot(delta, frame.east),
        math::dot(delta, frame.up),
        math::dot(delta, frame.north)
    };
}

math::Vector3 worldToLocalVector(
    const LandingSiteFrame& frame,
    const math::Vector3& worldVector)
{
    return math::Vector3{
        math::dot(worldVector, frame.east),
        math::dot(worldVector, frame.up),
        math::dot(worldVector, frame.north)
    };
}


math::Quaternion localBodyToWorldOrientation(
    const LandingSiteFrame& frame,
    const math::Quaternion& localBodyToLocal)
{
    // Ориентация PDI сначала задана в локальных осях посадки; умножение на
    // localToWorldMatrix переносит ее в мировую систему без потери смысла осей аппарата.
    // Используется: scenarios NearOrbitalDescent.cpp makePdiInitialState.
    const math::Matrix3 bodyToWorldMatrix =
        localToWorldMatrix(frame) * localBodyToLocal.toRotationMatrixBodyToWorld();

    return math::Quaternion::fromRotationMatrix(bodyToWorldMatrix);
}

} // namespace lunar::scenarios
