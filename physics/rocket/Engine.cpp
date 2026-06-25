#include "physics/rocket/Engine.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::physics {

MainEngine::MainEngine(
    double minThrust,
    double maxThrust,
    double specificImpulse,
    double maxGimbalAngle,
    const math::Vector3& positionBody)
    : mMinThrust(minThrust),
      mMaxThrust(maxThrust),
      mSpecificImpulse(specificImpulse),
      mMaxGimbalAngle(maxGimbalAngle),
      mPositionBody(positionBody) {

    if (mMinThrust < 0.0 || mMaxThrust < mMinThrust) {
        throw std::runtime_error("Invalid main engine thrust limits.");
    }
    if (mSpecificImpulse <= 0.0) {
        throw std::runtime_error("Main engine specific impulse must be positive.");
    }
    if (mMaxGimbalAngle < 0.0) {
        throw std::runtime_error("Main engine gimbal limit must be non-negative.");
    }
}

double MainEngine::clampThrust(double thrust) const {
    return math::clamp(thrust, mMinThrust, mMaxThrust);
}

double MainEngine::clampGimbalTheta(double theta) const {
    return math::clamp(theta, 0.0, mMaxGimbalAngle);
}

math::Vector3 MainEngine::thrustDirectionBody(double theta, double phi) const {
    const double clampedTheta = clampGimbalTheta(theta);
    const double sinTheta = std::sin(clampedTheta);
    return math::Vector3{
        sinTheta * std::cos(phi),
        std::cos(clampedTheta),
        sinTheta * std::sin(phi)
    };
}

math::Vector3 MainEngine::forceBody(double commandedThrust, double theta, double phi) const {
    return clampThrust(commandedThrust) * thrustDirectionBody(theta, phi);
}

double MainEngine::propellantMassFlow(double commandedThrust, double standardGravity) const {
    const double effectiveExhaustVelocity = mSpecificImpulse * standardGravity;
    return clampThrust(commandedThrust) / effectiveExhaustVelocity;
}

const math::Vector3& MainEngine::positionBody() const {
    return mPositionBody;
}

double MainEngine::minThrust() const {
    return mMinThrust;
}

double MainEngine::maxThrust() const {
    return mMaxThrust;
}

double MainEngine::specificImpulse() const {
    return mSpecificImpulse;
}

double MainEngine::maxGimbalAngle() const {
    return mMaxGimbalAngle;
}

} // namespace lunar::physics
