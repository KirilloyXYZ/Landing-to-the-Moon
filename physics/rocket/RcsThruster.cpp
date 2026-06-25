#include "physics/rocket/RcsThruster.hpp"

#include <stdexcept>

namespace lunar::physics {

RcsThruster::RcsThruster(
    const math::Vector3& positionBody,
    const math::Vector3& directionBody,
    double maxThrust,
    double specificImpulse)
    : mPositionBody(positionBody),
      mDirectionBody(directionBody.normalized()),
      mMaxThrust(maxThrust),
      mSpecificImpulse(specificImpulse) {

    if (mMaxThrust < 0.0) {
        throw std::runtime_error("RCS max thrust must be non-negative.");
    }
    if (mSpecificImpulse <= 0.0) {
        throw std::runtime_error("RCS specific impulse must be positive.");
    }
}

double RcsThruster::clampThrust(double commandedThrust) const {
    return math::clamp(commandedThrust, 0.0, mMaxThrust);
}

math::Vector3 RcsThruster::forceBody(double commandedThrust) const {
    return clampThrust(commandedThrust) * mDirectionBody;
}

math::Vector3 RcsThruster::torqueBody(double commandedThrust) const {
    return math::cross(mPositionBody, forceBody(commandedThrust));
}

double RcsThruster::propellantMassFlow(double commandedThrust, double standardGravity) const {
    const double effectiveExhaustVelocity = mSpecificImpulse * standardGravity;
    return clampThrust(commandedThrust) / effectiveExhaustVelocity;
}

const math::Vector3& RcsThruster::positionBody() const {
    return mPositionBody;
}

const math::Vector3& RcsThruster::directionBody() const {
    return mDirectionBody;
}

double RcsThruster::maxThrust() const {
    return mMaxThrust;
}

double RcsThruster::specificImpulse() const {
    return mSpecificImpulse;
}

} // namespace lunar::physics
