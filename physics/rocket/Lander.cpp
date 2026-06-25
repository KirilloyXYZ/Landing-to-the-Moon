#include "physics/rocket/Lander.hpp"

#include <stdexcept>

namespace lunar::physics {

Lander::Lander(
    double dryMass,
    const math::Matrix3& inertiaBody,
    const MainEngine& mainEngine,
    const RcsSystem& rcsSystem,
    LanderGeometry geometry)
    : mDryMass(dryMass),
      mInertiaBody(inertiaBody),
      mInverseInertiaBody(inertiaBody.inverse()),
      mMainEngine(mainEngine),
      mRcsSystem(rcsSystem),
      mGeometry() {
    mGeometry.swap(geometry);

    if (mDryMass <= 0.0) {
        throw std::runtime_error("Dry mass must be positive.");
    }
}

double Lander::dryMass() const {
    return mDryMass;
}

const math::Matrix3& Lander::inertiaBody() const {
    return mInertiaBody;
}

const math::Matrix3& Lander::inverseInertiaBody() const {
    return mInverseInertiaBody;
}

const MainEngine& Lander::mainEngine() const {
    return mMainEngine;
}

const RcsSystem& Lander::rcsSystem() const {
    return mRcsSystem;
}

const LanderGeometry& Lander::geometry() const {
    return mGeometry;
}

bool Lander::hasUsablePropellant(double mass) const {
    return mass > mDryMass;
}

} // namespace lunar::physics
