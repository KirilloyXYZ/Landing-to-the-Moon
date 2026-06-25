#include "physics/Dynamics.hpp"

#include <algorithm>
#include <stdexcept>

namespace lunar::physics {

Dynamics::Dynamics(
    const Lander& lander,
    const Environment& environment,
    LandingLegContactConfig contactConfig,
    bool enableLandingLegContact)
    : mLander(lander),
      mEnvironment(environment),
      mLandingLegContactModel(contactConfig),
      mEnableLandingLegContact(enableLandingLegContact) {}

RigidBodyDerivative Dynamics::evaluate(const RigidBodyState& state, const ActuatorCommand& control) const {
    if (state.mass <= 0.0) {
        throw std::runtime_error("RigidBodyState mass must be positive.");
    }

    RigidBodyState normalizedState = state;
    normalizedState.normalizeOrientation();

    ForceTorqueResult forceTorque =
        mForceTorqueCalculator.compute(normalizedState, control, mLander);
    if (mEnableLandingLegContact) {
        const LandingLegContactState contact = mLandingLegContactModel.compute(
            normalizedState,
            mLander,
            mEnvironment);
        forceTorque.forceWorld += contact.totalForceWorld;
        forceTorque.forceBody += normalizedState.orientationBodyToWorld.rotateWorldToBody(contact.totalForceWorld);
        forceTorque.torqueBody += contact.totalTorqueBody;
    }

    RigidBodyDerivative derivative;

    // Поступательная кинематика: dr/dt = v.
    derivative.positionDotWorld = normalizedState.velocityWorld;

    // Второй закон Ньютона для центра масс:
    // dv/dt = g + F_world / m.
    const double massForDivision = std::max(normalizedState.mass, mLander.dryMass());
    const math::Vector3 gravity = mEnvironment.gravityAt(normalizedState.positionWorld);
    derivative.velocityDotWorld =
        gravity + forceTorque.forceWorld / massForDivision;

    // Кинематика ориентации через кватернион:
    // dq/dt = 1/2 * q * omega_q.
    derivative.orientationDotBodyToWorld =
        0.5 * (normalizedState.orientationBodyToWorld *
               math::angularVelocityQuaternion(normalizedState.angularVelocityBody));

    // Уравнение Эйлера для вращения твердого тела:
    // domega/dt = I^-1 * (tau - omega x I*omega).
    const math::Vector3 angularMomentumBody =
        mLander.inertiaBody() * normalizedState.angularVelocityBody;
    derivative.angularVelocityDotBody =
        mLander.inverseInertiaBody() *
        (forceTorque.torqueBody -
         math::cross(normalizedState.angularVelocityBody, angularMomentumBody));

    // Масса уменьшается из-за расхода топлива. Ниже сухой массы не уходим.
    derivative.massDot = -forceTorque.propellantMassFlow;
    if (normalizedState.mass <= mLander.dryMass()) {
        derivative.massDot = 0.0;
    }

    return derivative;
}

LandingLegContactState Dynamics::contactState(const RigidBodyState& state) const {
    RigidBodyState normalizedState = state;
    normalizedState.normalizeOrientation();
    return mLandingLegContactModel.compute(normalizedState, mLander, mEnvironment);
}

double Dynamics::dryMass() const {
    return mLander.dryMass();
}

} // namespace lunar::physics
