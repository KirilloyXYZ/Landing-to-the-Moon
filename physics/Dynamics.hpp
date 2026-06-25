#pragma once

#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/Environment.hpp"
#include "physics/ForceTorque.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/rocket/LandingLegContact.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::physics {

// Правая часть уравнений движения: по состоянию и командам считает производные
// для RK4, включая гравитацию, тягу, моменты, расход топлива и контакт ног.
// Используется: physics Integrator.cpp step, simulation RealtimeSimulation.cpp stepFixed.
class Dynamics {
public:
    Dynamics(
        const Lander& lander,
        const Environment& environment,
        LandingLegContactConfig contactConfig,
        bool enableLandingLegContact);

    // Возвращает производную rigid body state на текущем состоянии.
    // Используется: physics Integrator.cpp step.
    RigidBodyDerivative evaluate(const RigidBodyState& state, const ActuatorCommand& control) const;
    LandingLegContactState contactState(const RigidBodyState& state) const;
    double dryMass() const;

private:
    const Lander& mLander;
    const Environment& mEnvironment;
    ForceTorqueCalculator mForceTorqueCalculator;
    LandingLegContactModel mLandingLegContactModel;
    bool mEnableLandingLegContact = false;
};

} // namespace lunar::physics
