#pragma once

#include "math/Matrix3.hpp"
#include "physics/rocket/Engine.hpp"
#include "physics/rocket/LanderGeometry.hpp"
#include "physics/rocket/RcsSystem.hpp"

namespace lunar::physics {

// Физическая модель аппарата как единый объект: масса без топлива, инерция,
// главный двигатель, RCS и точки контакта шасси.
// Используется: physics Dynamics.cpp evaluate, control LandingAutopilot.cpp computeControl, simulation RealtimeSimulation.cpp stepFixed.
class Lander {
public:
    Lander(
        double dryMass,
        const math::Matrix3& inertiaBody,
        const MainEngine& mainEngine,
        const RcsSystem& rcsSystem,
        LanderGeometry geometry);

    double dryMass() const;
    const math::Matrix3& inertiaBody() const;
    const math::Matrix3& inverseInertiaBody() const;
    const MainEngine& mainEngine() const;
    const RcsSystem& rcsSystem() const;
    const LanderGeometry& geometry() const;
    bool hasUsablePropellant(double mass) const;

private:
    double mDryMass = 0.0;
    math::Matrix3 mInertiaBody;
    math::Matrix3 mInverseInertiaBody;
    MainEngine mMainEngine;
    RcsSystem mRcsSystem;
    LanderGeometry mGeometry;
};

} // namespace lunar::physics
