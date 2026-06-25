#pragma once

#include "math/MathUtils.hpp"
#include "math/Vector3.hpp"

namespace lunar::physics {

// Один малый двигатель ориентации: позиция и направление заданы в Body frame,
// поэтому сила и момент считаются локально, без знания мира.
// Используется: physics RcsSystem.cpp forceBody, physics RcsSystem.cpp torqueBody, simulation VisualTelemetry.cpp makeVisualTelemetry.
class RcsThruster {
public:
    RcsThruster() = default;

    RcsThruster(
        const math::Vector3& positionBody,
        const math::Vector3& directionBody,
        double maxThrust,
        double specificImpulse);

    double clampThrust(double commandedThrust) const;
    // Сила отдельного thruster в Body frame после зажима тяги.
    // Используется: physics RcsSystem.cpp forceBody, physics ForceTorque.cpp compute.
    math::Vector3 forceBody(double commandedThrust) const;
    // Момент r x F от этого thruster относительно центра масс.
    // Используется: physics RcsSystem.cpp torqueBody, physics ForceTorque.cpp compute.
    math::Vector3 torqueBody(double commandedThrust) const;
    double propellantMassFlow(double commandedThrust, double standardGravity) const;
    const math::Vector3& positionBody() const;
    const math::Vector3& directionBody() const;
    double maxThrust() const;
    double specificImpulse() const;

private:
    math::Vector3 mPositionBody;
    math::Vector3 mDirectionBody;
    double mMaxThrust = 0.0;
    double mSpecificImpulse = 0.0;
};

} // namespace lunar::physics
