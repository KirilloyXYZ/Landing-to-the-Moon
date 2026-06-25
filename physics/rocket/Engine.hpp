#pragma once

#include "math/MathUtils.hpp"
#include "math/Vector3.hpp"

namespace lunar::physics {

// Главный двигатель: знает свои пределы тяги, Isp, граничный угол кардана
// и точку приложения силы в Body frame.
// Используется: physics ForceTorque.cpp compute, control GimbalController.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
class MainEngine {
public:
    MainEngine(
        double minThrust,
        double maxThrust,
        double specificImpulse,
        double maxGimbalAngle,
        const math::Vector3& positionBody);

    // Зажимает команду тяги в физический диапазон двигателя.
    // Используется: control GimbalController.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
    double clampThrust(double thrust) const;
    double clampGimbalTheta(double theta) const;
    // Возвращает направление тяги в Body frame после отклонения кардана.
    // Используется: physics ForceTorque.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
    math::Vector3 thrustDirectionBody(double theta, double phi) const;
    math::Vector3 forceBody(double commandedThrust, double theta, double phi) const;
    double propellantMassFlow(double commandedThrust, double standardGravity) const;
    const math::Vector3& positionBody() const;
    double minThrust() const;
    double maxThrust() const;
    double specificImpulse() const;
    double maxGimbalAngle() const;

private:
    double mMinThrust = 0.0;
    double mMaxThrust = 0.0;
    double mSpecificImpulse = 0.0;
    double mMaxGimbalAngle = 0.0;
    math::Vector3 mPositionBody;
};

} // namespace lunar::physics
