#pragma once

#include "math/Vector3.hpp"
#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/PhysicalConstants.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::physics {

// Суммарный результат от всех двигателей за текущий шаг.
// Используется: physics Dynamics.cpp evaluate, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct ForceTorqueResult {
    // Суммарная сила двигателей в Body frame.
    math::Vector3 forceBody;

    // Та же сила, переведенная в World frame через кватернион ориентации.
    math::Vector3 forceWorld;

    // Суммарный момент сил относительно центра масс в Body frame.
    math::Vector3 torqueBody;

    // Положительная величина расхода топлива, кг/с.
    double propellantMassFlow = 0.0;
};

// Переводит ActuatorCommand в силу, момент и расход топлива.
// Используется: physics Dynamics.cpp evaluate, simulation VisualTelemetry.cpp makeVisualTelemetry.
class ForceTorqueCalculator {
public:
    // Считает главный двигатель и RCS вместе, но контактные силы сюда не входят.
    // Используется: physics Dynamics.cpp evaluate.
    ForceTorqueResult compute(
        const RigidBodyState& state,
        const ActuatorCommand& control,
        const Lander& lander) const;
};

} // namespace lunar::physics
