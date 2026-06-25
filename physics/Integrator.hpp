#pragma once

#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/Dynamics.hpp"
#include "physics/RigidBodyState.hpp"

namespace lunar::physics {

// Интегратор Рунге-Кутты 4-го порядка: делает один физический шаг фиксированной длины.
// Используется: simulation RealtimeSimulation.cpp stepFixed.
class Rk4Integrator {
public:
    // Обновляет state на dt, используя Dynamics::evaluate как правую часть ОДУ.
    // Используется: simulation RealtimeSimulation.cpp stepFixed.
    void step(const Dynamics& dynamics, RigidBodyState& state, const ActuatorCommand& control, double dt) const;
};

} // namespace lunar::physics
