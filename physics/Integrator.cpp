#include "physics/Integrator.hpp"

#include <algorithm>
#include <stdexcept>

namespace lunar::physics {

void Rk4Integrator::step(const Dynamics& dynamics, RigidBodyState& state, const ActuatorCommand& control, double dt) const {
    if (dt <= 0.0) {
        throw std::runtime_error("RK4 step dt must be positive.");
    }

    // Классическая схема RK4: четыре оценки производной на интервале dt.
    const RigidBodyDerivative k1 = dynamics.evaluate(state, control);
    const RigidBodyDerivative k2 = dynamics.evaluate(addScaledDerivative(state, k1, 0.5 * dt), control);
    const RigidBodyDerivative k3 = dynamics.evaluate(addScaledDerivative(state, k2, 0.5 * dt), control);
    const RigidBodyDerivative k4 = dynamics.evaluate(addScaledDerivative(state, k3, dt), control);

    const RigidBodyDerivative combined = combineDerivatives(k1, k2, k3, k4);
    state = addScaledDerivative(state, combined, dt);

    // Физические ограничения после шага: топливо не может уйти ниже сухой массы,
    // а кватернион должен оставаться единичным.
    state.mass = std::max(state.mass, dynamics.dryMass());
    state.normalizeOrientation();
}

} // namespace lunar::physics
