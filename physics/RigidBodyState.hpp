#pragma once

#include "math/Quaternion.hpp"
#include "math/Vector3.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::physics {

struct RigidBodyState {
    // Положение и скорость центра масс задаются в World frame.
    math::Vector3 positionWorld;
    math::Vector3 velocityWorld;

    // Кватернион хранит ориентацию Body -> World.
    math::Quaternion orientationBodyToWorld;

    // Угловая скорость выражена в Body frame, как и тензор инерции.
    math::Vector3 angularVelocityBody;

    // Текущая масса аппарата: сухая масса + оставшееся топливо.
    double mass = 0.0;

    bool isFinite() const {
        return positionWorld.isFinite() &&
               velocityWorld.isFinite() &&
               orientationBodyToWorld.isFinite() &&
               angularVelocityBody.isFinite() &&
               std::isfinite(mass);
    }

    void normalizeOrientation() {
        orientationBodyToWorld.normalize();
    }
};

struct RigidBodyDerivative {
    // Производные состояния: правая часть системы ОДУ для rigid body.
    math::Vector3 positionDotWorld;
    math::Vector3 velocityDotWorld;
    math::Quaternion orientationDotBodyToWorld;
    math::Vector3 angularVelocityDotBody;
    double massDot = 0.0;
};

inline RigidBodyState addScaledDerivative(
    const RigidBodyState& state,
    const RigidBodyDerivative& derivative,
    double scale) {
    // Вспомогательная операция RK4: state + derivative * scale.
    RigidBodyState result = state;
    result.positionWorld += derivative.positionDotWorld * scale;
    result.velocityWorld += derivative.velocityDotWorld * scale;
    result.orientationBodyToWorld += derivative.orientationDotBodyToWorld * scale;
    result.angularVelocityBody += derivative.angularVelocityDotBody * scale;
    result.mass += derivative.massDot * scale;
    return result;
}

inline RigidBodyDerivative combineDerivatives(
    const RigidBodyDerivative& k1,
    const RigidBodyDerivative& k2,
    const RigidBodyDerivative& k3,
    const RigidBodyDerivative& k4) {

    RigidBodyDerivative result;
    result.positionDotWorld =
        (k1.positionDotWorld + 2.0 * k2.positionDotWorld + 2.0 * k3.positionDotWorld + k4.positionDotWorld) / 6.0;
    result.velocityDotWorld =
        (k1.velocityDotWorld + 2.0 * k2.velocityDotWorld + 2.0 * k3.velocityDotWorld + k4.velocityDotWorld) / 6.0;
    result.orientationDotBodyToWorld =
        (k1.orientationDotBodyToWorld + 2.0 * k2.orientationDotBodyToWorld +
         2.0 * k3.orientationDotBodyToWorld + k4.orientationDotBodyToWorld) * (1.0 / 6.0);
    result.angularVelocityDotBody =
        (k1.angularVelocityDotBody + 2.0 * k2.angularVelocityDotBody +
         2.0 * k3.angularVelocityDotBody + k4.angularVelocityDotBody) / 6.0;
    result.massDot = (k1.massDot + 2.0 * k2.massDot + 2.0 * k3.massDot + k4.massDot) / 6.0;
    return result;
}

} // namespace lunar::physics
