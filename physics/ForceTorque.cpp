#include "physics/ForceTorque.hpp"

namespace lunar::physics {

ForceTorqueResult ForceTorqueCalculator::compute(
    const RigidBodyState& state,
    const ActuatorCommand& control,
    const Lander& lander) const {

    ForceTorqueResult result;

    if (!lander.hasUsablePropellant(state.mass)) {
        return result;
    }

    const MainEngine& mainEngine = lander.mainEngine();

    // Главный двигатель: F = T*n, момент tau = r x F.
    const math::Vector3 mainForceBody =
        mainEngine.forceBody(control.mainThrustN, control.gimbalThetaRad, control.gimbalPhiRad);
    const math::Vector3 mainTorqueBody =
        math::cross(mainEngine.positionBody(), mainForceBody);

    // RCS считается как набор отдельных малых двигателей:
    // суммируем и силы, и моменты каждого thruster.
    const RcsSystem& rcs = lander.rcsSystem();
    const math::Vector3 rcsForceBody = rcs.forceBody(control.rcsThrustsN);
    const math::Vector3 rcsTorqueBody = rcs.torqueBody(control.rcsThrustsN);

    result.forceBody = mainForceBody + rcsForceBody;
    result.forceWorld = state.orientationBodyToWorld.rotateBodyToWorld(result.forceBody);
    result.torqueBody = mainTorqueBody + rcsTorqueBody;

    // Инженерная форма следствия уравнения Мещерского:
    // mdot = T / (Isp*g0), отдельно для главного двигателя и RCS.
    result.propellantMassFlow =
        mainEngine.propellantMassFlow(control.mainThrustN, PhysicalConstants::standardGravity) +
        rcs.propellantMassFlow(control.rcsThrustsN, PhysicalConstants::standardGravity);

    return result;
}

} // namespace lunar::physics
