#include "control/RcsTorqueAllocator.hpp"

#include "physics/rocket/RcsSystem.hpp"

#include <cmath>

namespace lunar::control {
namespace {

void addAxis(
    core::Sequence<double>* commands,
    const vehicle::LanderApi& lander,
    double desiredTorque,
    double torquePerNewton,
    physics::RcsMode positiveMode,
    physics::RcsMode negativeMode) {

    if (torquePerNewton <= 0.0 || desiredTorque == 0.0) {
        return;
    }

    const double thrust = std::abs(desiredTorque) / torquePerNewton;
    lander.addRcsMode(
        commands,
        desiredTorque > 0.0 ? positiveMode : negativeMode,
        thrust);
}

} // namespace

core::Sequence<double>* RcsTorqueAllocator::allocate(
    const vehicle::LanderApi& lander,
    const math::Vector3& desiredTorqueBody) const {

    core::Sequence<double>* commands = lander.zeroRcsCommands();
    const physics::RcsSystem& rcs = lander.rcsSystem();

    addAxis(
        commands,
        lander,
        desiredTorqueBody.x,
        2.0 * rcs.verticalArm(),
        physics::RcsMode::RollPositive,
        physics::RcsMode::RollNegative);

    addAxis(
        commands,
        lander,
        desiredTorqueBody.z,
        2.0 * rcs.verticalArm(),
        physics::RcsMode::PitchPositive,
        physics::RcsMode::PitchNegative);

    addAxis(
        commands,
        lander,
        desiredTorqueBody.y,
        4.0 * rcs.horizontalArm(),
        physics::RcsMode::YawPositive,
        physics::RcsMode::YawNegative);

    return commands;
}

} // namespace lunar::control
