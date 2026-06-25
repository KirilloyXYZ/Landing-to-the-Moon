#pragma once

#include "core/sequence/Sequence.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/ActuatorCommand.hpp"
#include "physics/rocket/Lander.hpp"

namespace lunar::vehicle {

// Тонкий адаптер вокруг physics::Lander для контроллеров: дает удобные
// операции с командами, не копируя сам аппарат.
// Используется: control LandingAutopilot.cpp computeControl, control GimbalController.cpp compute, simulation RealtimeSimulation.cpp stepFixed.
class LanderApi {
public:
    explicit LanderApi(const physics::Lander& lander)
        : mLander(lander) {}

    const physics::Lander& lander() const {
        return mLander;
    }

    const physics::MainEngine& mainEngine() const {
        return mLander.mainEngine();
    }

    const physics::RcsSystem& rcsSystem() const {
        return mLander.rcsSystem();
    }

    physics::ActuatorCommand zeroCommand() const {
        return physics::ActuatorCommand::zero(mLander.rcsSystem().size());
    }

    core::Sequence<double>* zeroRcsCommands() const {
        return mLander.rcsSystem().zeroCommands();
    }

    void addRcsMode(
        core::Sequence<double>* commands,
        physics::RcsMode mode,
        double commandedThrustN) const {

        mLander.rcsSystem().addMode(commands, mode, commandedThrustN);
    }

    double clampMainEngineThrustN(double thrustN) const {
        return mLander.mainEngine().clampThrust(thrustN);
    }

    math::Vector3 mainEngineThrustDirectionBody(double thetaRad, double phiRad) const {
        return mLander.mainEngine().thrustDirectionBody(thetaRad, phiRad);
    }

    math::Vector3 mainEngineForceBody(const physics::ActuatorCommand& command) const {
        return mLander.mainEngine().forceBody(
            command.mainThrustN,
            command.gimbalThetaRad,
            command.gimbalPhiRad);
    }

    math::Vector3 mainEngineTorqueBody(const physics::ActuatorCommand& command) const {
        return math::cross(mLander.mainEngine().positionBody(), mainEngineForceBody(command));
    }

private:
    const physics::Lander& mLander;
};

} // namespace lunar::vehicle
