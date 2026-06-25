#pragma once

#include "core/sequence/SequenceHelpers.hpp"

#include <cstddef>
#include <utility>

namespace lunar::physics {

// Команда всех актуаторов на один физический шаг: главный двигатель, кардан
// и массив тяг RCS по индексам конкретных сопел.
// Используется: control LandingAutopilot.cpp computeControl, physics ForceTorque.cpp compute, simulation RealtimeSimulation.cpp stepFixed.
struct ActuatorCommand {
    double mainThrustN = 0.0;
    double gimbalThetaRad = 0.0;
    double gimbalPhiRad = 0.0;
    core::Sequence<double>* rcsThrustsN = core::MakeSequence<double>();

    ActuatorCommand() = default;

    ~ActuatorCommand() {
        core::DeleteSequence(rcsThrustsN);
    }

    ActuatorCommand(const ActuatorCommand& other)
        : mainThrustN(other.mainThrustN),
          gimbalThetaRad(other.gimbalThetaRad),
          gimbalPhiRad(other.gimbalPhiRad),
          rcsThrustsN(core::CloneSequenceOrEmpty(other.rcsThrustsN)) {}

    ActuatorCommand& operator=(const ActuatorCommand& other) {
        if (this == &other) {
            return *this;
        }
        ActuatorCommand copy(other);
        swap(copy);
        return *this;
    }

    ActuatorCommand(ActuatorCommand&& other) noexcept
        : mainThrustN(other.mainThrustN),
          gimbalThetaRad(other.gimbalThetaRad),
          gimbalPhiRad(other.gimbalPhiRad),
          rcsThrustsN(other.rcsThrustsN) {
        other.rcsThrustsN = nullptr;
    }

    ActuatorCommand& operator=(ActuatorCommand&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        core::DeleteSequence(rcsThrustsN);
        mainThrustN = other.mainThrustN;
        gimbalThetaRad = other.gimbalThetaRad;
        gimbalPhiRad = other.gimbalPhiRad;
        rcsThrustsN = other.rcsThrustsN;
        other.rcsThrustsN = nullptr;
        return *this;
    }

    void swap(ActuatorCommand& other) noexcept {
        std::swap(mainThrustN, other.mainThrustN);
        std::swap(gimbalThetaRad, other.gimbalThetaRad);
        std::swap(gimbalPhiRad, other.gimbalPhiRad);
        core::SwapSequencePointers(rcsThrustsN, other.rcsThrustsN);
    }

    // Создает полностью нулевую команду с правильным числом RCS-сопел.
    // Используется: vehicle LanderApi.hpp zeroCommand, simulation RealtimeSimulation.cpp reset.
    static ActuatorCommand zero(std::size_t rcsCount) {
        ActuatorCommand command;
        for (std::size_t i = 0; i < rcsCount; ++i) {
            command.rcsThrustsN->Append(0.0);
        }
        return command;
    }
};

} // namespace lunar::physics
