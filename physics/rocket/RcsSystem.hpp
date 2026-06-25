#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "physics/PhysicalConstants.hpp"
#include "physics/rocket/RcsThruster.hpp"

#include <cstddef>

namespace lunar::physics {

// Дискретные управляющие режимы RCS: автопилот говорит “дать roll/pitch/yaw”,
// а RcsSystem раскладывает это по конкретным соплам.
// Используется: control RcsTorqueAllocator.cpp allocate, physics RcsSystem.cpp addMode.
enum class RcsMode {
    RollPositive,
    RollNegative,
    PitchPositive,
    PitchNegative,
    YawPositive,
    YawNegative
};

// Набор RCS-сопел и таблица, какие сопла включаются для каждого момента.
// Используется: physics Lander.hpp Lander, control RcsTorqueAllocator.cpp allocate, simulation VisualTelemetry.cpp makeVisualTelemetry.
class RcsSystem {
public:
    RcsSystem();
    ~RcsSystem();
    RcsSystem(const RcsSystem& other);
    RcsSystem& operator=(const RcsSystem& other);
    RcsSystem(RcsSystem&& other) noexcept;
    RcsSystem& operator=(RcsSystem&& other) noexcept;

    explicit RcsSystem(core::Sequence<RcsThruster>* thrusters);
    RcsSystem(
        core::Sequence<RcsThruster>* thrusters,
        double horizontalArm,
        double verticalArm);

    // Штатная симметричная схема из восьми сопел вокруг аппарата.
    // Используется: vehicle DefaultLander.cpp defaultRcsSystem.
    static RcsSystem symmetricEightThrusterLayout(
        double horizontalArm = PhysicalConstants::rcsHorizontalArm,
        double verticalArm = PhysicalConstants::rcsVerticalArm,
        double maxThrust = PhysicalConstants::rcsMaxThrust,
        double specificImpulse = PhysicalConstants::rcsIsp);

    std::size_t size() const;
    const core::Sequence<RcsThruster>* thrusters() const;
    double horizontalArm() const;
    double verticalArm() const;
    core::Sequence<double>* zeroCommands() const;
    // Добавляет режим к уже существующему массиву команд; так allocator может
    // суммировать несколько осей вращения в одном кадре.
    // Используется: control RcsTorqueAllocator.cpp allocate, tests core_smoke_tests.cpp testVehicleRcsAndEngineCommands.
    void addMode(
        core::Sequence<double>* commands,
        RcsMode mode,
        double commandedThrust) const;
    math::Vector3 forceBody(const core::Sequence<double>* commandedThrusts) const;
    math::Vector3 torqueBody(const core::Sequence<double>* commandedThrusts) const;
    double propellantMassFlow(
        const core::Sequence<double>* commandedThrusts,
        double standardGravity) const;

private:
    double clampModeThrust(double commandedThrust) const;
    void ensureCommandSize(core::Sequence<double>* commands) const;
    void addToThruster(
        core::Sequence<double>* commands,
        std::size_t index,
        double thrust) const;
    static double commandAt(
        const core::Sequence<double>* commands,
        std::size_t index);

    core::Sequence<RcsThruster>* mThrusters = nullptr;
    double mHorizontalArm = PhysicalConstants::rcsHorizontalArm;
    double mVerticalArm = PhysicalConstants::rcsVerticalArm;
};

} // namespace lunar::physics
