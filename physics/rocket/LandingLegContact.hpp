#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/RigidBodyState.hpp"

#include <cstddef>
#include <utility>

namespace lunar::physics {

// Настройки пружинно-демпферной модели ног: жесткость, демпфирование,
// предел сжатия и предел нормальной силы.
// Используется: simulation RealtimeSimulation.hpp RealtimeSimulationConfig, physics LandingLegContact.cpp LandingLegContactModel.
struct LandingLegContactConfig {
    double stiffnessNPerM = 14'000.0;
    double dampingNSPerM = 5'200.0;
    double maxCompressionM = 0.80;
    double maxNormalForceN = 60'000.0;
    double contactToleranceM = 1.0e-5;
};

// Состояние одной контактной точки шасси в текущем кадре.
// Используется: physics LandingLegContact.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct LandingLegContactPointState {
    std::size_t index = 0;
    math::Vector3 pointBody;
    math::Vector3 normalWorld = math::Vector3::unitY();
    double compressionM = 0.0;
};

// Суммарный отчет контакта всех ног: силы, моменты, сжатие и флаги превышений.
// Используется: physics Dynamics.cpp contactState, simulation RealtimeSimulation.cpp enrichReportWithContact, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct LandingLegContactState {
    core::Sequence<LandingLegContactPointState>* points =
        core::MakeSequence<LandingLegContactPointState>();
    math::Vector3 totalForceWorld;
    math::Vector3 totalTorqueBody;
    math::Vector3 averageContactPointWorld;
    math::Vector3 averageNormalWorld = math::Vector3::unitY();
    double minFootClearanceM = 0.0;
    double maxCompressionM = 0.0;
    double maxNormalForceN = 0.0;
    int feetInContactCount = 0;
    bool compressionLimitExceeded = false;
    bool forceLimitExceeded = false;

    LandingLegContactState() = default;

    ~LandingLegContactState() {
        core::DeleteSequence(points);
    }

    LandingLegContactState(const LandingLegContactState& other)
        : points(core::CloneSequenceOrEmpty(other.points)),
          totalForceWorld(other.totalForceWorld),
          totalTorqueBody(other.totalTorqueBody),
          averageContactPointWorld(other.averageContactPointWorld),
          averageNormalWorld(other.averageNormalWorld),
          minFootClearanceM(other.minFootClearanceM),
          maxCompressionM(other.maxCompressionM),
          maxNormalForceN(other.maxNormalForceN),
          feetInContactCount(other.feetInContactCount),
          compressionLimitExceeded(other.compressionLimitExceeded),
          forceLimitExceeded(other.forceLimitExceeded) {}

    LandingLegContactState& operator=(const LandingLegContactState& other) {
        if (this == &other) {
            return *this;
        }
        LandingLegContactState copy(other);
        swap(copy);
        return *this;
    }

    LandingLegContactState(LandingLegContactState&& other) noexcept
        : points(other.points),
          totalForceWorld(other.totalForceWorld),
          totalTorqueBody(other.totalTorqueBody),
          averageContactPointWorld(other.averageContactPointWorld),
          averageNormalWorld(other.averageNormalWorld),
          minFootClearanceM(other.minFootClearanceM),
          maxCompressionM(other.maxCompressionM),
          maxNormalForceN(other.maxNormalForceN),
          feetInContactCount(other.feetInContactCount),
          compressionLimitExceeded(other.compressionLimitExceeded),
          forceLimitExceeded(other.forceLimitExceeded) {
        other.points = nullptr;
    }

    LandingLegContactState& operator=(LandingLegContactState&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        core::DeleteSequence(points);
        points = other.points;
        other.points = nullptr;
        totalForceWorld = other.totalForceWorld;
        totalTorqueBody = other.totalTorqueBody;
        averageContactPointWorld = other.averageContactPointWorld;
        averageNormalWorld = other.averageNormalWorld;
        minFootClearanceM = other.minFootClearanceM;
        maxCompressionM = other.maxCompressionM;
        maxNormalForceN = other.maxNormalForceN;
        feetInContactCount = other.feetInContactCount;
        compressionLimitExceeded = other.compressionLimitExceeded;
        forceLimitExceeded = other.forceLimitExceeded;
        return *this;
    }

    void swap(LandingLegContactState& other) noexcept {
        core::SwapSequencePointers(points, other.points);
        std::swap(totalForceWorld, other.totalForceWorld);
        std::swap(totalTorqueBody, other.totalTorqueBody);
        std::swap(averageContactPointWorld, other.averageContactPointWorld);
        std::swap(averageNormalWorld, other.averageNormalWorld);
        std::swap(minFootClearanceM, other.minFootClearanceM);
        std::swap(maxCompressionM, other.maxCompressionM);
        std::swap(maxNormalForceN, other.maxNormalForceN);
        std::swap(feetInContactCount, other.feetInContactCount);
        std::swap(compressionLimitExceeded, other.compressionLimitExceeded);
        std::swap(forceLimitExceeded, other.forceLimitExceeded);
    }

    bool hasContact() const { return feetInContactCount > 0; }
};

// Модель контакта шасси с рельефом: каждая нога работает как пружина с демпфером.
// Используется: physics Dynamics.cpp contactState.
class LandingLegContactModel {
public:
    explicit LandingLegContactModel(LandingLegContactConfig config = {});

    // Считает контактные силы по текущему положению аппарата и terrain surface frame.
    // Используется: physics Dynamics.cpp contactState.
    LandingLegContactState compute(
        const RigidBodyState& state,
        const Lander& lander,
        const Environment& environment) const;

private:
    LandingLegContactConfig mConfig;
};

} // namespace lunar::physics
