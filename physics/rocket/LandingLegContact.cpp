#include "physics/rocket/LandingLegContact.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lunar::physics {
namespace {

const double kHugeClearanceM = 1.0e100;
const double kContactBroadPhaseMarginM = 12.0;

math::Vector3 normalizedOrFallback(const math::Vector3& value, const math::Vector3& fallback) {
    const double length = value.norm();
    if (length <= 1.0e-12 || !value.isFinite()) {
        return fallback;
    }
    return value / length;
}

void validateConfig(const LandingLegContactConfig& config) {
    if (config.stiffnessNPerM <= 0.0) {
        throw std::runtime_error("Landing leg contact stiffness must be positive.");
    }
    if (config.dampingNSPerM < 0.0) {
        throw std::runtime_error("Landing leg contact damping must be non-negative.");
    }
    if (config.maxCompressionM <= 0.0) {
        throw std::runtime_error("Landing leg contact max compression must be positive.");
    }
    if (config.maxNormalForceN <= 0.0) {
        throw std::runtime_error("Landing leg contact max normal force must be positive.");
    }
    if (config.contactToleranceM < 0.0) {
        throw std::runtime_error("Landing leg contact tolerance must be non-negative.");
    }
}

} // namespace

LandingLegContactModel::LandingLegContactModel(LandingLegContactConfig config)
    : mConfig(config) {
    validateConfig(mConfig);
}

LandingLegContactState LandingLegContactModel::compute(
    const RigidBodyState& state,
    const Lander& lander,
    const Environment& environment) const {

    // Каждая посадочная точка проверяется отдельно: если footpad ниже terrain
    // или в пределах tolerance, считаем сжатие пружины и демпфер по скорости ноги.
    // Используется: physics Dynamics.cpp contactState, simulation RealtimeSimulation.cpp updateLandingReportFromState.
    LandingLegContactState result;
    result.minFootClearanceM = kHugeClearanceM;

    const core::Sequence<math::Vector3>* contactPointsBody =
        lander.geometry().landingContactPointsBody();

    const double centerClearanceM = environment.terrainClearance(state.positionWorld);
    const double contactRadiusM = lander.geometry().contactBoundingRadius();
    if (centerClearanceM > contactRadiusM + kContactBroadPhaseMarginM) {
        result.minFootClearanceM = centerClearanceM - contactRadiusM;
        return result;
    }

    const math::Vector3 angularVelocityWorld =
        state.orientationBodyToWorld.rotateBodyToWorld(state.angularVelocityBody);

    math::Vector3 normalSum;
    math::Vector3 contactPointSum;

    for (int i = 0; i < contactPointsBody->GetLength(); ++i) {
        const math::Vector3& pointBody = contactPointsBody->Get(i);
        const math::Vector3 armWorld =
            state.orientationBodyToWorld.rotateBodyToWorld(pointBody);
        const math::Vector3 pointWorld = state.positionWorld + armWorld;
        const double clearanceM = environment.terrainClearance(pointWorld);

        LandingLegContactPointState point;
        point.index = static_cast<std::size_t>(i);
        point.pointBody = pointBody;

        result.minFootClearanceM = std::min(result.minFootClearanceM, clearanceM);

        if (clearanceM <= mConfig.contactToleranceM) {
            const math::Vector3 footVelocityWorld =
                state.velocityWorld + math::cross(angularVelocityWorld, armWorld);
            const LocalSurfaceFrame surfaceFrame =
                environment.terrainSurfaceFrame(pointWorld, footVelocityWorld);
            point.normalWorld = normalizedOrFallback(surfaceFrame.up, math::Vector3::unitY());
            point.compressionM = std::max(0.0, -clearanceM);
            const double compressionRateMps =
                std::max(0.0, -math::dot(footVelocityWorld, point.normalWorld));

            // Нормальная сила = k*x + c*v, но сверху ограничена прочностью ноги.
            // Если уперлись в лимит, landing report потом классифицирует это как разрушение.
            // Используется: physics LandingLegContact.cpp compute.
            const double unclampedForce =
                mConfig.stiffnessNPerM * point.compressionM +
                mConfig.dampingNSPerM * compressionRateMps;
            double normalForceN = std::max(0.0, unclampedForce);
            if (normalForceN > mConfig.maxNormalForceN) {
                normalForceN = mConfig.maxNormalForceN;
                result.forceLimitExceeded = true;
            }

            const math::Vector3 forceWorld = point.normalWorld * normalForceN;

            ++result.feetInContactCount;
            result.maxCompressionM = std::max(result.maxCompressionM, point.compressionM);
            result.maxNormalForceN = std::max(result.maxNormalForceN, normalForceN);
            result.totalForceWorld += forceWorld;
            result.totalTorqueBody += state.orientationBodyToWorld.rotateWorldToBody(
                math::cross(armWorld, forceWorld));
            // Средняя точка и нормаль нужны не для динамики, а для dust/visual telemetry.
            // Используется: simulation DustEmissionModel.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry.
            normalSum += point.normalWorld;
            contactPointSum += pointWorld;

            if (point.compressionM > mConfig.maxCompressionM) {
                result.compressionLimitExceeded = true;
            }
        }

        result.points->Append(point);
    }

    if (!std::isfinite(result.minFootClearanceM)) {
        result.minFootClearanceM = 0.0;
    }

    if (result.feetInContactCount > 0) {
        result.averageContactPointWorld =
            contactPointSum / static_cast<double>(result.feetInContactCount);
        result.averageNormalWorld = normalizedOrFallback(normalSum, math::Vector3::unitY());
    }

    return result;
}

} // namespace lunar::physics
