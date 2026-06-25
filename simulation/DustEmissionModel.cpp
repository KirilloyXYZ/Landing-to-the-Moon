#include "simulation/DustEmissionModel.hpp"

#include "math/MathUtils.hpp"

#include <algorithm>
#include <cmath>

namespace lunar::simulation {
namespace {

double clamp01(double value) {
    return std::clamp(value, 0.0, 1.0);
}

double smoothstep01(double value) {
    const double t = clamp01(value);
    return t * t * (3.0 - 2.0 * t);
}

math::Vector3 normalizedOrFallback(const math::Vector3& value, const math::Vector3& fallback) {
    const double length = value.norm();
    if (length <= 1.0e-12 || !value.isFinite()) {
        return fallback;
    }
    return value / length;
}

double terrainRoughnessAt(
    const physics::Environment& environment,
    const math::Vector3& pointWorld,
    const math::Vector3& terrainNormalWorld) {

    // Грубость для пыли берем как угол между гладкой сферической вертикалью
    // и реальной нормалью terrain: чем круче локальный рельеф, тем “грязнее” пылевой лист.
    // Используется: simulation DustEmissionModel.cpp compute.
    const physics::LocalSurfaceFrame smoothFrame =
        environment.localSurfaceFrame(pointWorld, math::Vector3::zero());
    const double slope = std::acos(math::clampUnit(math::dot(
        normalizedOrFallback(terrainNormalWorld, smoothFrame.up),
        normalizedOrFallback(smoothFrame.up, math::Vector3::unitY()))));
    return clamp01(slope / (0.5 * math::pi));
}

} // namespace

DustEmissionState DustEmissionModel::compute(
    const physics::Environment& environment,
    const math::Vector3& mainEngineNozzleWorld,
    const math::Vector3& mainEngineDirectionWorld,
    double mainEngineThrustRatio,
    double gearAltitudeM,
    physics::LandingStatus landingStatus,
    const physics::LandingLegContactState& contactState) const {

    // Сначала ищем, где струя главного двигателя пересекает поверхность.
    // Если уже есть контакт ног, источник пыли переносится к средней точке контакта.
    // Используется: simulation VisualTelemetry.cpp makeVisualTelemetry.
    DustEmissionState state;
    state.engineOn = mainEngineThrustRatio > 0.012;

    const physics::LocalSurfaceFrame nozzleFrame =
        environment.terrainSurfaceFrame(mainEngineNozzleWorld, math::Vector3::zero());
    const math::Vector3 plumeDirectionWorld =
        normalizedOrFallback(-mainEngineDirectionWorld, -nozzleFrame.up);
    const double plumeApproach =
        std::max(0.18, -math::dot(plumeDirectionWorld, nozzleFrame.up));
    state.plumeGroundDistanceM = std::max(0.0, nozzleFrame.height) / plumeApproach;

    const math::Vector3 plumeImpactWorld =
        mainEngineNozzleWorld + plumeDirectionWorld * state.plumeGroundDistanceM;
    const physics::LocalSurfaceFrame impactFrame =
        environment.terrainSurfaceFrame(plumeImpactWorld, math::Vector3::zero());

    state.originWorld = contactState.hasContact()
        ? contactState.averageContactPointWorld
        : plumeImpactWorld - impactFrame.height * impactFrame.up;
    state.directionWorld = contactState.hasContact()
        ? normalizedOrFallback(contactState.averageNormalWorld, impactFrame.up)
        : normalizedOrFallback(impactFrame.up, nozzleFrame.up);
    state.terrainRoughness = terrainRoughnessAt(environment, state.originWorld, state.directionWorld);

    const bool landed =
        landingStatus == physics::LandingStatus::LandedSoft ||
        landingStatus == physics::LandingStatus::LandedHard;
    if (landed && !state.engineOn) {
        return state;
    }

    const double altitude = std::max(0.0, gearAltitudeM);
    const double highAltitudeFactor = smoothstep01((150.0 - altitude) / 150.0);
    const double midAltitudeFactor = smoothstep01((60.0 - altitude) / 60.0);
    const double lowAltitudeFactor = smoothstep01((20.0 - altitude) / 20.0);
    const double plumeGroundFactor = smoothstep01((150.0 - state.plumeGroundDistanceM) / 150.0);
    const double roughnessFactor = 0.86 + 0.28 * state.terrainRoughness;
    const double throttleFactor = clamp01(mainEngineThrustRatio);

    const double plumeDust = throttleFactor * plumeGroundFactor * roughnessFactor *
        (0.24 * highAltitudeFactor + 0.72 * midAltitudeFactor + 1.22 * lowAltitudeFactor);

    // Первое касание дает короткий всплеск пыли даже при почти выключенном двигателе:
    // это не plume, а выброс от footpad-ов и сжатия грунта.
    // Используется: simulation DustEmissionModel.cpp compute.
    if (landingStatus == physics::LandingStatus::FirstContact) {
        state.touchdownBurst =
            std::min(1.0, 0.26 + contactState.maxNormalForceN / 6'000.0);
    } else if (landingStatus == physics::LandingStatus::Settling) {
        state.touchdownBurst =
            std::min(0.10, contactState.maxNormalForceN / 18'000.0);
    }
    const double contactDust = contactState.hasContact()
        ? std::min(0.24, 0.025 + contactState.maxNormalForceN / 16'000.0)
        : 0.0;

    state.intensity = clamp01(plumeDust + contactDust + 0.42 * state.touchdownBurst);
    state.active = state.intensity > 0.01;

    if (!state.active) {
        return state;
    }

    state.sourceRadiusM = 1.4 + 6.2 * throttleFactor + 3.0 * lowAltitudeFactor;
    state.maxRadiusM = 16.0 + 58.0 * highAltitudeFactor + 68.0 * midAltitudeFactor +
        54.0 * lowAltitudeFactor + 44.0 * state.touchdownBurst;
    state.sheetSpeedMps = 10.0 + 58.0 * state.intensity + 14.0 * throttleFactor +
        10.0 * lowAltitudeFactor + 7.0 * state.touchdownBurst;
    state.layerHeightM = 0.32 + 1.70 * state.intensity + 1.15 * lowAltitudeFactor +
        0.58 * state.terrainRoughness + 0.75 * state.touchdownBurst;
    state.decayRate = 0.30 + 0.72 * (1.0 - state.intensity) + 0.32 * (1.0 - throttleFactor);
    state.radiusM = state.maxRadiusM;
    return state;
}

} // namespace lunar::simulation
