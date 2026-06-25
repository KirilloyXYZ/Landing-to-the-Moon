#pragma once

#include "math/Vector3.hpp"
#include "physics/Environment.hpp"
#include "physics/rocket/LandingLegContact.hpp"
#include "physics/rocket/LandingTypes.hpp"

namespace lunar::simulation {

// Параметры пылевого следа в физическом смысле: где рождается пыль,
// насколько она сильная и как быстро расползается по поверхности.
// Используется: simulation DustEmissionModel.cpp compute, simulation VisualTelemetry.cpp makeVisualTelemetry, visual scene.py update.
struct DustEmissionState {
    bool active = false;
    double intensity = 0.0;
    math::Vector3 originWorld = math::Vector3::zero();
    math::Vector3 directionWorld = math::Vector3::unitY();
    double radiusM = 0.0;
    double sourceRadiusM = 0.0;
    double sheetSpeedMps = 0.0;
    double maxRadiusM = 0.0;
    double layerHeightM = 0.0;
    double decayRate = 0.0;
    double plumeGroundDistanceM = 0.0;
    double terrainRoughness = 0.0;
    bool engineOn = false;
    double touchdownBurst = 0.0;
};

// Маленькая модель связи “тяга около грунта -> пыль”: она не рисует частицы,
// а только выдает стабильные параметры для визуального слоя.
// Используется: simulation VisualTelemetry.cpp makeVisualTelemetry, visual scene.py update.
class DustEmissionModel {
public:
    // Считает состояние пыли для текущего кадра по тяге, высоте шасси и контакту ног.
    // Используется: simulation VisualTelemetry.cpp makeVisualTelemetry.
    DustEmissionState compute(
        const physics::Environment& environment,
        const math::Vector3& mainEngineNozzleWorld,
        const math::Vector3& mainEngineDirectionWorld,
        double mainEngineThrustRatio,
        double gearAltitudeM,
        physics::LandingStatus landingStatus,
        const physics::LandingLegContactState& contactState) const;
};

} // namespace lunar::simulation
