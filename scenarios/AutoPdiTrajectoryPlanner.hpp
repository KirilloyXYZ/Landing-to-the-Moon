#pragma once

#include "physics/PhysicalConstants.hpp"
#include "physics/RigidBodyState.hpp"
#include "scenarios/LandingSiteFrame.hpp"
#include "scenarios/PdiTrajectoryPlan.hpp"

namespace lunar::scenarios {

// Настройки авто-планировщика PDI: из начального состояния он сам подбирает
// контрольные точки, длительность и допустимые наклоны.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory, scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan.
struct AutoPdiPlannerConfig {
    double sampleInterval = 0.25;

    // Политика длительности. Абсолютные времена выводятся из торможения,
    // снижения и запаса топлива, а не забиты константами сценария.
    double minDurationFactor = 0.85;
    double nominalDurationFactor = 1.05;
    double maxDurationFactor = 1.35;
    double fuelDurationSafetyFactor = 0.80;

    // Ручные переопределения ускорений. Значения <= 0 означают:
    // планировщик сам выводит пределы из тяги, массы, гравитации и наклона.
    double maxHorizontalAcceleration = 0.0;
    double maxVerticalAcceleration = 0.0;
    double horizontalAccelReserve = 0.75;
    double verticalAccelReserve = 0.75;

    // Аппарат и топливо, которыми ограничивается сгенерированная длительность.
    double dryMass = physics::PhysicalConstants::dryMass;
    double mainEngineMaxThrust = physics::PhysicalConstants::mainEngineMaxThrust;
    double mainEngineIsp = physics::PhysicalConstants::mainEngineIsp;
    double gravityEstimate = physics::defaultMoonSurfaceGravity();

    // Проверки допустимости начального состояния.
    double minInitialRange = 100.0;
    double minInitialAltitudeAboveTerminalEntry = 100.0;

    // Правила оценки общей длительности траектории.
    double minHorizontalPlanningAcceleration = 0.35;
    double horizontalAccelerationTimeFactor = 0.55;
    double minHorizontalClosureSpeed = 40.0;
    double horizontalClosureSpeedFactor = 0.45;
    double verticalDescentRateEstimate = 14.0;

    // Времена ключевых gate-точек: доли считаются от общей длительности.
    double highGateTimeFraction = 0.30;
    double approachGateTimeFraction = 0.50;
    double preCaptureTimeBlend = 0.50;
    double verticalCaptureTimeFraction = 0.78;
    double terminalEntryTimeFraction = 0.89;

    // Высоты ключевых gate-точек.
    double terminalEntryAltitude = 80.0;
    double touchdownAltitude = 0.0;
    double minVerticalCaptureAltitude = 250.0;
    double maxVerticalCaptureAltitude = 650.0;

    // Как планировщик выбирает высоты gate-точек.
    double highGateAltitudeFraction = 0.35;
    double minHighGateAltitude = 2400.0;
    double maxHighGateAltitudeFraction = 0.65;
    double approachGateAltitudeFraction = 0.13;
    double minApproachGateAltitude = 900.0;
    double highToApproachAltitudeGap = 300.0;
    double preCaptureAltitudeFraction = 0.065;
    double minPreCaptureAltitude = 420.0;
    double approachToPreCaptureAltitudeGap = 180.0;
    double verticalCaptureAltitudeFraction = 0.035;
    double preCaptureToVerticalCaptureAltitudeGap = 100.0;

    // Ограничения вертикальной скорости снижения. Сначала скорость выводится
    // из высот и времен сегментов, потом зажимается этими пределами.
    double highGateVerticalSpeed = -26.0;
    double approachGateVerticalSpeed = -7.0;
    double preCaptureVerticalSpeed = -3.2;
    double verticalCaptureVerticalSpeed = -1.6;
    double terminalVerticalSpeed = -0.90;
    double touchdownVerticalSpeed = -0.85;

    // Необязательные пределы горизонтальной скорости в gate-точках.
    // Цели выводятся из дальности и тормозного конверта, затем зажимаются.
    double highGateSpeedFraction = 0.52;
    double approachGateSpeedFraction = 0.16;
    double preCaptureSpeedFraction = 0.023;

    // Ограничения по горизонтальной дальности до цели.
    double minPreCaptureRange = 80.0;
    double minGateRangeGap = 120.0;

    // Как планировщик раскладывает дальность между gate-точками.
    double highGateRangeFraction = 0.24;
    double approachGateRangeFraction = 0.056;
    double preCaptureRangeFraction = 0.010;
    double minHighGateRangeFraction = 0.18;
    double maxHighGateRangeFraction = 0.65;
    double minApproachGateRangeFraction = 0.035;

    // Ограничения длительности отдельных сегментов.
    double minSegmentTime = 25.0;
    double maxTerminalSegmentTime = 140.0;
    double maxVerticalCaptureToTerminalTime = 180.0;

    // Защита от траектории, похожей на зависание без настоящего снижения.
    double maxAllowedHoverLikeTime = 180.0;

    // Профиль допустимого и запланированного наклона.
    double startMaxTiltDeg = 45.0;
    double startPlannedTiltDeg = 42.0;
    double highGateMaxTiltDeg = 30.0;
    double highGatePlannedTiltDeg = 26.0;
    double approachGateMaxTiltDeg = 18.0;
    double approachGatePlannedTiltDeg = 14.0;
    double preCaptureMaxTiltDeg = 10.0;
    double preCapturePlannedTiltDeg = 8.0;
    double verticalCaptureMaxTiltDeg = 12.0;
    double verticalCapturePlannedTiltDeg = 4.0;
    double terminalEntryMaxTiltDeg = 8.0;
    double terminalEntryPlannedTiltDeg = 2.0;
    double touchdownMaxTiltDeg = 4.0;
    double touchdownPlannedTiltDeg = 0.5;
};

// Диагностика того, как планировщик пришел к траектории: скорости, времена,
// ограничения по топливу и итоговые gate-точки.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory, scenarios NearOrbitalDescent.cpp configureNearOrbitalTrajectoryTracker, tests core_smoke_tests.cpp testNearOrbitalPlanAndTelemetryStayRich.
struct AutoPdiPlannerDiagnostics {
    double initialRange = 0.0;
    double initialAltitude = 0.0;
    double initialHorizontalSpeed = 0.0;
    double initialVerticalSpeed = 0.0;

    double gravityMagnitude = 0.0;
    double hoverThrottleRatio = 0.0;
    double maxThrustAcceleration = 0.0;
    double maxHorizontalAcceleration = 0.0;
    double maxUpwardVerticalAcceleration = 0.0;

    double safeHorizontalAcceleration = 0.0;
    double safeVerticalAcceleration = 0.0;

    double estimatedHorizontalBrakingTime = 0.0;
    double estimatedHorizontalStoppingDistance = 0.0;

    double horizontalTimeEstimate = 0.0;
    double verticalTimeEstimate = 0.0;
    double horizontalBrakingDistanceTimeEstimate = 0.0;
    double verticalGateFeasibilityTimeEstimate = 0.0;
    double fuelBudgetMaxDuration = 0.0;
    double fuelBudgetSafeDuration = 0.0;
    double rawDuration = 0.0;
    double minDuration = 0.0;
    double nominalDuration = 0.0;
    double maxDuration = 0.0;
    double requestedDuration = 0.0;
    double totalDuration = 0.0;

    double highGateTime = 0.0;
    double approachGateTime = 0.0;
    double preCaptureTime = 0.0;
    double verticalCaptureTime = 0.0;
    double terminalEntryTime = 0.0;
    double touchdownTime = 0.0;

    double highGateRange = 0.0;
    double approachGateRange = 0.0;
    double preCaptureRange = 0.0;

    double highGateHorizontalSpeed = 0.0;
    double approachGateHorizontalSpeed = 0.0;
    double preCaptureHorizontalSpeed = 0.0;

    double highGateVerticalSpeed = 0.0;
    double approachGateVerticalSpeed = 0.0;
    double preCaptureVerticalSpeed = 0.0;
    double verticalCaptureVerticalSpeed = 0.0;
    double terminalVerticalSpeed = 0.0;
    double touchdownVerticalSpeed = 0.0;

    double highGateAltitude = 0.0;
    double approachGateAltitude = 0.0;
    double preCaptureAltitude = 0.0;
    double verticalCaptureAltitude = 0.0;
};

// Готовый результат планировщика: профиль knot-ов и уже дискретизированная
// опорную траекторию для трекера.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan, tests core_smoke_tests.cpp testNearOrbitalPlanAndTelemetryStayRich.
struct AutoPdiTrajectoryPlan {
    PdiTrajectoryPlan plan;
    AutoPdiPlannerDiagnostics diagnostics;
};

// Строит PDI-траекторию из начального состояния без ручного списка knot-ов.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan.
AutoPdiTrajectoryPlan planAutoPdiTrajectory(
    const LandingSiteFrame& siteFrame,
    const physics::RigidBodyState& initialState,
    const AutoPdiPlannerConfig& config = {});

} // namespace lunar::scenarios
