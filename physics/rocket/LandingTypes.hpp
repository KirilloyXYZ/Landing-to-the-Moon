#pragma once

#include "math/MathUtils.hpp"

namespace lunar::physics {

// Численные метрики посадки в текущем состоянии аппарата.
// Используется: physics LandingChecker.cpp computeMetrics, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct LandingMetrics {
    // Основная высота оставлена для старого имени, но теперь это клиренс шасси
    // над рельефом, а не высота центра масс.
    double height = 0.0;
    double centerOfMassHeight = 0.0;
    double gearHeight = 0.0;
    double verticalSpeed = 0.0;
    double horizontalSpeed = 0.0;
    double totalSpeed = 0.0;
    double distanceToTarget = 0.0;
    double tiltAngle = 0.0;
    double angularSpeed = 0.0;
    int feetInContactCount = 0;
    double minFootClearance = 0.0;
    double maxLegCompression = 0.0;
    double maxContactForce = 0.0;
};

// Пороги, по которым касание классифицируется как мягкое, жесткое,
// опрокидывание или разрушение.
// Используется: physics LandingChecker.cpp classifyTouchdown, simulation RealtimeSimulation.hpp RealtimeSimulationConfig.
struct LandingCriteria {
    // Мягкая посадка: все параметры должны быть внутри этих пределов.
    double maxSoftAbsVerticalSpeed = 2.0;
    double maxSoftHorizontalSpeed = 1.0;
    double maxSoftDistanceToTarget = 10.0;
    double maxSoftTiltAngle = math::degToRad(5.0);
    double maxSoftAngularSpeed = math::degToRad(2.0);

    // Жесткая, но еще не разрушительная посадка.
    double maxHardAbsVerticalSpeed = 6.0;
    double maxHardHorizontalSpeed = 4.0;
    double maxHardTiltAngle = math::degToRad(15.0);
    double maxHardAngularSpeed = math::degToRad(8.0);

    // Опрокидывание: аппарат коснулся поверхности с слишком большим наклоном.
    double tipOverTiltAngle = math::degToRad(25.0);

    // Разрушение: превышены предельные скорости/наклоны касания.
    double maxSurvivableAbsVerticalSpeed = 10.0;
    double maxSurvivableHorizontalSpeed = 8.0;
    double maxSurvivableTiltAngle = math::degToRad(45.0);
    double maxSurvivableAngularSpeed = math::degToRad(20.0);

};

// Итоговый статус посадки и несколько промежуточных runtime-состояний.
// Используется: physics LandingChecker.cpp check, simulation RealtimeSimulation.cpp isTerminal, bindings PyLunarModule.cpp PYBIND11_MODULE.
enum LandingStatus {
    Flying,
    FirstContact,
    Settling,
    LandedSoft,
    LandedHard,
    TippedOver,
    Destroyed,
    OutOfFuel,
    Timeout
};

// Отчет landing checker-а: статус плюс метрики и флаги топлива/касания.
// Используется: simulation RealtimeSimulation.cpp updateLandingReportFromState, simulation VisualTelemetry.cpp makeVisualTelemetry.
struct LandingReport {
    LandingStatus status = LandingStatus::Flying;
    LandingMetrics metrics;
    bool hasFuelRemaining = true;
    bool touchdown = false;
};

inline bool isTerminalLandingStatus(LandingStatus status) {
    return status != LandingStatus::Flying &&
           status != LandingStatus::FirstContact &&
           status != LandingStatus::Settling;
}

} // namespace lunar::physics
