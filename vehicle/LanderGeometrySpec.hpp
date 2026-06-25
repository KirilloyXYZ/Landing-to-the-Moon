#pragma once

#include "core/sequence/Sequence.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/LanderGeometry.hpp"

namespace lunar::vehicle {

// Размеры корпуса визуальной модели: это не физика контакта, а “чертеж”
// для генерации примитивов lander-а.
// Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives, vehicle LanderGeometrySpec.cpp defaultLanderGeometrySpec.
struct LanderBodyGeometrySpec {
    math::Vector3 descentStageCenter{0.0, -1.08, 0.0};
    double descentStageBottomRadius = 0.92;
    double descentStageTopRadius = 1.04;
    double descentStageHeight = 0.38;

    math::Vector3 descentCoreCenter{0.0, -0.69, 0.0};
    double descentCoreBottomRadius = 0.54;
    double descentCoreTopRadius = 0.76;
    double descentCoreHeight = 0.66;

    math::Vector3 deckCenter{0.0, -0.79, 0.0};
    double deckRadius = 1.00;
    double deckHeight = 0.082;
    math::Vector3 upperDeckCenter{0.0, -0.60, 0.0};
    double upperDeckRadius = 0.78;
    double upperDeckHeight = 0.045;
    double deckRimRadiusScale = 1.035;
    double deckRimYOffset = -0.018;
    double deckRimHeightScale = 0.72;
    int deckPanelCount = 4;
    math::Vector3 deckPanelSize{0.52, 0.030, 0.18};
    double deckPanelRadiusScale = 0.48;
    double deckPanelYOffsetScale = 0.62;
    double deckRailRadius = 0.018;
    double deckRailRadiusScale = 0.70;
    double deckRailYOffsetScale = 0.92;
    double deckRailHalfAngleRad = 0.18;

    math::Vector3 ascentStageCenter{0.0, 0.48, 0.0};
    double ascentStageBottomRadius = 0.42;
    double ascentStageTopRadius = 0.50;
    double ascentStageHeight = 1.86;

    math::Vector3 collarCenter{0.0, 1.40, 0.0};
    double collarRadius = 0.53;
    double collarHeight = 0.095;

    math::Vector3 cabinCenter{0.0, 1.72, 0.07};
    math::Vector3 cabinSize{0.72, 0.78, 0.58};

    math::Vector3 neckCenter{0.0, 2.18, 0.02};
    double neckRadius = 0.23;
    double neckHeight = 0.34;

    math::Vector3 noseCenter{0.0, 2.49, 0.02};
    double noseBottomRadius = 0.11;
    double noseTopRadius = 0.31;
    double noseHeight = 0.56;

    math::Vector3 hatchCenter{0.0, 1.42, 0.418};
    double hatchRadius = 0.19;
    double hatchHeight = 0.070;
    double hatchFrameRadiusScale = 1.13;
    double hatchFrameHeightScale = 0.52;
    double hatchFrameDepthOffset = -0.010;

    math::Vector3 leftEquipmentBayCenter{-0.45, 0.42, 0.26};
    math::Vector3 rightEquipmentBayCenter{0.45, 0.42, 0.26};
    math::Vector3 equipmentBaySize{0.12, 0.46, 0.20};
};

// Геометрия посадочных ног: одновременно задает визуальные стойки и точки,
// из которых собирается физическая LanderGeometry.
// Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives, vehicle LanderGeometrySpec.cpp landingContactPointsFromSpec, simulation RealtimeSimulation.cpp snapToSurfaceIfTouchdown.
struct LanderLandingGearGeometrySpec {
    double contactHalfSpanX = 1.8;
    double contactHalfSpanZ = 1.8;
    double contactY = -2.6;

    double rootHalfSpanX = 0.68;
    double rootHalfSpanZ = 0.68;
    double rootY = -1.06;

    double lowerJointHalfSpanX = 1.12;
    double lowerJointHalfSpanZ = 1.12;
    double lowerJointY = -1.72;

    double upperBraceHalfSpanX = 0.34;
    double upperBraceHalfSpanZ = 0.34;
    double upperBraceY = -0.58;

    double footpadRadius = 0.32;
    double footpadHalfThickness = 0.032;
    double footpadStrutClearance = 0.245;
    double footpadScaleX = 1.18;
    double footpadScaleZ = 0.82;
    double footpadRimRadiusScale = 1.07;
    double footpadRimHeight = 0.018;
    double footpadSoleRadiusScale = 0.92;
    double footpadSoleHeightScale = 0.40;
    double shockBodyFraction = 0.42;
    double shockCylinderRadius = 0.034;
    double shockPistonRadius = 0.017;

    double primaryStrutRadius = 0.026;
    double secondaryStrutRadius = 0.015;
    double braceRadius = 0.010;
    double hingeRadius = 0.065;
    double railHalfSpacing = 0.120;
    double jointHalfSpacing = 0.160;
};

// Окна и рамки кабины как часть визуальной модели.
// Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives.
struct LanderWindowGeometrySpec {
    math::Vector3 leftCenter{-0.17, 1.75, 0.412};
    math::Vector3 rightCenter{0.17, 1.75, 0.412};
    math::Vector3 centerCenter{0.0, 1.92, 0.412};
    math::Vector3 size{0.18, 0.11, 0.026};
    math::Vector3 sideFramePadding{0.055, 0.040, 0.010};
    math::Vector3 centerFramePadding{0.050, 0.038, 0.010};
    double frameDepthOffset = -0.010;
};

// Визуальная геометрия главного сопла и RCS-сопел.
// Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives.
struct LanderEngineGeometrySpec {
    math::Vector3 mainNozzleOffsetFromEngine{0.0, 0.50, 0.0};
    double mainNozzleBottomRadius = 0.12;
    double mainNozzleTopRadius = 0.27;
    double mainNozzleHeight = 0.74;

    double rcsUpperMountY = 1.66;
    double rcsLowerMountY = -0.94;
    double rcsUpperAttachRadius = 0.36;
    double rcsLowerAttachRadius = 0.76;
    double rcsUpperNozzleRadius = 0.57;
    double rcsLowerNozzleRadius = 0.93;
    double rcsNozzleDirectionOffset = 0.035;
    double rcsMountRadius = 0.030;
    double rcsNozzleBottomRadius = 0.050;
    double rcsNozzleTopRadius = 0.024;
    double rcsNozzleHeight = 0.150;
};

// Полный визуально-физический spec lander-а: тело, ноги, окна и двигатели.
// Используется: vehicle DefaultLander.cpp defaultLander, simulation RealtimeSimulation.cpp initializeWorldObjects.
struct LanderGeometrySpec {
    LanderBodyGeometrySpec body;
    LanderLandingGearGeometrySpec landingGear;
    LanderWindowGeometrySpec windows;
    LanderEngineGeometrySpec engines;
};

// Возвращает штатный “чертеж” lander-а.
// Используется: vehicle DefaultLander.cpp defaultLander, simulation RealtimeSimulation.cpp initializeWorldObjects.
const LanderGeometrySpec& defaultLanderGeometrySpec();
// Из spec-а достает только точки контакта ног в Body frame.
// Используется: vehicle LanderGeometrySpec.cpp landerGeometryFromSpec.
core::Sequence<math::Vector3>* landingContactPointsFromSpec(const LanderGeometrySpec& spec);
// Собирает физическую LanderGeometry из визуального spec-а.
// Используется: vehicle DefaultLander.cpp defaultLander, simulation RealtimeSimulation.cpp RealtimeSimulation.
physics::LanderGeometry landerGeometryFromSpec(const LanderGeometrySpec& spec);

} // namespace lunar::vehicle
