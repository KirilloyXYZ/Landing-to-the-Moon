#include "vehicle/LanderGeometryPrimitives.hpp"

#include "math/MathUtils.hpp"
#include "vehicle/LanderGeometrySpec.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace lunar::vehicle {
namespace {

math::Vector3 normalizedOrFallback(const math::Vector3& value, const math::Vector3& fallback) {
    return value.norm() > 1.0e-12 ? value.normalized() : fallback.normalized();
}

math::Quaternion orientationFromYAxis(const math::Vector3& direction) {
    // Все cylinder/frustum примитивы по умолчанию вытянуты вдоль локальной Y.
    // Эта функция поворачивает их так, чтобы Y совпала с нужным направлением детали.
    // Используется: vehicle LanderGeometryPrimitives.cpp cylinderBetween, vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives.
    const math::Vector3 yAxis = normalizedOrFallback(direction, math::Vector3::unitY());
    math::Vector3 helper = math::Vector3::unitY();
    if (std::abs(math::dot(helper, yAxis)) > 0.92) {
        helper = math::Vector3::unitX();
    }

    const math::Vector3 xAxis = normalizedOrFallback(
        math::cross(helper, yAxis),
        math::Vector3::unitX());
    const math::Vector3 zAxis = normalizedOrFallback(
        math::cross(xAxis, yAxis),
        math::Vector3::unitZ());

    return math::Quaternion::fromRotationMatrix(math::Matrix3{
        xAxis.x, yAxis.x, zAxis.x,
        xAxis.y, yAxis.y, zAxis.y,
        xAxis.z, yAxis.z, zAxis.z
    });
}

math::Quaternion yawOrientation(double radians) {
    return math::Quaternion::fromAxisAngle(math::Vector3::unitY(), radians);
}

world::Transform transform(
    const math::Vector3& position,
    const math::Quaternion& orientation = math::Quaternion::identity(),
    const math::Vector3& scale = math::Vector3{1.0, 1.0, 1.0}) {
    world::Transform result;
    result.positionWorld = position;
    result.orientationBodyToWorld = orientation;
    result.scale = scale;
    return result;
}

world::GeometryPrimitive primitive(
    std::string& name,
    world::GeometryPrimitiveType type,
    std::string& material,
    const world::Transform& localTransform,
    std::array<double, 4> dimensions,
    int segments) {
    // Здесь собирается “сырой” примитив без mesh: mesh появится позже в WorldObject::setGeometry.
    // Используется: vehicle LanderGeometryPrimitives.cpp box, vehicle LanderGeometryPrimitives.cpp cylinder.
    world::GeometryPrimitive result;
    result.name.swap(name);
    result.type = type;
    result.material.swap(material);
    result.transform = localTransform;
    result.dimensions = dimensions;
    result.segments = segments;
    return result;
}

world::GeometryPrimitive box(
    std::string name,
    std::string material,
    const math::Vector3& center,
    const math::Vector3& size,
    const math::Quaternion& orientation = math::Quaternion::identity()) {
    return primitive(
        name,
        world::GeometryPrimitiveType::Box,
        material,
        transform(center, orientation),
        {size.x, size.y, size.z, 0.0},
        0);
}

world::GeometryPrimitive cylinder(
    std::string name,
    std::string material,
    const math::Vector3& center,
    double radius,
    double height,
    int segments,
    const math::Quaternion& orientation = math::Quaternion::identity(),
    const math::Vector3& scale = math::Vector3{1.0, 1.0, 1.0}) {
    return primitive(
        name,
        world::GeometryPrimitiveType::Cylinder,
        material,
        transform(center, orientation, scale),
        {radius, height, 0.0, 0.0},
        segments);
}

world::GeometryPrimitive sphere(
    std::string name,
    std::string material,
    const math::Vector3& center,
    double radius,
    int segments) {
    return primitive(
        name,
        world::GeometryPrimitiveType::Sphere,
        material,
        transform(center),
        {radius, 0.0, 0.0, 0.0},
        segments);
}

world::GeometryPrimitive frustum(
    std::string name,
    std::string material,
    const math::Vector3& center,
    double bottomRadius,
    double topRadius,
    double height,
    int segments,
    const math::Quaternion& orientation = math::Quaternion::identity()) {
    return primitive(
        name,
        world::GeometryPrimitiveType::Frustum,
        material,
        transform(center, orientation),
        {bottomRadius, topRadius, height, 0.0},
        segments);
}

world::GeometryPrimitive cylinderBetween(
    std::string name,
    std::string material,
    const math::Vector3& start,
    const math::Vector3& end,
    double radius,
    int segments) {
    // Стойки и распорки удобнее задавать двумя точками, а не центром+углами:
    // длина и ориентация выводятся прямо из start/end.
    // Используется: vehicle LanderGeometryPrimitives.cpp landerGeometryPrimitives.
    const math::Vector3 direction = end - start;
    const double length = direction.norm();
    return primitive(
        name,
        world::GeometryPrimitiveType::Cylinder,
        material,
        transform((start + end) * 0.5, orientationFromYAxis(direction)),
        {radius, length, 0.0, 0.0},
        segments);
}

double footpadHeight(const LanderLandingGearGeometrySpec& gear) {
    return gear.footpadHalfThickness * 2.0;
}

double footpadSoleHeight(const LanderLandingGearGeometrySpec& gear) {
    return footpadHeight(gear) * gear.footpadSoleHeightScale;
}

math::Vector3 footpadCenter(
    const LanderLandingGearGeometrySpec& gear,
    const math::Vector3& foot,
    const math::Vector3& normal) {
    return foot + normal * (footpadSoleHeight(gear) + gear.footpadHalfThickness);
}

math::Vector3 footpadStrutAnchor(
    const LanderLandingGearGeometrySpec& gear,
    const math::Vector3& foot,
    const math::Vector3& normal) {
    return foot + normal * gear.footpadStrutClearance;
}

math::Vector3 horizontalUnit(const math::Vector3& value, const math::Vector3& fallback) {
    const math::Vector3 horizontal{value.x, 0.0, value.z};
    return horizontal.norm() > 1.0e-7 ? horizontal.normalized() : fallback;
}

math::Vector3 tangentialUnit(const math::Vector3& outward) {
    return normalizedOrFallback(
        math::cross(math::Vector3::unitY(), outward),
        math::Vector3::unitZ());
}

math::Vector3 radialPoint(double angleRad, double radius, double y) {
    return math::Vector3{
        std::cos(angleRad) * radius,
        y,
        std::sin(angleRad) * radius
    };
}

} // namespace

core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander) {
    return landerGeometryPrimitives(lander, lander.geometry().landingContactPointsBody());
}

core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander,
    const core::Sequence<math::Vector3>* landingContactPointsBody) {

    std::unique_ptr<core::Sequence<math::Vector3>> normals(
        core::MakeSequence<math::Vector3>());
    for (int i = 0; i < landingContactPointsBody->GetLength(); ++i) {
        normals->Append(math::Vector3::unitY());
    }
    core::Sequence<world::GeometryPrimitive>* geometry =
        landerGeometryPrimitives(lander, landingContactPointsBody, normals.get());
    return geometry;
}

core::Sequence<world::GeometryPrimitive>* landerGeometryPrimitives(
    const physics::Lander& lander,
    const core::Sequence<math::Vector3>* landingContactPointsBody,
    const core::Sequence<math::Vector3>* landingContactNormalsBody) {

    // Генератор визуальной модели специально читает физическую геометрию ног:
    // при контакте simulation может передать уже сжатые footpad-точки и нормали terrain.
    // Используется: simulation RealtimeSimulation.cpp initializeWorldObjects, simulation RealtimeSimulation.cpp updateWorldObjects.
    const LanderGeometrySpec& spec = defaultLanderGeometrySpec();
    const LanderBodyGeometrySpec& body = spec.body;
    const LanderLandingGearGeometrySpec& gear = spec.landingGear;
    const LanderWindowGeometrySpec& windows = spec.windows;
    const LanderEngineGeometrySpec& engines = spec.engines;

    const core::Sequence<math::Vector3>* nominalFeet =
        lander.geometry().landingContactPointsBody();
    if (landingContactPointsBody == nullptr ||
        landingContactPointsBody->GetLength() != nominalFeet->GetLength()) {
        throw std::runtime_error("Lander visual geometry contact point count must match physics geometry.");
    }
    if (landingContactNormalsBody == nullptr ||
        landingContactNormalsBody->GetLength() != nominalFeet->GetLength()) {
        throw std::runtime_error("Lander visual geometry contact normal count must match physics geometry.");
    }

    std::unique_ptr<core::Sequence<world::GeometryPrimitive>> geometry(
        core::MakeSequence<world::GeometryPrimitive>());

    // Корпус собран из простых примитивов: так модель остается легкой,
    // а C++ может пересобирать ноги при контакте без загрузки внешних assets.
    // Используется: world WorldObject.hpp setGeometry.
    geometry->Append(frustum("descent_stage", "lander_foil", body.descentStageCenter, body.descentStageBottomRadius, body.descentStageTopRadius, body.descentStageHeight, 24));
    geometry->Append(frustum("descent_core", "lander_metal", body.descentCoreCenter, body.descentCoreBottomRadius, body.descentCoreTopRadius, body.descentCoreHeight, 24));
    geometry->Append(cylinder(
        "deck_rim",
        "lander_trim",
        body.deckCenter + math::Vector3{0.0, body.deckRimYOffset, 0.0},
        body.deckRadius * body.deckRimRadiusScale,
        body.deckHeight * body.deckRimHeightScale,
        48));
    geometry->Append(cylinder("deck", "lander_gold", body.deckCenter, body.deckRadius, body.deckHeight, 48));
    geometry->Append(cylinder("upper_deck", "lander_foil", body.upperDeckCenter, body.upperDeckRadius, body.upperDeckHeight, 48));
    geometry->Append(frustum("ascent_stage", "lander_white", body.ascentStageCenter, body.ascentStageBottomRadius, body.ascentStageTopRadius, body.ascentStageHeight, 36));
    geometry->Append(cylinder("collar", "lander_trim", body.collarCenter, body.collarRadius, body.collarHeight, 36));
    geometry->Append(box("cabin", "lander_white", body.cabinCenter, body.cabinSize));
    geometry->Append(cylinder("neck", "lander_metal", body.neckCenter, body.neckRadius, body.neckHeight, 32));
    geometry->Append(frustum("nose", "lander_white", body.noseCenter, body.noseBottomRadius, body.noseTopRadius, body.noseHeight, 32));
    geometry->Append(frustum(
        "main_nozzle",
        "lander_dark",
        lander.mainEngine().positionBody() + engines.mainNozzleOffsetFromEngine,
        engines.mainNozzleBottomRadius,
        engines.mainNozzleTopRadius,
        engines.mainNozzleHeight,
        52));

    geometry->Append(box(
        "window_frame_left",
        "lander_trim",
        windows.leftCenter + math::Vector3{0.0, 0.0, windows.frameDepthOffset},
        windows.size + windows.sideFramePadding));
    geometry->Append(box(
        "window_frame_right",
        "lander_trim",
        windows.rightCenter + math::Vector3{0.0, 0.0, windows.frameDepthOffset},
        windows.size + windows.sideFramePadding));
    geometry->Append(box(
        "window_frame_center",
        "lander_trim",
        windows.centerCenter + math::Vector3{0.0, 0.0, windows.frameDepthOffset},
        windows.size + windows.centerFramePadding));
    geometry->Append(box("window_left", "lander_window", windows.leftCenter, windows.size));
    geometry->Append(box("window_right", "lander_window", windows.rightCenter, windows.size));
    geometry->Append(box("window_center", "lander_window", windows.centerCenter, windows.size));
    geometry->Append(cylinder(
        "hatch",
        "lander_gold",
        body.hatchCenter,
        body.hatchRadius,
        body.hatchHeight,
        36,
        orientationFromYAxis(math::Vector3::unitZ())));
    geometry->Append(cylinder(
        "hatch_frame",
        "lander_trim",
        body.hatchCenter + math::Vector3{0.0, 0.0, body.hatchFrameDepthOffset},
        body.hatchRadius * body.hatchFrameRadiusScale,
        body.hatchHeight * body.hatchFrameHeightScale,
        36,
        orientationFromYAxis(math::Vector3::unitZ())));
    geometry->Append(box("equipment_bay_left", "lander_metal", body.leftEquipmentBayCenter, body.equipmentBaySize));
    geometry->Append(box("equipment_bay_right", "lander_metal", body.rightEquipmentBayCenter, body.equipmentBaySize));

    const int deckPanelCount = std::max(1, body.deckPanelCount);
    const double deckPanelAngleStep = 2.0 * math::pi / static_cast<double>(deckPanelCount);
    for (int panel = 0; panel < deckPanelCount; ++panel) {
        const double angle = 0.5 * deckPanelAngleStep + deckPanelAngleStep * panel;
        const std::string suffix = "_" + std::to_string(panel);
        geometry->Append(box(
            "deck_panel" + suffix,
            "lander_foil",
            radialPoint(
                angle,
                body.deckRadius * body.deckPanelRadiusScale,
                body.deckCenter.y + body.deckHeight * body.deckPanelYOffsetScale),
            body.deckPanelSize,
            yawOrientation(-angle)));
        geometry->Append(cylinderBetween(
            "deck_rail" + suffix,
            "lander_trim",
            radialPoint(
                angle - body.deckRailHalfAngleRad,
                body.deckRadius * body.deckRailRadiusScale,
                body.deckCenter.y + body.deckHeight * body.deckRailYOffsetScale),
            radialPoint(
                angle + body.deckRailHalfAngleRad,
                body.deckRadius * body.deckRailRadiusScale,
                body.deckCenter.y + body.deckHeight * body.deckRailYOffsetScale),
            body.deckRailRadius,
            12));
    }

    for (int i = 0; i < landingContactPointsBody->GetLength(); ++i) {
        // Каждая нога строится от фиксированных корней корпуса к текущей footpad-точке.
        // Если physics сжала ногу, сюда приходит уже измененная точка контакта.
        // Используется: simulation RealtimeSimulation.cpp visualLandingContactPointsBody.
        const math::Vector3& foot = landingContactPointsBody->Get(i);
        const math::Vector3 footNormal = normalizedOrFallback(
            landingContactNormalsBody->Get(i),
            math::Vector3::unitY());
        const double signX = foot.x < 0.0 ? -1.0 : 1.0;
        const double signZ = foot.z < 0.0 ? -1.0 : 1.0;
        const math::Vector3 root{signX * gear.rootHalfSpanX, gear.rootY, signZ * gear.rootHalfSpanZ};
        const math::Vector3 lowerJoint{signX * gear.lowerJointHalfSpanX, gear.lowerJointY, signZ * gear.lowerJointHalfSpanZ};
        const math::Vector3 upperBrace{signX * gear.upperBraceHalfSpanX, gear.upperBraceY, signZ * gear.upperBraceHalfSpanZ};
        const math::Vector3 footAnchor = footpadStrutAnchor(gear, foot, footNormal);
        const math::Vector3 center = footpadCenter(gear, foot, footNormal);
        const math::Vector3 outward = horizontalUnit(foot, math::Vector3{signX, 0.0, signZ}.normalized());
        const math::Vector3 tangent = tangentialUnit(outward);
        const math::Vector3 rootLeft = root - gear.railHalfSpacing * tangent;
        const math::Vector3 rootRight = root + gear.railHalfSpacing * tangent;
        const math::Vector3 jointLeft = lowerJoint - gear.jointHalfSpacing * tangent;
        const math::Vector3 jointRight = lowerJoint + gear.jointHalfSpacing * tangent;
        const math::Vector3 footLeft = footAnchor - gear.railHalfSpacing * tangent;
        const math::Vector3 footRight = footAnchor + gear.railHalfSpacing * tangent;
        const std::string suffix = "_" + std::to_string(i);

        const math::Vector3 shockMid = root + gear.shockBodyFraction * (footAnchor - root);
        geometry->Append(cylinderBetween("leg_primary" + suffix, "lander_metal", root, footAnchor, gear.primaryStrutRadius, 18));
        geometry->Append(cylinderBetween("leg_shock_body" + suffix, "lander_body", root, shockMid, gear.shockCylinderRadius, 18));
        geometry->Append(cylinderBetween("leg_shock_piston" + suffix, "lander_trim", shockMid, footAnchor, gear.shockPistonRadius, 14));
        geometry->Append(cylinderBetween("leg_lower_left" + suffix, "lander_trim", rootLeft, jointLeft, gear.secondaryStrutRadius, 10));
        geometry->Append(cylinderBetween("leg_lower_right" + suffix, "lander_trim", rootRight, jointRight, gear.secondaryStrutRadius, 10));
        geometry->Append(cylinderBetween("leg_foot_left" + suffix, "lander_trim", jointLeft, footLeft, gear.secondaryStrutRadius, 10));
        geometry->Append(cylinderBetween("leg_foot_right" + suffix, "lander_trim", jointRight, footRight, gear.secondaryStrutRadius, 10));
        geometry->Append(cylinderBetween("leg_upper_left" + suffix, "lander_trim", upperBrace, jointLeft, gear.braceRadius, 10));
        geometry->Append(cylinderBetween("leg_upper_right" + suffix, "lander_trim", upperBrace, jointRight, gear.braceRadius, 10));
        geometry->Append(cylinderBetween("leg_cross_front" + suffix, "lander_trim", rootLeft, jointRight, gear.braceRadius, 10));
        geometry->Append(cylinderBetween("leg_cross_back" + suffix, "lander_trim", rootRight, jointLeft, gear.braceRadius, 10));
        geometry->Append(sphere("leg_root_hinge" + suffix, "lander_trim", root, gear.hingeRadius, 16));
        geometry->Append(sphere("leg_knee_left" + suffix, "lander_trim", jointLeft, gear.hingeRadius * 0.82, 14));
        geometry->Append(sphere("leg_knee_right" + suffix, "lander_trim", jointRight, gear.hingeRadius * 0.82, 14));
        geometry->Append(sphere("leg_foot_hinge" + suffix, "lander_trim", footAnchor, gear.hingeRadius * 0.90, 14));
        geometry->Append(cylinder(
            "footpad" + suffix,
            "lander_metal",
            center,
            gear.footpadRadius,
            footpadHeight(gear),
            48,
            orientationFromYAxis(footNormal),
            {gear.footpadScaleX, 1.0, gear.footpadScaleZ}));
        // Подошва, обод и нижняя пластина имеют одну и ту же нормаль рельефа, чтобы опора
        // визуально ложилась на склон, а не висела горизонтально.
        // Используется: simulation RealtimeSimulation.cpp updateWorldObjects.
        geometry->Append(cylinder(
            "footpad_rim" + suffix,
            "lander_trim",
            foot + footNormal *
                (footpadSoleHeight(gear) + footpadHeight(gear) + gear.footpadRimHeight * 0.5),
            gear.footpadRadius * gear.footpadRimRadiusScale,
            gear.footpadRimHeight,
            48,
            orientationFromYAxis(footNormal),
            {gear.footpadScaleX, 1.0, gear.footpadScaleZ}));
        geometry->Append(cylinder(
            "footpad_sole" + suffix,
            "lander_dark",
            foot + footNormal * (footpadSoleHeight(gear) * 0.5),
            gear.footpadRadius * gear.footpadSoleRadiusScale,
            footpadSoleHeight(gear),
            48,
            orientationFromYAxis(footNormal),
            {gear.footpadScaleX, 1.0, gear.footpadScaleZ}));
    }

    const auto* thrusters = lander.rcsSystem().thrusters();
    for (int i = 0; i < thrusters->GetLength(); ++i) {
        // Геометрия сопел RCS берется из реальных физических двигателей:
        // визуальный факел потом сможет совпасть с соплом по индексу.
        // Используется: simulation VisualTelemetry.cpp makeVisualTelemetry, visual scene.py update.
        const auto& thruster = thrusters->Get(i);
        const math::Vector3 rawPosition = thruster.positionBody();
        math::Vector3 side = horizontalUnit(rawPosition, math::Vector3::unitX());
        math::Vector3 direction = normalizedOrFallback(thruster.directionBody(), side);
        if (math::dot(direction, side) < -0.35) {
            direction = -direction;
        }

        const bool upperMount = rawPosition.y >= 0.0;
        const double y = upperMount ? engines.rcsUpperMountY : engines.rcsLowerMountY;
        const double attachRadius = upperMount ? engines.rcsUpperAttachRadius : engines.rcsLowerAttachRadius;
        const double nozzleRadius = upperMount ? engines.rcsUpperNozzleRadius : engines.rcsLowerNozzleRadius;
        const math::Vector3 attach{side.x * attachRadius, y, side.z * attachRadius};
        const math::Vector3 nozzle =
            math::Vector3{side.x * nozzleRadius, y, side.z * nozzleRadius}
            + direction * engines.rcsNozzleDirectionOffset;
        const std::string suffix = "_" + std::to_string(i);

        geometry->Append(cylinderBetween("rcs_mount" + suffix, "lander_metal", attach, nozzle, engines.rcsMountRadius, 12));
        geometry->Append(frustum(
            "rcs_nozzle" + suffix,
            "lander_dark",
            nozzle,
            engines.rcsNozzleBottomRadius,
            engines.rcsNozzleTopRadius,
            engines.rcsNozzleHeight,
            18,
            orientationFromYAxis(direction)));
    }

    return geometry.release();
}

} // namespace lunar::vehicle
