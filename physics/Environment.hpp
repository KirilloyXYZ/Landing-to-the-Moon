#pragma once

#include "math/Vector3.hpp"
#include "physics/surface/LocalSurfaceFrame.hpp"
#include "world/CelestialBody.hpp"
#include "world/Transform.hpp"

namespace lunar::physics {

// Геометрия Луны для физики: радиус, гравитационный параметр и центр в World frame.
// Используется: scenarios LandingSiteFrame.cpp makeSphericalLandingSiteFrame, physics Environment.cpp gravityAt, simulation RealtimeSimulation.cpp initializeWorldObjects.
struct EnvironmentConfig {
    world::CelestialBody moonBody = world::defaultMoonBody();
    world::Transform moonTransform = world::Transform::identity();
};

// Абстрактный локальный рельеф посадочной площадки: координаты x/z живут
// в tangent frame около цели, а не в глобальной системе Луны.
// Используется: physics surface/LunarTerrain.hpp ProceduralLunarTerrain, physics Environment.cpp terrainHeight.
class TerrainModel {
public:
    virtual ~TerrainModel() = default;

    virtual double heightAt(double x, double z) const = 0;

    // Единичная нормаль поверхности в локальной системе посадочного участка:
    // +Y смотрит вверх от поверхности, X/Z идут по площадке.
    virtual math::Vector3 normalAt(double x, double z) const = 0;
};

// Окружение симуляции: точечная гравитация Луны, локальная поверхность
// посадочной площадки и перевод world-позиции в surface frame.
// Используется: physics Dynamics.cpp evaluate, control TrajectoryTracker.cpp guidanceCommand, simulation VisualTelemetry.cpp makeVisualTelemetry.
class Environment {
public:
    Environment(
        const math::Vector3& targetWorld,
        const TerrainModel& terrain,
        EnvironmentConfig config);

    math::Vector3 gravityAt(const math::Vector3& positionWorld) const;
    const math::Vector3& targetWorld() const;

    double terrainHeight(double x, double z) const;
    math::Vector3 terrainNormal(double x, double z) const;
    double terrainClearance(const math::Vector3& positionWorld) const;
    LocalSurfaceFrame localSurfaceFrame(
        const math::Vector3& positionWorld,
        const math::Vector3& velocityWorld) const;
    LocalSurfaceFrame terrainSurfaceFrame(
        const math::Vector3& positionWorld,
        const math::Vector3& velocityWorld) const;

private:
    LocalSurfaceFrame sphericalMoonSurfaceFrame(
        const math::Vector3& positionWorld,
        const math::Vector3& velocityWorld) const;
    LocalSurfaceFrame sphericalMoonTerrainSurfaceFrame(
        const math::Vector3& positionWorld,
        const math::Vector3& velocityWorld) const;
    math::Vector3 terrainLocalCoordinates(const math::Vector3& positionWorld) const;

    math::Vector3 mTargetWorld;
    const TerrainModel& mTerrain;
    EnvironmentConfig mConfig;
    LocalSurfaceFrame mTargetSurfaceFrame;
};

} // namespace lunar::physics
