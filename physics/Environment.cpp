#include "physics/Environment.hpp"

#include "physics/surface/MoonSurfaceGeometry.hpp"

#include <cmath>
#include <stdexcept>

namespace lunar::physics {
namespace {

const double kMinimumMoonCenterDistance = 1.0e-6;

void validateEnvironmentConfig(const EnvironmentConfig& config) {
    if (!config.moonBody.isFinite()) {
        throw std::runtime_error("Environment Moon body data must be finite and positive.");
    }
    if (!config.moonTransform.isFinite()) {
        throw std::runtime_error("Environment Moon transform must be finite.");
    }
}

} // namespace

Environment::Environment(
    const math::Vector3& targetWorld,
    const TerrainModel& terrain,
    EnvironmentConfig config)
    : mTargetWorld(targetWorld),
      mTerrain(terrain),
      mConfig(config) {

    validateEnvironmentConfig(mConfig);
    mTargetSurfaceFrame = sphericalMoonSurfaceFrame(mTargetWorld, math::Vector3::zero());
}

math::Vector3 Environment::gravityAt(const math::Vector3& positionWorld) const {
    // Гравитация считается от центра Луны как точечная масса: для размеров
    // посадочного сценария этого достаточно, а направление автоматически радиальное.
    // Используется: physics Dynamics.cpp evaluate, simulation VisualTelemetry.cpp makeVisualTelemetry.
    const math::Vector3 radiusVector = positionWorld - mConfig.moonTransform.positionWorld;
    const double distance = radiusVector.norm();
    if (distance <= kMinimumMoonCenterDistance) {
        throw std::runtime_error("Point-mass Moon gravity is undefined at the Moon center.");
    }

    return radiusVector *
        (-mConfig.moonBody.gravitationalParameter / (distance * distance * distance));
}

const math::Vector3& Environment::targetWorld() const {
    return mTargetWorld;
}

double Environment::terrainHeight(double x, double z) const {
    return mTerrain.heightAt(x, z);
}

math::Vector3 Environment::terrainNormal(double x, double z) const {
    return mTerrain.normalAt(x, z);
}

double Environment::terrainClearance(const math::Vector3& positionWorld) const {
    // Быстрый клиренс без нормали terrain: нужен для дальнего отсечения контактов,
    // когда до поверхности еще слишком много метров для касания ног.
    // Используется: physics LandingLegContact.cpp compute, physics LandingChecker.cpp computeMetrics.
    const math::Vector3 local = terrainLocalCoordinates(positionWorld);
    return local.y - terrainHeight(local.x, local.z);
}

LocalSurfaceFrame Environment::localSurfaceFrame(
    const math::Vector3& positionWorld,
    const math::Vector3& velocityWorld) const {

    return sphericalMoonSurfaceFrame(positionWorld, velocityWorld);
}

LocalSurfaceFrame Environment::terrainSurfaceFrame(
    const math::Vector3& positionWorld,
    const math::Vector3& velocityWorld) const {

    return sphericalMoonTerrainSurfaceFrame(positionWorld, velocityWorld);
}

LocalSurfaceFrame Environment::sphericalMoonSurfaceFrame(
    const math::Vector3& positionWorld,
    const math::Vector3& velocityWorld) const {

    return MoonSurfaceGeometry{mConfig.moonBody.radiusM, mConfig.moonTransform.positionWorld}
        .localFrame(positionWorld, velocityWorld);
}

LocalSurfaceFrame Environment::sphericalMoonTerrainSurfaceFrame(
    const math::Vector3& positionWorld,
    const math::Vector3& velocityWorld) const {

    // Рельеф живет в локальной касательной плоскости посадочной точки.
    // Поэтому world-позицию сначала проецируем в siteFrame, а затем подмешиваем
    // реальную нормаль рельефа вместо гладкой радиальной нормали Луны.
    // Используется: physics LandingLegContact.cpp compute, physics LandingChecker.cpp computeMetrics.
    const math::Vector3 local = terrainLocalCoordinates(positionWorld);
    const double localX = local.x;
    const double localY = local.y;
    const double localZ = local.z;

    const math::Vector3 normalLocal = terrainNormal(localX, localZ);
    const math::Vector3 normalWorldRaw =
        normalLocal.x * mTargetSurfaceFrame.east +
        normalLocal.y * mTargetSurfaceFrame.up +
        normalLocal.z * mTargetSurfaceFrame.north;
    const double normalWorldLength = normalWorldRaw.norm();
    if (normalWorldLength <= 1.0e-12 || !normalWorldRaw.isFinite()) {
        throw std::runtime_error("Terrain surface frame requires a finite non-zero terrain normal.");
    }

    LocalSurfaceFrame frame;
    frame.up = normalWorldRaw / normalWorldLength;

    // Берем ту ось посадочной площадки, которая лучше проецируется на касательную
    // плоскость реального рельефа. Так frame остается правым даже на крутом склоне.
    const math::Vector3 tangentSeed =
        std::abs(math::dot(mTargetSurfaceFrame.east, frame.up)) < 0.82
            ? mTargetSurfaceFrame.east
            : mTargetSurfaceFrame.north;
    const math::Vector3 eastRaw =
        tangentSeed - math::dot(tangentSeed, frame.up) * frame.up;
    const double eastLength = eastRaw.norm();
    if (eastLength <= 1.0e-12 || !eastRaw.isFinite()) {
        throw std::runtime_error("Terrain surface frame tangent axis is undefined.");
    }

    frame.east = eastRaw / eastLength;
    frame.north = math::cross(frame.east, frame.up).normalized();
    frame.east = math::cross(frame.up, frame.north).normalized();

    frame.height = localY - terrainHeight(localX, localZ);
    frame.verticalSpeed = math::dot(velocityWorld, frame.up);
    frame.horizontalVelocity = velocityWorld - frame.verticalSpeed * frame.up;
    frame.horizontalSpeed = frame.horizontalVelocity.norm();

    return frame;
}

math::Vector3 Environment::terrainLocalCoordinates(const math::Vector3& positionWorld) const {
    const math::Vector3 delta = positionWorld - mTargetWorld;
    return math::Vector3{
        math::dot(delta, mTargetSurfaceFrame.east),
        math::dot(delta, mTargetSurfaceFrame.up),
        math::dot(delta, mTargetSurfaceFrame.north)
    };
}

} // namespace lunar::physics
