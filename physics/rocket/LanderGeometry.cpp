#include "physics/rocket/LanderGeometry.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>

namespace lunar::physics {
namespace {

const double kHugeClearanceM = 1.0e100;

} // namespace

LanderGeometry::LanderGeometry()
    : mLandingContactPointsBody(core::MakeSequence<math::Vector3>()) {}

LanderGeometry::LanderGeometry(core::Sequence<math::Vector3>* landingContactPointsBody)
    : mLandingContactPointsBody(
          landingContactPointsBody != nullptr
              ? landingContactPointsBody
              : core::MakeSequence<math::Vector3>()) {
    if (mLandingContactPointsBody->IsEmpty()) {
        core::DeleteSequence(mLandingContactPointsBody);
        throw std::runtime_error("Lander geometry must contain at least one landing contact point.");
    }
}

LanderGeometry::~LanderGeometry() {
    core::DeleteSequence(mLandingContactPointsBody);
}

LanderGeometry::LanderGeometry(const LanderGeometry& other)
    : mLandingContactPointsBody(
          core::CloneSequenceOrEmpty(other.mLandingContactPointsBody)) {}

LanderGeometry& LanderGeometry::operator=(const LanderGeometry& other) {
    if (this == &other) {
        return *this;
    }
    LanderGeometry copy(other);
    swap(copy);
    return *this;
}

LanderGeometry::LanderGeometry(LanderGeometry&& other) noexcept
    : mLandingContactPointsBody(other.mLandingContactPointsBody) {
    other.mLandingContactPointsBody = nullptr;
}

LanderGeometry& LanderGeometry::operator=(LanderGeometry&& other) noexcept {
    if (this == &other) {
        return *this;
    }
    core::DeleteSequence(mLandingContactPointsBody);
    mLandingContactPointsBody = other.mLandingContactPointsBody;
    other.mLandingContactPointsBody = nullptr;
    return *this;
}

void LanderGeometry::swap(LanderGeometry& other) noexcept {
    core::SwapSequencePointers(
        mLandingContactPointsBody,
        other.mLandingContactPointsBody);
}

const core::Sequence<math::Vector3>* LanderGeometry::landingContactPointsBody() const {
    return mLandingContactPointsBody;
}

core::Sequence<math::Vector3>* LanderGeometry::landingContactPointsWorld(
    const RigidBodyState& state) const {
    std::unique_ptr<core::Sequence<math::Vector3>> points(
        core::MakeSequence<math::Vector3>());
    for (int i = 0; i < mLandingContactPointsBody->GetLength(); ++i) {
        const math::Vector3& pointBody = mLandingContactPointsBody->Get(i);
        points->Append(
            state.positionWorld +
            state.orientationBodyToWorld.rotateBodyToWorld(pointBody));
    }
    return points.release();
}

ContactPointReport LanderGeometry::lowestContactPoint(const RigidBodyState& state, const Environment& environment) const {
    // Посадка оценивается по самой нижней точке шасси: именно она первая
    // встречает terrain и задает gear clearance.
    // Используется: physics LandingChecker.cpp computeMetrics.
    ContactPointReport result;
    result.height = kHugeClearanceM;

    for (int i = 0; i < mLandingContactPointsBody->GetLength(); ++i) {
        const math::Vector3& pointBody = mLandingContactPointsBody->Get(i);
        const math::Vector3 pointWorld =
            state.positionWorld + state.orientationBodyToWorld.rotateBodyToWorld(pointBody);
        const double height = environment.terrainClearance(pointWorld);

        if (height < result.height) {
            result.index = static_cast<std::size_t>(i);
            result.pointBody = pointBody;
            result.pointWorld = pointWorld;
            result.height = height;
        }
    }

    return result;
}

double LanderGeometry::nominalUprightClearance() const {
    // Номинальный клиренс нужен для финальной “поставить на поверхность” позы:
    // при upright-ориентации это расстояние от центра масс до нижней ноги.
    // Используется: simulation RealtimeSimulation.cpp snapToSurfaceIfTouchdown.
    double lowestY = kHugeClearanceM;
    for (int i = 0; i < mLandingContactPointsBody->GetLength(); ++i) {
        const math::Vector3& pointBody = mLandingContactPointsBody->Get(i);
        if (pointBody.y < lowestY) {
            lowestY = pointBody.y;
        }
    }
    return -lowestY;
}

double LanderGeometry::contactBoundingRadius() const {
    // Максимальное плечо от центра масс до точки ноги. Если центр выше terrain
    // больше этого радиуса с запасом, касание геометрически невозможно.
    // Используется: physics LandingLegContact.cpp compute, physics LandingChecker.cpp computeMetrics.
    double radius = 0.0;
    for (int i = 0; i < mLandingContactPointsBody->GetLength(); ++i) {
        radius = std::max(radius, mLandingContactPointsBody->Get(i).norm());
    }
    return radius;
}

} // namespace lunar::physics
