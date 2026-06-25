#include "simulation/RealtimeSimulation.hpp"

#include "vehicle/LanderGeometrySpec.hpp"
#include "vehicle/LanderGeometryPrimitives.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lunar::simulation {
namespace {

math::Vector3 normalizedOrFallback(const math::Vector3& value, const math::Vector3& fallback) {
    if (!value.isFinite()) {
        return fallback.normalized();
    }
    const double length = value.norm();
    return length > 1.0e-12 ? value / length : fallback.normalized();
}

math::Vector3 projectOntoPlane(const math::Vector3& value, const math::Vector3& normal) {
    return value - math::dot(value, normal) * normal;
}

math::Quaternion orientationFromBodyYAndForwardHint(
    const math::Vector3& bodyYWorld,
    const math::Vector3& forwardHintWorld,
    const math::Vector3& fallbackForwardWorld) {

    // Собираем финальную ориентацию при посадке: ось Body +Y ставим по нормали
    // поверхности, а Body +Z стараемся сохранить по текущему направлению вперед.
    // Используется: simulation RealtimeSimulation.cpp finalizeContactLandingPose.
    const math::Vector3 bodyY = normalizedOrFallback(bodyYWorld, math::Vector3::unitY());
    math::Vector3 bodyZCandidate = projectOntoPlane(forwardHintWorld, bodyY);

    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        bodyZCandidate = projectOntoPlane(fallbackForwardWorld, bodyY);
    }
    if (!bodyZCandidate.isFinite() || bodyZCandidate.norm() <= 1.0e-12) {
        bodyZCandidate = projectOntoPlane(math::Vector3::unitZ(), bodyY);
    }

    math::Vector3 bodyZ = normalizedOrFallback(bodyZCandidate, math::Vector3::unitZ());
    const math::Vector3 bodyX = normalizedOrFallback(math::cross(bodyY, bodyZ), math::Vector3::unitX());
    bodyZ = normalizedOrFallback(math::cross(bodyX, bodyY), math::Vector3::unitZ());

    return math::Quaternion::fromRotationMatrix(math::Matrix3{
        bodyX.x, bodyY.x, bodyZ.x,
        bodyX.y, bodyY.y, bodyZ.y,
        bodyX.z, bodyY.z, bodyZ.z
    });
}

math::Vector3 footpadXAxisForNormal(const math::Vector3& normalBody) {
    math::Vector3 helper = math::Vector3::unitY();
    if (std::abs(math::dot(helper, normalBody)) > 0.92) {
        helper = math::Vector3::unitX();
    }

    return normalizedOrFallback(math::cross(helper, normalBody), math::Vector3::unitX());
}

double requiredFootpadTerrainLift(
    const physics::Environment& environment,
    const physics::RigidBodyState& state,
    const math::Vector3& footBody,
    const math::Vector3& normalBody,
    const vehicle::LanderLandingGearGeometrySpec& gear) {

    // Опора ноги - не точка, а эллиптическая подошва. Поэтому после деформации ноги
    // проверяем несколько точек по краю, чтобы визуальная подошва не ушла под рельеф.
    // Используется: simulation RealtimeSimulation.cpp visualLandingContactPointsBody.
    const math::Vector3 normalWorld = normalizedOrFallback(
        state.orientationBodyToWorld.rotateBodyToWorld(normalBody),
        math::Vector3::unitY());
    const math::Vector3 xAxisBody = footpadXAxisForNormal(normalBody);
    const math::Vector3 zAxisBody = normalizedOrFallback(
        math::cross(xAxisBody, normalBody),
        math::Vector3::unitZ());
    const math::Vector3 xAxisWorld = state.orientationBodyToWorld.rotateBodyToWorld(xAxisBody);
    const math::Vector3 zAxisWorld = state.orientationBodyToWorld.rotateBodyToWorld(zAxisBody);
    const math::Vector3 footWorld =
        state.positionWorld + state.orientationBodyToWorld.rotateBodyToWorld(footBody);

    double requiredLiftM = 0.0;
    const auto sample = [&](const math::Vector3& sampleWorld) {
        const physics::LocalSurfaceFrame frame =
            environment.terrainSurfaceFrame(sampleWorld, math::Vector3::zero());
        if (frame.height >= 0.0) {
            return;
        }

        const double alignment = std::max(
            0.25,
            std::abs(math::dot(normalWorld, normalizedOrFallback(frame.up, math::Vector3::unitY()))));
        requiredLiftM = std::max(requiredLiftM, -frame.height / alignment);
    };

    sample(footWorld);

    const int footpadSegments = 48;
    const double radiusX = gear.footpadRadius * gear.footpadScaleX;
    const double radiusZ = gear.footpadRadius * gear.footpadScaleZ;
    for (int i = 0; i < footpadSegments; ++i) {
        const double angle =
            2.0 * math::pi * static_cast<double>(i) / static_cast<double>(footpadSegments);
        const math::Vector3 offsetWorld =
            std::cos(angle) * radiusX * xAxisWorld +
            std::sin(angle) * radiusZ * zAxisWorld;
        sample(footWorld + offsetWorld);
    }

    return requiredLiftM;
}

world::Transform skyTransform(
    const math::Vector3& originWorld,
    const math::Vector3& directionWorld,
    double distanceM) {
    // Небесные тела живут в World как реальные объекты сцены, но для симуляции
    // посадки их положение нужно только визуалу: диск Земли/Солнца и направление света.
    // Используется: simulation RealtimeSimulation.cpp initializeWorldObjects.
    world::Transform transform;
    transform.positionWorld = originWorld + distanceM * directionWorld.normalized();
    return transform;
}

world::Transform earthSkyTransform(const math::Vector3& moonCenterWorld) {
    return skyTransform(moonCenterWorld, math::Vector3{0.30, 0.84, 0.45}, 384'400'000.0);
}

world::Transform sunSkyTransform(const math::Vector3& moonCenterWorld) {
    return skyTransform(moonCenterWorld, math::Vector3{0.78, 0.30, 0.55}, 149'597'870'700.0);
}

} // namespace

RealtimeSimulation::RealtimeSimulation(RealtimeSimulationConfig config)
    : mConfig(validatedConfig(config)),
      mTerrain(makeTerrain(mConfig)),
      mEnvironment{
          mConfig.targetWorld,
          *mTerrain,
          mConfig.environmentConfig
      },
      mRcsSystem(vehicle::defaultRcsSystem(mConfig.landerParameters)),
      mLander{
          mConfig.landerParameters.dryMass,
          vehicle::defaultInertiaBody(mConfig.landerParameters),
          vehicle::defaultMainEngine(mConfig.landerParameters),
          mRcsSystem,
          vehicle::landerGeometryFromSpec(vehicle::defaultLanderGeometrySpec())
      },
      mLanderApi(mLander),
      mController(makeAutopilotConfig(mConfig)),
      mDynamics(
          mLander,
          mEnvironment,
          mConfig.landingLegContactConfig,
          mConfig.enableLandingLegContact),
      mLandingChecker(mEnvironment, mLander.geometry(), mConfig.landingCriteria),
      mInitialState(mConfig.initialState),
      mTrajectorySamples(core::MakeSequence<TrajectorySample>()) {

    initializeWorldObjects();
    reset();
}

RealtimeSimulation::~RealtimeSimulation() {
    core::DeleteSequence(mTrajectorySamples);
}

void RealtimeSimulation::reset() {
    mState = mInitialState;
    mTime = 0.0;
    mNextTrajectorySampleTime = 0.0;
    resetContactLandingState();
    mController.reset();
    mLastControl = mLanderApi.zeroCommand();
    updateLandingReportFromState();
    mTrajectorySamples->Clear();
    updateWorldObjects();
    recordTrajectoryPointIfNeeded(true);
}

VisualTelemetry RealtimeSimulation::step() {
    stepFixed();
    return telemetry();
}

void RealtimeSimulation::stepPhysics() {
    stepFixed();
}

void RealtimeSimulation::stepPhysicsSteps(int steps) {
    if (steps < 0) {
        throw std::runtime_error("Physics step count must be non-negative.");
    }
    for (int i = 0; i < steps && !isTerminal(); ++i) {
        stepFixed();
    }
}

VisualTelemetry RealtimeSimulation::telemetry() const {
    const control::LandingAutopilotConfig autopilotConfig = makeAutopilotConfig(mConfig);
    return makeVisualTelemetry(
        mTime,
        mState,
        mLastReport,
        mLastControl,
        mLander,
        mEnvironment,
        autopilotConfig,
        currentDescentPhase(),
        mTrajectorySamples,
        mWorld.snapshot(mTime),
        mLastContactState);
}

bool RealtimeSimulation::isTerminal() const {
    return physics::isTerminalLandingStatus(mLastReport.status);
}

physics::LandingStatus RealtimeSimulation::status() const {
    return mLastReport.status;
}

const char* RealtimeSimulation::statusName() const {
    return visualLandingStatusName(mLastReport.status);
}

double RealtimeSimulation::time() const {
    return mTime;
}

double RealtimeSimulation::timeStep() const {
    return mConfig.timeStep;
}

double RealtimeSimulation::terrainHeightLocal(double eastM, double northM) const {
    return mEnvironment.terrainHeight(eastM, northM);
}

math::Vector3 RealtimeSimulation::terrainNormalLocal(double eastM, double northM) const {
    return mEnvironment.terrainNormal(eastM, northM);
}

physics::TerrainMeshPatch RealtimeSimulation::terrainMeshPatchLocal(
    double centerEastM,
    double centerNorthM,
    double sizeM,
    int resolution) const {

    return physics::generateTerrainMeshPatch(
        *mTerrain,
        centerEastM,
        centerNorthM,
        sizeM,
        resolution);
}

RealtimeSimulationConfig RealtimeSimulation::validatedConfig(RealtimeSimulationConfig config) {
    // Валидация тут сознательно жесткая: realtime loop не должен угадывать,
    // что делать с отрицательным dt, пустой reference trajectory или сломанным terrain.
    // Используется: simulation RealtimeSimulation.cpp RealtimeSimulation.
    if (config.timeStep <= 0.0) {
        throw std::runtime_error("Realtime simulation time step must be positive.");
    }
    if (config.maxTime <= 0.0) {
        throw std::runtime_error("Realtime simulation max time must be positive.");
    }
    if (config.terrainVerticalOffset < -1.0e9 || config.terrainVerticalOffset > 1.0e9) {
        throw std::runtime_error("Terrain height is outside the supported range.");
    }
    if (config.terrainPatchRadius <= 1.0) {
        throw std::runtime_error("Terrain patch radius must be positive.");
    }
    if (!config.environmentConfig.moonBody.isFinite()) {
        throw std::runtime_error("Simulation Moon body data must be finite and positive.");
    }
    if (!config.environmentConfig.moonTransform.isFinite()) {
        throw std::runtime_error("Simulation Moon transform must be finite.");
    }
    if (config.terrainLandingPadRadius < 0.0 ||
        config.terrainLandingPadBlendRadius < config.terrainLandingPadRadius) {
        throw std::runtime_error("Invalid terrain landing pad radii.");
    }
    if (config.terrainPhysicalDetailRadius < 0.0 ||
        config.terrainPhysicalDetailBlendRadius < config.terrainPhysicalDetailRadius) {
        throw std::runtime_error("Invalid terrain physical detail radii.");
    }
    if (config.landerParameters.dryMass <= 0.0) {
        throw std::runtime_error("Lander dry mass must be positive.");
    }
    if (config.landerParameters.initialMass <= config.landerParameters.dryMass) {
        throw std::runtime_error("Lander initial mass must be greater than dry mass.");
    }
    if (config.landerParameters.mainEngineMaxThrust <= config.landerParameters.mainEngineMinThrust) {
        throw std::runtime_error("Main engine max thrust must be greater than min thrust.");
    }
    if (config.landerParameters.mainEngineIsp <= 0.0) {
        throw std::runtime_error("Main engine Isp must be positive.");
    }
    if (config.trajectorySampleInterval < 0.0) {
        throw std::runtime_error("Trajectory sample interval must be non-negative.");
    }
    if (config.contactSettlingDuration < 0.0) {
        throw std::runtime_error("Contact settling duration must be non-negative.");
    }
    if (config.contactMinFeetForStableLanding < 1) {
        throw std::runtime_error("Contact stable landing requires at least one foot.");
    }
    if (config.contactSettledMaxAbsVerticalSpeed < 0.0 ||
        config.contactSettledMaxHorizontalSpeed < 0.0 ||
        config.contactSettledMaxAngularSpeed < 0.0 ||
        config.contactSettledMaxTiltAngle < 0.0) {
        throw std::runtime_error("Contact settling thresholds must be non-negative.");
    }
    if (config.autopilotConfig.trajectoryTracker.referenceTrajectory.empty()) {
        throw std::runtime_error("Realtime simulation requires a non-empty reference trajectory.");
    }

    config.terrainCraterCount = std::max(0, config.terrainCraterCount);
    return config;
}

std::unique_ptr<physics::TerrainModel> RealtimeSimulation::makeTerrain(
    const RealtimeSimulationConfig& config) {
    physics::LunarTerrainConfig terrainConfig;
    terrainConfig.bodyRadiusM = config.environmentConfig.moonBody.radiusM;
    terrainConfig.patchRadiusM = config.terrainPatchRadius;
    terrainConfig.verticalOffsetM = config.terrainVerticalOffset;
    terrainConfig.reliefStrengthM = config.terrainReliefStrength;
    terrainConfig.landingPadRadiusM = config.terrainLandingPadRadius;
    terrainConfig.landingPadBlendRadiusM = config.terrainLandingPadBlendRadius;
    terrainConfig.physicalDetailRadiusM = config.terrainPhysicalDetailRadius;
    terrainConfig.physicalDetailBlendRadiusM = config.terrainPhysicalDetailBlendRadius;
    terrainConfig.craterCount = config.terrainCraterCount;
    terrainConfig.craterSeed = config.terrainCraterSeed;

    return std::make_unique<physics::ProceduralLunarTerrain>(terrainConfig);
}

control::LandingAutopilotConfig RealtimeSimulation::makeAutopilotConfig(
    const RealtimeSimulationConfig& config) {
    control::LandingAutopilotConfig autopilotConfig = config.autopilotConfig;
    autopilotConfig.rcsMode =
        config.pulseRcs ? control::RcsControlMode::Pulse : control::RcsControlMode::Continuous;
    return autopilotConfig;
}

void RealtimeSimulation::stepFixed() {
    // Один фиксированный шаг симуляции: отчет о посадке -> автопилот -> actuator command
    // -> интегратор -> контакт/статус -> world snapshot для визуала.
    // Используется: simulation RealtimeSimulation.cpp step.
    if (isTerminal()) {
        return;
    }

    if (mTime >= mConfig.maxTime) {
        mLastReport = mLandingChecker.timeoutReport(mState, mLander.dryMass());
        recordTrajectoryPointIfNeeded(true);
        return;
    }

    updateLandingReportFromState();
    if (isTerminal()) {
        recordTrajectoryPointIfNeeded(true);
        return;
    }

    physics::ActuatorCommand commandedControl =
        mController.computeControl(mState, mLanderApi, mEnvironment, mTime);
    if (mConfig.mainThrustSlewRateNPerSecond > 0.0) {
        // Ограничение скорости нарастания тяги не дает автопилоту
        // не телепортировал двигатель между режимами за один физический шаг.
        // Используется: simulation RealtimeSimulation.cpp stepFixed.
        const double maxThrustDelta =
            mConfig.mainThrustSlewRateNPerSecond * mConfig.timeStep;
        const double previousThrust = mLastControl.mainThrustN;
        if (commandedControl.mainThrustN > previousThrust + maxThrustDelta) {
            commandedControl.mainThrustN = previousThrust + maxThrustDelta;
        } else if (commandedControl.mainThrustN < previousThrust - maxThrustDelta) {
            commandedControl.mainThrustN = previousThrust - maxThrustDelta;
        }
    }
    applyContactCutoff(commandedControl);
    mLastControl = commandedControl;
    mIntegrator.step(mDynamics, mState, mLastControl, mConfig.timeStep);
    mTime += mConfig.timeStep;

    if (mTime >= mConfig.maxTime) {
        mLastReport = mLandingChecker.timeoutReport(mState, mLander.dryMass());
        mLastContactState = mDynamics.contactState(mState);
        enrichReportWithContact(mLastReport);
    } else {
        updateLandingReportFromState();
    }

    if (!mConfig.enableLandingLegContact) {
        snapToSurfaceIfTouchdown();
    }
    updateWorldObjects();
    recordTrajectoryPointIfNeeded(isTerminal());
}

void RealtimeSimulation::snapToSurfaceIfTouchdown() {
    // Режим без контактной модели: после touchdown просто ставим аппарат на поверхность,
    // чтобы старая проверка посадки не оставляла модель чуть ниже terrain.
    // Используется: simulation RealtimeSimulation.cpp stepFixed.
    if (!mLastReport.touchdown || mLastReport.metrics.height >= 0.0) {
        return;
    }

    const auto frame = mEnvironment.terrainSurfaceFrame(mState.positionWorld, mState.velocityWorld);
    mState.positionWorld -= mLastReport.metrics.height * frame.up;
    mLastReport = mLandingChecker.check(mState, mLander.dryMass());
}

void RealtimeSimulation::finalizeContactLandingPose(physics::LandingStatus finalStatus) {
    // Когда ноги уже успокоились, фиксируем красивую финальную позу:
    // выравниваем Body +Y по нормали, убираем отрицательную вертикальную скорость
    // и чуть поджимаем ноги, чтобы посадка визуально стояла на грунте.
    // Используется: simulation RealtimeSimulation.cpp updateLandingReportFromState.
    if (!mConfig.enableLandingLegContact ||
        mLastContactState.points == nullptr ||
        mLastContactState.points->IsEmpty()) {
        return;
    }

    const physics::LocalSurfaceFrame surfaceFrame =
        mEnvironment.terrainSurfaceFrame(mState.positionWorld, math::Vector3::zero());
    math::Vector3 liftDirection = surfaceFrame.up;
    liftDirection = normalizedOrFallback(liftDirection, math::Vector3::unitY());

    const math::Vector3 currentForwardWorld =
        mState.orientationBodyToWorld.rotateBodyToWorld(math::Vector3::unitZ());
    mState.orientationBodyToWorld = orientationFromBodyYAndForwardHint(
        liftDirection,
        currentForwardWorld,
        surfaceFrame.north);

    double requiredLiftM = 0.0;
    for (int i = 0; i < mLastContactState.points->GetLength(); ++i) {
        const physics::LandingLegContactPointState& point =
            mLastContactState.points->Get(i);
        const math::Vector3 pointWorld =
            mState.positionWorld +
            mState.orientationBodyToWorld.rotateBodyToWorld(point.pointBody);
        const physics::LocalSurfaceFrame frame =
            mEnvironment.terrainSurfaceFrame(pointWorld, math::Vector3::zero());
        if (frame.height >= 0.0) {
            continue;
        }

        const double alignment = std::max(
            0.20,
            std::abs(math::dot(liftDirection, normalizedOrFallback(frame.up, math::Vector3::unitY()))));
        requiredLiftM = std::max(requiredLiftM, -frame.height / alignment);
    }

    if (requiredLiftM > 0.0) {
        mState.positionWorld += liftDirection * requiredLiftM;
    }

    const double normalVelocity = math::dot(mState.velocityWorld, liftDirection);
    if (normalVelocity < 0.0) {
        mState.velocityWorld -= normalVelocity * liftDirection;
    }
    mState.angularVelocityBody = math::Vector3::zero();

    mLastContactState = mDynamics.contactState(mState);
    const double finalCompressionM = std::min(
        1.0e-3,
        mConfig.landingLegContactConfig.maxCompressionM * 0.01);
    const double targetClearanceM = -finalCompressionM;
    if (mLastContactState.minFootClearanceM > targetClearanceM) {
        mState.positionWorld -=
            liftDirection * (mLastContactState.minFootClearanceM - targetClearanceM);
        mLastContactState = mDynamics.contactState(mState);
    }
    if (mLastContactState.minFootClearanceM < targetClearanceM) {
        mState.positionWorld +=
            liftDirection * (targetClearanceM - mLastContactState.minFootClearanceM);
        mLastContactState = mDynamics.contactState(mState);
    }

    mLastReport = mLandingChecker.check(mState, mLander.dryMass());
    enrichReportWithContact(mLastReport);
    mLastReport.touchdown = true;
    mLastReport.status = finalStatus;
}

void RealtimeSimulation::resetContactLandingState() {
    mFirstContactTime = -1.0;
    mStableContactSince = -1.0;
    mContactHasOccurred = false;
    mLastContactState = physics::LandingLegContactState{};
}

void RealtimeSimulation::enrichReportWithContact(physics::LandingReport& report) const {
    report.metrics.feetInContactCount = mLastContactState.feetInContactCount;
    report.metrics.minFootClearance = mLastContactState.minFootClearanceM;
    report.metrics.maxLegCompression = mLastContactState.maxCompressionM;
    report.metrics.maxContactForce = mLastContactState.maxNormalForceN;
}

bool RealtimeSimulation::contactSettled(const physics::LandingReport& report) const {
    // “Settled” - это не первое касание, а спокойное состояние: достаточно ног
    // стоит на земле, скорости малы, углы в пределах и пружины не пробиты.
    // Используется: simulation RealtimeSimulation.cpp updateLandingReportFromState.
    return mLastContactState.feetInContactCount >= mConfig.contactMinFeetForStableLanding &&
           std::abs(report.metrics.verticalSpeed) <= mConfig.contactSettledMaxAbsVerticalSpeed &&
           report.metrics.horizontalSpeed <= mConfig.contactSettledMaxHorizontalSpeed &&
           report.metrics.angularSpeed <= mConfig.contactSettledMaxAngularSpeed &&
           report.metrics.tiltAngle <= mConfig.contactSettledMaxTiltAngle &&
           mLastContactState.maxCompressionM <= mConfig.landingLegContactConfig.maxCompressionM &&
           !mLastContactState.forceLimitExceeded &&
           !mLastContactState.compressionLimitExceeded;
}

void RealtimeSimulation::updateLandingReportFromState() {
    // Основной автомат статуса посадки. До контакта доверяем LandingChecker,
    // после контакта держим промежуточные FirstContact/Settling и только затем
    // переводим в финальный LandedSoft/LandedHard/Destroyed.
    // Используется: simulation RealtimeSimulation.cpp stepFixed.
    mLastContactState = mDynamics.contactState(mState);
    physics::LandingReport report = mLandingChecker.check(mState, mLander.dryMass());
    enrichReportWithContact(report);

    if (!mConfig.enableLandingLegContact) {
        mLastReport = report;
        return;
    }

    const bool contactNow =
        mLastContactState.hasContact() ||
        report.metrics.height <= mConfig.landingLegContactConfig.contactToleranceM;

    if (!contactNow && !mContactHasOccurred) {
        mLastReport = report;
        return;
    }

    if (contactNow && !mContactHasOccurred) {
        mContactHasOccurred = true;
        mFirstContactTime = mTime;
    }

    report.touchdown = mContactHasOccurred;

    if (mLastContactState.forceLimitExceeded || mLastContactState.compressionLimitExceeded) {
        report.status = physics::LandingStatus::Destroyed;
        mStableContactSince = -1.0;
        mLastReport = report;
        return;
    }

    const physics::LandingCriteria& landingCriteria = mConfig.landingCriteria;
    const bool catastrophicImpact =
        std::abs(report.metrics.verticalSpeed) > landingCriteria.maxSurvivableAbsVerticalSpeed ||
        report.metrics.horizontalSpeed > landingCriteria.maxSurvivableHorizontalSpeed ||
        report.metrics.tiltAngle > landingCriteria.maxSurvivableTiltAngle ||
        report.metrics.angularSpeed > landingCriteria.maxSurvivableAngularSpeed;

    if ((report.status == physics::LandingStatus::Destroyed && catastrophicImpact) ||
        report.status == physics::LandingStatus::TippedOver ||
        report.status == physics::LandingStatus::OutOfFuel) {
        mStableContactSince = -1.0;
        mLastReport = report;
        return;
    }

    if (contactSettled(report)) {
        if (mStableContactSince < 0.0) {
            mStableContactSince = mTime;
        }
        if (mTime - mStableContactSince >= mConfig.contactSettlingDuration) {
            report.status = report.status == physics::LandingStatus::LandedHard
                ? physics::LandingStatus::LandedHard
                : physics::LandingStatus::LandedSoft;
            mLastReport = report;
            finalizeContactLandingPose(report.status);
            return;
        }
    } else {
        mStableContactSince = -1.0;
    }

    report.status = (mTime - mFirstContactTime) <= mConfig.timeStep + 1.0e-12
        ? physics::LandingStatus::FirstContact
        : physics::LandingStatus::Settling;
    mLastReport = report;
}

void RealtimeSimulation::applyContactCutoff(physics::ActuatorCommand& command) const {
    // После первого контакта можно жестко выключить двигатели, чтобы аппарат
    // не продолжал “толкать” себя через грунт во время settling.
    // Используется: simulation RealtimeSimulation.cpp stepFixed.
    if (!mConfig.enableLandingLegContact ||
        !mConfig.cutMainEngineOnContact ||
        !mContactHasOccurred) {
        return;
    }

    command.mainThrustN = 0.0;
    core::FillSequence(command.rcsThrustsN, 0.0);
}

void RealtimeSimulation::recordTrajectoryPointIfNeeded(bool force) {
    // Фактическая траектория пишется редко, не каждый physics step:
    // так линия остается легкой для визуала и при этом достаточно гладкой.
    // Используется: simulation RealtimeSimulation.cpp reset, simulation RealtimeSimulation.cpp stepFixed.
    if (!mState.isFinite()) {
        return;
    }

    if (!force &&
        mConfig.trajectorySampleInterval > 0.0 &&
        mTime + 1.0e-12 < mNextTrajectorySampleTime) {
        return;
    }

    const bool shouldRecord =
        mTrajectorySamples->IsEmpty() ||
        (mTrajectorySamples->GetLast().positionWorld - mState.positionWorld).norm() > 1.0e-9 ||
        force;

    if (shouldRecord) {
        mTrajectorySamples->Append(TrajectorySample{
            mState.positionWorld,
            mState.velocityWorld,
            mTime,
            currentDescentPhase()
        });
    }

    if (mConfig.trajectorySampleInterval > 0.0) {
        while (mNextTrajectorySampleTime <= mTime + 1.0e-12) {
            mNextTrajectorySampleTime += mConfig.trajectorySampleInterval;
        }
    } else {
        mNextTrajectorySampleTime = mTime;
    }

    if (mConfig.maxTrajectorySamples > 0 &&
        static_cast<std::size_t>(mTrajectorySamples->GetLength()) >
            mConfig.maxTrajectorySamples) {
        const int excess = mTrajectorySamples->GetLength() -
            static_cast<int>(mConfig.maxTrajectorySamples);
        core::TrimFirstN(mTrajectorySamples, excess);
    }
}

control::DescentPhase RealtimeSimulation::currentDescentPhase() const {
    return isTerminal() || mContactHasOccurred
        ? control::DescentPhase::Touchdown
        : mController.currentPhase(mState, mEnvironment, mTime);
}

void RealtimeSimulation::initializeWorldObjects() {
    // Мир содержит только то, что нужно визуалу как объекты сцены:
    // небесные тела, сам аппарат и маркер цели. Физика не читает геометрию обратно.
    // Используется: simulation RealtimeSimulation.cpp RealtimeSimulation.
    world::WorldObject& moonObject =
        mWorld.createObject("Moon", world::ObjectKind::CelestialBody, mConfig.environmentConfig.moonTransform);
    moonObject.setCelestialBody(mConfig.environmentConfig.moonBody);
    mMoonObjectId = moonObject.id();

    world::WorldObject& earthObject =
        mWorld.createObject(
            "Earth",
            world::ObjectKind::CelestialBody,
            earthSkyTransform(mConfig.environmentConfig.moonTransform.positionWorld));
    earthObject.setCelestialBody(world::defaultEarthBody());
    mEarthObjectId = earthObject.id();

    world::WorldObject& sunObject =
        mWorld.createObject(
            "Sun",
            world::ObjectKind::CelestialBody,
            sunSkyTransform(mConfig.environmentConfig.moonTransform.positionWorld));
    sunObject.setCelestialBody(world::defaultSunBody());
    mSunObjectId = sunObject.id();

    world::Transform landerTransform;
    landerTransform.positionWorld = mInitialState.positionWorld;
    landerTransform.orientationBodyToWorld = mInitialState.orientationBodyToWorld;

    world::WorldObject& landerObject =
        mWorld.createObject("Lander", world::ObjectKind::Rocket, landerTransform);
    landerObject.setGeometry(vehicle::landerGeometryPrimitives(mLander));
    mLanderObjectId = landerObject.id();

    world::Transform targetTransform;
    targetTransform.positionWorld = mConfig.targetWorld;
    mTargetObjectId =
        mWorld.createObject("Landing target", world::ObjectKind::VisualMarker, targetTransform).id();
}

void RealtimeSimulation::updateWorldObjects() {
    // Каждый кадр синхронизируем world object lander-а с физическим состоянием.
    // Если ноги реально сжаты контактом, пересобираем визуальную геометрию ног.
    // Используется: simulation RealtimeSimulation.cpp stepFixed, simulation RealtimeSimulation.cpp reset.
    if (world::WorldObject* landerObject = mWorld.find(mLanderObjectId)) {
        world::Transform transform;
        transform.positionWorld = mState.positionWorld;
        transform.orientationBodyToWorld = mState.orientationBodyToWorld;
        landerObject->setTransform(transform);

        const bool useContactGeometry =
            mConfig.enableLandingLegContact &&
            mLastContactState.hasContact() &&
            mLastContactState.maxCompressionM > 1.0e-6;
        if (useContactGeometry) {
            std::unique_ptr<core::Sequence<math::Vector3>> contactPoints(
                visualLandingContactPointsBody());
            std::unique_ptr<core::Sequence<math::Vector3>> contactNormals(
                visualLandingContactNormalsBody());
            landerObject->setGeometry(
                vehicle::landerGeometryPrimitives(
                    mLander,
                    contactPoints.get(),
                    contactNormals.get()));
            mLanderContactGeometryActive = true;
        } else if (mLanderContactGeometryActive) {
            landerObject->setGeometry(vehicle::landerGeometryPrimitives(mLander));
            mLanderContactGeometryActive = false;
        }
    }

    if (world::WorldObject* targetObject = mWorld.find(mTargetObjectId)) {
        world::Transform transform;
        transform.positionWorld = mConfig.targetWorld;
        targetObject->setTransform(transform);
    }
}

core::Sequence<math::Vector3>*
RealtimeSimulation::visualLandingContactPointsBody() const {
    // Физическая точка контакта остается простой, а визуальная footpad-точка
    // поднимается/сдвигается по нормали, чтобы стойка выглядела сжатой.
    // Используется: simulation RealtimeSimulation.cpp updateWorldObjects.
    core::Sequence<math::Vector3>* feet =
        mLander.geometry().landingContactPointsBody()->CloneSequence();
    if (!mConfig.enableLandingLegContact ||
        mLastContactState.points == nullptr ||
        mLastContactState.points->IsEmpty()) {
        return feet;
    }

    const vehicle::LanderLandingGearGeometrySpec& gear =
        vehicle::defaultLanderGeometrySpec().landingGear;

    for (int i = 0; i < mLastContactState.points->GetLength(); ++i) {
        const physics::LandingLegContactPointState& point =
            mLastContactState.points->Get(i);
        if (point.index >= static_cast<std::size_t>(feet->GetLength()) ||
            point.compressionM <= 0.0) {
            continue;
        }
        const math::Vector3 normalBody =
            normalizedOrFallback(
                mState.orientationBodyToWorld.rotateWorldToBody(point.normalWorld),
                math::Vector3::unitY());
        math::Vector3 visualFootBody = point.pointBody + normalBody * point.compressionM;
        visualFootBody += normalBody * requiredFootpadTerrainLift(
            mEnvironment,
            mState,
            visualFootBody,
            normalBody,
            gear);
        feet->Set(static_cast<int>(point.index), visualFootBody);
    }

    return feet;
}

core::Sequence<math::Vector3>*
RealtimeSimulation::visualLandingContactNormalsBody() const {
    // Нормали контакта переводятся в Body frame, чтобы генератор lander geometry
    // мог повернуть footpad-ы по наклону terrain.
    // Используется: simulation RealtimeSimulation.cpp updateWorldObjects.
    core::Sequence<math::Vector3>* normals = core::MakeSequence<math::Vector3>();
    const int contactPointCount =
        mLander.geometry().landingContactPointsBody()->GetLength();
    for (int i = 0; i < contactPointCount; ++i) {
        normals->Append(math::Vector3::unitY());
    }
    if (!mConfig.enableLandingLegContact ||
        mLastContactState.points == nullptr ||
        mLastContactState.points->IsEmpty()) {
        return normals;
    }

    for (int i = 0; i < mLastContactState.points->GetLength(); ++i) {
        const physics::LandingLegContactPointState& point =
            mLastContactState.points->Get(i);
        if (point.index >= static_cast<std::size_t>(normals->GetLength()) ||
            point.compressionM <= 0.0) {
            continue;
        }
        normals->Set(static_cast<int>(point.index), normalizedOrFallback(
            mState.orientationBodyToWorld.rotateWorldToBody(point.normalWorld),
            math::Vector3::unitY()));
    }

    return normals;
}

} // namespace lunar::simulation
