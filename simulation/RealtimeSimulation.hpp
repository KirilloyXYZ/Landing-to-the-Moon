#pragma once

#include "control/LandingAutopilot.hpp"
#include "core/sequence/SequenceHelpers.hpp"
#include "math/MathUtils.hpp"
#include "math/Vector3.hpp"
#include "physics/Dynamics.hpp"
#include "physics/Environment.hpp"
#include "physics/Integrator.hpp"
#include "physics/rocket/Lander.hpp"
#include "physics/rocket/LanderParameters.hpp"
#include "physics/rocket/LandingChecker.hpp"
#include "physics/surface/LunarTerrain.hpp"
#include "physics/PhysicalConstants.hpp"
#include "physics/RigidBodyState.hpp"
#include "simulation/VisualTelemetry.hpp"
#include "simulation/TrajectorySample.hpp"
#include "vehicle/DefaultLander.hpp"
#include "vehicle/LanderApi.hpp"
#include "world/World.hpp"

#include <memory>

namespace lunar::simulation {

// Все настройки одного запуска realtime-симуляции: физика, рельеф, аппарат,
// автопилот и начальное состояние собираются здесь перед созданием Simulation.
// Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalDescentRealtimeConfig, simulation RealtimeSimulation.cpp validatedConfig, bindings PyLunarModule.cpp PYBIND11_MODULE.
struct RealtimeSimulationConfig {
    double timeStep = physics::PhysicalConstants::defaultTimeStep;
    double maxTime = 360.0;

    double terrainVerticalOffset = 0.0;

    double terrainPatchRadius = 80'000.0;
    double terrainReliefStrength = 18.0;
    double terrainLandingPadRadius = 6.2;
    double terrainLandingPadBlendRadius = 13.0;
    double terrainPhysicalDetailRadius = 720.0;
    double terrainPhysicalDetailBlendRadius = 2400.0;
    int terrainCraterCount = 180;
    unsigned int terrainCraterSeed = 42U;

    double trajectorySampleInterval = 0.10;
    std::size_t maxTrajectorySamples = 3000;

    double mainThrustSlewRateNPerSecond = 6000.0;
    bool pulseRcs = false;

    bool enableLandingLegContact = true;
    bool cutMainEngineOnContact = true;
    physics::LandingCriteria landingCriteria = {};
    physics::LandingLegContactConfig landingLegContactConfig = {};
    double contactSettlingDuration = 0.70;
    int contactMinFeetForStableLanding = 3;
    double contactSettledMaxAbsVerticalSpeed = 0.18;
    double contactSettledMaxHorizontalSpeed = 0.30;
    double contactSettledMaxAngularSpeed = math::degToRad(0.90);
    double contactSettledMaxTiltAngle = math::degToRad(5.0);

    physics::LanderParameters landerParameters = {};
    control::LandingAutopilotConfig autopilotConfig = {};
    physics::EnvironmentConfig environmentConfig = {};
    math::Vector3 targetWorld = math::Vector3::zero();
    physics::RigidBodyState initialState = {};
};

// Главный runtime-объект: держит состояние аппарата, мир для визуала,
// автопилот, интегратор и контактную модель; наружу отдает только step/telemetry.
// Используется: visual simulation.py SimulationClient.step, bindings PyLunarModule.cpp PYBIND11_MODULE, tests core_smoke_tests.cpp testNearOrbitalPlanAndTelemetryStayRich.
class RealtimeSimulation {
public:
    explicit RealtimeSimulation(RealtimeSimulationConfig config);
    ~RealtimeSimulation();

    void reset();

    VisualTelemetry step();
    void stepPhysics();
    void stepPhysicsSteps(int steps);
    VisualTelemetry telemetry() const;

    bool isTerminal() const;
    physics::LandingStatus status() const;
    const char* statusName() const;

    double time() const;
    double timeStep() const;

    double terrainHeightLocal(double eastM, double northM) const;
    math::Vector3 terrainNormalLocal(double eastM, double northM) const;
    physics::TerrainMeshPatch terrainMeshPatchLocal(
        double centerEastM,
        double centerNorthM,
        double sizeM,
        int resolution) const;

private:
    static RealtimeSimulationConfig validatedConfig(RealtimeSimulationConfig config);
    static std::unique_ptr<physics::TerrainModel> makeTerrain(const RealtimeSimulationConfig& config);
    static control::LandingAutopilotConfig makeAutopilotConfig(const RealtimeSimulationConfig& config);

    void stepFixed();
    void snapToSurfaceIfTouchdown();
    void finalizeContactLandingPose(physics::LandingStatus finalStatus);
    void updateLandingReportFromState();
    void resetContactLandingState();
    void enrichReportWithContact(physics::LandingReport& report) const;
    bool contactSettled(const physics::LandingReport& report) const;
    void applyContactCutoff(physics::ActuatorCommand& command) const;
    void recordTrajectoryPointIfNeeded(bool force = false);
    control::DescentPhase currentDescentPhase() const;
    void initializeWorldObjects();
    void updateWorldObjects();
    core::Sequence<math::Vector3>* visualLandingContactPointsBody() const;
    core::Sequence<math::Vector3>* visualLandingContactNormalsBody() const;

    RealtimeSimulationConfig mConfig;
    std::unique_ptr<physics::TerrainModel> mTerrain;
    physics::Environment mEnvironment;
    physics::RcsSystem mRcsSystem;
    physics::Lander mLander;
    vehicle::LanderApi mLanderApi;
    world::World mWorld;
    world::ObjectId mMoonObjectId = world::ObjectId::invalid();
    world::ObjectId mEarthObjectId = world::ObjectId::invalid();
    world::ObjectId mSunObjectId = world::ObjectId::invalid();
    world::ObjectId mLanderObjectId = world::ObjectId::invalid();
    world::ObjectId mTargetObjectId = world::ObjectId::invalid();
    control::LandingAutopilot mController;
    physics::Dynamics mDynamics;
    physics::Rk4Integrator mIntegrator;
    physics::LandingConditionChecker mLandingChecker;

    physics::RigidBodyState mInitialState;
    physics::RigidBodyState mState;
    physics::ActuatorCommand mLastControl;
    physics::LandingReport mLastReport;
    physics::LandingLegContactState mLastContactState;

    double mTime = 0.0;
    double mNextTrajectorySampleTime = 0.0;
    double mFirstContactTime = -1.0;
    double mStableContactSince = -1.0;
    bool mContactHasOccurred = false;
    bool mLanderContactGeometryActive = false;
    core::Sequence<TrajectorySample>* mTrajectorySamples = nullptr;
};

} // namespace lunar::simulation
