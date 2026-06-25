#include "scenarios/AutoPdiTrajectoryPlanner.hpp"

#include "math/MathUtils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lunar::scenarios {
namespace {

bool isFinite(double value)
{
    return std::isfinite(value);
}

double horizontalNorm(const math::Vector3& value)
{
    return std::sqrt(value.x * value.x + value.z * value.z);
}

struct PlannedGateAltitudes {
    double highGateAltitude = 0.0;
    double approachGateAltitude = 0.0;
    double preCaptureAltitude = 0.0;
    double verticalCaptureAltitude = 0.0;
};

struct PlannedGateRanges {
    double highGateRange = 0.0;
    double approachGateRange = 0.0;
    double preCaptureRange = 0.0;
};

struct PlannedGateHorizontalSpeeds {
    double highGateHorizontalSpeed = 0.0;
    double approachGateHorizontalSpeed = 0.0;
    double preCaptureHorizontalSpeed = 0.0;
};

struct PlannedGateVerticalSpeeds {
    double highGateVerticalSpeed = 0.0;
    double approachGateVerticalSpeed = 0.0;
    double preCaptureVerticalSpeed = 0.0;
    double verticalCaptureVerticalSpeed = 0.0;
    double terminalVerticalSpeed = 0.0;
    double touchdownVerticalSpeed = 0.0;
};

struct AccelerationEnvelope {
    double gravityMagnitude = 0.0;
    double maxThrustAcceleration = 0.0;
    double hoverThrottleRatio = 0.0;
    double maxHorizontalAcceleration = 0.0;
    double maxUpwardVerticalAcceleration = 0.0;
};

// Этот planner бросает исключения рано: лучше остановить сборку сценария,
// чем получить “красивую”, но физически невозможную reference trajectory.
// Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
void requireFinite(double value, const char* name)
{
    if (!isFinite(value)) {
        throw std::runtime_error(std::string("Auto PDI planner requires finite ") + name + ".");
    }
}

void requireFiniteVector(const math::Vector3& value, const char* name)
{
    if (!value.isFinite()) {
        throw std::runtime_error(std::string("Auto PDI planner requires finite ") + name + ".");
    }
}

void requirePositive(double value, const char* name)
{
    if (value <= 0.0) {
        throw std::runtime_error(std::string("Auto PDI planner requires positive ") + name + ".");
    }
}

void requireOpenUnitFraction(double value, const char* name)
{
    if (!(value > 0.0 && value < 1.0)) {
        throw std::runtime_error(
            std::string("Auto PDI planner requires ") + name + " to be between 0 and 1.");
    }
}

void requireTiltPair(double maxTiltDeg, double plannedTiltDeg, const char* name)
{
    if (maxTiltDeg < 0.0 || plannedTiltDeg < 0.0) {
        throw std::runtime_error(
            std::string("Auto PDI planner requires non-negative tilt values for ") + name + ".");
    }
    if (plannedTiltDeg > maxTiltDeg) {
        throw std::runtime_error(
            std::string("Auto PDI planner requires planned tilt <= max tilt for ") + name + ".");
    }
}

void validateConfig(const AutoPdiPlannerConfig& config)
{
    requireFinite(config.sampleInterval, "sample interval");
    requireFinite(config.minDurationFactor, "minimum duration factor");
    requireFinite(config.nominalDurationFactor, "nominal duration factor");
    requireFinite(config.maxDurationFactor, "maximum duration factor");
    requireFinite(config.fuelDurationSafetyFactor, "fuel duration safety factor");
    requireFinite(config.maxHorizontalAcceleration, "maximum horizontal acceleration");
    requireFinite(config.maxVerticalAcceleration, "maximum vertical acceleration");
    requireFinite(config.horizontalAccelReserve, "horizontal acceleration reserve");
    requireFinite(config.verticalAccelReserve, "vertical acceleration reserve");
    requireFinite(config.dryMass, "dry mass");
    requireFinite(config.mainEngineMaxThrust, "main engine maximum thrust");
    requireFinite(config.mainEngineIsp, "main engine specific impulse");
    requireFinite(config.gravityEstimate, "gravity estimate");
    requireFinite(config.minInitialRange, "minimum initial range");
    requireFinite(
        config.minInitialAltitudeAboveTerminalEntry,
        "minimum initial altitude above terminal entry");
    requireFinite(
        config.minHorizontalPlanningAcceleration,
        "minimum horizontal planning acceleration");
    requireFinite(
        config.horizontalAccelerationTimeFactor,
        "horizontal acceleration time factor");
    requireFinite(config.minHorizontalClosureSpeed, "minimum horizontal closure speed");
    requireFinite(config.horizontalClosureSpeedFactor, "horizontal closure speed factor");
    requireFinite(config.verticalDescentRateEstimate, "vertical descent rate estimate");
    requireFinite(config.highGateTimeFraction, "high gate time fraction");
    requireFinite(config.approachGateTimeFraction, "approach gate time fraction");
    requireFinite(config.preCaptureTimeBlend, "pre-capture time blend");
    requireFinite(config.verticalCaptureTimeFraction, "vertical capture time fraction");
    requireFinite(config.terminalEntryTimeFraction, "terminal entry time fraction");
    requireFinite(config.terminalEntryAltitude, "terminal entry altitude");
    requireFinite(config.touchdownAltitude, "touchdown altitude");
    requireFinite(config.minVerticalCaptureAltitude, "minimum vertical capture altitude");
    requireFinite(config.maxVerticalCaptureAltitude, "maximum vertical capture altitude");
    requireFinite(config.highGateAltitudeFraction, "high gate altitude fraction");
    requireFinite(config.minHighGateAltitude, "minimum high gate altitude");
    requireFinite(config.maxHighGateAltitudeFraction, "maximum high gate altitude fraction");
    requireFinite(config.approachGateAltitudeFraction, "approach gate altitude fraction");
    requireFinite(config.minApproachGateAltitude, "minimum approach gate altitude");
    requireFinite(config.highToApproachAltitudeGap, "high-to-approach altitude gap");
    requireFinite(config.preCaptureAltitudeFraction, "pre-capture altitude fraction");
    requireFinite(config.minPreCaptureAltitude, "minimum pre-capture altitude");
    requireFinite(
        config.approachToPreCaptureAltitudeGap,
        "approach-to-pre-capture altitude gap");
    requireFinite(config.verticalCaptureAltitudeFraction, "vertical capture altitude fraction");
    requireFinite(
        config.preCaptureToVerticalCaptureAltitudeGap,
        "pre-capture-to-vertical-capture altitude gap");
    requireFinite(config.highGateVerticalSpeed, "high gate vertical speed");
    requireFinite(config.approachGateVerticalSpeed, "approach gate vertical speed");
    requireFinite(config.preCaptureVerticalSpeed, "pre-capture vertical speed");
    requireFinite(config.verticalCaptureVerticalSpeed, "vertical capture vertical speed");
    requireFinite(config.terminalVerticalSpeed, "terminal vertical speed");
    requireFinite(config.touchdownVerticalSpeed, "touchdown vertical speed");
    requireFinite(config.highGateSpeedFraction, "high gate speed fraction");
    requireFinite(config.approachGateSpeedFraction, "approach gate speed fraction");
    requireFinite(config.preCaptureSpeedFraction, "pre-capture speed fraction");
    requireFinite(config.minPreCaptureRange, "minimum pre-capture range");
    requireFinite(config.minGateRangeGap, "minimum gate range gap");
    requireFinite(config.highGateRangeFraction, "high gate range fraction");
    requireFinite(config.approachGateRangeFraction, "approach gate range fraction");
    requireFinite(config.preCaptureRangeFraction, "pre-capture range fraction");
    requireFinite(config.minHighGateRangeFraction, "minimum high gate range fraction");
    requireFinite(config.maxHighGateRangeFraction, "maximum high gate range fraction");
    requireFinite(config.minApproachGateRangeFraction, "minimum approach gate range fraction");
    requireFinite(config.minSegmentTime, "minimum segment time");
    requireFinite(config.maxTerminalSegmentTime, "maximum terminal segment time");
    requireFinite(
        config.maxVerticalCaptureToTerminalTime,
        "maximum vertical-capture-to-terminal time");
    requireFinite(config.maxAllowedHoverLikeTime, "maximum allowed hover-like time");
    requireFinite(config.startMaxTiltDeg, "start maximum tilt");
    requireFinite(config.startPlannedTiltDeg, "start planned tilt");
    requireFinite(config.highGateMaxTiltDeg, "high gate maximum tilt");
    requireFinite(config.highGatePlannedTiltDeg, "high gate planned tilt");
    requireFinite(config.approachGateMaxTiltDeg, "approach gate maximum tilt");
    requireFinite(config.approachGatePlannedTiltDeg, "approach gate planned tilt");
    requireFinite(config.preCaptureMaxTiltDeg, "pre-capture maximum tilt");
    requireFinite(config.preCapturePlannedTiltDeg, "pre-capture planned tilt");
    requireFinite(config.verticalCaptureMaxTiltDeg, "vertical capture maximum tilt");
    requireFinite(config.verticalCapturePlannedTiltDeg, "vertical capture planned tilt");
    requireFinite(config.terminalEntryMaxTiltDeg, "terminal entry maximum tilt");
    requireFinite(config.terminalEntryPlannedTiltDeg, "terminal entry planned tilt");
    requireFinite(config.touchdownMaxTiltDeg, "touchdown maximum tilt");
    requireFinite(config.touchdownPlannedTiltDeg, "touchdown planned tilt");

    if (config.sampleInterval <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive sample interval.");
    }
    if (config.horizontalAccelReserve <= 0.0 || config.verticalAccelReserve <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive acceleration reserves.");
    }
    requirePositive(config.dryMass, "dry mass");
    requirePositive(config.mainEngineMaxThrust, "main engine maximum thrust");
    requirePositive(config.mainEngineIsp, "main engine specific impulse");
    requirePositive(config.gravityEstimate, "gravity estimate");
    requirePositive(config.minInitialRange, "minimum initial range");
    requirePositive(
        config.minInitialAltitudeAboveTerminalEntry,
        "minimum initial altitude above terminal entry");
    requirePositive(
        config.minHorizontalPlanningAcceleration,
        "minimum horizontal planning acceleration");
    requirePositive(
        config.horizontalAccelerationTimeFactor,
        "horizontal acceleration time factor");
    requirePositive(config.minHorizontalClosureSpeed, "minimum horizontal closure speed");
    requirePositive(config.horizontalClosureSpeedFactor, "horizontal closure speed factor");
    requirePositive(config.verticalDescentRateEstimate, "vertical descent rate estimate");
    if (!(config.minDurationFactor < config.nominalDurationFactor &&
          config.nominalDurationFactor < config.maxDurationFactor)) {
        throw std::runtime_error(
            "Auto PDI planner requires minDurationFactor < nominalDurationFactor < maxDurationFactor.");
    }
    if (!(config.minDurationFactor > 0.0 &&
          config.fuelDurationSafetyFactor > 0.0 &&
          config.fuelDurationSafetyFactor <= 1.0)) {
        throw std::runtime_error(
            "Auto PDI planner requires positive duration factors and fuelDurationSafetyFactor <= 1.");
    }
    if (!(config.highGateTimeFraction < config.approachGateTimeFraction &&
          config.approachGateTimeFraction < config.verticalCaptureTimeFraction &&
          config.verticalCaptureTimeFraction < config.terminalEntryTimeFraction)) {
        throw std::runtime_error("Auto PDI planner gate time fractions must strictly increase.");
    }
    requireOpenUnitFraction(config.highGateTimeFraction, "high gate time fraction");
    requireOpenUnitFraction(config.approachGateTimeFraction, "approach gate time fraction");
    requireOpenUnitFraction(config.preCaptureTimeBlend, "pre-capture time blend");
    requireOpenUnitFraction(config.verticalCaptureTimeFraction, "vertical capture time fraction");
    requireOpenUnitFraction(config.terminalEntryTimeFraction, "terminal entry time fraction");
    if (!(config.touchdownAltitude < config.terminalEntryAltitude)) {
        throw std::runtime_error(
            "Auto PDI planner requires touchdown altitude below terminal entry altitude.");
    }
    if (!(config.minVerticalCaptureAltitude < config.maxVerticalCaptureAltitude)) {
        throw std::runtime_error(
            "Auto PDI planner requires minVerticalCaptureAltitude < maxVerticalCaptureAltitude.");
    }
    requireOpenUnitFraction(config.highGateAltitudeFraction, "high gate altitude fraction");
    requirePositive(config.minHighGateAltitude, "minimum high gate altitude");
    requireOpenUnitFraction(
        config.maxHighGateAltitudeFraction,
        "maximum high gate altitude fraction");
    requireOpenUnitFraction(config.approachGateAltitudeFraction, "approach gate altitude fraction");
    requirePositive(config.minApproachGateAltitude, "minimum approach gate altitude");
    requirePositive(config.highToApproachAltitudeGap, "high-to-approach altitude gap");
    requireOpenUnitFraction(config.preCaptureAltitudeFraction, "pre-capture altitude fraction");
    requirePositive(config.minPreCaptureAltitude, "minimum pre-capture altitude");
    requirePositive(
        config.approachToPreCaptureAltitudeGap,
        "approach-to-pre-capture altitude gap");
    requireOpenUnitFraction(
        config.verticalCaptureAltitudeFraction,
        "vertical capture altitude fraction");
    requirePositive(
        config.preCaptureToVerticalCaptureAltitudeGap,
        "pre-capture-to-vertical-capture altitude gap");
    if (config.highGateVerticalSpeed >= 0.0 ||
        config.approachGateVerticalSpeed >= 0.0 ||
        config.preCaptureVerticalSpeed >= 0.0 ||
        config.verticalCaptureVerticalSpeed >= 0.0 ||
        config.terminalVerticalSpeed >= 0.0 ||
        config.touchdownVerticalSpeed >= 0.0) {
        throw std::runtime_error("Auto PDI planner vertical speed caps must descend.");
    }
    if (config.highGateSpeedFraction < 0.0 ||
        config.approachGateSpeedFraction < 0.0 ||
        config.preCaptureSpeedFraction < 0.0) {
        throw std::runtime_error(
            "Auto PDI planner requires non-negative gate speed fraction caps.");
    }
    if (config.highGateSpeedFraction > 0.0) {
        requireOpenUnitFraction(config.highGateSpeedFraction, "high gate speed fraction");
    }
    if (config.approachGateSpeedFraction > 0.0) {
        requireOpenUnitFraction(config.approachGateSpeedFraction, "approach gate speed fraction");
    }
    if (config.preCaptureSpeedFraction > 0.0) {
        requireOpenUnitFraction(config.preCaptureSpeedFraction, "pre-capture speed fraction");
    }
    if (config.highGateSpeedFraction > 0.0 &&
        config.approachGateSpeedFraction > 0.0 &&
        config.preCaptureSpeedFraction > 0.0) {
        if (!(config.highGateSpeedFraction > config.approachGateSpeedFraction &&
              config.approachGateSpeedFraction > config.preCaptureSpeedFraction)) {
            throw std::runtime_error(
                "Auto PDI planner gate speed fraction caps must strictly decrease.");
        }
    }
    if (config.minPreCaptureRange <= 0.0 || config.minGateRangeGap <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive gate range constraints.");
    }
    requireOpenUnitFraction(config.highGateRangeFraction, "high gate range fraction");
    requireOpenUnitFraction(config.approachGateRangeFraction, "approach gate range fraction");
    requireOpenUnitFraction(config.preCaptureRangeFraction, "pre-capture range fraction");
    requireOpenUnitFraction(config.minHighGateRangeFraction, "minimum high gate range fraction");
    requireOpenUnitFraction(config.maxHighGateRangeFraction, "maximum high gate range fraction");
    requireOpenUnitFraction(
        config.minApproachGateRangeFraction,
        "minimum approach gate range fraction");
    if (!(config.minHighGateRangeFraction < config.maxHighGateRangeFraction)) {
        throw std::runtime_error(
            "Auto PDI planner requires minHighGateRangeFraction < maxHighGateRangeFraction.");
    }
    if (config.minSegmentTime <= 0.0 ||
        config.maxTerminalSegmentTime <= 0.0 ||
        config.maxVerticalCaptureToTerminalTime <= 0.0 ||
        config.maxAllowedHoverLikeTime <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive segment duration limits.");
    }
    requireTiltPair(config.startMaxTiltDeg, config.startPlannedTiltDeg, "start");
    requireTiltPair(config.highGateMaxTiltDeg, config.highGatePlannedTiltDeg, "high gate");
    requireTiltPair(
        config.approachGateMaxTiltDeg,
        config.approachGatePlannedTiltDeg,
        "approach gate");
    requireTiltPair(
        config.preCaptureMaxTiltDeg,
        config.preCapturePlannedTiltDeg,
        "pre-capture");
    requireTiltPair(
        config.verticalCaptureMaxTiltDeg,
        config.verticalCapturePlannedTiltDeg,
        "vertical capture");
    requireTiltPair(
        config.terminalEntryMaxTiltDeg,
        config.terminalEntryPlannedTiltDeg,
        "terminal entry");
    requireTiltPair(config.touchdownMaxTiltDeg, config.touchdownPlannedTiltDeg, "touchdown");
}

double positiveOverrideOrAuto(double overrideValue, double autoValue)
{
    if (overrideValue > 0.0) {
        return std::min(overrideValue, autoValue);
    }

    return autoValue;
}

AccelerationEnvelope resolveAccelerationEnvelope(
    const physics::RigidBodyState& initialState,
    const AutoPdiPlannerConfig& config)
{
    // Конверт ускорений показывает, что аппарат вообще может сделать:
    // сколько тяги остается после hover, сколько можно отдать в горизонтальное торможение.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    if (initialState.mass <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive initial mass.");
    }

    AccelerationEnvelope envelope;
    envelope.gravityMagnitude = config.gravityEstimate;
    envelope.maxThrustAcceleration = config.mainEngineMaxThrust / initialState.mass;
    if (envelope.maxThrustAcceleration <= envelope.gravityMagnitude) {
        throw std::runtime_error(
            "Auto PDI planner requires thrust acceleration to exceed gravity.");
    }

    envelope.hoverThrottleRatio =
        envelope.gravityMagnitude / envelope.maxThrustAcceleration;

    const double startMaxTiltRad =
        std::min(math::degToRad(config.startMaxTiltDeg), 0.5 * math::pi);
    const double maxHorizontalByTilt =
        envelope.maxThrustAcceleration * std::sin(startMaxTiltRad);
    const double maxHorizontalByHover =
        std::sqrt(
            std::max(
                0.0,
                envelope.maxThrustAcceleration * envelope.maxThrustAcceleration -
                    envelope.gravityMagnitude * envelope.gravityMagnitude));

    const double autoMaxHorizontalAcceleration =
        std::min(maxHorizontalByTilt, maxHorizontalByHover);
    const double autoMaxUpwardVerticalAcceleration =
        envelope.maxThrustAcceleration - envelope.gravityMagnitude;

    envelope.maxHorizontalAcceleration =
        positiveOverrideOrAuto(config.maxHorizontalAcceleration, autoMaxHorizontalAcceleration);
    envelope.maxUpwardVerticalAcceleration =
        positiveOverrideOrAuto(config.maxVerticalAcceleration, autoMaxUpwardVerticalAcceleration);

    requireFinite(envelope.gravityMagnitude, "gravity magnitude");
    requireFinite(envelope.maxThrustAcceleration, "maximum thrust acceleration");
    requireFinite(envelope.hoverThrottleRatio, "hover throttle ratio");
    requireFinite(envelope.maxHorizontalAcceleration, "maximum horizontal acceleration");
    requireFinite(
        envelope.maxUpwardVerticalAcceleration,
        "maximum upward vertical acceleration");

    if (envelope.maxHorizontalAcceleration <= 0.0 ||
        envelope.maxUpwardVerticalAcceleration <= 0.0) {
        throw std::runtime_error(
            "Auto PDI planner computed non-positive acceleration envelope.");
    }

    return envelope;
}

void validateInitialState(
    const LandingSiteFrame& siteFrame,
    const physics::RigidBodyState& initialState,
    const math::Vector3& localPosition,
    const math::Vector3& localVelocity,
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    requireFiniteVector(siteFrame.originWorld, "landing site origin");
    requireFiniteVector(siteFrame.up, "landing site up axis");
    requireFiniteVector(siteFrame.east, "landing site east axis");
    requireFiniteVector(siteFrame.north, "landing site north axis");

    if (!initialState.isFinite()) {
        throw std::runtime_error("Auto PDI planner requires finite initial rigid-body state.");
    }
    requireFiniteVector(localPosition, "initial local position");
    requireFiniteVector(localVelocity, "initial local velocity");
    requireFinite(diagnostics.initialRange, "initial range");
    requireFinite(diagnostics.initialAltitude, "initial altitude");
    requireFinite(diagnostics.initialHorizontalSpeed, "initial horizontal speed");
    requireFinite(diagnostics.initialVerticalSpeed, "initial vertical speed");

    if (diagnostics.initialRange <= config.minInitialRange) {
        throw std::runtime_error(
            "Auto PDI planner requires initial range greater than configured minimum.");
    }
    if (diagnostics.initialAltitude <=
        config.terminalEntryAltitude + config.minInitialAltitudeAboveTerminalEntry) {
        throw std::runtime_error(
            "Auto PDI planner requires initial altitude safely above terminal entry altitude.");
    }
    if (initialState.mass <= config.dryMass) {
        throw std::runtime_error("Auto PDI planner requires usable propellant in the initial state.");
    }
}

bool strictlyIncreasing(std::initializer_list<double> values)
{
    double previous = *values.begin();
    for (auto iterator = values.begin() + 1; iterator != values.end(); ++iterator) {
        if (!(previous < *iterator)) {
            return false;
        }
        previous = *iterator;
    }
    return true;
}

void validateGateTimes(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    if (!strictlyIncreasing({
            0.0,
            diagnostics.highGateTime,
            diagnostics.approachGateTime,
            diagnostics.preCaptureTime,
            diagnostics.verticalCaptureTime,
            diagnostics.terminalEntryTime,
            diagnostics.touchdownTime})) {
        throw std::runtime_error("Auto PDI planner gate times must be strictly increasing.");
    }

    const std::array<double, 6> segmentDurations = {
        diagnostics.highGateTime,
        diagnostics.approachGateTime - diagnostics.highGateTime,
        diagnostics.preCaptureTime - diagnostics.approachGateTime,
        diagnostics.verticalCaptureTime - diagnostics.preCaptureTime,
        diagnostics.terminalEntryTime - diagnostics.verticalCaptureTime,
        diagnostics.touchdownTime - diagnostics.terminalEntryTime
    };

    for (double duration : segmentDurations) {
        if (duration < config.minSegmentTime) {
            throw std::runtime_error(
                "Auto PDI planner produced a segment shorter than the minimum segment time.");
        }
    }

    if (diagnostics.terminalEntryTime - diagnostics.verticalCaptureTime >
        config.maxVerticalCaptureToTerminalTime) {
        throw std::runtime_error(
            "Auto PDI planner vertical-capture-to-terminal segment exceeds the time limit.");
    }
    if (diagnostics.touchdownTime - diagnostics.terminalEntryTime >
        config.maxTerminalSegmentTime) {
        throw std::runtime_error("Auto PDI planner terminal segment exceeds the time limit.");
    }
    if (diagnostics.touchdownTime - diagnostics.verticalCaptureTime >
        config.maxAllowedHoverLikeTime) {
        throw std::runtime_error(
            "Auto PDI planner vertical-capture-to-touchdown time is too hover-like.");
    }
}

void validateGateRanges(
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    if (!(diagnostics.initialRange > diagnostics.highGateRange &&
          diagnostics.highGateRange > diagnostics.approachGateRange &&
          diagnostics.approachGateRange > diagnostics.preCaptureRange &&
          diagnostics.preCaptureRange > 0.0)) {
        throw std::runtime_error("Auto PDI planner gate ranges must strictly decrease.");
    }
}

double descendingSpeedMagnitude(double verticalSpeed);

void validateGateHorizontalSpeeds(const AutoPdiPlannerDiagnostics& diagnostics)
{
    if (!(diagnostics.initialHorizontalSpeed > diagnostics.highGateHorizontalSpeed &&
          diagnostics.highGateHorizontalSpeed > diagnostics.approachGateHorizontalSpeed &&
          diagnostics.approachGateHorizontalSpeed > diagnostics.preCaptureHorizontalSpeed &&
          diagnostics.preCaptureHorizontalSpeed >= 0.0)) {
        throw std::runtime_error("Auto PDI planner gate horizontal speeds must decrease.");
    }
}

void validateGateVerticalSpeeds(const AutoPdiPlannerDiagnostics& diagnostics)
{
    const double highGateDescentSpeed =
        descendingSpeedMagnitude(diagnostics.highGateVerticalSpeed);
    const double approachGateDescentSpeed =
        descendingSpeedMagnitude(diagnostics.approachGateVerticalSpeed);
    const double preCaptureDescentSpeed =
        descendingSpeedMagnitude(diagnostics.preCaptureVerticalSpeed);
    const double verticalCaptureDescentSpeed =
        descendingSpeedMagnitude(diagnostics.verticalCaptureVerticalSpeed);
    const double terminalDescentSpeed =
        descendingSpeedMagnitude(diagnostics.terminalVerticalSpeed);
    const double touchdownDescentSpeed =
        descendingSpeedMagnitude(diagnostics.touchdownVerticalSpeed);

    if (!(highGateDescentSpeed > approachGateDescentSpeed &&
          approachGateDescentSpeed > preCaptureDescentSpeed &&
          preCaptureDescentSpeed > verticalCaptureDescentSpeed &&
          verticalCaptureDescentSpeed > terminalDescentSpeed &&
          terminalDescentSpeed >= touchdownDescentSpeed &&
          touchdownDescentSpeed > 0.0)) {
        throw std::runtime_error("Auto PDI planner gate vertical speeds must taper down.");
    }
}

void validateGateAltitudes(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    if (!(diagnostics.initialAltitude > diagnostics.highGateAltitude &&
          diagnostics.highGateAltitude > diagnostics.approachGateAltitude &&
          diagnostics.approachGateAltitude > diagnostics.preCaptureAltitude &&
          diagnostics.preCaptureAltitude > diagnostics.verticalCaptureAltitude &&
          diagnostics.verticalCaptureAltitude > config.terminalEntryAltitude &&
          config.terminalEntryAltitude > config.touchdownAltitude)) {
        throw std::runtime_error("Auto PDI planner gate altitudes must strictly decrease.");
    }
}

PlannedGateAltitudes planGateAltitudes(
    const AutoPdiPlannerConfig& config,
    double initialAltitude)
{
    // Высоты gate-точек задаются долями от стартовой высоты, но зажимаются
    // минимальными зазорами, чтобы профиль не схлопнулся в один короткий участок.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    PlannedGateAltitudes altitudes;
    altitudes.highGateAltitude = math::clamp(
        config.highGateAltitudeFraction * initialAltitude,
        config.minHighGateAltitude,
        config.maxHighGateAltitudeFraction * initialAltitude);
    altitudes.approachGateAltitude = math::clamp(
        config.approachGateAltitudeFraction * initialAltitude,
        config.minApproachGateAltitude,
        altitudes.highGateAltitude - config.highToApproachAltitudeGap);
    altitudes.preCaptureAltitude = math::clamp(
        config.preCaptureAltitudeFraction * initialAltitude,
        config.minPreCaptureAltitude,
        altitudes.approachGateAltitude - config.approachToPreCaptureAltitudeGap);
    altitudes.verticalCaptureAltitude = math::clamp(
        config.verticalCaptureAltitudeFraction * initialAltitude,
        config.minVerticalCaptureAltitude,
        std::min(
            config.maxVerticalCaptureAltitude,
            altitudes.preCaptureAltitude - config.preCaptureToVerticalCaptureAltitudeGap));
    return altitudes;
}

PlannedGateRanges planGateRangesFromPolicy(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    // Дальности gate-точек сначала берутся политикой сценария: high -> approach
    // -> pre-capture должны монотонно приближать аппарат к цели.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    PlannedGateRanges ranges;
    ranges.highGateRange = math::clamp(
        config.highGateRangeFraction * diagnostics.initialRange,
        config.minHighGateRangeFraction * diagnostics.initialRange,
        config.maxHighGateRangeFraction * diagnostics.initialRange);
    ranges.approachGateRange = math::clamp(
        config.approachGateRangeFraction * diagnostics.initialRange,
        config.minApproachGateRangeFraction * diagnostics.initialRange,
        ranges.highGateRange - config.minGateRangeGap);
    ranges.preCaptureRange = math::clamp(
        config.preCaptureRangeFraction * diagnostics.initialRange,
        config.minPreCaptureRange,
        ranges.approachGateRange - config.minGateRangeGap);
    return ranges;
}

double stoppingDistance(double horizontalSpeed, double safeHorizontalAcceleration)
{
    return horizontalSpeed * horizontalSpeed / (2.0 * safeHorizontalAcceleration);
}

double horizontalGateSpeedFromBrakingEnvelope(
    const AutoPdiPlannerDiagnostics& diagnostics,
    double gateRange)
{
    // Скорость на gate выбирается так, чтобы оставшейся дистанции хватило
    // на торможение с safeHorizontalAcceleration.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planGateHorizontalSpeeds.
    const double rangeFraction =
        math::clamp(gateRange / diagnostics.initialRange, 0.0, 1.0);
    const double stoppingSpeed =
        std::sqrt(2.0 * diagnostics.safeHorizontalAcceleration * gateRange);
    const double terminalTaper =
        std::sqrt(std::max(0.0, 2.0 * rangeFraction - rangeFraction * rangeFraction));

    return std::min(
        diagnostics.initialHorizontalSpeed,
        stoppingSpeed * terminalTaper);
}

PlannedGateHorizontalSpeeds planGateHorizontalSpeeds(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics,
    const PlannedGateRanges& ranges)
{
    PlannedGateHorizontalSpeeds speeds;
    speeds.highGateHorizontalSpeed =
        horizontalGateSpeedFromBrakingEnvelope(diagnostics, ranges.highGateRange);
    speeds.approachGateHorizontalSpeed =
        horizontalGateSpeedFromBrakingEnvelope(diagnostics, ranges.approachGateRange);
    speeds.preCaptureHorizontalSpeed =
        horizontalGateSpeedFromBrakingEnvelope(diagnostics, ranges.preCaptureRange);

    if (config.highGateSpeedFraction > 0.0) {
        speeds.highGateHorizontalSpeed = std::min(
            speeds.highGateHorizontalSpeed,
            config.highGateSpeedFraction * diagnostics.initialHorizontalSpeed);
    }
    if (config.approachGateSpeedFraction > 0.0) {
        speeds.approachGateHorizontalSpeed = std::min(
            speeds.approachGateHorizontalSpeed,
            config.approachGateSpeedFraction * diagnostics.initialHorizontalSpeed);
    }
    if (config.preCaptureSpeedFraction > 0.0) {
        speeds.preCaptureHorizontalSpeed = std::min(
            speeds.preCaptureHorizontalSpeed,
            config.preCaptureSpeedFraction * diagnostics.initialHorizontalSpeed);
    }
    return speeds;
}

PlannedGateRanges constrainGateRangesForHorizontalStopping(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics,
    const PlannedGateRanges& plannedRanges,
    const PlannedGateHorizontalSpeeds& speeds)
{
    // Если policy поставила gate слишком близко к цели, раздвигаем дальности
    // до минимально возможных по тормозному пути.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    PlannedGateRanges ranges = plannedRanges;
    ranges.highGateRange = std::max(
        ranges.highGateRange,
        stoppingDistance(
            speeds.highGateHorizontalSpeed,
            diagnostics.safeHorizontalAcceleration));
    ranges.approachGateRange = std::max(
        ranges.approachGateRange,
        stoppingDistance(
            speeds.approachGateHorizontalSpeed,
            diagnostics.safeHorizontalAcceleration));
    ranges.preCaptureRange = std::max({
        ranges.preCaptureRange,
        config.minPreCaptureRange,
        stoppingDistance(
            speeds.preCaptureHorizontalSpeed,
            diagnostics.safeHorizontalAcceleration)
    });

    ranges.highGateRange = math::clamp(
        ranges.highGateRange,
        config.minHighGateRangeFraction * diagnostics.initialRange,
        config.maxHighGateRangeFraction * diagnostics.initialRange);
    ranges.approachGateRange = math::clamp(
        ranges.approachGateRange,
        config.minApproachGateRangeFraction * diagnostics.initialRange,
        ranges.highGateRange - config.minGateRangeGap);
    ranges.preCaptureRange = math::clamp(
        ranges.preCaptureRange,
        config.minPreCaptureRange,
        ranges.approachGateRange - config.minGateRangeGap);
    return ranges;
}

double preCaptureTimeFraction(const AutoPdiPlannerConfig& config)
{
    return config.approachGateTimeFraction +
        config.preCaptureTimeBlend *
            (config.verticalCaptureTimeFraction - config.approachGateTimeFraction);
}

double descendingSpeedMagnitude(double verticalSpeed)
{
    return std::max(0.0, -verticalSpeed);
}

double cappedVerticalSpeedForSegment(
    double altitudeDrop,
    double segmentDuration,
    double descentSpeedCap)
{
    // Вертикальная скорость сегмента выводится из падения высоты за время,
    // но не быстрее заданного cap: профиль должен снижаться, а не проваливаться.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planGateVerticalSpeeds.
    if (altitudeDrop <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive vertical segment altitude drop.");
    }
    if (segmentDuration <= 0.0) {
        throw std::runtime_error("Auto PDI planner requires positive vertical segment duration.");
    }

    const double averageDescentSpeed = altitudeDrop / segmentDuration;
    const double capMagnitude = descendingSpeedMagnitude(descentSpeedCap);
    const double plannedDescentSpeed =
        capMagnitude > 0.0
            ? std::min(averageDescentSpeed, capMagnitude)
            : averageDescentSpeed;
    return -plannedDescentSpeed;
}

PlannedGateVerticalSpeeds planGateVerticalSpeeds(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics)
{
    PlannedGateVerticalSpeeds speeds;
    speeds.highGateVerticalSpeed = cappedVerticalSpeedForSegment(
        diagnostics.initialAltitude - diagnostics.highGateAltitude,
        diagnostics.highGateTime,
        config.highGateVerticalSpeed);
    speeds.approachGateVerticalSpeed = cappedVerticalSpeedForSegment(
        diagnostics.highGateAltitude - diagnostics.approachGateAltitude,
        diagnostics.approachGateTime - diagnostics.highGateTime,
        config.approachGateVerticalSpeed);
    speeds.preCaptureVerticalSpeed = cappedVerticalSpeedForSegment(
        diagnostics.approachGateAltitude - diagnostics.preCaptureAltitude,
        diagnostics.preCaptureTime - diagnostics.approachGateTime,
        config.preCaptureVerticalSpeed);
    speeds.verticalCaptureVerticalSpeed = cappedVerticalSpeedForSegment(
        diagnostics.preCaptureAltitude - diagnostics.verticalCaptureAltitude,
        diagnostics.verticalCaptureTime - diagnostics.preCaptureTime,
        config.verticalCaptureVerticalSpeed);
    speeds.terminalVerticalSpeed = cappedVerticalSpeedForSegment(
        diagnostics.verticalCaptureAltitude - config.terminalEntryAltitude,
        diagnostics.terminalEntryTime - diagnostics.verticalCaptureTime,
        config.terminalVerticalSpeed);
    speeds.touchdownVerticalSpeed = cappedVerticalSpeedForSegment(
        config.terminalEntryAltitude - config.touchdownAltitude,
        diagnostics.touchdownTime - diagnostics.terminalEntryTime,
        config.touchdownVerticalSpeed);
    return speeds;
}

double requiredTotalDurationForVerticalSegment(
    double altitudeDrop,
    double segmentTimeFraction,
    double startVerticalSpeed,
    double endVerticalSpeed,
    const AutoPdiPlannerConfig& config)
{
    if (altitudeDrop <= 0.0) {
        return 0.0;
    }
    if (segmentTimeFraction <= 0.0) {
        throw std::runtime_error(
            "Auto PDI planner produced a non-positive vertical segment time fraction.");
    }

    const double averageDescentRateLimit = std::max({
        config.verticalDescentRateEstimate,
        descendingSpeedMagnitude(startVerticalSpeed),
        descendingSpeedMagnitude(endVerticalSpeed)
    });

    return altitudeDrop / (averageDescentRateLimit * segmentTimeFraction);
}

double estimateVerticalGateFeasibilityDuration(
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics,
    const PlannedGateAltitudes& altitudes)
{
    // Оцениваем минимальную общую длительность, при которой все вертикальные
    // сегменты успевают пройти свои высоты без нарушения caps.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    const double preCaptureFraction = preCaptureTimeFraction(config);

    return std::max({
        requiredTotalDurationForVerticalSegment(
            diagnostics.initialAltitude - altitudes.highGateAltitude,
            config.highGateTimeFraction,
            diagnostics.initialVerticalSpeed,
            config.highGateVerticalSpeed,
            config),
        requiredTotalDurationForVerticalSegment(
            altitudes.highGateAltitude - altitudes.approachGateAltitude,
            config.approachGateTimeFraction - config.highGateTimeFraction,
            config.highGateVerticalSpeed,
            config.approachGateVerticalSpeed,
            config),
        requiredTotalDurationForVerticalSegment(
            altitudes.approachGateAltitude - altitudes.preCaptureAltitude,
            preCaptureFraction - config.approachGateTimeFraction,
            config.approachGateVerticalSpeed,
            config.preCaptureVerticalSpeed,
            config),
        requiredTotalDurationForVerticalSegment(
            altitudes.preCaptureAltitude - altitudes.verticalCaptureAltitude,
            config.verticalCaptureTimeFraction - preCaptureFraction,
            config.preCaptureVerticalSpeed,
            config.verticalCaptureVerticalSpeed,
            config),
        requiredTotalDurationForVerticalSegment(
            altitudes.verticalCaptureAltitude - config.terminalEntryAltitude,
            config.terminalEntryTimeFraction - config.verticalCaptureTimeFraction,
            config.verticalCaptureVerticalSpeed,
            config.terminalVerticalSpeed,
            config),
        requiredTotalDurationForVerticalSegment(
            config.terminalEntryAltitude - config.touchdownAltitude,
            1.0 - config.terminalEntryTimeFraction,
            config.terminalVerticalSpeed,
            config.touchdownVerticalSpeed,
            config)
    });
}

double estimateFuelBudgetMaxDuration(
    const physics::RigidBodyState& initialState,
    const AutoPdiPlannerConfig& config)
{
    // Грубая верхняя граница длительности по топливу через ракетное уравнение:
    // сколько можно “платить” за hover-подобную тягу до сухой массы.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    const double initialHoverThrust = initialState.mass * config.gravityEstimate;
    if (initialHoverThrust <= 0.0) {
        throw std::runtime_error("Auto PDI planner computed non-positive hover thrust.");
    }
    if (config.mainEngineMaxThrust < initialHoverThrust) {
        throw std::runtime_error(
            "Auto PDI planner requires main engine thrust to exceed initial hover thrust.");
    }
    if (initialState.mass <= config.dryMass) {
        throw std::runtime_error("Auto PDI planner requires usable propellant for fuel budgeting.");
    }

    return config.mainEngineIsp * physics::PhysicalConstants::standardGravity /
        config.gravityEstimate * std::log(initialState.mass / config.dryMass);
}

math::Vector3 positionAtRange(
    const math::Vector3& startLocalPosition,
    double gateRange,
    double initialRange,
    double altitude)
{
    // Горизонтальная позиция gate-а лежит на линии от старта к цели,
    // а высота задается отдельно политикой altitude gates.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    const double scale = gateRange / initialRange;
    return math::Vector3{
        startLocalPosition.x * scale,
        altitude,
        startLocalPosition.z * scale
    };
}

math::Vector3 horizontalVelocityWithSpeed(
    const math::Vector3& initialLocalVelocity,
    double targetHorizontalSpeed,
    double verticalSpeed)
{
    const double initialHorizontalSpeed = horizontalNorm(initialLocalVelocity);
    if (initialHorizontalSpeed <= 1.0e-12) {
        return math::Vector3{0.0, verticalSpeed, 0.0};
    }

    const double fraction = targetHorizontalSpeed / initialHorizontalSpeed;
    return math::Vector3{
        initialLocalVelocity.x * fraction,
        verticalSpeed,
        initialLocalVelocity.z * fraction
    };
}

PdiReferenceKnot makeKnot(
    double time,
    const math::Vector3& position,
    const math::Vector3& velocity,
    control::DescentPhase phase,
    double maxTiltDeg,
    double plannedAttitudeTiltDeg)
{
    PdiReferenceKnot knot;
    knot.time = time;
    knot.localPosition = position;
    knot.localVelocity = velocity;
    knot.localAcceleration = math::Vector3::zero();
    knot.phase = phase;
    knot.maxTiltRad = math::degToRad(maxTiltDeg);
    knot.hasPlannedAttitudeTiltRad = true;
    knot.plannedAttitudeTiltRad = math::degToRad(plannedAttitudeTiltDeg);
    return knot;
}

void validateGeneratedReference(
    const LandingSiteFrame& siteFrame,
    const physics::RigidBodyState& initialState,
    const AutoPdiPlannerConfig& config,
    const AutoPdiPlannerDiagnostics& diagnostics,
    const control::ReferenceTrajectory& referenceTrajectory)
{
    // Финальная защита: planner мог пройти локальные расчеты, но reference
    // все равно обязана стартовать в initialState и закончиться в посадочном origin.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp planAutoPdiTrajectory.
    if (referenceTrajectory.empty()) {
        throw std::runtime_error("Auto PDI planner generated an empty reference trajectory.");
    }

    const auto* points = referenceTrajectory.points();
    for (int i = 0; i < points->GetLength(); ++i) {
        const auto& point = points->Get(i);
        if (!isFinite(point.time) ||
            !point.positionWorld.isFinite() ||
            !point.velocityWorld.isFinite() ||
            !point.accelerationWorld.isFinite()) {
            throw std::runtime_error(
                "Auto PDI planner generated non-finite reference trajectory data.");
        }
    }

    const auto& first = points->GetFirst();
    if ((first.positionWorld - initialState.positionWorld).norm() > 1.0e-5 ||
        (first.velocityWorld - initialState.velocityWorld).norm() > 1.0e-9) {
        throw std::runtime_error(
            "Auto PDI planner generated reference does not start at the initial state.");
    }

    const math::Vector3 lastLocalPosition =
        worldToLocalPosition(siteFrame, points->GetLast().positionWorld);
    if (lastLocalPosition.norm() > 1.0e-5) {
        throw std::runtime_error(
            "Auto PDI planner generated reference does not end at the landing site.");
    }

    if (referenceTrajectory.duration() > diagnostics.maxDuration) {
        throw std::runtime_error("Auto PDI planner exceeded maximum total duration.");
    }
    if (diagnostics.terminalEntryTime - diagnostics.verticalCaptureTime >
        config.maxVerticalCaptureToTerminalTime) {
        throw std::runtime_error(
            "Auto PDI planner generated an overlong vertical-capture-to-terminal segment.");
    }
    if (diagnostics.touchdownTime - diagnostics.terminalEntryTime >
        config.maxTerminalSegmentTime) {
        throw std::runtime_error("Auto PDI planner generated an overlong terminal segment.");
    }
    if (diagnostics.touchdownTime - diagnostics.verticalCaptureTime >
        config.maxAllowedHoverLikeTime) {
        throw std::runtime_error("Auto PDI planner generated a hover-like terminal descent.");
    }
}

} // namespace

AutoPdiTrajectoryPlan planAutoPdiTrajectory(
    const LandingSiteFrame& siteFrame,
    const physics::RigidBodyState& initialState,
    const AutoPdiPlannerConfig& config)
{
    // Главный пайплайн авто-PDI:
    // 1) переводим старт в локальные оси участка,
    // 2) выводим конверт ускорений и длительность,
    // 3) расставляем gate-ы по времени/дальности/высоте,
    // 4) собираем knot-ы и дискретизируем reference trajectory.
    // Используется: scenarios NearOrbitalDescent.cpp makeNearOrbitalAutoPdiTrajectoryPlan.
    validateConfig(config);

    const math::Vector3 localPosition =
        worldToLocalPosition(siteFrame, initialState.positionWorld);
    const math::Vector3 localVelocity =
        worldToLocalVector(siteFrame, initialState.velocityWorld);

    AutoPdiPlannerDiagnostics diagnostics;
    diagnostics.initialRange = horizontalNorm(localPosition);
    diagnostics.initialAltitude = localPosition.y;
    diagnostics.initialHorizontalSpeed = horizontalNorm(localVelocity);
    diagnostics.initialVerticalSpeed = localVelocity.y;

    validateInitialState(
        siteFrame,
        initialState,
        localPosition,
        localVelocity,
        config,
        diagnostics);

    const AccelerationEnvelope accelerationEnvelope =
        resolveAccelerationEnvelope(initialState, config);
    diagnostics.gravityMagnitude = accelerationEnvelope.gravityMagnitude;
    diagnostics.maxThrustAcceleration = accelerationEnvelope.maxThrustAcceleration;
    diagnostics.hoverThrottleRatio = accelerationEnvelope.hoverThrottleRatio;
    diagnostics.maxHorizontalAcceleration =
        accelerationEnvelope.maxHorizontalAcceleration;
    diagnostics.maxUpwardVerticalAcceleration =
        accelerationEnvelope.maxUpwardVerticalAcceleration;
    diagnostics.safeHorizontalAcceleration =
        config.horizontalAccelReserve * diagnostics.maxHorizontalAcceleration;
    diagnostics.safeVerticalAcceleration =
        config.verticalAccelReserve * diagnostics.maxUpwardVerticalAcceleration;

    requireFinite(diagnostics.safeHorizontalAcceleration, "safe horizontal acceleration");
    requireFinite(diagnostics.safeVerticalAcceleration, "safe vertical acceleration");
    if (diagnostics.safeHorizontalAcceleration <= 0.0 ||
        diagnostics.safeVerticalAcceleration <= 0.0) {
        throw std::runtime_error("Auto PDI planner computed non-positive safe acceleration.");
    }

    diagnostics.estimatedHorizontalBrakingTime =
        diagnostics.initialHorizontalSpeed / diagnostics.safeHorizontalAcceleration;
    diagnostics.estimatedHorizontalStoppingDistance =
        diagnostics.initialHorizontalSpeed * diagnostics.initialHorizontalSpeed /
        (2.0 * diagnostics.safeHorizontalAcceleration);

    const PlannedGateAltitudes gateAltitudes =
        planGateAltitudes(config, diagnostics.initialAltitude);

    const double horizontalClosureSpeed = std::max(
        config.minHorizontalClosureSpeed,
        config.horizontalClosureSpeedFactor * diagnostics.initialHorizontalSpeed);
    diagnostics.horizontalBrakingDistanceTimeEstimate =
        diagnostics.estimatedHorizontalBrakingTime +
        std::max(
            0.0,
            diagnostics.initialRange - diagnostics.estimatedHorizontalStoppingDistance) /
            horizontalClosureSpeed;
    diagnostics.verticalGateFeasibilityTimeEstimate =
        estimateVerticalGateFeasibilityDuration(config, diagnostics, gateAltitudes);
    diagnostics.fuelBudgetMaxDuration =
        estimateFuelBudgetMaxDuration(initialState, config);

    const double horizontalTimeEstimate = std::max(
        diagnostics.initialHorizontalSpeed /
            std::max(
                config.minHorizontalPlanningAcceleration,
                config.horizontalAccelerationTimeFactor * diagnostics.safeHorizontalAcceleration),
        diagnostics.horizontalBrakingDistanceTimeEstimate);
    const double verticalTimeEstimate =
        diagnostics.initialAltitude / config.verticalDescentRateEstimate;
    const double rawDuration = std::max({
        horizontalTimeEstimate,
        verticalTimeEstimate,
        diagnostics.verticalGateFeasibilityTimeEstimate
    });
    diagnostics.horizontalTimeEstimate = horizontalTimeEstimate;
    diagnostics.verticalTimeEstimate = verticalTimeEstimate;
    diagnostics.rawDuration = rawDuration;

    diagnostics.fuelBudgetSafeDuration =
        config.fuelDurationSafetyFactor * diagnostics.fuelBudgetMaxDuration;
    diagnostics.minDuration = config.minDurationFactor * diagnostics.rawDuration;
    diagnostics.nominalDuration = config.nominalDurationFactor * diagnostics.rawDuration;
    diagnostics.maxDuration = std::min(
        config.maxDurationFactor * diagnostics.rawDuration,
        diagnostics.fuelBudgetSafeDuration);
    diagnostics.requestedDuration = diagnostics.nominalDuration;

    if (diagnostics.minDuration > diagnostics.maxDuration) {
        throw std::runtime_error(
            "Auto PDI planner minimum duration exceeds the available fuel budget.");
    }
    diagnostics.totalDuration = math::clamp(
        diagnostics.requestedDuration,
        diagnostics.minDuration,
        diagnostics.maxDuration);
    // Все gate-времена хранятся в абсолютных секундах reference trajectory,
    // хотя config задает их долями общей длительности.
    // Используется: scenarios AutoPdiTrajectoryPlanner.cpp makeKnot.
    diagnostics.highGateTime = config.highGateTimeFraction * diagnostics.totalDuration;
    diagnostics.approachGateTime = config.approachGateTimeFraction * diagnostics.totalDuration;
    diagnostics.verticalCaptureTime =
        config.verticalCaptureTimeFraction * diagnostics.totalDuration;
    diagnostics.terminalEntryTime =
        config.terminalEntryTimeFraction * diagnostics.totalDuration;
    diagnostics.touchdownTime = diagnostics.totalDuration;
    diagnostics.preCaptureTime = diagnostics.approachGateTime +
        config.preCaptureTimeBlend *
            (diagnostics.verticalCaptureTime - diagnostics.approachGateTime);

    validateGateTimes(config, diagnostics);

    const PlannedGateRanges plannedGateRanges =
        planGateRangesFromPolicy(config, diagnostics);
    const PlannedGateHorizontalSpeeds plannedGateHorizontalSpeeds =
        planGateHorizontalSpeeds(config, diagnostics, plannedGateRanges);
    const PlannedGateRanges gateRanges =
        constrainGateRangesForHorizontalStopping(
            config,
            diagnostics,
            plannedGateRanges,
            plannedGateHorizontalSpeeds);
    const PlannedGateHorizontalSpeeds gateHorizontalSpeeds =
        planGateHorizontalSpeeds(config, diagnostics, gateRanges);

    diagnostics.highGateRange = gateRanges.highGateRange;
    diagnostics.approachGateRange = gateRanges.approachGateRange;
    diagnostics.preCaptureRange = gateRanges.preCaptureRange;
    diagnostics.highGateHorizontalSpeed = gateHorizontalSpeeds.highGateHorizontalSpeed;
    diagnostics.approachGateHorizontalSpeed =
        gateHorizontalSpeeds.approachGateHorizontalSpeed;
    diagnostics.preCaptureHorizontalSpeed =
        gateHorizontalSpeeds.preCaptureHorizontalSpeed;

    validateGateRanges(diagnostics);
    validateGateHorizontalSpeeds(diagnostics);

    diagnostics.highGateAltitude = gateAltitudes.highGateAltitude;
    diagnostics.approachGateAltitude = gateAltitudes.approachGateAltitude;
    diagnostics.preCaptureAltitude = gateAltitudes.preCaptureAltitude;
    diagnostics.verticalCaptureAltitude = gateAltitudes.verticalCaptureAltitude;

    validateGateAltitudes(config, diagnostics);

    const PlannedGateVerticalSpeeds gateVerticalSpeeds =
        planGateVerticalSpeeds(config, diagnostics);
    diagnostics.highGateVerticalSpeed = gateVerticalSpeeds.highGateVerticalSpeed;
    diagnostics.approachGateVerticalSpeed = gateVerticalSpeeds.approachGateVerticalSpeed;
    diagnostics.preCaptureVerticalSpeed = gateVerticalSpeeds.preCaptureVerticalSpeed;
    diagnostics.verticalCaptureVerticalSpeed =
        gateVerticalSpeeds.verticalCaptureVerticalSpeed;
    diagnostics.terminalVerticalSpeed = gateVerticalSpeeds.terminalVerticalSpeed;
    diagnostics.touchdownVerticalSpeed = gateVerticalSpeeds.touchdownVerticalSpeed;

    validateGateVerticalSpeeds(diagnostics);

    PdiReferenceProfile profile;
    profile.sampleInterval = config.sampleInterval;
    // Семь узлов дают читаемый профиль: старт, высокая точка, заход,
    // предзахват, вертикальный участок, вход в финал и касание.
    // Используется: scenarios PdiReferenceTrajectory.cpp makePdiReferenceTrajectory.
    profile.knots->Append(makeKnot(
            0.0,
            localPosition,
            localVelocity,
            control::DescentPhase::Braking,
            config.startMaxTiltDeg,
            config.startPlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.highGateTime,
            positionAtRange(
                localPosition,
                diagnostics.highGateRange,
                diagnostics.initialRange,
                diagnostics.highGateAltitude),
            horizontalVelocityWithSpeed(
                localVelocity,
                diagnostics.highGateHorizontalSpeed,
                diagnostics.highGateVerticalSpeed),
            control::DescentPhase::Approach,
            config.highGateMaxTiltDeg,
            config.highGatePlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.approachGateTime,
            positionAtRange(
                localPosition,
                diagnostics.approachGateRange,
                diagnostics.initialRange,
                diagnostics.approachGateAltitude),
            horizontalVelocityWithSpeed(
                localVelocity,
                diagnostics.approachGateHorizontalSpeed,
                diagnostics.approachGateVerticalSpeed),
            control::DescentPhase::Approach,
            config.approachGateMaxTiltDeg,
            config.approachGatePlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.preCaptureTime,
            positionAtRange(
                localPosition,
                diagnostics.preCaptureRange,
                diagnostics.initialRange,
                diagnostics.preCaptureAltitude),
            horizontalVelocityWithSpeed(
                localVelocity,
                diagnostics.preCaptureHorizontalSpeed,
                diagnostics.preCaptureVerticalSpeed),
            control::DescentPhase::Approach,
            config.preCaptureMaxTiltDeg,
            config.preCapturePlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.verticalCaptureTime,
            math::Vector3{0.0, diagnostics.verticalCaptureAltitude, 0.0},
            math::Vector3{0.0, diagnostics.verticalCaptureVerticalSpeed, 0.0},
            control::DescentPhase::Approach,
            config.verticalCaptureMaxTiltDeg,
            config.verticalCapturePlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.terminalEntryTime,
            math::Vector3{0.0, config.terminalEntryAltitude, 0.0},
            math::Vector3{0.0, diagnostics.terminalVerticalSpeed, 0.0},
            control::DescentPhase::TerminalDescent,
            config.terminalEntryMaxTiltDeg,
            config.terminalEntryPlannedTiltDeg));

    profile.knots->Append(makeKnot(
            diagnostics.touchdownTime,
            math::Vector3{0.0, config.touchdownAltitude, 0.0},
            math::Vector3{0.0, diagnostics.touchdownVerticalSpeed, 0.0},
            control::DescentPhase::Touchdown,
            config.touchdownMaxTiltDeg,
            config.touchdownPlannedTiltDeg));

    AutoPdiTrajectoryPlan result;
    result.diagnostics = diagnostics;
    result.plan.profile = profile;
    result.plan.referenceTrajectory = makePdiReferenceTrajectory(siteFrame, profile);

    validateGeneratedReference(
        siteFrame,
        initialState,
        config,
        result.diagnostics,
        result.plan.referenceTrajectory);

    return result;
}

} // namespace lunar::scenarios
