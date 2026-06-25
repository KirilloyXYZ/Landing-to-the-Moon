#include "control/DescentPhase.hpp"
#include "control/LandingAutopilot.hpp"
#include "math/Vector3.hpp"
#include "physics/rocket/LandingTypes.hpp"
#include "scenarios/NearOrbitalDescent.hpp"
#include "simulation/RealtimeSimulation.hpp"
#include "simulation/VisualTelemetry.hpp"
#include "world/Geometry.hpp"
#include "world/World.hpp"

#include <array>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <string>

namespace py = pybind11;

namespace {

template <typename Class, typename Member>
void bindReadOnlyProperty(Class& cls, const char* name, Member member) {
    cls.def_readonly(name, member);
}

std::array<double, 3> vectorToArray(const lunar::math::Vector3& value) {
    return {value.x, value.y, value.z};
}

std::array<double, 4> quaternionToArray(const lunar::math::Quaternion& value) {
    return {value.w, value.x, value.y, value.z};
}

template <typename T>
py::list sequenceToPyList(const lunar::core::Sequence<T>* values) {
    py::list result;
    if (values == nullptr) {
        return result;
    }
    for (int i = 0; i < values->GetLength(); ++i) {
        result.append(py::cast(values->Get(i)));
    }
    return result;
}

py::list vectorsToArrays(const lunar::core::Sequence<lunar::math::Vector3>* values) {
    py::list result;
    if (values == nullptr) {
        return result;
    }
    for (int i = 0; i < values->GetLength(); ++i) {
        result.append(py::cast(vectorToArray(values->Get(i))));
    }
    return result;
}

} // namespace

PYBIND11_MODULE(_lunar_lander, module) {
    module.doc() = "Python bindings for the C++ lunar lander physics core.";

    py::enum_<lunar::physics::LandingStatus>(module, "LandingStatus")
        .value("Flying", lunar::physics::LandingStatus::Flying)
        .value("FirstContact", lunar::physics::LandingStatus::FirstContact)
        .value("Settling", lunar::physics::LandingStatus::Settling)
        .value("LandedSoft", lunar::physics::LandingStatus::LandedSoft)
        .value("LandedHard", lunar::physics::LandingStatus::LandedHard)
        .value("TippedOver", lunar::physics::LandingStatus::TippedOver)
        .value("Destroyed", lunar::physics::LandingStatus::Destroyed)
        .value("OutOfFuel", lunar::physics::LandingStatus::OutOfFuel)
        .value("Timeout", lunar::physics::LandingStatus::Timeout);

    py::enum_<lunar::control::DescentPhase>(module, "DescentPhase")
        .value("Braking", lunar::control::DescentPhase::Braking)
        .value("Approach", lunar::control::DescentPhase::Approach)
        .value("TerminalDescent", lunar::control::DescentPhase::TerminalDescent)
        .value("Touchdown", lunar::control::DescentPhase::Touchdown);

    py::enum_<lunar::world::ObjectKind>(module, "ObjectKind")
        .value("Generic", lunar::world::ObjectKind::Generic)
        .value("CelestialBody", lunar::world::ObjectKind::CelestialBody)
        .value("Rocket", lunar::world::ObjectKind::Rocket)
        .value("VisualMarker", lunar::world::ObjectKind::VisualMarker);

    py::enum_<lunar::world::GeometryPrimitiveType>(module, "GeometryPrimitiveType")
        .value("Box", lunar::world::GeometryPrimitiveType::Box)
        .value("Cylinder", lunar::world::GeometryPrimitiveType::Cylinder)
        .value("Frustum", lunar::world::GeometryPrimitiveType::Frustum)
        .value("Cone", lunar::world::GeometryPrimitiveType::Cone)
        .value("Sphere", lunar::world::GeometryPrimitiveType::Sphere);

    py::class_<lunar::world::ObjectId>(module, "ObjectId")
        .def_readonly("value", &lunar::world::ObjectId::value)
        .def_property_readonly("valid", &lunar::world::ObjectId::isValid);

    py::class_<lunar::world::Transform>(module, "WorldTransform")
        .def_property_readonly("position", [](const lunar::world::Transform& transform) {
            return vectorToArray(transform.positionWorld);
        })
        .def_property_readonly("orientation", [](const lunar::world::Transform& transform) {
            return quaternionToArray(transform.orientationBodyToWorld);
        })
        .def_property_readonly("scale", [](const lunar::world::Transform& transform) {
            return vectorToArray(transform.scale);
        });

    py::class_<lunar::world::GeometryPrimitive>(module, "GeometryPrimitive")
        .def_readonly("name", &lunar::world::GeometryPrimitive::name)
        .def_readonly("type", &lunar::world::GeometryPrimitive::type)
        .def_readonly("material", &lunar::world::GeometryPrimitive::material)
        .def_readonly("transform", &lunar::world::GeometryPrimitive::transform)
        .def_readonly("dimensions", &lunar::world::GeometryPrimitive::dimensions)
        .def_readonly("segments", &lunar::world::GeometryPrimitive::segments)
        .def_property_readonly("mesh_vertices", [](const lunar::world::GeometryPrimitive& primitive) {
            return sequenceToPyList(primitive.meshVertices);
        })
        .def_property_readonly("mesh_indices", [](const lunar::world::GeometryPrimitive& primitive) {
            return sequenceToPyList(primitive.meshIndices);
        });

    py::class_<lunar::world::CelestialBody>(module, "CelestialBody")
        .def_readonly("radius_m", &lunar::world::CelestialBody::radiusM)
        .def_readonly("gravitational_parameter", &lunar::world::CelestialBody::gravitationalParameter);

    py::class_<lunar::world::ObjectSnapshot>(module, "ObjectSnapshot")
        .def_readonly("id", &lunar::world::ObjectSnapshot::id)
        .def_readonly("kind", &lunar::world::ObjectSnapshot::kind)
        .def_readonly("name", &lunar::world::ObjectSnapshot::name)
        .def_readonly("transform", &lunar::world::ObjectSnapshot::transform)
        .def_readonly("active", &lunar::world::ObjectSnapshot::active)
        .def_property_readonly("geometry", [](const lunar::world::ObjectSnapshot& snapshot) {
            return sequenceToPyList(snapshot.geometry);
        })
        .def_readonly("has_celestial_body", &lunar::world::ObjectSnapshot::hasCelestialBody)
        .def_readonly("celestial_body", &lunar::world::ObjectSnapshot::celestialBody);

    py::class_<lunar::world::WorldSnapshot>(module, "WorldSnapshot")
        .def_readonly("time", &lunar::world::WorldSnapshot::timeSec)
        .def_property_readonly("objects", [](const lunar::world::WorldSnapshot& snapshot) {
            return sequenceToPyList(snapshot.objects);
        });

    py::class_<lunar::simulation::RealtimeSimulationConfig>(module, "SimulationConfig")
        .def(py::init<>())
        .def_readwrite("time_step", &lunar::simulation::RealtimeSimulationConfig::timeStep)
        .def_readwrite("max_time", &lunar::simulation::RealtimeSimulationConfig::maxTime)
        .def_readwrite("terrain_vertical_offset", &lunar::simulation::RealtimeSimulationConfig::terrainVerticalOffset)
        .def_readwrite("terrain_patch_radius", &lunar::simulation::RealtimeSimulationConfig::terrainPatchRadius)
        .def_readwrite("terrain_relief_strength", &lunar::simulation::RealtimeSimulationConfig::terrainReliefStrength)
        .def_readwrite("terrain_landing_pad_radius", &lunar::simulation::RealtimeSimulationConfig::terrainLandingPadRadius)
        .def_readwrite("terrain_landing_pad_blend_radius", &lunar::simulation::RealtimeSimulationConfig::terrainLandingPadBlendRadius)
        .def_readwrite("terrain_physical_detail_radius", &lunar::simulation::RealtimeSimulationConfig::terrainPhysicalDetailRadius)
        .def_readwrite("terrain_physical_detail_blend_radius", &lunar::simulation::RealtimeSimulationConfig::terrainPhysicalDetailBlendRadius)
        .def_readwrite("terrain_crater_count", &lunar::simulation::RealtimeSimulationConfig::terrainCraterCount)
        .def_readwrite("terrain_crater_seed", &lunar::simulation::RealtimeSimulationConfig::terrainCraterSeed)
        .def_readwrite("trajectory_sample_interval", &lunar::simulation::RealtimeSimulationConfig::trajectorySampleInterval)
        .def_readwrite("max_trajectory_samples", &lunar::simulation::RealtimeSimulationConfig::maxTrajectorySamples)
        .def_readwrite("pulse_rcs", &lunar::simulation::RealtimeSimulationConfig::pulseRcs)
        .def_readwrite("enable_landing_leg_contact", &lunar::simulation::RealtimeSimulationConfig::enableLandingLegContact)
        .def_readwrite("cut_main_engine_on_contact", &lunar::simulation::RealtimeSimulationConfig::cutMainEngineOnContact)
        .def_readwrite("contact_settling_duration", &lunar::simulation::RealtimeSimulationConfig::contactSettlingDuration)
        .def_readwrite("contact_min_feet_for_stable_landing", &lunar::simulation::RealtimeSimulationConfig::contactMinFeetForStableLanding)
        .def_readwrite("contact_settled_max_abs_vertical_speed", &lunar::simulation::RealtimeSimulationConfig::contactSettledMaxAbsVerticalSpeed)
        .def_readwrite("contact_settled_max_horizontal_speed", &lunar::simulation::RealtimeSimulationConfig::contactSettledMaxHorizontalSpeed)
        .def_readwrite("contact_settled_max_angular_speed", &lunar::simulation::RealtimeSimulationConfig::contactSettledMaxAngularSpeed)
        .def_readwrite("contact_settled_max_tilt_angle", &lunar::simulation::RealtimeSimulationConfig::contactSettledMaxTiltAngle)
        .def_property("contact_stiffness",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landingLegContactConfig.stiffnessNPerM; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landingLegContactConfig.stiffnessNPerM = value; })
        .def_property("contact_damping",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landingLegContactConfig.dampingNSPerM; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landingLegContactConfig.dampingNSPerM = value; })
        .def_property("contact_max_compression",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landingLegContactConfig.maxCompressionM; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landingLegContactConfig.maxCompressionM = value; })
        .def_property("contact_max_normal_force",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landingLegContactConfig.maxNormalForceN; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landingLegContactConfig.maxNormalForceN = value; })
        .def_property("lander_initial_mass",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.initialMass; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.initialMass = value; })
        .def_property("lander_dry_mass",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.dryMass; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.dryMass = value; })
        .def_property("main_engine_max_thrust",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.mainEngineMaxThrust; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.mainEngineMaxThrust = value; })
        .def_property("main_engine_isp",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.mainEngineIsp; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.mainEngineIsp = value; })
        .def_property("main_engine_gimbal_limit_rad",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.mainEngineMaxGimbalAngle; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.mainEngineMaxGimbalAngle = value; })
        .def_property("rcs_max_thrust",
            [](const lunar::simulation::RealtimeSimulationConfig& config) { return config.landerParameters.rcsMaxThrust; },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) { config.landerParameters.rcsMaxThrust = value; })
        .def_property("moon_radius",
            [](const lunar::simulation::RealtimeSimulationConfig& config) {
                return config.environmentConfig.moonBody.radiusM;
            },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) {
                config.environmentConfig.moonBody.radiusM = value;
            })
        .def_property("moon_mu",
            [](const lunar::simulation::RealtimeSimulationConfig& config) {
                return config.environmentConfig.moonBody.gravitationalParameter;
            },
            [](lunar::simulation::RealtimeSimulationConfig& config, double value) {
                config.environmentConfig.moonBody.gravitationalParameter = value;
            })
        .def_property("moon_center",
            [](const lunar::simulation::RealtimeSimulationConfig& config) {
                return vectorToArray(config.environmentConfig.moonTransform.positionWorld);
            },
            [](lunar::simulation::RealtimeSimulationConfig& config, const std::array<double, 3>& value) {
                config.environmentConfig.moonTransform.positionWorld =
                    lunar::math::Vector3{value[0], value[1], value[2]};
            });

    auto rcsJet = py::class_<lunar::simulation::VisualRcsJet>(module, "RcsJetTelemetry");
    bindReadOnlyProperty(rcsJet, "position_body", &lunar::simulation::VisualRcsJet::positionBody);
    bindReadOnlyProperty(rcsJet, "direction_body", &lunar::simulation::VisualRcsJet::directionBody);
    bindReadOnlyProperty(rcsJet, "position", &lunar::simulation::VisualRcsJet::positionWorld);
    bindReadOnlyProperty(rcsJet, "direction", &lunar::simulation::VisualRcsJet::directionWorld);
    bindReadOnlyProperty(rcsJet, "thrust", &lunar::simulation::VisualRcsJet::thrust);
    bindReadOnlyProperty(rcsJet, "thrust_ratio", &lunar::simulation::VisualRcsJet::thrustRatio);
    bindReadOnlyProperty(rcsJet, "active", &lunar::simulation::VisualRcsJet::active);

    py::class_<lunar::simulation::TrajectorySample>(module, "TrajectorySample")
        .def_property_readonly("position", [](const lunar::simulation::TrajectorySample& sample) {
            return std::array<double, 3>{sample.positionWorld.x, sample.positionWorld.y, sample.positionWorld.z};
        })
        .def_property_readonly("velocity", [](const lunar::simulation::TrajectorySample& sample) {
            return std::array<double, 3>{sample.velocityWorld.x, sample.velocityWorld.y, sample.velocityWorld.z};
        })
        .def_readonly("time", &lunar::simulation::TrajectorySample::time)
        .def_readonly("phase", &lunar::simulation::TrajectorySample::phase)
        .def_property_readonly("phase_name", [](const lunar::simulation::TrajectorySample& sample) {
            return std::string(lunar::control::toString(sample.phase));
        });

    auto telemetry = py::class_<lunar::simulation::VisualTelemetry>(module, "Telemetry");
    bindReadOnlyProperty(telemetry, "time", &lunar::simulation::VisualTelemetry::time);
    bindReadOnlyProperty(telemetry, "position", &lunar::simulation::VisualTelemetry::positionWorld);
    bindReadOnlyProperty(telemetry, "velocity", &lunar::simulation::VisualTelemetry::velocityWorld);
    bindReadOnlyProperty(telemetry, "orientation", &lunar::simulation::VisualTelemetry::orientationBodyToWorld);
    bindReadOnlyProperty(telemetry, "rotation_matrix_row_major", &lunar::simulation::VisualTelemetry::rotationMatrixBodyToWorldRowMajor);
    bindReadOnlyProperty(telemetry, "model_matrix_column_major", &lunar::simulation::VisualTelemetry::modelMatrixBodyToWorldColumnMajor);
    bindReadOnlyProperty(telemetry, "angular_velocity", &lunar::simulation::VisualTelemetry::angularVelocityBody);
    bindReadOnlyProperty(telemetry, "mass", &lunar::simulation::VisualTelemetry::mass);
    bindReadOnlyProperty(telemetry, "dry_mass", &lunar::simulation::VisualTelemetry::dryMass);
    bindReadOnlyProperty(telemetry, "fuel_mass", &lunar::simulation::VisualTelemetry::fuelMass);
    bindReadOnlyProperty(telemetry, "fuel_fraction", &lunar::simulation::VisualTelemetry::fuelFraction);
    bindReadOnlyProperty(telemetry, "main_engine_thrust", &lunar::simulation::VisualTelemetry::mainEngineThrust);
    bindReadOnlyProperty(telemetry, "main_engine_thrust_ratio", &lunar::simulation::VisualTelemetry::mainEngineThrustRatio);
    bindReadOnlyProperty(telemetry, "gimbal_theta", &lunar::simulation::VisualTelemetry::gimbalThetaRad);
    bindReadOnlyProperty(telemetry, "gimbal_phi", &lunar::simulation::VisualTelemetry::gimbalPhiRad);
    bindReadOnlyProperty(telemetry, "main_engine_nozzle", &lunar::simulation::VisualTelemetry::mainEngineNozzleWorld);
    bindReadOnlyProperty(telemetry, "main_engine_direction", &lunar::simulation::VisualTelemetry::mainEngineDirectionWorld);
    bindReadOnlyProperty(telemetry, "main_engine_thrust_vector", &lunar::simulation::VisualTelemetry::mainEngineThrustVectorWorld);
    bindReadOnlyProperty(telemetry, "thrust_vector", &lunar::simulation::VisualTelemetry::thrustVectorWorld);
    bindReadOnlyProperty(telemetry, "velocity_vector", &lunar::simulation::VisualTelemetry::velocityVectorWorld);
    bindReadOnlyProperty(telemetry, "actual_body_up", &lunar::simulation::VisualTelemetry::actualBodyUpWorld);
    bindReadOnlyProperty(telemetry, "actual_acceleration", &lunar::simulation::VisualTelemetry::actualAccelerationWorld);
    bindReadOnlyProperty(telemetry, "has_guidance_command", &lunar::simulation::VisualTelemetry::hasGuidanceCommand);
    bindReadOnlyProperty(telemetry, "desired_acceleration", &lunar::simulation::VisualTelemetry::desiredAccelerationWorld);
    bindReadOnlyProperty(telemetry, "desired_force", &lunar::simulation::VisualTelemetry::desiredForceWorld);
    bindReadOnlyProperty(telemetry, "desired_thrust_axis", &lunar::simulation::VisualTelemetry::desiredThrustAxisWorld);
    bindReadOnlyProperty(telemetry, "desired_main_engine_thrust", &lunar::simulation::VisualTelemetry::desiredMainEngineThrust);
    bindReadOnlyProperty(telemetry, "desired_main_engine_thrust_ratio", &lunar::simulation::VisualTelemetry::desiredMainEngineThrustRatio);
    bindReadOnlyProperty(telemetry, "commanded_tilt_angle", &lunar::simulation::VisualTelemetry::commandedTiltAngle);
    bindReadOnlyProperty(telemetry, "actual_body_up_to_desired_thrust_axis_angle", &lunar::simulation::VisualTelemetry::actualBodyUpToDesiredThrustAxisAngle);
    bindReadOnlyProperty(telemetry, "main_engine_to_desired_force_angle", &lunar::simulation::VisualTelemetry::mainEngineToDesiredForceAngle);
    bindReadOnlyProperty(telemetry, "main_engine_thrust_saturated", &lunar::simulation::VisualTelemetry::mainEngineThrustSaturated);
    bindReadOnlyProperty(telemetry, "max_rcs_thrust_ratio", &lunar::simulation::VisualTelemetry::maxRcsThrustRatio);
    bindReadOnlyProperty(telemetry, "rcs_saturated", &lunar::simulation::VisualTelemetry::rcsSaturated);
    bindReadOnlyProperty(telemetry, "has_current_reference", &lunar::simulation::VisualTelemetry::hasCurrentReference);
    bindReadOnlyProperty(telemetry, "reference_time", &lunar::simulation::VisualTelemetry::referenceTime);
    bindReadOnlyProperty(telemetry, "reference_position", &lunar::simulation::VisualTelemetry::referencePositionWorld);
    bindReadOnlyProperty(telemetry, "reference_velocity", &lunar::simulation::VisualTelemetry::referenceVelocityWorld);
    bindReadOnlyProperty(telemetry, "reference_acceleration", &lunar::simulation::VisualTelemetry::referenceAccelerationWorld);
    bindReadOnlyProperty(telemetry, "reference_phase", &lunar::simulation::VisualTelemetry::referencePhase);
    bindReadOnlyProperty(telemetry, "reference_phase_name", &lunar::simulation::VisualTelemetry::referencePhaseName);
    bindReadOnlyProperty(telemetry, "reference_max_tilt", &lunar::simulation::VisualTelemetry::referenceMaxTiltRad);
    bindReadOnlyProperty(telemetry, "reference_has_planned_thrust_direction", &lunar::simulation::VisualTelemetry::referenceHasPlannedThrustDirectionWorld);
    bindReadOnlyProperty(telemetry, "reference_planned_thrust_direction", &lunar::simulation::VisualTelemetry::referencePlannedThrustDirectionWorld);
    bindReadOnlyProperty(telemetry, "position_error", &lunar::simulation::VisualTelemetry::positionErrorWorld);
    bindReadOnlyProperty(telemetry, "velocity_error", &lunar::simulation::VisualTelemetry::velocityErrorWorld);
    bindReadOnlyProperty(telemetry, "position_error_norm", &lunar::simulation::VisualTelemetry::positionErrorNorm);
    bindReadOnlyProperty(telemetry, "velocity_error_norm", &lunar::simulation::VisualTelemetry::velocityErrorNorm);
    bindReadOnlyProperty(telemetry, "altitude", &lunar::simulation::VisualTelemetry::altitude);
    bindReadOnlyProperty(telemetry, "center_of_mass_altitude", &lunar::simulation::VisualTelemetry::centerOfMassAltitude);
    bindReadOnlyProperty(telemetry, "gear_altitude", &lunar::simulation::VisualTelemetry::gearAltitude);
    bindReadOnlyProperty(telemetry, "vertical_speed", &lunar::simulation::VisualTelemetry::verticalSpeed);
    bindReadOnlyProperty(telemetry, "horizontal_speed", &lunar::simulation::VisualTelemetry::horizontalSpeed);
    bindReadOnlyProperty(telemetry, "total_speed", &lunar::simulation::VisualTelemetry::totalSpeed);
    bindReadOnlyProperty(telemetry, "distance_to_target", &lunar::simulation::VisualTelemetry::distanceToTarget);
    bindReadOnlyProperty(telemetry, "tilt_angle", &lunar::simulation::VisualTelemetry::tiltAngle);
    bindReadOnlyProperty(telemetry, "angular_speed", &lunar::simulation::VisualTelemetry::angularSpeed);
    bindReadOnlyProperty(telemetry, "target", &lunar::simulation::VisualTelemetry::targetWorld);
    bindReadOnlyProperty(telemetry, "visual_origin_world", &lunar::simulation::VisualTelemetry::visualOriginWorld);
    bindReadOnlyProperty(telemetry, "visual_east_world", &lunar::simulation::VisualTelemetry::visualEastWorld);
    bindReadOnlyProperty(telemetry, "visual_up_world", &lunar::simulation::VisualTelemetry::visualUpWorld);
    bindReadOnlyProperty(telemetry, "visual_north_world", &lunar::simulation::VisualTelemetry::visualNorthWorld);
    bindReadOnlyProperty(telemetry, "terrain_height_at_lander", &lunar::simulation::VisualTelemetry::terrainHeightAtLander);
    bindReadOnlyProperty(telemetry, "terrain_normal_at_lander", &lunar::simulation::VisualTelemetry::terrainNormalAtLander);
    bindReadOnlyProperty(telemetry, "terrain_height_at_target", &lunar::simulation::VisualTelemetry::terrainHeightAtTarget);
    bindReadOnlyProperty(telemetry, "terrain_normal_at_target", &lunar::simulation::VisualTelemetry::terrainNormalAtTarget);
    bindReadOnlyProperty(telemetry, "guidance_profile_name", &lunar::simulation::VisualTelemetry::guidanceProfileName);
    telemetry.def_property_readonly(
        "landing_contact_points_body",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.landingContactPointsBody);
        });
    telemetry.def_property_readonly(
        "landing_contact_points",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.landingContactPointsWorld);
        });
    bindReadOnlyProperty(telemetry, "feet_in_contact_count", &lunar::simulation::VisualTelemetry::feetInContactCount);
    bindReadOnlyProperty(telemetry, "min_foot_clearance", &lunar::simulation::VisualTelemetry::minFootClearanceM);
    bindReadOnlyProperty(telemetry, "max_leg_compression", &lunar::simulation::VisualTelemetry::maxLegCompressionM);
    bindReadOnlyProperty(telemetry, "max_contact_force", &lunar::simulation::VisualTelemetry::maxContactForceN);
    bindReadOnlyProperty(telemetry, "contact_normal", &lunar::simulation::VisualTelemetry::contactNormalWorld);
    bindReadOnlyProperty(telemetry, "contact_force", &lunar::simulation::VisualTelemetry::contactForceWorld);
    bindReadOnlyProperty(telemetry, "contact_torque", &lunar::simulation::VisualTelemetry::contactTorqueBody);
    bindReadOnlyProperty(telemetry, "contact_force_limit_exceeded", &lunar::simulation::VisualTelemetry::contactForceLimitExceeded);
    bindReadOnlyProperty(telemetry, "contact_compression_limit_exceeded", &lunar::simulation::VisualTelemetry::contactCompressionLimitExceeded);
    bindReadOnlyProperty(telemetry, "first_contact", &lunar::simulation::VisualTelemetry::firstContact);
    bindReadOnlyProperty(telemetry, "settling", &lunar::simulation::VisualTelemetry::settling);
    bindReadOnlyProperty(telemetry, "dust_active", &lunar::simulation::VisualTelemetry::dustActive);
    bindReadOnlyProperty(telemetry, "dust_intensity", &lunar::simulation::VisualTelemetry::dustIntensity);
    bindReadOnlyProperty(telemetry, "dust_origin", &lunar::simulation::VisualTelemetry::dustOriginWorld);
    bindReadOnlyProperty(telemetry, "dust_direction", &lunar::simulation::VisualTelemetry::dustDirectionWorld);
    bindReadOnlyProperty(telemetry, "dust_radius", &lunar::simulation::VisualTelemetry::dustRadiusM);
    bindReadOnlyProperty(telemetry, "dust_source_radius", &lunar::simulation::VisualTelemetry::dustSourceRadiusM);
    bindReadOnlyProperty(telemetry, "dust_sheet_speed", &lunar::simulation::VisualTelemetry::dustSheetSpeedMps);
    bindReadOnlyProperty(telemetry, "dust_max_radius", &lunar::simulation::VisualTelemetry::dustMaxRadiusM);
    bindReadOnlyProperty(telemetry, "dust_layer_height", &lunar::simulation::VisualTelemetry::dustLayerHeightM);
    bindReadOnlyProperty(telemetry, "dust_decay_rate", &lunar::simulation::VisualTelemetry::dustDecayRate);
    bindReadOnlyProperty(telemetry, "dust_plume_ground_distance", &lunar::simulation::VisualTelemetry::dustPlumeGroundDistanceM);
    bindReadOnlyProperty(telemetry, "dust_terrain_roughness", &lunar::simulation::VisualTelemetry::dustTerrainRoughness);
    bindReadOnlyProperty(telemetry, "dust_engine_on", &lunar::simulation::VisualTelemetry::dustEngineOn);
    bindReadOnlyProperty(telemetry, "dust_touchdown_burst", &lunar::simulation::VisualTelemetry::dustTouchdownBurst);
    bindReadOnlyProperty(telemetry, "landing_status", &lunar::simulation::VisualTelemetry::landingStatus);
    bindReadOnlyProperty(telemetry, "landing_status_name", &lunar::simulation::VisualTelemetry::landingStatusName);
    bindReadOnlyProperty(telemetry, "descent_phase", &lunar::simulation::VisualTelemetry::descentPhase);
    bindReadOnlyProperty(telemetry, "descent_phase_name", &lunar::simulation::VisualTelemetry::descentPhaseName);
    bindReadOnlyProperty(telemetry, "touchdown", &lunar::simulation::VisualTelemetry::touchdown);
    bindReadOnlyProperty(telemetry, "has_fuel_remaining", &lunar::simulation::VisualTelemetry::hasFuelRemaining);
    telemetry.def_property_readonly(
        "trajectory_samples",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.trajectorySamples);
        });
    telemetry.def_property_readonly(
        "reference_trajectory_samples",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.referenceTrajectorySamples);
        });
    telemetry.def_property_readonly(
        "rcs_thrusts",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.rcsThrustsN);
        });
    telemetry.def_property_readonly(
        "rcs_jets",
        [](const lunar::simulation::VisualTelemetry& value) {
            return sequenceToPyList(value.rcsJets);
        });
    bindReadOnlyProperty(telemetry, "world_snapshot", &lunar::simulation::VisualTelemetry::worldSnapshot);

    py::class_<lunar::simulation::RealtimeSimulation>(module, "Simulation")
        .def(py::init<lunar::simulation::RealtimeSimulationConfig>())
        .def("reset", &lunar::simulation::RealtimeSimulation::reset)
        .def("step", &lunar::simulation::RealtimeSimulation::step)
        .def("step_physics", &lunar::simulation::RealtimeSimulation::stepPhysics)
        .def("step_physics_steps", &lunar::simulation::RealtimeSimulation::stepPhysicsSteps)
        .def("telemetry", &lunar::simulation::RealtimeSimulation::telemetry)
        .def("is_terminal", &lunar::simulation::RealtimeSimulation::isTerminal)
        .def("status", &lunar::simulation::RealtimeSimulation::status)
        .def("status_name", &lunar::simulation::RealtimeSimulation::statusName)
        .def("time", &lunar::simulation::RealtimeSimulation::time)
        .def("time_step", &lunar::simulation::RealtimeSimulation::timeStep)
        .def(
            "terrain_height_local",
            &lunar::simulation::RealtimeSimulation::terrainHeightLocal,
            py::arg("east_m"),
            py::arg("north_m"))
        .def("terrain_normal_local", [](const lunar::simulation::RealtimeSimulation& simulation, double eastM, double northM) {
            return vectorToArray(simulation.terrainNormalLocal(eastM, northM));
        }, py::arg("east_m"), py::arg("north_m"))
        .def("terrain_patch_local", [](const lunar::simulation::RealtimeSimulation& simulation,
                                        double centerEastM,
                                        double centerNorthM,
                                        double sizeM,
                                        int resolution) {
            const lunar::physics::TerrainMeshPatch patch =
                simulation.terrainMeshPatchLocal(centerEastM, centerNorthM, sizeM, resolution);
            py::dict result;
            result["positions"] = vectorsToArrays(patch.positionsLocal);
            result["normals"] = vectorsToArrays(patch.normalsLocal);
            result["indices"] = sequenceToPyList(patch.indices);
            return result;
        }, py::arg("center_east_m"), py::arg("center_north_m"), py::arg("size_m"), py::arg("resolution"));

    module.def("make_near_orbital_config", []() {
        return lunar::scenarios::makeNearOrbitalDescentRealtimeConfig();
    });
}
