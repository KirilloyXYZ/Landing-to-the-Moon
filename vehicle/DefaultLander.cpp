#include "vehicle/DefaultLander.hpp"

#include "vehicle/LanderGeometrySpec.hpp"

namespace lunar::vehicle {

math::Matrix3 defaultInertiaBody(const physics::LanderParameters& parameters) {
    return parameters.inertiaBody;
}

physics::MainEngine defaultMainEngine(const physics::LanderParameters& parameters) {
    return physics::MainEngine{
        parameters.mainEngineMinThrust,
        parameters.mainEngineMaxThrust,
        parameters.mainEngineIsp,
        parameters.mainEngineMaxGimbalAngle,
        parameters.mainEnginePositionBody
    };
}

physics::RcsSystem defaultRcsSystem(const physics::LanderParameters& parameters) {
    return physics::RcsSystem::symmetricEightThrusterLayout(
        parameters.rcsHorizontalArm,
        parameters.rcsVerticalArm,
        parameters.rcsMaxThrust,
        parameters.rcsIsp);
}

physics::Lander defaultLander(const physics::LanderParameters& parameters) {
    // Единая точка сборки штатного аппарата: физический lander получает те же
    // параметры двигателя/RCS/геометрии, которые потом видит визуальный world.
    // Используется: tests core_smoke_tests.cpp testVehicleRcsAndEngineCommands.
    const physics::RcsSystem rcsSystem = defaultRcsSystem(parameters);
    const LanderGeometrySpec& geometrySpec = defaultLanderGeometrySpec();
    return physics::Lander{
        parameters.dryMass,
        defaultInertiaBody(parameters),
        defaultMainEngine(parameters),
        rcsSystem,
        landerGeometryFromSpec(geometrySpec)
    };
}

} // namespace lunar::vehicle
