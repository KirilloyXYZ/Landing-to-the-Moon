#include "vehicle/LanderGeometrySpec.hpp"

#include "core/sequence/SequenceHelpers.hpp"

namespace lunar::vehicle {

const LanderGeometrySpec& defaultLanderGeometrySpec()
{
    static const LanderGeometrySpec spec;
    return spec;
}

core::Sequence<math::Vector3>* landingContactPointsFromSpec(const LanderGeometrySpec& spec)
{
    // Физика контакта берет только четыре нижние точки footpad-ов.
    // Вся декоративная геометрия ног остается в LanderGeometryPrimitives.
    // Используется: vehicle LanderGeometrySpec.cpp landerGeometryFromSpec.
    const LanderLandingGearGeometrySpec& gear = spec.landingGear;
    const math::Vector3 points[] = {
        {-gear.contactHalfSpanX, gear.contactY, -gear.contactHalfSpanZ},
        { gear.contactHalfSpanX, gear.contactY, -gear.contactHalfSpanZ},
        {-gear.contactHalfSpanX, gear.contactY,  gear.contactHalfSpanZ},
        { gear.contactHalfSpanX, gear.contactY,  gear.contactHalfSpanZ}
    };
    return core::MakeSequence(points, 4);
}

physics::LanderGeometry landerGeometryFromSpec(const LanderGeometrySpec& spec)
{
    return physics::LanderGeometry{landingContactPointsFromSpec(spec)};
}

} // namespace lunar::vehicle
