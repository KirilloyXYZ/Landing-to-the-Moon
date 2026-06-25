#pragma once

#include "core/sequence/Sequence.hpp"
#include "math/Vector3.hpp"
#include "vehicle/LanderApi.hpp"

namespace lunar::control {

class RcsTorqueAllocator {
public:
    core::Sequence<double>* allocate(
        const vehicle::LanderApi& lander,
        const math::Vector3& desiredTorqueBody) const;
};

} // namespace lunar::control
