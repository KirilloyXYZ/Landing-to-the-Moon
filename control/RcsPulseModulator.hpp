#pragma once

#include "core/sequence/Sequence.hpp"
#include "math/MathUtils.hpp"
#include "vehicle/LanderApi.hpp"

namespace lunar::control {

enum class RcsControlMode {
    Continuous,
    Pulse
};

struct RcsPulseModulatorConfig {
    double pulseWindow = 0.10;
    double minimumPulseDuration = 0.01;
};

class RcsPulseModulator {
public:
    explicit RcsPulseModulator(RcsPulseModulatorConfig config = {});

    core::Sequence<double>* modulate(
        const vehicle::LanderApi& lander,
        const core::Sequence<double>* averageCommands,
        double time) const;

private:
    RcsPulseModulatorConfig mConfig;
};

} // namespace lunar::control
