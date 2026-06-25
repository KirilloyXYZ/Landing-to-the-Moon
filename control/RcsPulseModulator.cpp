#include "control/RcsPulseModulator.hpp"

#include "core/sequence/SequenceHelpers.hpp"

#include <algorithm>
#include <cmath>

namespace lunar::control {

RcsPulseModulator::RcsPulseModulator(RcsPulseModulatorConfig config)
    : mConfig(config) {}

core::Sequence<double>* RcsPulseModulator::modulate(
    const vehicle::LanderApi& lander,
    const core::Sequence<double>* averageCommands,
    double time) const {

    if (mConfig.pulseWindow <= 0.0) {
        return core::CloneSequenceOrEmpty(averageCommands);
    }

    const double phase = std::fmod(std::max(0.0, time), mConfig.pulseWindow);
    core::Sequence<double>* result = lander.zeroRcsCommands();
    const physics::RcsSystem& rcs = lander.rcsSystem();
    const core::Sequence<physics::RcsThruster>* thrusters = rcs.thrusters();

    for (std::size_t i = 0; i < rcs.size(); ++i) {
        const int index = static_cast<int>(i);
        const double maxThrust = thrusters->Get(index).maxThrust();
        const double averageThrust =
            averageCommands != nullptr && index < averageCommands->GetLength()
                ? averageCommands->Get(index)
                : 0.0;
        const double duty = maxThrust > 0.0
            ? math::clamp(averageThrust / maxThrust, 0.0, 1.0)
            : 0.0;

        const double onDuration = duty * mConfig.pulseWindow;
        const bool fullOn = duty >= 1.0;
        const bool pulseAllowed = onDuration >= mConfig.minimumPulseDuration;
        result->Set(
            index,
            (fullOn || (pulseAllowed && phase < onDuration)) ? maxThrust : 0.0);
    }

    return result;
}

} // namespace lunar::control
