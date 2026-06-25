#pragma once

#include <string_view>

namespace lunar::control {

enum class DescentPhase {
    Braking,
    Approach,
    TerminalDescent,
    Touchdown
};

inline std::string_view toString(DescentPhase phase) {
    switch (phase) {
    case DescentPhase::Braking:
        return "Braking";
    case DescentPhase::Approach:
        return "Approach";
    case DescentPhase::TerminalDescent:
        return "TerminalDescent";
    case DescentPhase::Touchdown:
        return "Touchdown";
    }
    return "Unknown";
}

} // namespace lunar::control
