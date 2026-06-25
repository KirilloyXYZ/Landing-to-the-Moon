#pragma once

#include <stdexcept>
#include <string>

namespace lunar::core {

class IndexOutOfRange final : public std::out_of_range {
public:
    explicit IndexOutOfRange(const std::string& message)
        : std::out_of_range(message) {}
};

} // namespace lunar::core
