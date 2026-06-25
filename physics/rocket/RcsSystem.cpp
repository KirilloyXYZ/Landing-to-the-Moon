#include "physics/rocket/RcsSystem.hpp"

#include <stdexcept>
#include <utility>

namespace lunar::physics {

RcsSystem::RcsSystem()
    : mThrusters(core::MakeSequence<RcsThruster>()) {}

RcsSystem::~RcsSystem() {
    core::DeleteSequence(mThrusters);
}

RcsSystem::RcsSystem(const RcsSystem& other)
    : mThrusters(core::CloneSequenceOrEmpty(other.mThrusters)),
      mHorizontalArm(other.mHorizontalArm),
      mVerticalArm(other.mVerticalArm) {}

RcsSystem& RcsSystem::operator=(const RcsSystem& other) {
    if (this == &other) {
        return *this;
    }
    RcsSystem copy(other);
    std::swap(mThrusters, copy.mThrusters);
    std::swap(mHorizontalArm, copy.mHorizontalArm);
    std::swap(mVerticalArm, copy.mVerticalArm);
    return *this;
}

RcsSystem::RcsSystem(RcsSystem&& other) noexcept
    : mThrusters(other.mThrusters),
      mHorizontalArm(other.mHorizontalArm),
      mVerticalArm(other.mVerticalArm) {
    other.mThrusters = nullptr;
}

RcsSystem& RcsSystem::operator=(RcsSystem&& other) noexcept {
    if (this == &other) {
        return *this;
    }
    core::DeleteSequence(mThrusters);
    mThrusters = other.mThrusters;
    mHorizontalArm = other.mHorizontalArm;
    mVerticalArm = other.mVerticalArm;
    other.mThrusters = nullptr;
    return *this;
}

RcsSystem::RcsSystem(core::Sequence<RcsThruster>* thrusters)
    : mThrusters(thrusters != nullptr ? thrusters : core::MakeSequence<RcsThruster>()) {}

RcsSystem::RcsSystem(
    core::Sequence<RcsThruster>* thrusters,
    double horizontalArm,
    double verticalArm)
    : mHorizontalArm(horizontalArm),
      mVerticalArm(verticalArm) {
    mThrusters = thrusters != nullptr ? thrusters : core::MakeSequence<RcsThruster>();

    if (mHorizontalArm <= 0.0 || mVerticalArm <= 0.0) {
        core::DeleteSequence(mThrusters);
        throw std::runtime_error("RCS arms must be positive.");
    }
}

RcsSystem RcsSystem::symmetricEightThrusterLayout(
    double horizontalArm,
    double verticalArm,
    double maxThrust,
    double specificImpulse) {

    const double a = horizontalArm;
    const double h = verticalArm;

    // Симметричная схема из 8 RCS: пары/группы создают чистые моменты
    // по roll, pitch и yaw, а суммарная поступательная сила в штатных
    // режимах близка к нулю.
    core::Sequence<RcsThruster>* thrusters = core::MakeSequence<RcsThruster>();
    thrusters->Append(RcsThruster{{ a,  h, 0.0}, { 0.0, 0.0,  1.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{ a, -h, 0.0}, { 0.0, 0.0, -1.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{-a,  h, 0.0}, { 0.0, 0.0, -1.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{-a, -h, 0.0}, { 0.0, 0.0,  1.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{0.0,  h,  a}, {-1.0, 0.0,  0.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{0.0, -h,  a}, { 1.0, 0.0,  0.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{0.0,  h, -a}, { 1.0, 0.0,  0.0}, maxThrust, specificImpulse});
    thrusters->Append(RcsThruster{{0.0, -h, -a}, {-1.0, 0.0,  0.0}, maxThrust, specificImpulse});
    return RcsSystem{thrusters, horizontalArm, verticalArm};
}

std::size_t RcsSystem::size() const {
    return mThrusters != nullptr
        ? static_cast<std::size_t>(mThrusters->GetLength())
        : 0U;
}

const core::Sequence<RcsThruster>* RcsSystem::thrusters() const {
    return mThrusters;
}

double RcsSystem::horizontalArm() const {
    return mHorizontalArm;
}

double RcsSystem::verticalArm() const {
    return mVerticalArm;
}

core::Sequence<double>* RcsSystem::zeroCommands() const {
    core::Sequence<double>* commands = core::MakeSequence<double>();
    for (std::size_t i = 0; i < size(); ++i) {
        commands->Append(0.0);
    }
    return commands;
}

void RcsSystem::addMode(
    core::Sequence<double>* commands,
    RcsMode mode,
    double commandedThrust) const {
    ensureCommandSize(commands);
    const double thrust = clampModeThrust(commandedThrust);

    // Индексы ниже соответствуют утвержденной RCS-схеме:
    // 0..7 в коде == RCS_1..RCS_8 в формулах модели.
    switch (mode) {
    case RcsMode::RollPositive:
        addToThruster(commands, 0, thrust);
        addToThruster(commands, 1, thrust);
        break;
    case RcsMode::RollNegative:
        addToThruster(commands, 2, thrust);
        addToThruster(commands, 3, thrust);
        break;
    case RcsMode::PitchPositive:
        addToThruster(commands, 4, thrust);
        addToThruster(commands, 5, thrust);
        break;
    case RcsMode::PitchNegative:
        addToThruster(commands, 6, thrust);
        addToThruster(commands, 7, thrust);
        break;
    case RcsMode::YawPositive:
        addToThruster(commands, 1, thrust);
        addToThruster(commands, 3, thrust);
        addToThruster(commands, 5, thrust);
        addToThruster(commands, 7, thrust);
        break;
    case RcsMode::YawNegative:
        addToThruster(commands, 0, thrust);
        addToThruster(commands, 2, thrust);
        addToThruster(commands, 4, thrust);
        addToThruster(commands, 6, thrust);
        break;
    }
}

math::Vector3 RcsSystem::forceBody(const core::Sequence<double>* commandedThrusts) const {
    math::Vector3 result = math::Vector3::zero();
    for (std::size_t i = 0; i < size(); ++i) {
        result += mThrusters->Get(static_cast<int>(i)).forceBody(commandAt(commandedThrusts, i));
    }
    return result;
}

math::Vector3 RcsSystem::torqueBody(const core::Sequence<double>* commandedThrusts) const {
    math::Vector3 result = math::Vector3::zero();
    for (std::size_t i = 0; i < size(); ++i) {
        result += mThrusters->Get(static_cast<int>(i)).torqueBody(commandAt(commandedThrusts, i));
    }
    return result;
}

double RcsSystem::propellantMassFlow(
    const core::Sequence<double>* commandedThrusts,
    double standardGravity) const {
    double result = 0.0;
    for (std::size_t i = 0; i < size(); ++i) {
        result += mThrusters->Get(static_cast<int>(i))
            .propellantMassFlow(commandAt(commandedThrusts, i), standardGravity);
    }
    return result;
}

double RcsSystem::clampModeThrust(double commandedThrust) const {
    if (mThrusters == nullptr || mThrusters->IsEmpty()) {
        return 0.0;
    }
    return mThrusters->GetFirst().clampThrust(commandedThrust);
}

void RcsSystem::ensureCommandSize(core::Sequence<double>* commands) const {
    if (commands == nullptr) {
        throw std::runtime_error("RCS commands sequence must not be null.");
    }
    while (static_cast<std::size_t>(commands->GetLength()) < size()) {
        commands->Append(0.0);
    }
}

void RcsSystem::addToThruster(
    core::Sequence<double>* commands,
    std::size_t index,
    double thrust) const {
    if (index >= size()) {
        throw std::runtime_error("RCS mode requested a thruster that does not exist.");
    }
    const int sequenceIndex = static_cast<int>(index);
    commands->Set(
        sequenceIndex,
        mThrusters->Get(sequenceIndex).clampThrust(commands->Get(sequenceIndex) + thrust));
}

double RcsSystem::commandAt(
    const core::Sequence<double>* commands,
    std::size_t index) {
    return commands != nullptr && index < static_cast<std::size_t>(commands->GetLength())
        ? commands->Get(static_cast<int>(index))
        : 0.0;
}

} // namespace lunar::physics
