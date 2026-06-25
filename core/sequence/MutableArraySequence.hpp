#pragma once

#include "core/sequence/ArraySequence.hpp"

namespace lunar::core {

template <typename T>
class MutableArraySequence final : public ArraySequence<T> {
public:
    MutableArraySequence() = default;

    MutableArraySequence(const T* items, int count)
        : ArraySequence<T>(items, count) {}

    MutableArraySequence(const MutableArraySequence&) = default;
    MutableArraySequence& operator=(const MutableArraySequence&) = default;
    MutableArraySequence(MutableArraySequence&&) noexcept = default;
    MutableArraySequence& operator=(MutableArraySequence&&) noexcept = default;
    ~MutableArraySequence() override = default;

protected:
    ArraySequence<T>* CreateEmpty() const override {
        return new MutableArraySequence<T>();
    }

    ArraySequence<T>* Clone() const override {
        return new MutableArraySequence<T>(*this);
    }

    ArraySequence<T>* Instance() override {
        return this;
    }
};

} // namespace lunar::core
