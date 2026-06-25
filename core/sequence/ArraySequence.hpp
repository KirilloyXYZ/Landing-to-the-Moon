#pragma once

#include "core/sequence/DynamicArray.hpp"
#include "core/sequence/Sequence.hpp"

#include <stdexcept>

namespace lunar::core {

template <typename T>
class ArraySequence : public Sequence<T> {
public:
    ArraySequence() = default;

    ArraySequence(const T* items, int count)
        : mItems(items, count) {}

    ArraySequence(const ArraySequence&) = default;
    ArraySequence& operator=(const ArraySequence&) = default;
    ArraySequence(ArraySequence&&) noexcept = default;
    ArraySequence& operator=(ArraySequence&&) noexcept = default;
    ~ArraySequence() override = default;

    const T& GetFirst() const override {
        if (mItems.IsEmpty()) {
            throw IndexOutOfRange("ArraySequence::GetFirst: sequence is empty.");
        }
        return mItems.Get(0);
    }

    const T& GetLast() const override {
        if (mItems.IsEmpty()) {
            throw IndexOutOfRange("ArraySequence::GetLast: sequence is empty.");
        }
        return mItems.Get(mItems.GetSize() - 1);
    }

    const T& Get(int index) const override {
        return mItems.Get(index);
    }

    T& GetMutable(int index) override {
        return mItems.GetMutable(index);
    }

    Sequence<T>* GetSubsequence(int startIndex, int endIndex) const override {
        if (startIndex < 0 || endIndex < startIndex || endIndex >= GetLength()) {
            throw IndexOutOfRange("ArraySequence::GetSubsequence: index out of range.");
        }

        Sequence<T>* result = CreateEmpty();
        for (int i = startIndex; i <= endIndex; ++i) {
            result->Append(Get(i));
        }
        return result;
    }

    int GetLength() const override {
        return mItems.GetSize();
    }

    Sequence<T>* Append(const T& item) override {
        return Instance()->AppendInternal(item);
    }

    Sequence<T>* Prepend(const T& item) override {
        return Instance()->PrependInternal(item);
    }

    Sequence<T>* InsertAt(const T& item, int index) override {
        return Instance()->InsertAtInternal(item, index);
    }

    Sequence<T>* Concat(const Sequence<T>* sequence) const override {
        if (sequence == nullptr) {
            throw std::invalid_argument("ArraySequence::Concat: null sequence.");
        }

        Sequence<T>* result = CloneSequence();
        for (int i = 0; i < sequence->GetLength(); ++i) {
            result->Append(sequence->Get(i));
        }
        return result;
    }

    void Clear() override {
        mItems.Clear();
    }

    bool IsEmpty() const override {
        return mItems.IsEmpty();
    }

    void Set(int index, const T& value) override {
        mItems.Set(index, value);
    }

    Sequence<T>* CloneSequence() const override {
        return Clone();
    }

    Sequence<T>* Map(T (*function)(const T&)) const override {
        if (function == nullptr) {
            throw std::invalid_argument("ArraySequence::Map: null function.");
        }

        Sequence<T>* result = CreateEmpty();
        for (int i = 0; i < GetLength(); ++i) {
            result->Append(function(Get(i)));
        }
        return result;
    }

    Sequence<T>* Where(bool (*predicate)(const T&)) const override {
        if (predicate == nullptr) {
            throw std::invalid_argument("ArraySequence::Where: null predicate.");
        }

        Sequence<T>* result = CreateEmpty();
        for (int i = 0; i < GetLength(); ++i) {
            const T& value = Get(i);
            if (predicate(value)) {
                result->Append(value);
            }
        }
        return result;
    }

protected:
    ArraySequence<T>* AppendInternal(const T& item) {
        mItems.PushBack(item);
        return this;
    }

    ArraySequence<T>* PrependInternal(const T& item) {
        mItems.InsertAt(0, item);
        return this;
    }

    ArraySequence<T>* InsertAtInternal(const T& item, int index) {
        mItems.InsertAt(index, item);
        return this;
    }

    virtual ArraySequence<T>* CreateEmpty() const = 0;
    virtual ArraySequence<T>* Clone() const = 0;
    virtual ArraySequence<T>* Instance() = 0;

private:
    DynamicArray<T> mItems;
};

} // namespace lunar::core
