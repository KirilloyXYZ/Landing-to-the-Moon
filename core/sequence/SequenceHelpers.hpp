#pragma once

#include "core/sequence/MutableArraySequence.hpp"

#include <algorithm>
#include <utility>

namespace lunar::core {

template <typename T>
Sequence<T>* MakeSequence() {
    return new MutableArraySequence<T>();
}

template <typename T>
Sequence<T>* MakeSequence(const T* items, int count) {
    return new MutableArraySequence<T>(items, count);
}

template <typename T>
Sequence<T>* CloneSequenceOrEmpty(const Sequence<T>* source) {
    return source != nullptr ? source->CloneSequence() : MakeSequence<T>();
}

template <typename T>
void DeleteSequence(Sequence<T>*& sequence) {
    delete sequence;
    sequence = nullptr;
}

template <typename T>
void ReplaceSequence(Sequence<T>*& destination, Sequence<T>* replacement) {
    if (destination == replacement) {
        return;
    }
    delete destination;
    destination = replacement;
}

template <typename T>
void SwapSequencePointers(Sequence<T>*& left, Sequence<T>*& right) noexcept {
    std::swap(left, right);
}

template <typename T>
void AppendAll(Sequence<T>* destination, const Sequence<T>* source) {
    if (destination == nullptr || source == nullptr) {
        return;
    }
    for (int i = 0; i < source->GetLength(); ++i) {
        destination->Append(source->Get(i));
    }
}

template <typename T>
void FillSequence(Sequence<T>* sequence, const T& value) {
    if (sequence == nullptr) {
        return;
    }
    for (int i = 0; i < sequence->GetLength(); ++i) {
        sequence->Set(i, value);
    }
}

template <typename T>
void TrimFirstN(Sequence<T>*& sequence, int countToRemove) {
    if (sequence == nullptr || countToRemove <= 0) {
        return;
    }

    const int length = sequence->GetLength();
    if (countToRemove >= length) {
        sequence->Clear();
        return;
    }

    Sequence<T>* trimmed = MakeSequence<T>();
    for (int i = countToRemove; i < length; ++i) {
        trimmed->Append(sequence->Get(i));
    }
    ReplaceSequence(sequence, trimmed);
}

template <typename T, typename Less>
void SortSequence(Sequence<T>* sequence, Less less) {
    if (sequence == nullptr) {
        return;
    }

    for (int i = 1; i < sequence->GetLength(); ++i) {
        T current = sequence->Get(i);
        int j = i - 1;
        while (j >= 0 && less(current, sequence->Get(j))) {
            sequence->Set(j + 1, sequence->Get(j));
            --j;
        }
        sequence->Set(j + 1, current);
    }
}

} // namespace lunar::core
