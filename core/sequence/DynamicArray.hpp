#pragma once

#include "core/sequence/SequenceExceptions.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

namespace lunar::core {

template <typename T>
class DynamicArray {
public:
    DynamicArray() = default;

    DynamicArray(const T* sourceItems, int count) {
        if (count < 0) {
            throw IndexOutOfRange("DynamicArray constructor: count cannot be negative.");
        }
        if (sourceItems == nullptr && count > 0) {
            throw std::invalid_argument(
                "DynamicArray constructor: null items with positive count.");
        }

        if (count > 0) {
            mItems = new T[count];
            mSize = count;
            mCapacity = count;
            for (int i = 0; i < count; ++i) {
                mItems[i] = sourceItems[i];
            }
        }
    }

    explicit DynamicArray(int size) {
        if (size < 0) {
            throw IndexOutOfRange("DynamicArray constructor: size cannot be negative.");
        }
        if (size > 0) {
            mItems = new T[size];
            mSize = size;
            mCapacity = size;
        }
    }

    DynamicArray(const DynamicArray& other)
        : DynamicArray(other.mItems, other.mSize) {}

    DynamicArray& operator=(const DynamicArray& other) {
        if (this == &other) {
            return *this;
        }
        DynamicArray copy(other);
        swap(copy);
        return *this;
    }

    DynamicArray(DynamicArray&& other) noexcept {
        swap(other);
    }

    DynamicArray& operator=(DynamicArray&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        ClearStorage();
        swap(other);
        return *this;
    }

    ~DynamicArray() {
        delete[] mItems;
    }

    const T& Get(int index) const {
        validateIndex(index, "Get");
        return mItems[index];
    }

    T& GetMutable(int index) {
        validateIndex(index, "GetMutable");
        return mItems[index];
    }

    int GetSize() const {
        return mSize;
    }

    bool IsEmpty() const {
        return mSize == 0;
    }

    void Set(int index, const T& value) {
        validateIndex(index, "Set");
        mItems[index] = value;
    }

    void Resize(int newSize) {
        if (newSize < 0) {
            throw IndexOutOfRange("Resize: new size cannot be negative.");
        }
        EnsureCapacity(newSize);
        mSize = newSize;
    }

    void PushBack(const T& value) {
        EnsureCapacity(mSize + 1);
        mItems[mSize] = value;
        ++mSize;
    }

    void InsertAt(int index, const T& value) {
        if (index < 0 || index > mSize) {
            throw IndexOutOfRange("InsertAt: index out of range.");
        }

        EnsureCapacity(mSize + 1);
        for (int i = mSize; i > index; --i) {
            mItems[i] = std::move(mItems[i - 1]);
        }
        mItems[index] = value;
        ++mSize;
    }

    void Clear() {
        for (int i = 0; i < mSize; ++i) {
            mItems[i] = T{};
        }
        mSize = 0;
    }

    void swap(DynamicArray& other) noexcept {
        std::swap(mItems, other.mItems);
        std::swap(mSize, other.mSize);
        std::swap(mCapacity, other.mCapacity);
    }

private:
    void validateIndex(int index, const char* operation) const {
        if (index < 0 || index >= mSize) {
            throw IndexOutOfRange(
                std::string("DynamicArray::") + operation + ": index out of range.");
        }
    }

    void Reallocate(int newCapacity) {
        T* newItems = newCapacity > 0 ? new T[newCapacity] : nullptr;
        const int copyCount = std::min(mSize, newCapacity);
        for (int i = 0; i < copyCount; ++i) {
            newItems[i] = std::move_if_noexcept(mItems[i]);
        }

        delete[] mItems;
        mItems = newItems;
        mCapacity = newCapacity;
        mSize = copyCount;
    }

    void EnsureCapacity(int minimumCapacity) {
        if (minimumCapacity <= mCapacity) {
            return;
        }

        int newCapacity = mCapacity == 0 ? 1 : mCapacity;
        while (newCapacity < minimumCapacity) {
            newCapacity *= 2;
        }
        Reallocate(newCapacity);
    }

    void ClearStorage() noexcept {
        delete[] mItems;
        mItems = nullptr;
        mSize = 0;
        mCapacity = 0;
    }

    T* mItems = nullptr;
    int mSize = 0;
    int mCapacity = 0;
};

} // namespace lunar::core
