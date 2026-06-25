#pragma once

namespace lunar::core {

template <typename T>
class Sequence {
public:
    virtual ~Sequence() = default;

    virtual const T& GetFirst() const = 0;
    virtual const T& GetLast() const = 0;
    virtual const T& Get(int index) const = 0;
    virtual T& GetMutable(int index) = 0;
    virtual Sequence<T>* GetSubsequence(int startIndex, int endIndex) const = 0;
    virtual int GetLength() const = 0;

    virtual Sequence<T>* Append(const T& item) = 0;
    virtual Sequence<T>* Prepend(const T& item) = 0;
    virtual Sequence<T>* InsertAt(const T& item, int index) = 0;
    virtual Sequence<T>* Concat(const Sequence<T>* sequence) const = 0;

    virtual void Clear() = 0;
    virtual bool IsEmpty() const = 0;
    virtual void Set(int index, const T& value) = 0;
    virtual Sequence<T>* CloneSequence() const = 0;

    virtual Sequence<T>* Map(T (*function)(const T&)) const = 0;
    virtual Sequence<T>* Where(bool (*predicate)(const T&)) const = 0;
};

} // namespace lunar::core
