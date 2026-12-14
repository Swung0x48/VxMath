#ifndef XBUFFER_H
#define XBUFFER_H

#include "XClassArray.h"
#include <stdexcept>
#include <initializer_list>
#include <utility>

// Sized storage for file data and fixtures. XClassArray's count constructor
// reserves capacity only, and resizing it can expose previously used slots.
template <class T>
class XBuffer {
public:
    using value_type = T;
    using Iterator = T *;
    using ConstIterator = const T *;

    XBuffer() = default;
    XBuffer(const XBuffer &) = default;
    XBuffer &operator=(const XBuffer &) = default;

    XBuffer(XBuffer &&other) noexcept { Swap(other); }

    XBuffer &operator=(XBuffer &&other) noexcept
    {
        if (this != &other) {
            Clear();
            Swap(other);
        }
        return *this;
    }

    explicit XBuffer(size_t count, const T &value = T()) { Resize(count, value); }

    XBuffer(std::initializer_list<T> values) { Assign(values.begin(), values.end()); }

    template <class I, class = decltype(*std::declval<I>())>
    XBuffer(I first, I last)
    {
        Assign(first, last);
    }

    T *begin() { return m_Items.begin(); }

    const T *begin() const { return m_Items.begin(); }

    T *end() { return m_Items.end(); }

    const T *end() const { return m_Items.end(); }

    const T *cbegin() const { return begin(); }

    const T *cend() const { return end(); }

    T *Data() { return begin(); }

    const T *Data() const { return begin(); }

    size_t Size() const { return m_Items.Size(); }

    bool IsEmpty() const { return !Size(); }

    T &operator[](size_t i) { return begin()[i]; }

    const T &operator[](size_t i) const { return begin()[i]; }

    T &At(size_t i)
    {
        if (i >= Size())
            throw std::out_of_range("XBuffer");
        return (*this)[i];
    }

    T &Front() { return *begin(); }

    const T &Front() const { return *begin(); }

    T &Back() { return end()[-1]; }

    const T &Back() const { return end()[-1]; }

    void Swap(XBuffer &other) { m_Items.Swap(other.m_Items); }

    void Clear() { m_Items.Clear(); }

    void Reserve(size_t count)
    {
        if (count > INT_MAX || count > SIZE_MAX / sizeof(T))
            throw std::length_error("XBuffer");
        if (count <= static_cast<size_t>(m_Items.Allocated()))
            return;
        // Transfer nested buffers so pointers issued for transient draws stay valid.
        XClassArray<T> grown(static_cast<int>(count));
        grown.Resize(m_Items.Size());
        for (int i = 0; i < m_Items.Size(); ++i)
            grown[i] = std::move_if_noexcept(m_Items[i]);
        m_Items.Swap(grown);
    }

    void Resize(size_t count, T value = T())
    {
        size_t old = Size();
        if (!count && !old)
            return;
        Reserve(count);
        for (size_t i = count; i < old; ++i)
            (*this)[i] = T();
        m_Items.Resize(static_cast<int>(count));
        for (size_t i = old; i < count; ++i)
            (*this)[i] = value;
    }

    void Assign(size_t count, const T &value)
    {
        XBuffer tmp(count, value);
        Swap(tmp);
    }

    template <class I, class = decltype(*std::declval<I>())>
    void Assign(I first, I last)
    {
        XBuffer tmp;
        for (; first != last; ++first)
            tmp.PushBack(*first);
        Swap(tmp);
    }

    void PushBack(T value)
    {
        const size_t old = Size();
        if (old == static_cast<size_t>(m_Items.Allocated())) {
            size_t limit = XMin(size_t(INT_MAX), SIZE_MAX / sizeof(T));
            if (old == limit)
                throw std::length_error("XBuffer");
            Reserve(old ? XMin(limit, old * 2) : 1);
        }
        m_Items.Resize(static_cast<int>(old + 1));
        Back() = std::move(value);
    }

    void PopBack()
    {
        if (!IsEmpty()) {
            Back() = T();
            m_Items.PopBack();
        }
    }

    void PopFront()
    {
        if (!IsEmpty())
            Erase(begin());
    }

    void Erase(T *pos)
    {
        for (; pos + 1 != end(); ++pos)
            *pos = std::move(pos[1]);
        PopBack();
    }

    void Insert(T *pos, T value)
    {
        const size_t offset = IsEmpty() ? 0 : pos - begin();
        PushBack(T());
        for (size_t i = Size() - 1; i > offset; --i)
            (*this)[i] = std::move((*this)[i - 1]);
        (*this)[offset] = std::move(value);
    }

    void Append(const T *first, const T *last)
    {
        if (first == last)
            return;
        const size_t count = last - first;
        if (count > size_t(INT_MAX) - Size())
            throw std::length_error("XBuffer");
        const size_t offset = Size();
        const size_t total = offset + count;
        if (total > static_cast<size_t>(m_Items.Allocated())) {
            XBuffer result;
            result.Reserve(total);
            for (const T &item : *this)
                result.PushBack(item);
            for (; first != last; ++first)
                result.PushBack(*first);
            Swap(result);
        } else {
            for (; first != last; ++first)
                PushBack(*first);
        }
    }

    bool operator==(const XBuffer &other) const
    {
        if (Size() != other.Size())
            return false;
        for (size_t i = 0; i < Size(); ++i)
            if (!((*this)[i] == other[i]))
                return false;
        return true;
    }

    bool operator!=(const XBuffer &other) const { return !(*this == other); }

private:
    XClassArray<T> m_Items;
};

template <class T, size_t N>
struct XFixedArray {
    T Items[N];

    T &operator[](size_t i) { return Items[i]; }

    const T &operator[](size_t i) const { return Items[i]; }

    T *Data() { return Items; }

    const T *Data() const { return Items; }

    constexpr size_t Size() const { return N; }

    T *begin() { return Items; }

    T *end() { return Items + N; }

    const T *begin() const { return Items; }

    const T *end() const { return Items + N; }

    bool operator<(const XFixedArray &other) const
    {
        for (size_t i = 0; i < N; ++i) {
            if (Items[i] < other[i])
                return true;
            if (other[i] < Items[i])
                return false;
        }
        return false;
    }

    bool operator==(const XFixedArray &other) const
    {
        for (size_t i = 0; i < N; ++i)
            if (!(Items[i] == other[i]))
                return false;
        return true;
    }

    bool operator!=(const XFixedArray &other) const { return !(*this == other); }
};

#endif
