#ifndef XSORTEDARRAY_H
#define XSORTEDARRAY_H

#include "XBuffer.h"

// Small, ordered lookup tables used by reference models and test fixtures.
// Insertion and removal can invalidate pointers into the array.
template <class K, class V>
struct XKeyValue {
    K first;
    V second;

    bool operator==(const XKeyValue &other) const { return first == other.first && second == other.second; }
};

template <class K, class T, class KeyOf>
class XSortedArray {
protected:
    XBuffer<T> m_Items;

    size_t LowerBound(const K &key) const
    {
        size_t first = 0, last = Size();
        while (first < last) {
            size_t mid = first + (last - first) / 2;
            if (KeyOf()(m_Items[mid]) < key)
                first = mid + 1;
            else
                last = mid;
        }
        return first;
    }

public:
    using Iterator = T *;
    using ConstIterator = const T *;

    T *begin() { return m_Items.begin(); }

    T *end() { return m_Items.end(); }

    const T *begin() const { return m_Items.begin(); }

    const T *end() const { return m_Items.end(); }

    size_t Size() const { return m_Items.Size(); }

    bool IsEmpty() const { return m_Items.IsEmpty(); }

    void Clear() { m_Items.Clear(); }

    const T *Find(const K &key) const
    {
        size_t i = LowerBound(key);
        return i == Size() || key < KeyOf()(m_Items[i]) ? end() : begin() + i;
    }

    T *Find(const K &key) { return const_cast<T *>(static_cast<const XSortedArray &>(*this).Find(key)); }

    bool Contains(const K &key) const { return Find(key) != end(); }

    void Erase(T *it) { m_Items.Erase(it); }

    void Erase(const K &key)
    {
        T *it = Find(key);
        if (it != end())
            Erase(it);
    }

    bool operator==(const XSortedArray &other) const { return m_Items == other.m_Items; }

    bool operator!=(const XSortedArray &other) const { return !(*this == other); }
};

template <class K>
struct XIdentityKey {
    const K &operator()(const K &value) const { return value; }
};

template <class K>
class XSortedSet : public XSortedArray<K, K, XIdentityKey<K>> {
public:
    XSortedSet() = default;

    XSortedSet(std::initializer_list<K> keys)
    {
        for (const K &key : keys)
            Insert(key);
    }

    bool Insert(const K &key)
    {
        size_t i = this->LowerBound(key);
        if (i < this->Size() && !(key < this->m_Items[i]))
            return false;
        this->m_Items.Insert(this->begin() + i, key);
        return true;
    }
};

template <class K, class V>
struct XFirstKey {
    const K &operator()(const XKeyValue<K, V> &item) const { return item.first; }
};

template <class K, class V>
class XSortedMap : public XSortedArray<K, XKeyValue<K, V>, XFirstKey<K, V>> {
public:
    V &operator[](const K &key)
    {
        size_t i = this->LowerBound(key);
        if (i == this->Size() || key < this->m_Items[i].first)
            this->m_Items.Insert(this->begin() + i, {key, V()});
        return this->m_Items[i].second;
    }
};

#endif
