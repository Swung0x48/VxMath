#ifndef XTEXT_H
#define XTEXT_H

#include "XArray.h"
#include <stdio.h>
#include <stdexcept>
#include <ostream>
#include <utility>

// Text for diagnostics, paths and file contents that can exceed XString's
// 16-bit length. The final terminator is part of storage, never part of Size().
class XText {
public:
    static constexpr size_t NPos = size_t(-1);
    XText() = default;

    XText(const char *s) : XText(s, s ? strlen(s) : 0) {}

    XText(const char *s, size_t count)
    {
        if (count) {
            Resize(count);
            memcpy(Data(), s, count);
        }
    }

    XText(size_t count, char value) { Resize(count, value); }

    template <class I, class = decltype(*std::declval<I>())>
    XText(I first, I last)
    {
        for (; first != last; ++first)
            *this += *first;
    }

    size_t Size() const { return m_Chars.Size() ? m_Chars.Size() - 1 : 0; }

    bool IsEmpty() const { return !Size(); }

    const char *CStr() const { return m_Chars.Size() ? m_Chars.Begin() : ""; }

    const char *Data() const { return CStr(); }

    char *Data()
    {
        if (!m_Chars.Size())
            m_Chars.PushBack('\0');
        return m_Chars.Begin();
    }

    const char *begin() const { return CStr(); }

    const char *end() const { return CStr() + Size(); }

    char *begin() { return Data(); }

    char *end() { return Data() + Size(); }

    char &operator[](size_t i) { return Data()[i]; }

    char operator[](size_t i) const { return CStr()[i]; }

    char Back() const { return end()[-1]; }

    void Clear() { m_Chars.Clear(); }

    void Reserve(size_t count)
    {
        if (count >= INT_MAX)
            throw std::length_error("XText");
        if (count >= size_t(m_Chars.Allocated()))
            m_Chars.Reserve(static_cast<int>(count + 1));
    }

    void Resize(size_t count, char value = 0)
    {
        size_t old = Size();
        Reserve(count);
        m_Chars.Resize(static_cast<int>(count + 1));
        if (count > old)
            memset(Data() + old, value, count - old);
        Data()[count] = 0;
    }

    XText &Append(const char *s, size_t count)
    {
        if (!count)
            return *this;
        const size_t old = Size();
        if (count >= INT_MAX - old)
            throw std::length_error("XText");
        const size_t next = old + count;
        if (next >= size_t(m_Chars.Allocated())) {
            const size_t capacity = next < INT_MAX / 2 ? next * 2 : next;
            XText tmp;
            tmp.Reserve(capacity);
            tmp.Append(CStr(), old);
            tmp.Append(s, count);
            m_Chars.Swap(tmp.m_Chars);
        } else {
            m_Chars.Resize(static_cast<int>(next + 1));
            memmove(Data() + old, s, count);
            Data()[next] = 0;
        }
        return *this;
    }

    XText &operator+=(const XText &s) { return Append(s.CStr(), s.Size()); }

    XText &operator+=(const char *s) { return Append(s, strlen(s)); }

    XText &operator+=(char c) { return Append(&c, 1); }

    friend XText operator+(XText a, const XText &b)
    {
        a += b;
        return a;
    }

    friend XText operator+(XText a, char b)
    {
        a += b;
        return a;
    }

    friend bool operator==(const XText &a, const XText &b)
    {
        return a.Size() == b.Size() && memcmp(a.CStr(), b.CStr(), a.Size()) == 0;
    }

    friend bool operator!=(const XText &a, const XText &b) { return !(a == b); }

    friend bool operator<(const XText &a, const XText &b)
    {
        int cmp = memcmp(a.CStr(), b.CStr(), XMin(a.Size(), b.Size()));
        return cmp < 0 || (!cmp && a.Size() < b.Size());
    }

    XText Substring(size_t start, size_t length = NPos) const
    {
        if (start > Size())
            throw std::out_of_range("XText");
        return XText(CStr() + start, XMin(length, Size() - start));
    }

    size_t Find(char c, size_t start = 0) const
    {
        if (start >= Size())
            return NPos;
        const char *p = static_cast<const char *>(memchr(CStr() + start, c, Size() - start));
        return p ? p - CStr() : NPos;
    }

    size_t Find(const XText &s, size_t start = 0) const
    {
        if (s.Size() > Size())
            return NPos;
        for (size_t i = start; i <= Size() - s.Size(); ++i)
            if (!memcmp(CStr() + i, s.CStr(), s.Size()))
                return i;
        return NPos;
    }

    size_t FindLastOf(const char *chars) const
    {
        for (size_t i = Size(); i; --i)
            if (strchr(chars, CStr()[i - 1]))
                return i - 1;
        return NPos;
    }

    size_t FindLastOf(char c) const
    {
        for (size_t i = Size(); i; --i)
            if (CStr()[i - 1] == c)
                return i - 1;
        return NPos;
    }

    friend std::ostream &operator<<(std::ostream &stream, const XText &s)
    {
        return stream.write(s.CStr(), s.Size());
    }

private:
    XArray<char> m_Chars;
};

template <class T>
XText XNumberText(T value)
{
    char buffer[64];
    if (value < 0)
        snprintf(buffer, sizeof(buffer), "%lld", static_cast<long long>(value));
    else
        snprintf(buffer, sizeof(buffer), "%llu", static_cast<unsigned long long>(value));
    return buffer;
}

#endif
