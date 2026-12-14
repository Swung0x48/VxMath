#ifndef XPATHTEXT_H
#define XPATHTEXT_H

#include "XText.h"
#include <filesystem>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

// Match the narrow encoding expected by legacy file APIs. SDL paths use UTF-8.
inline XText XPathText(const std::filesystem::path &path, bool utf8 = false)
{
#ifdef _WIN32
    const unsigned page = utf8 ? CP_UTF8 : CP_ACP;
    const int count = WideCharToMultiByte(page, 0, path.c_str(), -1, nullptr, 0, nullptr, nullptr);
    if (!count)
        throw std::system_error(GetLastError(), std::system_category());
    XText text;
    text.Resize(count - 1);
    if (!WideCharToMultiByte(page, 0, path.c_str(), -1, text.Data(), count, nullptr, nullptr))
        throw std::system_error(GetLastError(), std::system_category());
    return text;
#else
    (void)utf8;
    return path.c_str();
#endif
}

inline XText XErrorText(const std::error_code &ec)
{
#ifdef _WIN32
    if (ec.category() == std::system_category()) {
        wchar_t message[1024];
        if (FormatMessageW(FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, ec.value(),
                           0, message, 1024, nullptr))
            return XPathText(message, true);
    }
#endif
    return strerror(ec.value());
}

#endif
