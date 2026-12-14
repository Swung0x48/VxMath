#ifndef XTEXTSTREAM_H
#define XTEXTSTREAM_H

#include "XText.h"
#include <ostream>

// Keep stream formatting (precision, locale and field widths) in diagnostics.
class XTextStream : public std::ostream {
    struct Buffer : std::streambuf {
        XText Text;

        int_type overflow(int_type c) override
        {
            if (!traits_type::eq_int_type(c, traits_type::eof()))
                Text += traits_type::to_char_type(c);
            return traits_type::not_eof(c);
        }

        std::streamsize xsputn(const char *s, std::streamsize count) override
        {
            Text.Append(s, static_cast<size_t>(count));
            return count;
        }
    } m_Buffer;

public:
    XTextStream() : std::ostream(nullptr) { rdbuf(&m_Buffer); }

    const XText &Text() const { return m_Buffer.Text; }
};

#endif
