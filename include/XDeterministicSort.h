#ifndef XDETERMINISTICSORT_H
#define XDETERMINISTICSORT_H

#include "XSort.h"

/// @brief The earlier name of XSort(), for code that includes this header.
inline void XDeterministicQSort(void *base, size_t count, size_t width, VxSortFunc compare) {
    XSort(base, count, width, compare);
}

#endif // XDETERMINISTICSORT_H
