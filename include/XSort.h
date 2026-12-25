#ifndef XSORT_H
#define XSORT_H

#include <stddef.h>

#include "XUtil.h"

/// @brief Exchanges two elements of @p width bytes.
inline void XSwapElements(char *a, char *b, size_t width) {
    if (a == b) return;
    for (size_t i = 0; i < width; ++i) {
        const char byte = a[i];
        a[i] = b[i];
        b[i] = byte;
    }
}

/// @brief Sorts the elements from @p first to @p last, both included. See XSort().
inline void XSortRange(char *first, char *last, size_t width, VxSortFunc compare) {
    while (first < last) {
        const size_t count = (size_t) (last - first) / width + 1;
        if (count <= 8) {
            // Move the largest element to the end, then do the same with the rest.
            for (; first < last; last -= width) {
                char *largest = first;
                for (char *it = first + width; it <= last; it += width) {
                    if (compare(it, largest) > 0) largest = it;
                }
                XSwapElements(largest, last, width);
            }
            return;
        }

        // The pivot is the median of the first, the middle and the last element.
        char *pivot = first + count / 2 * width;
        if (compare(first, pivot) > 0) XSwapElements(first, pivot, width);
        if (compare(first, last) > 0) XSwapElements(first, last, width);
        if (compare(pivot, last) > 0) XSwapElements(pivot, last, width);

        char *up = first;
        char *down = last;
        for (;;) {
            do up += width; while (up <= last && (up == pivot || compare(up, pivot) <= 0));
            do down -= width; while (down > pivot && compare(down, pivot) > 0);
            if (down < up) break;
            XSwapElements(up, down, width);
            if (pivot == down) pivot = up;
        }

        // Elements equal to the pivot are in place already.
        down += width;
        do down -= width; while (down > first && (down == pivot || compare(down, pivot) == 0));

        // Recurse into the shorter side only: the depth stays below log2(count).
        if (down - first < last - up) {
            XSortRange(first, down, width, compare);
            first = up;
        } else {
            XSortRange(up, last, width, compare);
            last = down;
        }
    }
}

/**
 * @brief Sorts an array and leaves equal elements in the same order on every platform.
 *
 * @remarks
 * The order in which `qsort` leaves elements that compare equal differs between C libraries. The original engine uses
 * the `qsort` of msvcrt.dll, and this function gives the same order.
 */
inline void XSort(void *base, size_t count, size_t width, VxSortFunc compare) {
    if (count > 1) XSortRange((char *) base, (char *) base + (count - 1) * width, width, compare);
}

#endif // XSORT_H
