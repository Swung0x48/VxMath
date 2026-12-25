#ifndef VXOBBOVERLAP_H
#define VXOBBOVERLAP_H

#include <math.h>

#include <libx87/cert.h>

#include "VxOBB.h"
#include "VxFloat80.h"
#include "VxFPUControlWord.h"

static VxFloat80 VxOBBProductSum(VxFloatContext &context, const float *pairs, int count, bool paired = false) {
    VxFloat80 sum = VxFloat80Multiply(context, VxFloat80Load(context, pairs[0]), VxFloat80Load(context, pairs[1]));
    if (paired) {
        const VxFloat80 next =
            VxFloat80Multiply(context, VxFloat80Load(context, pairs[2]), VxFloat80Load(context, pairs[3]));
        sum = VxFloat80Add(context, sum, next);
        const VxFloat80 third =
            VxFloat80Multiply(context, VxFloat80Load(context, pairs[4]), VxFloat80Load(context, pairs[5]));
        const VxFloat80 fourth =
            VxFloat80Multiply(context, VxFloat80Load(context, pairs[6]), VxFloat80Load(context, pairs[7]));
        sum = VxFloat80Add(context, sum, VxFloat80Add(context, third, fourth));
    } else {
        for (int i = 1; i < count; ++i) {
            const VxFloat80 next = VxFloat80Multiply(context, VxFloat80Load(context, pairs[i * 2]),
                                                     VxFloat80Load(context, pairs[i * 2 + 1]));
            sum = VxFloat80Add(context, sum, next);
        }
    }
    return sum;
}

// The same sum in binary64, where the products are exact, and a bound on its distance from the 64-bit one of the x87: three
// additions, in any rounding.
struct VxOBBSum {
    double Value, Bound;
};
static VxOBBSum VxOBBProductSum64(const float *pairs, int count, bool paired = false) {
    double products[4], size = 0;
    for (int i = 0; i < count; ++i) {
        products[i] = double(pairs[i * 2]) * pairs[i * 2 + 1];
        size += fabs(products[i]);
    }
    double value = products[0];
    if (paired) {
        value = (value + products[1]) + (products[2] + products[3]);
    } else {
        for (int i = 1; i < count; ++i)
            value += products[i];
    }
    const VxOBBSum sum = {value, 8 * X87_CERT_U53_GUARD * size};
    return sum;
}
static bool VxOBBIsExtendedNearest(const VxFloatContext &context) {
    return context.Precision == VXFLOAT_PRECISION_64 && context.Rounding == VXFLOAT_ROUND_NEAREST;
}

static float VxOBBDot3(VxFloatContext &context, const VxVector &a, const VxVector &b, int first, int second,
                       int third) {
    const float pairs[] = {a[first], b[first], a[second], b[second], a[third], b[third]};
    if (VxOBBIsExtendedNearest(context)) {
        const VxOBBSum sum = VxOBBProductSum64(pairs, 3);
        float stored;
        if (x87_cert_to_float(sum.Value, sum.Bound, &stored))
            return stored;
    }
    return VxFloat80StoreFloat(context, VxOBBProductSum(context, pairs, 3));
}

static bool VxOBBRadiusContains(VxFloatContext &context, const float *radiusPairs, const float *projectionPairs,
                                int projectionTerms, bool paired = false) {
    if (VxOBBIsExtendedNearest(context)) {
        const VxOBBSum radius = VxOBBProductSum64(radiusPairs, 4, paired);
        const VxOBBSum projection = VxOBBProductSum64(projectionPairs, projectionTerms);
        const double excess = radius.Value - fabs(projection.Value);
        if (fabs(excess) > 2 * (radius.Bound + projection.Bound))
            return excess > 0;
    }
    const VxFloat80 radius = VxOBBProductSum(context, radiusPairs, 4, paired);
    const VxFloat80 projection = VxOBBProductSum(context, projectionPairs, projectionTerms);
    // All fifteen original comparisons accept unordered results.
    return VxFloat80Compare(context, radius, VxFloat80Absolute(context, projection)) != VXFLOAT_LESS;
}

// The fifteen tests in float arithmetic, for boxes that are clearly apart or clearly overlap on every axis. False when no
// test shows them apart and one is closer than the margin: the exact arithmetic below decides then.
//
// The margin covers the roundings of both ways at any precision and in any rounding. With u = 2^-23, S the sum of the
// extents, D that of the center's distances and axis components up to 1.1, the two ways differ by at most
//   26 u in a stored rotation, 8 u D in a stored translation,
//   67 u S in a radius and 155 u D in a projection, their subtraction included.
// 3e-5 is 251 u; 1e-30 covers what underflows.
static bool VxOBBOverlapEstimate(const VxOBB &a, const VxOBB &b, XBOOL &overlap) {
#if defined(VX_SIMD_SSE)
    const __m128 sign = _mm_set1_ps(-0.0f);
    const auto absolute = [&](__m128 v) { return _mm_andnot_ps(sign, v); };
    const auto splat = [](float value) { return _mm_set1_ps(value); };
    // x * first + y * second + z * third
    const auto combine = [](__m128 x, __m128 first, __m128 y, __m128 second, __m128 z, __m128 third) {
        return _mm_add_ps(_mm_add_ps(_mm_mul_ps(x, first), _mm_mul_ps(y, second)), _mm_mul_ps(z, third));
    };
    const auto next = [](__m128 v) { return _mm_shuffle_ps(v, v, _MM_SHUFFLE(3, 0, 2, 1)); };

    // The fourth element of a vector is never used: a row's is the number that follows it in the box.
    const auto extents = [](const VxOBB &box) {
        const __m128 last = _mm_loadu_ps(&box.m_Axis[2].z);
        return _mm_shuffle_ps(last, last, _MM_SHUFFLE(0, 3, 2, 1));
    };
    __m128 ax = _mm_loadu_ps(&a.m_Axis[0].x), ay = _mm_loadu_ps(&a.m_Axis[1].x);
    __m128 az = _mm_loadu_ps(&a.m_Axis[2].x), aw = _mm_setzero_ps();
    __m128 bx = _mm_loadu_ps(&b.m_Axis[0].x), by = _mm_loadu_ps(&b.m_Axis[1].x);
    __m128 bz = _mm_loadu_ps(&b.m_Axis[2].x), bw = _mm_setzero_ps();
    _MM_TRANSPOSE4_PS(ax, ay, az, aw);
    _MM_TRANSPOSE4_PS(bx, by, bz, bw);
    const __m128 e = extents(a), f = extents(b);

    const __m128 distance = _mm_sub_ps(_mm_loadu_ps(&b.m_Center.x), _mm_loadu_ps(&a.m_Center.x));
    __m128 size = _mm_add_ps(_mm_add_ps(absolute(e), absolute(f)), absolute(distance));
    size = _mm_add_ps(_mm_add_ps(size, next(size)), next(next(size)));
    const __m128 margin = _mm_add_ps(_mm_mul_ps(splat(3e-5f), _mm_shuffle_ps(size, size, 0)), splat(1e-30f));
    const auto outside = [&](__m128 v) { return _mm_cmpnle_ps(absolute(v), splat(1.1f)); };
    const __m128 unfit = _mm_or_ps(_mm_or_ps(_mm_or_ps(outside(ax), outside(ay)), _mm_or_ps(outside(az), outside(bx))),
                                   _mm_or_ps(_mm_or_ps(outside(by), outside(bz)), _mm_cmpnlt_ps(margin, splat(1e30f))));
    if (_mm_movemask_ps(unfit))
        return false;

    // Three tests at a time.
    __m128 uncertain = _mm_setzero_ps();
    const auto apart = [&](__m128 radius, __m128 projection) {
        const __m128 gap = _mm_sub_ps(absolute(projection), radius);
        uncertain = _mm_or_ps(uncertain, _mm_cmpnlt_ps(gap, _mm_xor_ps(sign, margin)));
        return (_mm_movemask_ps(_mm_cmpgt_ps(gap, margin)) & 7) != 0;
    };

    overlap = FALSE;
    const __m128 dx = _mm_shuffle_ps(distance, distance, 0x00), dy = _mm_shuffle_ps(distance, distance, 0x55);
    const __m128 dz = _mm_shuffle_ps(distance, distance, 0xAA);
    __m128 r[3], s[3];
    for (int i = 0; i < 3; ++i) {
        const VxVector &axis = a.m_Axis[i];
        r[i] = combine(splat(axis.x), bx, splat(axis.y), by, splat(axis.z), bz);
        s[i] = absolute(r[i]);
    }
    const __m128 translation = combine(dx, ax, dy, ay, dz, az);
    __m128 sx = s[0], sy = s[1], sz = s[2], sw = _mm_setzero_ps();
    _MM_TRANSPOSE4_PS(sx, sy, sz, sw);
    if (apart(_mm_add_ps(e, combine(splat(b.m_Extents.x), sx, splat(b.m_Extents.y), sy, splat(b.m_Extents.z), sz)), translation))
        return true;
    if (apart(_mm_add_ps(f, combine(splat(a.m_Extents.x), s[0], splat(a.m_Extents.y), s[1], splat(a.m_Extents.z), s[2])),
              combine(dx, bx, dy, by, dz, bz)))
        return true;

    float t[4];
    _mm_storeu_ps(t, translation);
    const __m128 f1 = next(f), f2 = next(f1);
    for (int i = 0; i < 3; ++i) {
        const int u = (i + 1) % 3, v = (i + 2) % 3;
        const __m128 s1 = next(s[i]), s2 = next(s1);
        const __m128 radius = _mm_add_ps(_mm_add_ps(_mm_mul_ps(s[u], splat(a.m_Extents[v])), _mm_mul_ps(s[v], splat(a.m_Extents[u]))),
                                         _mm_add_ps(_mm_mul_ps(s2, f1), _mm_mul_ps(s1, f2)));
        if (apart(radius, _mm_sub_ps(_mm_mul_ps(splat(t[v]), r[u]), _mm_mul_ps(splat(t[u]), r[v]))))
            return true;
    }
    overlap = TRUE;
    return (_mm_movemask_ps(uncertain) & 7) == 0;
#else
    (void) a, (void) b, (void) overlap;
    return false;
#endif
}

static XBOOL VxOBBOverlap(const VxOBB &a, const VxOBB &b) {
    XBOOL overlap;
    if (VxOBBOverlapEstimate(a, b, overlap))
        return overlap;
    VxFloatContext context;
    VxFloatInitContext(context, VxGetFPUControlWord());
    // Original queries use orthonormal SAT identities for saved box axes,
    // including slightly skewed frames. Preserve each float storage boundary
    // and the summation order at contact and overflow boundaries.
    const VxVector delta(b.m_Center.x - a.m_Center.x, b.m_Center.y - a.m_Center.y, b.m_Center.z - a.m_Center.z);
    float rotation[3][3], absolute[3][3], translation[3];
    for (int i = 0; i < 3; ++i) {
        translation[i] =
            i == 0 ? VxOBBDot3(context, delta, a.m_Axis[i], 1, 0, 2) : VxOBBDot3(context, delta, a.m_Axis[i], 2, 1, 0);
        for (int j = 0; j < 3; ++j) {
            if (j == 0)
                rotation[i][j] = i == 0 ? VxOBBDot3(context, a.m_Axis[i], b.m_Axis[j], 2, 0, 1)
                                        : VxOBBDot3(context, a.m_Axis[i], b.m_Axis[j], 1, 2, 0);
            else
                rotation[i][j] = VxOBBDot3(context, a.m_Axis[i], b.m_Axis[j], 2, 1, 0);
            absolute[i][j] = fabsf(rotation[i][j]);
        }
        const int first = i == 2 ? 2 : 0;
        const int second = i == 2 ? 1 : 2;
        const int third = i == 2 ? 0 : 1;
        const float radius[] = {absolute[i][first], b.m_Extents[first], absolute[i][second], b.m_Extents[second],
                                absolute[i][third], b.m_Extents[third], a.m_Extents[i],      1};
        const float projection[] = {translation[i], 1};
        if (!VxOBBRadiusContains(context, radius, projection, 1))
            return FALSE;
    }
    for (int j = 0; j < 3; ++j) {
        const float radius[] = {absolute[2][j], a.m_Extents[2], absolute[0][j], a.m_Extents[0],
                                absolute[1][j], a.m_Extents[1], b.m_Extents[j], 1};
        const int second = j == 0 ? 0 : 1, third = j == 0 ? 1 : 0;
        const float projection[] = {delta.z,      b.m_Axis[j].z,     delta[second], b.m_Axis[j][second],
                                    delta[third], b.m_Axis[j][third]};
        if (!VxOBBRadiusContains(context, radius, projection, 3))
            return FALSE;
    }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            const int u = (i + 1) % 3, v = (i + 2) % 3;
            const int k = (j + 1) % 3, l = (j + 2) % 3;
            float radius[] = {absolute[u][j], a.m_Extents[v], absolute[v][j], a.m_Extents[u],
                              absolute[i][l], b.m_Extents[k], absolute[i][k], b.m_Extents[l]};
            if (i == 0 && j == 0) {
                for (int n = 0; n < 4; ++n) {
                    const float saved = radius[n];
                    radius[n] = radius[n + 4];
                    radius[n + 4] = saved;
                }
            } else if (i < 2 && j > 0) {
                const float c = radius[4], e = radius[5];
                radius[4] = radius[6];
                radius[5] = radius[7];
                radius[6] = c;
                radius[7] = e;
            }
            const float projection[] = {translation[v], rotation[u][j], -rotation[v][j], translation[u]};
            if (!VxOBBRadiusContains(context, radius, projection, 2, true))
                return FALSE;
        }
    return TRUE;
}

#endif // VXOBBOVERLAP_H
