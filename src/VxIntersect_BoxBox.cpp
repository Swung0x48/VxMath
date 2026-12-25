#if VXMATH_ENABLE_X87_EMULATION
#include <libx87/cert.h> // for VxOBBOverlap.h, before windows.h and its macro "near"
#endif
#include "VxIntersect.h"

#include <atomic>
#include <cfloat>

#include "VxVector.h"
#include "VxMatrix.h"
#include "VxRay.h"
#include "VxOBB.h"
#include "VxAtomic.h"
#include "VxSIMD.h"
#include "VxSIMDDispatchInternal.h"
#include "VxIntersectDispatchStateInternal.h"
#if VXMATH_ENABLE_X87_EMULATION
#include "VxOBBOverlap.h"
#endif

constexpr float kHugeT = 1.0e30f;
constexpr float kSegmentMaxT = 1.0f + EPSILON;

namespace {

typedef XBOOL (*VxIntersectRayBoxDispatchFn)(const VxRay &, const VxBbox &);
typedef int (*VxIntersectRayBoxDetailedDispatchFn)(const VxRay &, const VxBbox &, VxVector &, VxVector *, VxVector *, VxVector *);
typedef XBOOL (*VxIntersectSegmentBoxDispatchFn)(const VxRay &, const VxBbox &);
typedef int (*VxIntersectSegmentBoxDetailedDispatchFn)(const VxRay &, const VxBbox &, VxVector &, VxVector *, VxVector *, VxVector *);
typedef XBOOL (*VxIntersectLineBoxDispatchFn)(const VxRay &, const VxBbox &);
typedef int (*VxIntersectLineBoxDetailedDispatchFn)(const VxRay &, const VxBbox &, VxVector &, VxVector *, VxVector *, VxVector *);
typedef XBOOL (*VxIntersectAABBAABBDispatchFn)(const VxBbox &, const VxBbox &);
typedef XBOOL (*VxIntersectAABBOBBDispatchFn)(const VxBbox &, const VxOBB &);
typedef XBOOL (*VxIntersectOBBOBBDispatchFn)(const VxOBB &, const VxOBB &);
typedef XBOOL (*VxIntersectAABBFaceDispatchFn)(const VxBbox &, const VxVector &, const VxVector &, const VxVector &, const VxVector &);

template <bool kUseSIMD>
static XBOOL RayBoxCore(const VxRay &ray, const VxBbox &box);
template <bool kUseSIMD>
static int RayBoxDetailedCore(const VxRay &ray, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal);
template <bool kUseSIMD>
static XBOOL SegmentBoxCore(const VxRay &segment, const VxBbox &box);
template <bool kUseSIMD>
static int SegmentBoxDetailedCore(const VxRay &segment, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal);
template <bool kUseSIMD>
static XBOOL LineBoxCore(const VxRay &line, const VxBbox &box);
template <bool kUseSIMD>
static int LineBoxDetailedCore(const VxRay &line, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal);
template <bool kUseSIMD>
static XBOOL AABBAABBCore(const VxBbox &box1, const VxBbox &box2);
template <bool kUseSIMD>
static XBOOL AABBOBBCore(const VxBbox &box1, const VxOBB &box2);
template <bool kUseSIMD>
static XBOOL OBBOBBCore(const VxOBB &box1, const VxOBB &box2);
template <bool kUseSIMD>
static XBOOL AABBFaceCore(const VxBbox &box, const VxVector &A0, const VxVector &A1, const VxVector &A2, const VxVector &N);

struct VxIntersectBoxDispatchTable {
    VxIntersectRayBoxDispatchFn rayBox;
    VxIntersectRayBoxDetailedDispatchFn rayBoxDetailed;
    VxIntersectSegmentBoxDispatchFn segmentBox;
    VxIntersectSegmentBoxDetailedDispatchFn segmentBoxDetailed;
    VxIntersectLineBoxDispatchFn lineBox;
    VxIntersectLineBoxDetailedDispatchFn lineBoxDetailed;
    VxIntersectAABBAABBDispatchFn aabbAabb;
    VxIntersectAABBOBBDispatchFn aabbObb;
    VxIntersectOBBOBBDispatchFn obbObb;
    VxIntersectAABBFaceDispatchFn aabbFace;
};

const VxIntersectBoxDispatchTable kVxIntersectBoxDispatchScalar = {
    RayBoxCore<false>,
    RayBoxDetailedCore<false>,
    SegmentBoxCore<false>,
    SegmentBoxDetailedCore<false>,
    LineBoxCore<false>,
    LineBoxDetailedCore<false>,
    AABBAABBCore<false>,
    AABBOBBCore<false>,
    OBBOBBCore<false>,
    AABBFaceCore<false>
};

#if defined(VX_SIMD_SSE)
const VxIntersectBoxDispatchTable kVxIntersectBoxDispatchSIMD = {
    RayBoxCore<true>,
    RayBoxDetailedCore<true>,
    SegmentBoxCore<true>,
    SegmentBoxDetailedCore<true>,
    LineBoxCore<true>,
    LineBoxDetailedCore<true>,
    AABBAABBCore<true>,
    AABBOBBCore<true>,
    OBBOBBCore<true>,
    AABBFaceCore<true>
};
#endif

std::atomic<const VxIntersectBoxDispatchTable *> g_VxIntersectBoxDispatch(&kVxIntersectBoxDispatchScalar);

const VxIntersectBoxDispatchTable *GetVxIntersectBoxDispatchTable() {
    return g_VxIntersectBoxDispatch.load(std::memory_order_acquire);
}

} // namespace

void VxIntersectDispatchRebuild(int effectiveMode) {
    const bool useSIMD = (effectiveMode != VX_SIMD_MODE_NONE);

#if defined(VX_SIMD_SSE)
    const VxIntersectBoxDispatchTable *next = useSIMD ? &kVxIntersectBoxDispatchSIMD : &kVxIntersectBoxDispatchScalar;
#else
    (void) useSIMD;
    const VxIntersectBoxDispatchTable *next = &kVxIntersectBoxDispatchScalar;
#endif
    g_VxIntersectBoxDispatch.store(next, std::memory_order_release);

    VxIntersectPlaneDispatchRebuild(useSIMD);
    VxIntersectSphereDispatchRebuild(useSIMD);
    VxIntersectFrustumDispatchRebuild(useSIMD);
    VxIntersectFaceDispatchRebuild(useSIMD);
}

#if defined(VX_SIMD_SSE)
static inline __m128 VxSIMDLoadVector3(const VxVector& v) {
    return VxSIMDLoadFloat3(&v.x);
}

static inline __m128 VxSIMDAbs3(__m128 v) {
    return _mm_and_ps(v, _mm_castsi128_ps(_mm_set1_epi32(0x7FFFFFFF)));
}

static inline float VxSIMDDot3Scalar(__m128 a, __m128 b) {
    return _mm_cvtss_f32(VxSIMDDotProduct3(a, b));
}

static inline XBOOL PointInAABB_OutCode_SIMD(const VxBbox& box, const VxVector& p, unsigned int& outCode) {
    const __m128 pV = VxSIMDLoadVector3(p);
    const __m128 minV = VxSIMDLoadVector3(box.Min);
    const __m128 maxV = VxSIMDLoadVector3(box.Max);

    const int lessMask = _mm_movemask_ps(_mm_cmplt_ps(pV, minV)) & 0x7;
    const int greaterMask = _mm_movemask_ps(_mm_cmpgt_ps(pV, maxV)) & 0x7;

    unsigned int code = 0;
    if ((lessMask & 0x1) != 0) {
        code |= 0x02;
    } else if ((greaterMask & 0x1) != 0) {
        code |= 0x01;
    }

    if ((lessMask & 0x2) != 0) {
        code |= 0x08;
    } else if ((greaterMask & 0x2) != 0) {
        code |= 0x04;
    }

    if ((lessMask & 0x4) != 0) {
        code |= 0x10;
    } else if ((greaterMask & 0x4) != 0) {
        code |= 0x20;
    }

    outCode = code;
    return code == 0;
}

static inline float VxSIMDAbsDotDiff3(const VxVector& a, const VxVector& b, const VxVector& n) {
    const __m128 diff = _mm_sub_ps(VxSIMDLoadVector3(a), VxSIMDLoadVector3(b));
    return _mm_cvtss_f32(VxSIMDAbs3(VxSIMDDotProduct3(diff, VxSIMDLoadVector3(n))));
}

struct VxSlabSIMDPrecompute {
    float tMin[4];
    float tMax[4];
    int parallelMask;
    int outsideParallelMask;
};

static inline VxSlabSIMDPrecompute VxSIMDPrecomputeSlabs(const VxVector& origin, const VxVector& direction, const VxBbox& box) {
    VxSlabSIMDPrecompute out{};
    const __m128 originV = VxSIMDLoadVector3(origin);
    const __m128 dirV = VxSIMDLoadVector3(direction);
    const __m128 minV = VxSIMDLoadVector3(box.Min);
    const __m128 maxV = VxSIMDLoadVector3(box.Max);
    const __m128 absDir = VxSIMDAbs3(dirV);
    const __m128 epsV = _mm_set1_ps(EPSILON);
    const __m128 parallel = _mm_cmplt_ps(absDir, epsV);
    const __m128 outside = _mm_or_ps(_mm_cmplt_ps(originV, minV), _mm_cmpgt_ps(originV, maxV));
    const __m128 parallelOutside = _mm_and_ps(parallel, outside);

    out.parallelMask = _mm_movemask_ps(parallel) & 0x7;
    out.outsideParallelMask = _mm_movemask_ps(parallelOutside) & 0x7;

    const __m128 invDir = _mm_div_ps(_mm_set1_ps(1.0f), dirV);
    const __m128 tA = _mm_mul_ps(_mm_sub_ps(minV, originV), invDir);
    const __m128 tB = _mm_mul_ps(_mm_sub_ps(maxV, originV), invDir);
    _mm_storeu_ps(out.tMin, _mm_min_ps(tA, tB));
    _mm_storeu_ps(out.tMax, _mm_max_ps(tA, tB));
    return out;
}
#endif

static inline XBOOL SlabContainsParallel(float origin, float minV, float maxV) {
    // Ground-truth treats slab bounds as inclusive when direction is ~0.
    return origin >= minV && origin <= maxV;
}

static inline float OppositeDirSign(float dir) {
    // Stores normals opposite to ray/segment direction sign
    return (dir >= 0.0f) ? -1.0f : 1.0f;
}

static inline XBOOL PointInAABB_OutCode(const VxBbox &box, const VxVector &p, unsigned int &outCode) {
    // Encodes outside-ness:
    // X: <Min -> 0x02, >Max -> 0x01
    // Y: <Min -> 0x08, >Max -> 0x04
    // Z: <Min -> 0x10, >Max -> 0x20
    unsigned int code = 0;
    if (p.x < box.Min.x) {
        code |= 0x02;
    } else if (p.x > box.Max.x) {
        code |= 0x01;
    }

    if (p.y < box.Min.y) {
        code |= 0x08;
    } else if (p.y > box.Max.y) {
        code |= 0x04;
    }

    if (p.z < box.Min.z) {
        code |= 0x10;
    } else if (p.z > box.Max.z) {
        code |= 0x20;
    }

    outCode = code;
    return code == 0;
}

//----------- Boxes

// Intersection Ray - Box (simple boolean version)
XBOOL VxIntersect::RayBox(const VxRay &ray, const VxBbox &box) {
    return GetVxIntersectBoxDispatchTable()->rayBox(ray, box);
}

namespace {

template <bool kUseSIMD>
static XBOOL RayBoxCore(const VxRay &ray, const VxBbox &box) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(ray.m_Origin), direction = VxSIMDLoadVector3(ray.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmpeq_ps(direction, _mm_setzero_ps())) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return FALSE;
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        // Parallel lanes are ignored below; a unit denominator avoids 0/0.
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : ray.m_Direction.y, parallel & 1 ? 1.0 : ray.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : ray.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = 0.0, farT = DBL_MAX;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) nearT = low[i];
            if (high[i] < farT) farT = high[i];
        }
        return nearT <= farT;
    }
#elif defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        const __m128 boxMin = VxSIMDLoadVector3(box.Min);
        const __m128 boxMax = VxSIMDLoadVector3(box.Max);
        const __m128 half = _mm_mul_ps(_mm_sub_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 center = _mm_mul_ps(_mm_add_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 origin = VxSIMDLoadVector3(ray.m_Origin);
        const __m128 direction = VxSIMDLoadVector3(ray.m_Direction);
        const __m128 p = _mm_sub_ps(origin, center);

        const __m128 outside = _mm_cmpgt_ps(VxSIMDAbs3(p), half);
        const __m128 away = _mm_cmpge_ps(_mm_mul_ps(p, direction), _mm_setzero_ps());
        const __m128 reject = _mm_and_ps(outside, away);
        if ((_mm_movemask_ps(reject) & 0x7) != 0) {
            return FALSE;
        }

        alignas(16) float crossVals[4];
        alignas(16) float absDirVals[4];
        alignas(16) float halfVals[4];
        _mm_store_ps(crossVals, VxSIMDAbs3(VxSIMDCrossProduct3(p, direction)));
        _mm_store_ps(absDirVals, VxSIMDAbs3(direction));
        _mm_store_ps(halfVals, half);

        if (crossVals[0] > absDirVals[2] * halfVals[1] + absDirVals[1] * halfVals[2]) return FALSE;
        if (crossVals[1] > absDirVals[0] * halfVals[2] + absDirVals[2] * halfVals[0]) return FALSE;
        if (crossVals[2] > absDirVals[0] * halfVals[1] + absDirVals[1] * halfVals[0]) return FALSE;

        return TRUE;
    }
#endif
    // The boolean query is a closed forward ray, without the detailed
    // overload's absolute parallel/forward thresholds. Divide after widening
    // to avoid float cross-product overflow, underflow, and center rounding.
    double nearT = 0.0, farT = DBL_MAX;
    for (int i = 0; i < 3; ++i) {
        const double origin = ray.m_Origin[i], direction = ray.m_Direction[i];
        if (direction == 0.0) {
            if (origin < box.Min[i] || origin > box.Max[i]) return FALSE;
            continue;
        }
        const double first = (double(box.Min[i]) - origin) / direction;
        const double last = (double(box.Max[i]) - origin) / direction;
        const double low = direction > 0.0 ? first : last, high = direction > 0.0 ? last : first;
        if (low > nearT) nearT = low;
        if (high < farT) farT = high;
    }
    return nearT <= farT;
}

} // namespace

// Intersection Ray - Box (detailed version with intersection points and normals)
int VxIntersect::RayBox(const VxRay &ray, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
    return GetVxIntersectBoxDispatchTable()->rayBoxDetailed(ray, box, inpoint, outpoint, innormal, outnormal);
}

namespace {

template <bool kUseSIMD>
static int RayBoxDetailedCore(const VxRay &ray, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(ray.m_Origin), direction = VxSIMDLoadVector3(ray.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmplt_ps(VxSIMDAbs3(direction), _mm_set1_ps(EPSILON))) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return 0;
        if (parallel == 7) {
            inpoint = ray.m_Origin;
            if (outpoint) *outpoint = ray.m_Origin;
            if (innormal) *innormal = VxVector::axis0();
            if (outnormal) *outnormal = VxVector::axis0();
            return -1;
        }
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : ray.m_Direction.y, parallel & 1 ? 1.0 : ray.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : ray.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = -DBL_MAX, farT = DBL_MAX;
        int nearAxis = 0, farAxis = 0;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) { nearT = low[i]; nearAxis = i; }
            if (high[i] < farT) { farT = high[i]; farAxis = i; }
        }
        if (nearT > farT || farT < EPSILON) return 0;
        const __m128d actualXY = _mm_cvtps_pd(direction), actualZ = _mm_cvtps_pd(_mm_movehl_ps(direction, direction));
        const __m128 entryXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(nearT))));
        const __m128 entryZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(nearT))));
        VxSIMDStoreFloat3(&inpoint.x, _mm_movelh_ps(entryXY, entryZ));
        inpoint[nearAxis] = ray.m_Direction[nearAxis] > 0.0f ? box.Min[nearAxis] : box.Max[nearAxis];
        if (outpoint) {
            const __m128 exitXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(farT))));
            const __m128 exitZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(farT))));
            VxSIMDStoreFloat3(&outpoint->x, _mm_movelh_ps(exitXY, exitZ));
            (*outpoint)[farAxis] = ray.m_Direction[farAxis] > 0.0f ? box.Max[farAxis] : box.Min[farAxis];
        }
        if (innormal) { *innormal = VxVector::axis0(); (*innormal)[nearAxis] = ray.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f; }
        if (outnormal) { *outnormal = VxVector::axis0(); (*outnormal)[farAxis] = ray.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f; }
        return nearT <= EPSILON ? -1 : 1;
    }
#elif defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        float tNear = -kHugeT;
        float tFar = kHugeT;
        int nearAxis = 0;
        float nearSign = -1.0f;
        int farAxis = 0;
        float farSign = 1.0f;

        const VxSlabSIMDPrecompute pre = VxSIMDPrecomputeSlabs(ray.m_Origin, ray.m_Direction, box);
        if (pre.outsideParallelMask != 0) {
            return 0;
        }

        for (int i = 0; i < 3; ++i) {
            if ((pre.parallelMask & (1 << i)) != 0) {
                continue;
            }

            float t1 = pre.tMin[i];
            float t2 = pre.tMax[i];

            if (t1 > tNear) {
                tNear = t1;
                nearAxis = i;
                nearSign = OppositeDirSign(ray.m_Direction[i]);
            }

            if (t2 < tFar) {
                tFar = t2;
                farAxis = i;
                farSign = OppositeDirSign(ray.m_Direction[i]);
            }

            if (tNear > tFar || tFar < EPSILON) {
                return 0;
            }
        }

        inpoint = ray.m_Origin + ray.m_Direction * tNear;
        if (outpoint) {
            *outpoint = ray.m_Origin + ray.m_Direction * tFar;
        }

        if (innormal) {
            *innormal = VxVector::axis0();
            (*innormal)[nearAxis] = nearSign;
        }

        if (outnormal) {
            *outnormal = VxVector::axis0();
            (*outnormal)[farAxis] = farSign;
        }

        return (tNear <= EPSILON) ? -1 : 1;
    }
#endif
    // Retain the original absolute thresholds, tie order and normal signs.
    // Finite float coordinates and active directions fit in double parameter
    // range; the old +/-1e30 sentinels could truncate or reject real hits.
    double tNear = -DBL_MAX;
    double tFar = DBL_MAX;
    int nearAxis = 0;
    int farAxis = 0;
    bool active = false;

    for (int i = 0; i < 3; ++i) {
        const float rayDir = ray.m_Direction[i];
        const float rayOrigin = ray.m_Origin[i];
        const float boxMin = box.Min[i];
        const float boxMax = box.Max[i];

        if (fabsf(rayDir) < EPSILON) {
            if (!SlabContainsParallel(rayOrigin, boxMin, boxMax))
                return 0;
            continue;
        }

        active = true;
        double t1 = (double(boxMin) - rayOrigin) / double(rayDir);
        double t2 = (double(boxMax) - rayOrigin) / double(rayDir);

        if (t1 > t2) {
            const double tmp = t1;
            t1 = t2;
            t2 = tmp;
        }

        if (t1 > tNear) {
            tNear = t1;
            nearAxis = i;
        }

        if (t2 < tFar) {
            tFar = t2;
            farAxis = i;
        }

        if (tNear > tFar || tFar < EPSILON)
            return 0;
    }

    if (!active) {
        inpoint = ray.m_Origin;
        if (outpoint) *outpoint = ray.m_Origin;
        if (innormal) *innormal = VxVector::axis0();
        if (outnormal) *outnormal = VxVector::axis0();
        return -1;
    }
    for (int i = 0; i < 3; ++i) inpoint[i] = float(double(ray.m_Origin[i]) + double(ray.m_Direction[i]) * tNear);
    // The selected face coordinate is known exactly, even when origin+t*d
    // loses that small boundary in cancellation against a very large origin.
    inpoint[nearAxis] = ray.m_Direction[nearAxis] > 0.0f ? box.Min[nearAxis] : box.Max[nearAxis];
    if (outpoint) {
        for (int i = 0; i < 3; ++i) (*outpoint)[i] = float(double(ray.m_Origin[i]) + double(ray.m_Direction[i]) * tFar);
        (*outpoint)[farAxis] = ray.m_Direction[farAxis] > 0.0f ? box.Max[farAxis] : box.Min[farAxis];
    }

    if (innormal) {
        *innormal = VxVector::axis0();
        (*innormal)[nearAxis] = ray.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f;
    }

    if (outnormal) {
        *outnormal = VxVector::axis0();
        (*outnormal)[farAxis] = ray.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f;
    }

    return (tNear <= EPSILON) ? -1 : 1;
}

} // namespace

// Intersection Segment - Box (simple boolean version)
XBOOL VxIntersect::SegmentBox(const VxRay &segment, const VxBbox &box) {
    return GetVxIntersectBoxDispatchTable()->segmentBox(segment, box);
}

namespace {

template <bool kUseSIMD>
static XBOOL SegmentBoxCore(const VxRay &segment, const VxBbox &box) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(segment.m_Origin), direction = VxSIMDLoadVector3(segment.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmpeq_ps(direction, _mm_setzero_ps())) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return FALSE;
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        const __m128d endXY = _mm_add_pd(originXY, _mm_cvtps_pd(direction));
        const __m128d endZ = _mm_add_sd(originZ, _mm_cvtps_pd(_mm_movehl_ps(direction, direction)));
        const __m128d minXY = _mm_cvtps_pd(minimum), maxXY = _mm_cvtps_pd(maximum);
        const __m128d minZ = _mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), maxZ = _mm_cvtps_pd(_mm_movehl_ps(maximum, maximum));
        // Preserve endpoint separation even when a quotient just past t=1
        // rounds to one after cancellation against a very large origin.
        const __m128d outsideXY = _mm_or_pd(_mm_and_pd(_mm_cmplt_pd(originXY, minXY), _mm_cmplt_pd(endXY, minXY)),
            _mm_and_pd(_mm_cmpgt_pd(originXY, maxXY), _mm_cmpgt_pd(endXY, maxXY)));
        const __m128d outsideZ = _mm_or_pd(_mm_and_pd(_mm_cmplt_sd(originZ, minZ), _mm_cmplt_sd(endZ, minZ)),
            _mm_and_pd(_mm_cmpgt_sd(originZ, maxZ), _mm_cmpgt_sd(endZ, maxZ)));
        if (_mm_movemask_pd(outsideXY) || (_mm_movemask_pd(outsideZ) & 1)) return FALSE;
        // Parallel lanes are ignored below; a unit denominator avoids 0/0.
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : segment.m_Direction.y, parallel & 1 ? 1.0 : segment.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : segment.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = 0.0, farT = 1.0;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) nearT = low[i];
            if (high[i] < farT) farT = high[i];
        }
        return nearT <= farT;
    }
#elif defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        const __m128 boxMin = VxSIMDLoadVector3(box.Min);
        const __m128 boxMax = VxSIMDLoadVector3(box.Max);
        const __m128 half = _mm_mul_ps(_mm_sub_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 center = _mm_mul_ps(_mm_add_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 origin = VxSIMDLoadVector3(segment.m_Origin);
        const __m128 segHalf = _mm_mul_ps(VxSIMDLoadVector3(segment.m_Direction), _mm_set1_ps(0.5f));
        const __m128 segCenter = _mm_add_ps(origin, segHalf);
        const __m128 d = _mm_sub_ps(segCenter, center);

        const __m128 sepAxis = _mm_cmpgt_ps(VxSIMDAbs3(d), _mm_add_ps(VxSIMDAbs3(segHalf), half));
        if ((_mm_movemask_ps(sepAxis) & 0x7) != 0) {
            return FALSE;
        }

        alignas(16) float crossVals[4];
        alignas(16) float absHalfVals[4];
        alignas(16) float halfVals[4];
        _mm_store_ps(crossVals, VxSIMDAbs3(VxSIMDCrossProduct3(d, segHalf)));
        _mm_store_ps(absHalfVals, VxSIMDAbs3(segHalf));
        _mm_store_ps(halfVals, half);

        if (crossVals[0] > absHalfVals[2] * halfVals[1] + absHalfVals[1] * halfVals[2]) return FALSE;
        if (crossVals[1] > absHalfVals[2] * halfVals[0] + absHalfVals[0] * halfVals[2]) return FALSE;
        if (crossVals[2] > absHalfVals[1] * halfVals[0] + absHalfVals[0] * halfVals[1]) return FALSE;

        return TRUE;
    }
#endif
    // Closed segment membership is t in [0,1], without the detailed
    // overload's absolute thresholds or its boundary-crossing requirement.
    // Widen before interval arithmetic and preserve endpoint separation.
    double nearT = 0.0, farT = 1.0;
    for (int i = 0; i < 3; ++i) {
        const double origin = segment.m_Origin[i], direction = segment.m_Direction[i];
        const double endpoint = origin + direction;
        if ((origin < box.Min[i] && endpoint < box.Min[i]) || (origin > box.Max[i] && endpoint > box.Max[i])) return FALSE;
        if (direction == 0.0) {
            if (origin < box.Min[i] || origin > box.Max[i]) return FALSE;
            continue;
        }
        const double first = (double(box.Min[i]) - origin) / direction;
        const double last = (double(box.Max[i]) - origin) / direction;
        const double low = direction > 0.0 ? first : last, high = direction > 0.0 ? last : first;
        if (low > nearT) nearT = low;
        if (high < farT) farT = high;
    }
    return nearT <= farT;
}

} // namespace

// Intersection Segment - Box (detailed version)
int VxIntersect::SegmentBox(const VxRay &segment, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
    return GetVxIntersectBoxDispatchTable()->segmentBoxDetailed(segment, box, inpoint, outpoint, innormal, outnormal);
}

namespace {

template <bool kUseSIMD>
static int SegmentBoxDetailedCore(const VxRay &segment, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(segment.m_Origin), direction = VxSIMDLoadVector3(segment.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmplt_ps(VxSIMDAbs3(direction), _mm_set1_ps(EPSILON))) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return 0;
        if (parallel == 7) return 0;
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : segment.m_Direction.y, parallel & 1 ? 1.0 : segment.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : segment.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = -DBL_MAX, farT = DBL_MAX;
        int nearAxis = 0, farAxis = 0;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) { nearT = low[i]; nearAxis = i; }
            if (high[i] < farT) { farT = high[i]; farAxis = i; }
        }
        if (nearT > farT || farT < EPSILON) return 0;
        if (nearT > kSegmentMaxT || (nearT < EPSILON && farT > kSegmentMaxT)) return 0;
        const __m128d actualXY = _mm_cvtps_pd(direction), actualZ = _mm_cvtps_pd(_mm_movehl_ps(direction, direction));
        const __m128 entryXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(nearT))));
        const __m128 entryZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(nearT))));
        VxSIMDStoreFloat3(&inpoint.x, _mm_movelh_ps(entryXY, entryZ));
        inpoint[nearAxis] = segment.m_Direction[nearAxis] > 0.0f ? box.Min[nearAxis] : box.Max[nearAxis];
        if (outpoint) {
            const __m128 exitXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(farT))));
            const __m128 exitZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(farT))));
            VxSIMDStoreFloat3(&outpoint->x, _mm_movelh_ps(exitXY, exitZ));
            (*outpoint)[farAxis] = segment.m_Direction[farAxis] > 0.0f ? box.Max[farAxis] : box.Min[farAxis];
        }
        if (innormal) { *innormal = VxVector::axis0(); (*innormal)[nearAxis] = segment.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f; }
        if (outnormal) { *outnormal = VxVector::axis0(); (*outnormal)[farAxis] = segment.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f; }
        return nearT <= EPSILON ? -1 : 1;
    }
#elif defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        float tNear = -kHugeT;
        float tFar = kHugeT;
        int nearAxis = 0;
        float nearSign = -1.0f;
        int farAxis = 0;
        float farSign = 1.0f;

        const VxSlabSIMDPrecompute pre = VxSIMDPrecomputeSlabs(segment.m_Origin, segment.m_Direction, box);
        if (pre.outsideParallelMask != 0) {
            return 0;
        }

        for (int i = 0; i < 3; ++i) {
            if ((pre.parallelMask & (1 << i)) != 0) {
                continue;
            }

            float t1 = pre.tMin[i];
            float t2 = pre.tMax[i];

            if (t1 > tNear) {
                tNear = t1;
                nearAxis = i;
                nearSign = OppositeDirSign(segment.m_Direction[i]);
            }

            if (t2 < tFar) {
                tFar = t2;
                farAxis = i;
                farSign = OppositeDirSign(segment.m_Direction[i]);
            }

            if (tNear > tFar || tFar < EPSILON) {
                return 0;
            }
        }

        if (tNear > kSegmentMaxT) {
            return 0;
        }
        if (tNear < EPSILON && tFar > kSegmentMaxT) {
            return 0;
        }

        inpoint = segment.m_Origin + segment.m_Direction * tNear;
        if (outpoint) {
            *outpoint = segment.m_Origin + segment.m_Direction * tFar;
        }

        if (innormal) {
            *innormal = VxVector::axis0();
            (*innormal)[nearAxis] = nearSign;
        }

        if (outnormal) {
            *outnormal = VxVector::axis0();
            (*outnormal)[farAxis] = farSign;
        }

        return (tNear <= EPSILON) ? -1 : 1;
    }
#endif
    // Retain the original absolute thresholds, tie order and normal signs.
    // Finite float coordinates and active directions fit in double parameter
    // range; the old +/-1e30 sentinels could truncate or reject real hits.
    double tNear = -DBL_MAX;
    double tFar = DBL_MAX;
    int nearAxis = 0;
    int farAxis = 0;
    bool active = false;

    for (int i = 0; i < 3; ++i) {
        const float rayDir = segment.m_Direction[i];
        const float rayOrigin = segment.m_Origin[i];
        const float boxMin = box.Min[i];
        const float boxMax = box.Max[i];

        if (fabsf(rayDir) < EPSILON) {
            if (!SlabContainsParallel(rayOrigin, boxMin, boxMax))
                return 0;
            continue;
        }

        active = true;
        double t1 = (double(boxMin) - rayOrigin) / double(rayDir);
        double t2 = (double(boxMax) - rayOrigin) / double(rayDir);

        if (t1 > t2) {
            const double tmp = t1;
            t1 = t2;
            t2 = tmp;
        }

        if (t1 > tNear) {
            tNear = t1;
            nearAxis = i;
        }

        if (t2 < tFar) {
            tFar = t2;
            farAxis = i;
        }

        if (tNear > tFar || tFar < EPSILON)
            return 0;
    }

    // The detailed API reports surface crossings, not a clipped segment.
    // A contained segment (including an all-parallel one) has no crossing.
    if (!active) return 0;
    if (tNear > kSegmentMaxT || (tNear < EPSILON && tFar > kSegmentMaxT)) return 0;
    for (int i = 0; i < 3; ++i) inpoint[i] = float(double(segment.m_Origin[i]) + double(segment.m_Direction[i]) * tNear);
    // The selected face coordinate is known exactly, even when origin+t*d
    // loses that small boundary in cancellation against a very large origin.
    inpoint[nearAxis] = segment.m_Direction[nearAxis] > 0.0f ? box.Min[nearAxis] : box.Max[nearAxis];
    if (outpoint) {
        for (int i = 0; i < 3; ++i) (*outpoint)[i] = float(double(segment.m_Origin[i]) + double(segment.m_Direction[i]) * tFar);
        (*outpoint)[farAxis] = segment.m_Direction[farAxis] > 0.0f ? box.Max[farAxis] : box.Min[farAxis];
    }

    if (innormal) {
        *innormal = VxVector::axis0();
        (*innormal)[nearAxis] = segment.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f;
    }

    if (outnormal) {
        *outnormal = VxVector::axis0();
        (*outnormal)[farAxis] = segment.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f;
    }

    return (tNear <= EPSILON) ? -1 : 1;
}

} // namespace

// Intersection Line - Box (simple boolean version)
XBOOL VxIntersect::LineBox(const VxRay &line, const VxBbox &box) {
    return GetVxIntersectBoxDispatchTable()->lineBox(line, box);
}

namespace {

template <bool kUseSIMD>
static XBOOL LineBoxCore(const VxRay &line, const VxBbox &box) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(line.m_Origin), direction = VxSIMDLoadVector3(line.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmpeq_ps(direction, _mm_setzero_ps())) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return FALSE;
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        // Parallel lanes are ignored below; a unit denominator avoids 0/0.
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : line.m_Direction.y, parallel & 1 ? 1.0 : line.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : line.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = -DBL_MAX, farT = DBL_MAX;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) nearT = low[i];
            if (high[i] < farT) farT = high[i];
        }
        return nearT <= farT;
    }
#endif
    // A closed infinite line has no forward or endpoint restriction. Only
    // an exactly zero direction is parallel; a zero line is point membership.
    // Widen before subtracting/dividing to avoid float SAT scale failures.
    double nearT = -DBL_MAX, farT = DBL_MAX;
    for (int i = 0; i < 3; ++i) {
        const double origin = line.m_Origin[i], direction = line.m_Direction[i];
        if (direction == 0.0) {
            if (origin < box.Min[i] || origin > box.Max[i]) return FALSE;
            continue;
        }
        const double first = (double(box.Min[i]) - origin) / direction;
        const double last = (double(box.Max[i]) - origin) / direction;
        const double low = direction > 0.0 ? first : last, high = direction > 0.0 ? last : first;
        if (low > nearT) nearT = low;
        if (high < farT) farT = high;
    }
    return nearT <= farT;
}

} // namespace

// Intersection Line - Box (detailed version)
int VxIntersect::LineBox(const VxRay &line, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
    return GetVxIntersectBoxDispatchTable()->lineBoxDetailed(line, box, inpoint, outpoint, innormal, outnormal);
}

namespace {

template <bool kUseSIMD>
static int LineBoxDetailedCore(const VxRay &line, const VxBbox &box, VxVector &inpoint, VxVector *outpoint, VxVector *innormal, VxVector *outnormal) {
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 origin = VxSIMDLoadVector3(line.m_Origin), direction = VxSIMDLoadVector3(line.m_Direction);
        const __m128 minimum = VxSIMDLoadVector3(box.Min), maximum = VxSIMDLoadVector3(box.Max);
        const int parallel = _mm_movemask_ps(_mm_cmplt_ps(VxSIMDAbs3(direction), _mm_set1_ps(EPSILON))) & 7;
        const __m128 outside = _mm_or_ps(_mm_cmplt_ps(origin, minimum), _mm_cmpgt_ps(origin, maximum));
        if (_mm_movemask_ps(outside) & parallel) return 0;
        if (parallel == 7) {
            inpoint = line.m_Origin;
            if (outpoint) *outpoint = line.m_Origin;
            if (innormal) *innormal = VxVector::axis0();
            if (outnormal) *outnormal = VxVector::axis0();
            return 1;
        }
        const __m128d originXY = _mm_cvtps_pd(origin), originZ = _mm_cvtps_pd(_mm_movehl_ps(origin, origin));
        const __m128d directionXY = _mm_set_pd(parallel & 2 ? 1.0 : line.m_Direction.y, parallel & 1 ? 1.0 : line.m_Direction.x);
        const __m128d directionZ = _mm_set_sd(parallel & 4 ? 1.0 : line.m_Direction.z);
        const __m128d firstXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(minimum), originXY), directionXY);
        const __m128d lastXY = _mm_div_pd(_mm_sub_pd(_mm_cvtps_pd(maximum), originXY), directionXY);
        const __m128d firstZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(minimum, minimum)), originZ), directionZ);
        const __m128d lastZ = _mm_div_sd(_mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(maximum, maximum)), originZ), directionZ);
        double low[3], high[3];
        _mm_storeu_pd(low, _mm_min_pd(firstXY, lastXY)); _mm_storeu_pd(high, _mm_max_pd(firstXY, lastXY));
        low[2] = _mm_cvtsd_f64(_mm_min_sd(firstZ, lastZ)); high[2] = _mm_cvtsd_f64(_mm_max_sd(firstZ, lastZ));
        double nearT = -DBL_MAX, farT = DBL_MAX;
        int nearAxis = 0, farAxis = 0;
        for (int i = 0; i < 3; ++i) if (!(parallel & (1 << i))) {
            if (low[i] > nearT) { nearT = low[i]; nearAxis = i; }
            if (high[i] < farT) { farT = high[i]; farAxis = i; }
        }
        if (nearT > farT) return 0;
        // Signed slabs establish membership before nearest-first ordering.
        bool nearMax = line.m_Direction[nearAxis] < 0.0f;
        bool farMax = line.m_Direction[farAxis] > 0.0f;
        const int nearRank = 2 * nearAxis + nearMax, farRank = 2 * farAxis + farMax;
        if (nearT < 0.0 && (farT <= 0.0 || fabs(farT) < fabs(nearT) ||
            (fabs(farT) == fabs(nearT) && farRank < nearRank))) {
            const double parameter = nearT; nearT = farT; farT = parameter;
            const int axis = nearAxis; nearAxis = farAxis; farAxis = axis;
            const bool maximum = nearMax; nearMax = farMax; farMax = maximum;
        }
        const __m128d actualXY = _mm_cvtps_pd(direction), actualZ = _mm_cvtps_pd(_mm_movehl_ps(direction, direction));
        const __m128 entryXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(nearT))));
        const __m128 entryZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(nearT))));
        VxSIMDStoreFloat3(&inpoint.x, _mm_movelh_ps(entryXY, entryZ));
        inpoint[nearAxis] = nearMax ? box.Max[nearAxis] : box.Min[nearAxis];
        if (outpoint) {
            const __m128 exitXY = _mm_cvtpd_ps(_mm_add_pd(originXY, _mm_mul_pd(actualXY, _mm_set1_pd(farT))));
            const __m128 exitZ = VxSIMDConvertScalarDoubleToFloat(_mm_setzero_ps(), _mm_add_sd(originZ, _mm_mul_sd(actualZ, _mm_set_sd(farT))));
            VxSIMDStoreFloat3(&outpoint->x, _mm_movelh_ps(exitXY, exitZ));
            (*outpoint)[farAxis] = farMax ? box.Max[farAxis] : box.Min[farAxis];
        }
        if (innormal) { *innormal = VxVector::axis0(); (*innormal)[nearAxis] = line.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f; }
        if (outnormal) { *outnormal = VxVector::axis0(); (*outnormal)[farAxis] = line.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f; }
        return 1;
    }
#endif
    // Retain the original parallel threshold and normal signs.
    // Finite float coordinates and active directions fit in double parameter
    // range; the old +/-1e30 sentinels could truncate or reject real hits.
    double tNear = -DBL_MAX;
    double tFar = DBL_MAX;
    int nearAxis = 0;
    int farAxis = 0;
    bool active = false;

    for (int i = 0; i < 3; ++i) {
        const float rayDir = line.m_Direction[i];
        const float rayOrigin = line.m_Origin[i];
        const float boxMin = box.Min[i];
        const float boxMax = box.Max[i];

        if (fabsf(rayDir) < EPSILON) {
            if (!SlabContainsParallel(rayOrigin, boxMin, boxMax))
                return 0;
            continue;
        }

        active = true;
        double t1 = (double(boxMin) - rayOrigin) / double(rayDir);
        double t2 = (double(boxMax) - rayOrigin) / double(rayDir);

        if (t1 > t2) {
            const double tmp = t1;
            t1 = t2;
            t2 = tmp;
        }

        if (t1 > tNear) {
            tNear = t1;
            nearAxis = i;
        }

        if (t2 < tFar) {
            tFar = t2;
            farAxis = i;
        }

        if (tNear > tFar)
            return 0;
    }

    if (!active) {
        inpoint = line.m_Origin;
        if (outpoint) *outpoint = line.m_Origin;
        if (innormal) *innormal = VxVector::axis0();
        if (outnormal) *outnormal = VxVector::axis0();
        return 1;
    }
    // Signed slabs establish membership before nearest-first ordering.
    bool nearMax = line.m_Direction[nearAxis] < 0.0f;
    bool farMax = line.m_Direction[farAxis] > 0.0f;
    const int nearRank = 2 * nearAxis + nearMax, farRank = 2 * farAxis + farMax;
    if (tNear < 0.0 && (tFar <= 0.0 || fabs(tFar) < fabs(tNear) ||
        (fabs(tFar) == fabs(tNear) && farRank < nearRank))) {
        const double parameter = tNear; tNear = tFar; tFar = parameter;
        const int axis = nearAxis; nearAxis = farAxis; farAxis = axis;
        const bool maximum = nearMax; nearMax = farMax; farMax = maximum;
    }
    for (int i = 0; i < 3; ++i) inpoint[i] = float(double(line.m_Origin[i]) + double(line.m_Direction[i]) * tNear);
    // The selected face coordinate is known exactly, even when origin+t*d
    // loses that small boundary in cancellation against a very large origin.
    inpoint[nearAxis] = nearMax ? box.Max[nearAxis] : box.Min[nearAxis];
    if (outpoint) {
        for (int i = 0; i < 3; ++i) (*outpoint)[i] = float(double(line.m_Origin[i]) + double(line.m_Direction[i]) * tFar);
        (*outpoint)[farAxis] = farMax ? box.Max[farAxis] : box.Min[farAxis];
    }

    if (innormal) {
        *innormal = VxVector::axis0();
        (*innormal)[nearAxis] = line.m_Direction[nearAxis] > 0.0f ? -1.0f : 1.0f;
    }

    if (outnormal) {
        *outnormal = VxVector::axis0();
        (*outnormal)[farAxis] = line.m_Direction[farAxis] > 0.0f ? -1.0f : 1.0f;
    }

    return 1;
}

} // namespace

// Intersection Box - Box
XBOOL VxIntersect::AABBAABB(const VxBbox &box1, const VxBbox &box2) {
    return GetVxIntersectBoxDispatchTable()->aabbAabb(box1, box2);
}

namespace {

template <bool kUseSIMD>
static XBOOL AABBAABBCore(const VxBbox &box1, const VxBbox &box2) {
#if defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        const __m128 min1 = VxSIMDLoadVector3(box1.Min);
        const __m128 max1 = VxSIMDLoadVector3(box1.Max);
        const __m128 min2 = VxSIMDLoadVector3(box2.Min);
        const __m128 max2 = VxSIMDLoadVector3(box2.Max);

        const __m128 minLeMax = _mm_cmple_ps(min1, max2);
        const __m128 maxGeMin = _mm_cmpge_ps(max1, min2);
        const __m128 overlap = _mm_and_ps(minLeMax, maxGeMin);
        return ((_mm_movemask_ps(overlap) & 0x7) == 0x7) ? TRUE : FALSE;
    }
#endif
    return (box1.Min.x <= box2.Max.x) && (box1.Max.x >= box2.Min.x) &&
           (box1.Min.y <= box2.Max.y) && (box1.Max.y >= box2.Min.y) &&
           (box1.Min.z <= box2.Max.z) && (box1.Max.z >= box2.Min.z);
}

} // namespace

// AABB - OBB intersection
XBOOL VxIntersect::AABBOBB(const VxBbox &box1, const VxOBB &box2) {
    return GetVxIntersectBoxDispatchTable()->aabbObb(box1, box2);
}

namespace {

template <bool kUseSIMD>
static XBOOL AABBOBBCore(const VxBbox &box1, const VxOBB &box2) {
#if defined(VX_SIMD_SSE) && !defined(VX_SIMD_SSE2)
    float aabbHalfX = 0.0f;
    float aabbHalfY = 0.0f;
    float aabbHalfZ = 0.0f;
    float Tx = 0.0f;
    float Ty = 0.0f;
    float Tz = 0.0f;
    float R00 = 0.0f, R01 = 0.0f, R02 = 0.0f;
    float R10 = 0.0f, R11 = 0.0f, R12 = 0.0f;
    float R20 = 0.0f, R21 = 0.0f, R22 = 0.0f;
    float absR00 = 0.0f, absR01 = 0.0f, absR02 = 0.0f;
    float absR10 = 0.0f, absR11 = 0.0f, absR12 = 0.0f;
    float absR20 = 0.0f, absR21 = 0.0f, absR22 = 0.0f;

#if defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        const __m128 boxMin = VxSIMDLoadVector3(box1.Min);
        const __m128 boxMax = VxSIMDLoadVector3(box1.Max);
        const __m128 boxCenter = _mm_mul_ps(_mm_add_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 aabbHalf = _mm_mul_ps(_mm_sub_ps(boxMax, boxMin), _mm_set1_ps(0.5f));
        const __m128 tVec = _mm_sub_ps(VxSIMDLoadVector3(box2.m_Center), boxCenter);

        alignas(16) float halfVals[4];
        alignas(16) float tVals[4];
        _mm_store_ps(halfVals, aabbHalf);
        _mm_store_ps(tVals, tVec);

        aabbHalfX = halfVals[0];
        aabbHalfY = halfVals[1];
        aabbHalfZ = halfVals[2];
        Tx = tVals[0];
        Ty = tVals[1];
        Tz = tVals[2];

        const __m128 axis0 = VxSIMDLoadVector3(box2.m_Axis[0]);
        const __m128 axis1 = VxSIMDLoadVector3(box2.m_Axis[1]);
        const __m128 axis2 = VxSIMDLoadVector3(box2.m_Axis[2]);
        const __m128 absAxis0 = VxSIMDAbs3(axis0);
        const __m128 absAxis1 = VxSIMDAbs3(axis1);
        const __m128 absAxis2 = VxSIMDAbs3(axis2);
        const __m128 ext2 = VxSIMDLoadVector3(box2.m_Extents);

        const __m128 row0 = _mm_setr_ps(box2.m_Axis[0].x, box2.m_Axis[1].x, box2.m_Axis[2].x, 0.0f);
        const __m128 row1 = _mm_setr_ps(box2.m_Axis[0].y, box2.m_Axis[1].y, box2.m_Axis[2].y, 0.0f);
        const __m128 row2 = _mm_setr_ps(box2.m_Axis[0].z, box2.m_Axis[1].z, box2.m_Axis[2].z, 0.0f);
        const __m128 absRow0 = VxSIMDAbs3(row0);
        const __m128 absRow1 = VxSIMDAbs3(row1);
        const __m128 absRow2 = VxSIMDAbs3(row2);

        if (XAbs(Tx) > aabbHalfX + VxSIMDDot3Scalar(absRow0, ext2))
            return FALSE;
        if (XAbs(Ty) > aabbHalfY + VxSIMDDot3Scalar(absRow1, ext2))
            return FALSE;
        if (XAbs(Tz) > aabbHalfZ + VxSIMDDot3Scalar(absRow2, ext2))
            return FALSE;

        if (XAbs(VxSIMDDot3Scalar(tVec, axis0)) > box2.m_Extents.x + VxSIMDDot3Scalar(absAxis0, aabbHalf))
            return FALSE;
        if (XAbs(VxSIMDDot3Scalar(tVec, axis1)) > box2.m_Extents.y + VxSIMDDot3Scalar(absAxis1, aabbHalf))
            return FALSE;
        if (XAbs(VxSIMDDot3Scalar(tVec, axis2)) > box2.m_Extents.z + VxSIMDDot3Scalar(absAxis2, aabbHalf))
            return FALSE;

        // OBB axis components (kept as scalars for cross-axis SAT tests)
        R00 = box2.m_Axis[0].x; R01 = box2.m_Axis[1].x; R02 = box2.m_Axis[2].x;
        R10 = box2.m_Axis[0].y; R11 = box2.m_Axis[1].y; R12 = box2.m_Axis[2].y;
        R20 = box2.m_Axis[0].z; R21 = box2.m_Axis[1].z; R22 = box2.m_Axis[2].z;

        absR00 = XAbs(R00); absR01 = XAbs(R01); absR02 = XAbs(R02);
        absR10 = XAbs(R10); absR11 = XAbs(R11); absR12 = XAbs(R12);
        absR20 = XAbs(R20); absR21 = XAbs(R21); absR22 = XAbs(R22);
    } else
#endif
    {
        // Get AABB center and half-extents
        aabbHalfX = (box1.Max.x - box1.Min.x) * 0.5f;
        aabbHalfY = (box1.Max.y - box1.Min.y) * 0.5f;
        aabbHalfZ = (box1.Max.z - box1.Min.z) * 0.5f;

        VxVector aabbCenter = (box1.Max + box1.Min) * 0.5f;

        // Vector from AABB center to OBB center
        Tx = box2.m_Center.x - aabbCenter.x;
        Ty = box2.m_Center.y - aabbCenter.y;
        Tz = box2.m_Center.z - aabbCenter.z;

        // OBB axis components
        R00 = box2.m_Axis[0].x; R01 = box2.m_Axis[1].x; R02 = box2.m_Axis[2].x;
        R10 = box2.m_Axis[0].y; R11 = box2.m_Axis[1].y; R12 = box2.m_Axis[2].y;
        R20 = box2.m_Axis[0].z; R21 = box2.m_Axis[1].z; R22 = box2.m_Axis[2].z;

        absR00 = XAbs(R00); absR01 = XAbs(R01); absR02 = XAbs(R02);
        absR10 = XAbs(R10); absR11 = XAbs(R11); absR12 = XAbs(R12);
        absR20 = XAbs(R20); absR21 = XAbs(R21); absR22 = XAbs(R22);

        // Test AABB X axis
        if (XAbs(Tx) > aabbHalfX + absR00 * box2.m_Extents.x + absR01 * box2.m_Extents.y + absR02 * box2.m_Extents.z)
            return FALSE;

        // Test AABB Y axis
        if (XAbs(Ty) > aabbHalfY + absR10 * box2.m_Extents.x + absR11 * box2.m_Extents.y + absR12 * box2.m_Extents.z)
            return FALSE;

        // Test AABB Z axis
        if (XAbs(Tz) > aabbHalfZ + absR20 * box2.m_Extents.x + absR21 * box2.m_Extents.y + absR22 * box2.m_Extents.z)
            return FALSE;

        // Test OBB axis 0
        if (XAbs(Tx * R00 + Ty * R10 + Tz * R20) > box2.m_Extents.x + absR00 * aabbHalfX + absR10 * aabbHalfY + absR20 * aabbHalfZ)
            return FALSE;

        // Test OBB axis 1
        if (XAbs(Tx * R01 + Ty * R11 + Tz * R21) > box2.m_Extents.y + absR01 * aabbHalfX + absR11 * aabbHalfY + absR21 * aabbHalfZ)
            return FALSE;

        // Test OBB axis 2
        if (XAbs(Tx * R02 + Ty * R12 + Tz * R22) > box2.m_Extents.z + absR02 * aabbHalfX + absR12 * aabbHalfY + absR22 * aabbHalfZ)
            return FALSE;
    }

    // Test cross product axes
    // AABB X axis x OBB axis 0
    if (XAbs(Tz * R10 - R20 * Ty) > absR20 * aabbHalfY + absR10 * aabbHalfZ + absR02 * box2.m_Extents.y + absR01 * box2.m_Extents.z)
        return FALSE;

    // AABB X axis x OBB axis 1
    if (XAbs(Tz * R11 - R21 * Ty) > absR21 * aabbHalfY + absR11 * aabbHalfZ + absR00 * box2.m_Extents.z + absR02 * box2.m_Extents.x)
        return FALSE;

    // AABB X axis x OBB axis 2
    if (XAbs(Tz * R12 - R22 * Ty) > absR22 * aabbHalfY + absR12 * aabbHalfZ + absR00 * box2.m_Extents.y + absR01 * box2.m_Extents.x)
        return FALSE;

    // AABB Y axis x OBB axis 0
    if (XAbs(R20 * Tx - Tz * R00) > absR20 * aabbHalfX + absR00 * aabbHalfZ + absR12 * box2.m_Extents.y + absR11 * box2.m_Extents.z)
        return FALSE;

    // AABB Y axis x OBB axis 1
    if (XAbs(R21 * Tx - Tz * R01) > absR10 * box2.m_Extents.z + absR12 * box2.m_Extents.x + absR21 * aabbHalfX + absR01 * aabbHalfZ)
        return FALSE;

    // AABB Y axis x OBB axis 2
    if (XAbs(R22 * Tx - Tz * R02) > absR10 * box2.m_Extents.y + absR11 * box2.m_Extents.x + absR22 * aabbHalfX + absR02 * aabbHalfZ)
        return FALSE;

    // AABB Z axis x OBB axis 0
    if (XAbs(Ty * R00 - R10 * Tx) > absR10 * aabbHalfX + absR00 * aabbHalfY + absR22 * box2.m_Extents.y + absR21 * box2.m_Extents.z)
        return FALSE;

    // AABB Z axis x OBB axis 1
    if (XAbs(Ty * R01 - R11 * Tx) > absR11 * aabbHalfX + absR01 * aabbHalfY + absR20 * box2.m_Extents.z + absR22 * box2.m_Extents.x)
        return FALSE;

    // AABB Z axis x OBB axis 2
    if (XAbs(Ty * R02 - R12 * Tx) > absR12 * aabbHalfX + absR02 * aabbHalfY + absR20 * box2.m_Extents.y + absR21 * box2.m_Extents.x)
        return FALSE;

    return TRUE;
#else
    // The original SAT assumes unit, mutually perpendicular OBB axes. Keep
    // its fifteen axes and strict separation test, with wide intermediates
    // so finite centers/half-sizes do not overflow before comparison.
    double half[3], delta[3], axis[3][3], absAxis[3][3];
    const double extent[3] = {box2.m_Extents.x, box2.m_Extents.y, box2.m_Extents.z};
    for (int j = 0; j < 3; ++j) for (int i = 0; i < 3; ++i) {
        axis[j][i] = box2.m_Axis[j][i];
        absAxis[j][i] = fabs(axis[j][i]);
    }
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 low = VxSIMDLoadVector3(box1.Min), high = VxSIMDLoadVector3(box1.Max);
        const __m128 center = VxSIMDLoadVector3(box2.m_Center);
        const __m128d lowXY = _mm_cvtps_pd(low), highXY = _mm_cvtps_pd(high);
        const __m128d halfXY = _mm_mul_pd(_mm_sub_pd(highXY, lowXY), _mm_set1_pd(0.5));
        const __m128d deltaXY = _mm_sub_pd(_mm_cvtps_pd(center), _mm_mul_pd(_mm_add_pd(highXY, lowXY), _mm_set1_pd(0.5)));
        const __m128d lowZ = _mm_cvtps_pd(_mm_movehl_ps(low, low)), highZ = _mm_cvtps_pd(_mm_movehl_ps(high, high));
        const __m128d halfZ = _mm_mul_sd(_mm_sub_sd(highZ, lowZ), _mm_set_sd(0.5));
        const __m128d deltaZ = _mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(center, center)), _mm_mul_sd(_mm_add_sd(highZ, lowZ), _mm_set_sd(0.5)));
        _mm_storeu_pd(half, halfXY); half[2] = _mm_cvtsd_f64(halfZ);
        _mm_storeu_pd(delta, deltaXY); delta[2] = _mm_cvtsd_f64(deltaZ);
        const __m128d sign = _mm_set1_pd(-0.0);
        __m128d supportXY = halfXY;
        for (int j = 0; j < 3; ++j)
            supportXY = _mm_add_pd(supportXY, _mm_mul_pd(_mm_setr_pd(absAxis[j][0], absAxis[j][1]), _mm_set1_pd(extent[j])));
        if (_mm_movemask_pd(_mm_cmpgt_pd(_mm_andnot_pd(sign, deltaXY), supportXY))) return FALSE;
        const __m128d zProducts = _mm_mul_pd(_mm_setr_pd(absAxis[0][2], absAxis[1][2]), _mm_setr_pd(extent[0], extent[1]));
        const __m128d supportZ = _mm_add_sd(_mm_add_sd(halfZ, _mm_add_sd(zProducts, _mm_unpackhi_pd(zProducts, zProducts))),
            _mm_mul_sd(_mm_set_sd(absAxis[2][2]), _mm_set_sd(extent[2])));
        if (_mm_movemask_pd(_mm_cmpgt_sd(_mm_andnot_pd(sign, deltaZ), supportZ)) & 1) return FALSE;
        for (int j = 0; j < 3; ++j) {
            const __m128d products = _mm_mul_pd(deltaXY, _mm_setr_pd(axis[j][0], axis[j][1]));
            const __m128d projection = _mm_add_sd(_mm_add_sd(products, _mm_unpackhi_pd(products, products)), _mm_mul_sd(deltaZ, _mm_set_sd(axis[j][2])));
            const __m128d supportProducts = _mm_mul_pd(halfXY, _mm_setr_pd(absAxis[j][0], absAxis[j][1]));
            const __m128d support = _mm_add_sd(_mm_add_sd(_mm_set_sd(extent[j]), _mm_add_sd(supportProducts, _mm_unpackhi_pd(supportProducts, supportProducts))),
                _mm_mul_sd(halfZ, _mm_set_sd(absAxis[j][2])));
            if (_mm_movemask_pd(_mm_cmpgt_sd(_mm_andnot_pd(sign, projection), support)) & 1) return FALSE;
        }
        for (int j = 0; j < 3; ++j) {
            const int k = (j + 1) % 3, l = (j + 2) % 3;
            // Test world X/Y cross OBB_j together, then world Z cross OBB_j.
            const __m128d projectionXY = _mm_sub_pd(
                _mm_mul_pd(_mm_setr_pd(delta[2], delta[0]), _mm_setr_pd(axis[j][1], axis[j][2])),
                _mm_mul_pd(_mm_setr_pd(delta[1], delta[2]), _mm_setr_pd(axis[j][2], axis[j][0])));
            const __m128d radiusXY = _mm_add_pd(
                _mm_add_pd(_mm_mul_pd(_mm_setr_pd(half[1], half[0]), _mm_set1_pd(absAxis[j][2])),
                    _mm_mul_pd(_mm_set1_pd(half[2]), _mm_setr_pd(absAxis[j][1], absAxis[j][0]))),
                _mm_add_pd(_mm_mul_pd(_mm_set1_pd(extent[k]), _mm_setr_pd(absAxis[l][0], absAxis[l][1])),
                    _mm_mul_pd(_mm_set1_pd(extent[l]), _mm_setr_pd(absAxis[k][0], absAxis[k][1]))));
            if (_mm_movemask_pd(_mm_cmpgt_pd(_mm_andnot_pd(sign, projectionXY), radiusXY))) return FALSE;
            const __m128d projectionZ = _mm_sub_sd(_mm_mul_sd(_mm_set_sd(delta[1]), _mm_set_sd(axis[j][0])),
                _mm_mul_sd(_mm_set_sd(delta[0]), _mm_set_sd(axis[j][1])));
            const __m128d radiusZParts = _mm_add_pd(
                _mm_mul_pd(_mm_setr_pd(half[0], half[1]), _mm_setr_pd(absAxis[j][1], absAxis[j][0])),
                _mm_mul_pd(_mm_setr_pd(extent[k], extent[l]), _mm_setr_pd(absAxis[l][2], absAxis[k][2])));
            const __m128d radiusZ = _mm_add_sd(radiusZParts, _mm_unpackhi_pd(radiusZParts, radiusZParts));
            if (_mm_movemask_pd(_mm_cmpgt_sd(_mm_andnot_pd(sign, projectionZ), radiusZ)) & 1) return FALSE;
        }
        return TRUE;
    }
#endif
    for (int i = 0; i < 3; ++i) {
        half[i] = (double(box1.Max[i]) - box1.Min[i]) * 0.5;
        delta[i] = double(box2.m_Center[i]) - (double(box1.Max[i]) + box1.Min[i]) * 0.5;
    }
    for (int i = 0; i < 3; ++i) {
        double support = half[i];
        for (int j = 0; j < 3; ++j) support += absAxis[j][i] * extent[j];
        if (fabs(delta[i]) > support) return FALSE;
    }
    for (int j = 0; j < 3; ++j) {
        double projection = 0, support = extent[j];
        for (int i = 0; i < 3; ++i) { projection += delta[i] * axis[j][i]; support += half[i] * absAxis[j][i]; }
        if (fabs(projection) > support) return FALSE;
    }
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
        const int u = (i + 1) % 3, v = (i + 2) % 3, k = (j + 1) % 3, l = (j + 2) % 3;
        const double projection = delta[v] * axis[j][u] - delta[u] * axis[j][v];
        const double support = half[u] * absAxis[j][v] + half[v] * absAxis[j][u] +
            extent[k] * absAxis[l][i] + extent[l] * absAxis[k][i];
        if (fabs(projection) > support) return FALSE;
    }
    return TRUE;
#endif
}

} // namespace

// OBB - OBB intersection using SAT (Separating Axis Theorem)
XBOOL VxIntersect::OBBOBB(const VxOBB &box1, const VxOBB &box2) {
    return GetVxIntersectBoxDispatchTable()->obbObb(box1, box2);
}

namespace {

template <bool kUseSIMD>
static XBOOL OBBOBBCore(const VxOBB &box1, const VxOBB &box2) {
#if VXMATH_ENABLE_X87_EMULATION
    return VxOBBOverlap(box1, box2);
#else
#if defined(VX_SIMD_SSE) && !defined(VX_SIMD_SSE2)
    float Tx = 0.0f;
    float Ty = 0.0f;
    float Tz = 0.0f;
    float R00 = 0.0f, R01 = 0.0f, R02 = 0.0f;
    float R10 = 0.0f, R11 = 0.0f, R12 = 0.0f;
    float R20 = 0.0f, R21 = 0.0f, R22 = 0.0f;
    float T0 = 0.0f, T1 = 0.0f, T2 = 0.0f;
    float absR00 = 0.0f, absR01 = 0.0f, absR02 = 0.0f;
    float absR10 = 0.0f, absR11 = 0.0f, absR12 = 0.0f;
    float absR20 = 0.0f, absR21 = 0.0f, absR22 = 0.0f;

#if defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        const __m128 centerDelta = _mm_sub_ps(VxSIMDLoadVector3(box2.m_Center), VxSIMDLoadVector3(box1.m_Center));
        const __m128 axisA0 = VxSIMDLoadVector3(box1.m_Axis[0]);
        const __m128 axisA1 = VxSIMDLoadVector3(box1.m_Axis[1]);
        const __m128 axisA2 = VxSIMDLoadVector3(box1.m_Axis[2]);
        const __m128 axisB0 = VxSIMDLoadVector3(box2.m_Axis[0]);
        const __m128 axisB1 = VxSIMDLoadVector3(box2.m_Axis[1]);
        const __m128 axisB2 = VxSIMDLoadVector3(box2.m_Axis[2]);
        const __m128 ext1 = VxSIMDLoadVector3(box1.m_Extents);
        const __m128 ext2 = VxSIMDLoadVector3(box2.m_Extents);

        alignas(16) float tComp[4];
        _mm_store_ps(tComp, centerDelta);
        Tx = tComp[0];
        Ty = tComp[1];
        Tz = tComp[2];

        R00 = VxSIMDDot3Scalar(axisA0, axisB0);
        R01 = VxSIMDDot3Scalar(axisA0, axisB1);
        R02 = VxSIMDDot3Scalar(axisA0, axisB2);
        R10 = VxSIMDDot3Scalar(axisA1, axisB0);
        R11 = VxSIMDDot3Scalar(axisA1, axisB1);
        R12 = VxSIMDDot3Scalar(axisA1, axisB2);
        R20 = VxSIMDDot3Scalar(axisA2, axisB0);
        R21 = VxSIMDDot3Scalar(axisA2, axisB1);
        R22 = VxSIMDDot3Scalar(axisA2, axisB2);

        T0 = VxSIMDDot3Scalar(centerDelta, axisA0);
        T1 = VxSIMDDot3Scalar(centerDelta, axisA1);
        T2 = VxSIMDDot3Scalar(centerDelta, axisA2);

        absR00 = XAbs(R00);
        absR01 = XAbs(R01);
        absR02 = XAbs(R02);
        absR10 = XAbs(R10);
        absR11 = XAbs(R11);
        absR12 = XAbs(R12);
        absR20 = XAbs(R20);
        absR21 = XAbs(R21);
        absR22 = XAbs(R22);

        const __m128 rowA0 = _mm_setr_ps(absR00, absR01, absR02, 0.0f);
        const __m128 rowA1 = _mm_setr_ps(absR10, absR11, absR12, 0.0f);
        const __m128 rowA2 = _mm_setr_ps(absR20, absR21, absR22, 0.0f);
        if (XAbs(T0) > box1.m_Extents.x + VxSIMDDot3Scalar(rowA0, ext2))
            return FALSE;
        if (XAbs(T1) > box1.m_Extents.y + VxSIMDDot3Scalar(rowA1, ext2))
            return FALSE;
        if (XAbs(T2) > box1.m_Extents.z + VxSIMDDot3Scalar(rowA2, ext2))
            return FALSE;

        const __m128 colB0 = _mm_setr_ps(absR00, absR10, absR20, 0.0f);
        const __m128 colB1 = _mm_setr_ps(absR01, absR11, absR21, 0.0f);
        const __m128 colB2 = _mm_setr_ps(absR02, absR12, absR22, 0.0f);
        if (XAbs(VxSIMDDot3Scalar(centerDelta, axisB0)) > box2.m_Extents.x + VxSIMDDot3Scalar(colB0, ext1))
            return FALSE;
        if (XAbs(VxSIMDDot3Scalar(centerDelta, axisB1)) > box2.m_Extents.y + VxSIMDDot3Scalar(colB1, ext1))
            return FALSE;
        if (XAbs(VxSIMDDot3Scalar(centerDelta, axisB2)) > box2.m_Extents.z + VxSIMDDot3Scalar(colB2, ext1))
            return FALSE;
    } else
#endif
    {
        // Translation vector between box centers
        Tx = box2.m_Center.x - box1.m_Center.x;
        Ty = box2.m_Center.y - box1.m_Center.y;
        Tz = box2.m_Center.z - box1.m_Center.z;

        // Rotation matrix from box1 to box2 coordinate system
        // R[i][j] = dot(box1.Axis[i], box2.Axis[j])
        R00 = box1.m_Axis[0].x * box2.m_Axis[0].x + box1.m_Axis[0].y * box2.m_Axis[0].y + box1.m_Axis[0].z * box2.m_Axis[0].z;
        R01 = box1.m_Axis[0].x * box2.m_Axis[1].x + box1.m_Axis[0].y * box2.m_Axis[1].y + box1.m_Axis[0].z * box2.m_Axis[1].z;
        R02 = box1.m_Axis[0].x * box2.m_Axis[2].x + box1.m_Axis[0].y * box2.m_Axis[2].y + box1.m_Axis[0].z * box2.m_Axis[2].z;

        // T in box1's coordinate frame for axis A0
        T0 = Tx * box1.m_Axis[0].x + Ty * box1.m_Axis[0].y + Tz * box1.m_Axis[0].z;
        absR00 = XAbs(R00);
        absR01 = XAbs(R01);
        absR02 = XAbs(R02);

        // Test axis A0
        if (XAbs(T0) > box1.m_Extents.x + absR00 * box2.m_Extents.x + absR01 * box2.m_Extents.y + absR02 * box2.m_Extents.z)
            return FALSE;

        R10 = box1.m_Axis[1].x * box2.m_Axis[0].x + box1.m_Axis[1].y * box2.m_Axis[0].y + box1.m_Axis[1].z * box2.m_Axis[0].z;
        R11 = box1.m_Axis[1].x * box2.m_Axis[1].x + box1.m_Axis[1].y * box2.m_Axis[1].y + box1.m_Axis[1].z * box2.m_Axis[1].z;
        R12 = box1.m_Axis[1].x * box2.m_Axis[2].x + box1.m_Axis[1].y * box2.m_Axis[2].y + box1.m_Axis[1].z * box2.m_Axis[2].z;

        // T in box1's coordinate frame for axis A1
        T1 = Tx * box1.m_Axis[1].x + Ty * box1.m_Axis[1].y + Tz * box1.m_Axis[1].z;
        absR10 = XAbs(R10);
        absR11 = XAbs(R11);
        absR12 = XAbs(R12);

        // Test axis A1
        if (XAbs(T1) > box1.m_Extents.y + absR10 * box2.m_Extents.x + absR11 * box2.m_Extents.y + absR12 * box2.m_Extents.z)
            return FALSE;

        R20 = box1.m_Axis[2].x * box2.m_Axis[0].x + box1.m_Axis[2].y * box2.m_Axis[0].y + box1.m_Axis[2].z * box2.m_Axis[0].z;
        R21 = box1.m_Axis[2].x * box2.m_Axis[1].x + box1.m_Axis[2].y * box2.m_Axis[1].y + box1.m_Axis[2].z * box2.m_Axis[1].z;
        R22 = box1.m_Axis[2].x * box2.m_Axis[2].x + box1.m_Axis[2].y * box2.m_Axis[2].y + box1.m_Axis[2].z * box2.m_Axis[2].z;

        // T in box1's coordinate frame for axis A2
        T2 = Tx * box1.m_Axis[2].x + Ty * box1.m_Axis[2].y + Tz * box1.m_Axis[2].z;
        absR20 = XAbs(R20);
        absR21 = XAbs(R21);
        absR22 = XAbs(R22);

        // Test axis A2
        if (XAbs(T2) > box1.m_Extents.z + absR20 * box2.m_Extents.x + absR21 * box2.m_Extents.y + absR22 * box2.m_Extents.z)
            return FALSE;

        // Test axis B0
        if (XAbs(Tx * box2.m_Axis[0].x + Ty * box2.m_Axis[0].y + Tz * box2.m_Axis[0].z) >
            box2.m_Extents.x + absR00 * box1.m_Extents.x + absR10 * box1.m_Extents.y + absR20 * box1.m_Extents.z)
            return FALSE;

        // Test axis B1
        if (XAbs(Tx * box2.m_Axis[1].x + Ty * box2.m_Axis[1].y + Tz * box2.m_Axis[1].z) >
            box2.m_Extents.y + absR01 * box1.m_Extents.x + absR11 * box1.m_Extents.y + absR21 * box1.m_Extents.z)
            return FALSE;

        // Test axis B2
        if (XAbs(Tx * box2.m_Axis[2].x + Ty * box2.m_Axis[2].y + Tz * box2.m_Axis[2].z) >
            box2.m_Extents.z + absR02 * box1.m_Extents.x + absR12 * box1.m_Extents.y + absR22 * box1.m_Extents.z)
            return FALSE;
    }

    // Test axis A0 x B0
    if (XAbs(T2 * R10 - R20 * T1) > absR20 * box1.m_Extents.y + absR10 * box1.m_Extents.z + absR02 * box2.m_Extents.y + absR01 * box2.m_Extents.z)
        return FALSE;

    // Test axis A0 x B1
    if (XAbs(T2 * R11 - R21 * T1) > absR21 * box1.m_Extents.y + absR11 * box1.m_Extents.z + absR02 * box2.m_Extents.x + absR00 * box2.m_Extents.z)
        return FALSE;

    // Test axis A0 x B2
    if (XAbs(T2 * R12 - R22 * T1) > absR22 * box1.m_Extents.y + absR12 * box1.m_Extents.z + absR01 * box2.m_Extents.x + absR00 * box2.m_Extents.y)
        return FALSE;

    // Test axis A1 x B0
    if (XAbs(R20 * T0 - T2 * R00) > absR20 * box1.m_Extents.x + absR00 * box1.m_Extents.z + absR12 * box2.m_Extents.y + absR11 * box2.m_Extents.z)
        return FALSE;

    // Test axis A1 x B1
    if (XAbs(R21 * T0 - T2 * R01) > absR21 * box1.m_Extents.x + absR01 * box1.m_Extents.z + absR12 * box2.m_Extents.x + absR10 * box2.m_Extents.z)
        return FALSE;

    // Test axis A1 x B2
    if (XAbs(R22 * T0 - T2 * R02) > absR22 * box1.m_Extents.x + absR02 * box1.m_Extents.z + absR11 * box2.m_Extents.x + absR10 * box2.m_Extents.y)
        return FALSE;

    // Test axis A2 x B0
    if (XAbs(T1 * R00 - R10 * T0) > absR10 * box1.m_Extents.x + absR00 * box1.m_Extents.y + absR22 * box2.m_Extents.y + absR21 * box2.m_Extents.z)
        return FALSE;

    // Test axis A2 x B1
    if (XAbs(T1 * R01 - R11 * T0) > absR11 * box1.m_Extents.x + absR01 * box1.m_Extents.y + absR22 * box2.m_Extents.x + absR20 * box2.m_Extents.z)
        return FALSE;

    // Test axis A2 x B2
    if (XAbs(T1 * R02 - R12 * T0) > absR12 * box1.m_Extents.x + absR02 * box1.m_Extents.y + absR21 * box2.m_Extents.x + absR20 * box2.m_Extents.y)
        return FALSE;

    // No separating axis found, boxes must intersect
    return TRUE;
#else
    // Retain the original fifteen SAT directions. Use the actual axes for
    // their supports: a float rotation basis is not exactly orthonormal, so
    // identities involving its rounded dot matrix can create false separation.
    const double extent[2][3] = {
        {box1.m_Extents.x, box1.m_Extents.y, box1.m_Extents.z},
        {box2.m_Extents.x, box2.m_Extents.y, box2.m_Extents.z}
    };
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 centerA = VxSIMDLoadVector3(box1.m_Center), centerB = VxSIMDLoadVector3(box2.m_Center);
        const __m128d deltaXY = _mm_sub_pd(_mm_cvtps_pd(centerB), _mm_cvtps_pd(centerA));
        const __m128d deltaZ = _mm_sub_sd(_mm_cvtps_pd(_mm_movehl_ps(centerB, centerB)), _mm_cvtps_pd(_mm_movehl_ps(centerA, centerA)));
        __m128d basisXY[2][3], basisZ[2][3];
        for (int j = 0; j < 3; ++j) {
            const __m128 a = VxSIMDLoadVector3(box1.m_Axis[j]), b = VxSIMDLoadVector3(box2.m_Axis[j]);
            basisXY[0][j] = _mm_cvtps_pd(a); basisZ[0][j] = _mm_cvtps_pd(_mm_movehl_ps(a, a));
            basisXY[1][j] = _mm_cvtps_pd(b); basisZ[1][j] = _mm_cvtps_pd(_mm_movehl_ps(b, b));
        }
        const __m128d sign = _mm_set1_pd(-0.0);
        for (int n = 0; n < 15; ++n) {
            __m128d axisXY, axisZ;
            if (n < 6) {
                axisXY = basisXY[n / 3][n % 3]; axisZ = basisZ[n / 3][n % 3];
            } else {
                const int i = (n - 6) / 3, j = (n - 6) % 3;
                const __m128d a = basisXY[0][i], az = basisZ[0][i], b = basisXY[1][j], bz = basisZ[1][j];
                axisXY = _mm_sub_pd(_mm_mul_pd(_mm_shuffle_pd(a, az, 1), _mm_shuffle_pd(bz, b, 0)),
                    _mm_mul_pd(_mm_shuffle_pd(az, a, 0), _mm_shuffle_pd(b, bz, 1)));
                axisZ = _mm_sub_sd(_mm_mul_sd(a, _mm_unpackhi_pd(b, b)), _mm_mul_sd(_mm_unpackhi_pd(a, a), b));
            }
            const __m128d products = _mm_mul_pd(deltaXY, axisXY);
            const __m128d projection = _mm_add_sd(_mm_add_sd(products, _mm_unpackhi_pd(products, products)), _mm_mul_sd(deltaZ, axisZ));
            __m128d radius[2] = {_mm_setzero_pd(), _mm_setzero_pd()};
            for (int box = 0; box < 2; ++box) for (int j = 0; j < 3; ++j) {
                const __m128d supportProducts = _mm_mul_pd(basisXY[box][j], axisXY);
                const __m128d supportDot = _mm_add_sd(_mm_add_sd(supportProducts, _mm_unpackhi_pd(supportProducts, supportProducts)),
                    _mm_mul_sd(basisZ[box][j], axisZ));
                radius[box] = _mm_add_sd(radius[box], _mm_mul_sd(_mm_andnot_pd(sign, supportDot), _mm_set_sd(extent[box][j])));
            }
            if (_mm_movemask_pd(_mm_cmpgt_sd(_mm_andnot_pd(sign, projection), _mm_add_sd(radius[0], radius[1]))) & 1) return FALSE;
        }
        return TRUE;
    }
#endif
    double delta[3], basis[2][3][3];
    for (int k = 0; k < 3; ++k) {
        delta[k] = double(box2.m_Center[k]) - box1.m_Center[k];
        for (int j = 0; j < 3; ++j) { basis[0][j][k] = box1.m_Axis[j][k]; basis[1][j][k] = box2.m_Axis[j][k]; }
    }
    for (int n = 0; n < 15; ++n) {
        double axis[3];
        if (n < 6) {
            for (int k = 0; k < 3; ++k) axis[k] = basis[n / 3][n % 3][k];
        } else {
            const int i = (n - 6) / 3, j = (n - 6) % 3;
            for (int k = 0; k < 3; ++k) {
                const int u = (k + 1) % 3, v = (k + 2) % 3;
                axis[k] = basis[0][i][u] * basis[1][j][v] - basis[0][i][v] * basis[1][j][u];
            }
        }
        const double projection = delta[0] * axis[0] + delta[1] * axis[1] + delta[2] * axis[2];
        double radius[2] = {};
        for (int box = 0; box < 2; ++box) for (int j = 0; j < 3; ++j) {
            const double support = basis[box][j][0] * axis[0] + basis[box][j][1] * axis[1] + basis[box][j][2] * axis[2];
            radius[box] += extent[box][j] * fabs(support);
        }
        if (fabs(projection) > radius[0] + radius[1]) return FALSE;
    }
    return TRUE;
#endif
#endif
}

} // namespace

// AABB - Face (triangle) intersection
XBOOL VxIntersect::AABBFace(const VxBbox &box, const VxVector &A0, const VxVector &A1, const VxVector &A2, const VxVector &N) {
    return GetVxIntersectBoxDispatchTable()->aabbFace(box, A0, A1, A2, N);
}

namespace {

template <bool kUseSIMD>
static XBOOL AABBFaceCore(const VxBbox &box, const VxVector &A0, const VxVector &A1, const VxVector &A2, const VxVector &N) {
    // Closed box boundaries, including Max, match the original outcodes.
    unsigned int code0 = 0, code1 = 0, code2 = 0;
#if defined(VX_SIMD_SSE)
    if constexpr (kUseSIMD) {
        if (PointInAABB_OutCode_SIMD(box, A0, code0))
            return TRUE;
        if (PointInAABB_OutCode_SIMD(box, A1, code1))
            return TRUE;
        if (PointInAABB_OutCode_SIMD(box, A2, code2))
            return TRUE;
    } else
#endif
    {
    if (PointInAABB_OutCode(box, A0, code0))
        return TRUE;
    if (PointInAABB_OutCode(box, A1, code1))
        return TRUE;
    if (PointInAABB_OutCode(box, A2, code2))
        return TRUE;
    }

    // Trivial reject: all vertices outside the same slab half-space.
    if ((code0 & code1 & code2) != 0)
        return FALSE;

#if defined(VX_SIMD_SSE) && !defined(VX_SIMD_SSE2)
    // Keep the SSE1 path's original edge/diagonal construction.
    // Test triangle edges against box.
    VxRay edge;
    edge.m_Origin = A0;
    edge.m_Direction = A1 - A0;
    if (VxIntersect::SegmentBox(edge, box))
        return TRUE;

    edge.m_Origin = A1;
    edge.m_Direction = A2 - A1;
    if (VxIntersect::SegmentBox(edge, box))
        return TRUE;

    edge.m_Origin = A0;
    edge.m_Direction = A2 - A0;
    if (VxIntersect::SegmentBox(edge, box))
        return TRUE;

    // Build box corners in the same order as the original.
    const VxVector corners[8] = {
        VxVector(box.Min.x, box.Min.y, box.Min.z), // 0
        VxVector(box.Min.x, box.Min.y, box.Max.z), // 1
        VxVector(box.Min.x, box.Max.y, box.Min.z), // 2
        VxVector(box.Min.x, box.Max.y, box.Max.z), // 3
        VxVector(box.Max.x, box.Min.y, box.Min.z), // 4
        VxVector(box.Max.x, box.Min.y, box.Max.z), // 5
        VxVector(box.Max.x, box.Max.y, box.Min.z), // 6
        VxVector(box.Max.x, box.Max.y, box.Max.z)  // 7
    };

    // The original chooses the diagonal with maximum |dot(diagonal, N)|.
    int bestA = 0;
    int bestB = 7;
#if defined(VX_SIMD_SSE)
    float bestScore = kUseSIMD
                      ? VxSIMDAbsDotDiff3(corners[bestA], corners[bestB], N)
                      : fabsf(DotProduct(corners[bestA] - corners[bestB], N));
#else
    float bestScore = fabsf(DotProduct(corners[bestA] - corners[bestB], N));
#endif

    {
        const int a = 1, b = 6;
#if defined(VX_SIMD_SSE)
        const float s = kUseSIMD
                        ? VxSIMDAbsDotDiff3(corners[a], corners[b], N)
                        : fabsf(DotProduct(corners[a] - corners[b], N));
#else
        const float s = fabsf(DotProduct(corners[a] - corners[b], N));
#endif
        if (s > bestScore) {
            bestScore = s;
            bestA = a;
            bestB = b;
        }
    }
    {
        const int a = 2, b = 5;
#if defined(VX_SIMD_SSE)
        const float s = kUseSIMD
                        ? VxSIMDAbsDotDiff3(corners[a], corners[b], N)
                        : fabsf(DotProduct(corners[a] - corners[b], N));
#else
        const float s = fabsf(DotProduct(corners[a] - corners[b], N));
#endif
        if (s > bestScore) {
            bestScore = s;
            bestA = a;
            bestB = b;
        }
    }
    {
        const int a = 3, b = 4;
#if defined(VX_SIMD_SSE)
        const float s = kUseSIMD
                        ? VxSIMDAbsDotDiff3(corners[a], corners[b], N)
                        : fabsf(DotProduct(corners[a] - corners[b], N));
#else
        const float s = fabsf(DotProduct(corners[a] - corners[b], N));
#endif
        if (s > bestScore) {
            bestScore = s;
            bestA = a;
            bestB = b;
        }
    }

    // Test the chosen diagonal against the triangle.
    VxRay diag;
    diag.m_Origin = corners[bestA];
    diag.m_Direction = corners[bestB] - corners[bestA];
    VxVector hit;
    hit.z = 0.0f;
    float dist = bestScore;
    return VxIntersect::SegmentFace(diag, A0, A1, A2, N, hit, dist) ? TRUE : FALSE;
#else
    // The outcodes tested the three box axes. Finish the triangle/box SAT
    // with its normal and nine edge/box-axis crosses. Unlike the diagonal
    // construction this also handles a coplanar flat box or a point box.
    // Form differences and supports in double to avoid float overflow and
    // dependence on an absolute SegmentPlane parallel threshold.
    const VxVector *points[3] = {&A0, &A1, &A2};
#if defined(VX_SIMD_SSE2)
    if constexpr (kUseSIMD) {
        const __m128 minV = VxSIMDLoadVector3(box.Min), maxV = VxSIMDLoadVector3(box.Max);
        const __m128d minXY = _mm_cvtps_pd(minV), maxXY = _mm_cvtps_pd(maxV);
        const __m128d minZ = _mm_cvtps_pd(_mm_movehl_ps(minV, minV)), maxZ = _mm_cvtps_pd(_mm_movehl_ps(maxV, maxV));
        const __m128d halfXY = _mm_mul_pd(_mm_sub_pd(maxXY, minXY), _mm_set1_pd(0.5));
        const __m128d halfZ = _mm_mul_sd(_mm_sub_sd(maxZ, minZ), _mm_set_sd(0.5));
        const __m128d centerXY = _mm_mul_pd(_mm_add_pd(maxXY, minXY), _mm_set1_pd(0.5));
        const __m128d centerZ = _mm_mul_sd(_mm_add_sd(maxZ, minZ), _mm_set_sd(0.5));
        __m128d worldXY[3], worldZ[3], vertexXY[3], vertexZ[3];
        for (int j = 0; j < 3; ++j) {
            const __m128 p = VxSIMDLoadVector3(*points[j]);
            worldXY[j] = _mm_cvtps_pd(p); worldZ[j] = _mm_cvtps_pd(_mm_movehl_ps(p, p));
            vertexXY[j] = _mm_sub_pd(worldXY[j], centerXY); vertexZ[j] = _mm_sub_sd(worldZ[j], centerZ);
        }
        const __m128 normal = VxSIMDLoadVector3(N);
        const __m128d sign = _mm_set1_pd(-0.0);
        for (int n = 0; n < 10; ++n) {
            __m128d axisXY, axisZ;
            if (n == 0) {
                axisXY = _mm_cvtps_pd(normal); axisZ = _mm_cvtps_pd(_mm_movehl_ps(normal, normal));
            } else {
                const int j = (n - 1) / 3, k = (n - 1) % 3;
                const __m128d edgeXY = _mm_sub_pd(worldXY[(j + 1) % 3], worldXY[j]);
                const __m128d edgeZ = _mm_sub_sd(worldZ[(j + 1) % 3], worldZ[j]);
                if (k == 0) {
                    axisXY = _mm_unpacklo_pd(_mm_setzero_pd(), edgeZ);
                    axisZ = _mm_sub_sd(_mm_setzero_pd(), _mm_unpackhi_pd(edgeXY, edgeXY));
                } else if (k == 1) {
                    axisXY = _mm_sub_sd(_mm_setzero_pd(), edgeZ); axisZ = edgeXY;
                } else {
                    axisXY = _mm_xor_pd(_mm_shuffle_pd(edgeXY, edgeXY, 1), _mm_set_pd(-0.0, 0.0)); axisZ = _mm_setzero_pd();
                }
            }
            __m128d low = _mm_setzero_pd(), high = _mm_setzero_pd();
            for (int j = 0; j < 3; ++j) {
                const __m128d products = _mm_mul_pd(vertexXY[j], axisXY);
                const __m128d projection = _mm_add_sd(_mm_add_sd(products, _mm_unpackhi_pd(products, products)), _mm_mul_sd(vertexZ[j], axisZ));
                low = j == 0 ? projection : _mm_min_sd(low, projection);
                high = j == 0 ? projection : _mm_max_sd(high, projection);
            }
            const __m128d supportXY = _mm_mul_pd(halfXY, _mm_andnot_pd(sign, axisXY));
            const __m128d radius = _mm_add_sd(_mm_add_sd(supportXY, _mm_unpackhi_pd(supportXY, supportXY)), _mm_mul_sd(halfZ, _mm_andnot_pd(sign, axisZ)));
            const __m128d separated = _mm_or_pd(_mm_cmpgt_sd(low, radius), _mm_cmplt_sd(high, _mm_sub_sd(_mm_setzero_pd(), radius)));
            if (_mm_movemask_pd(separated) & 1) return FALSE;
        }
        return TRUE;
    }
#endif
    double half[3], vertex[3][3], edge[3][3];
    for (int k = 0; k < 3; ++k) {
        const double center = (double(box.Max[k]) + box.Min[k]) * 0.5;
        half[k] = (double(box.Max[k]) - box.Min[k]) * 0.5;
        for (int j = 0; j < 3; ++j) {
            vertex[j][k] = double((*points[j])[k]) - center;
            edge[j][k] = double((*points[(j + 1) % 3])[k]) - (*points[j])[k];
        }
    }
    for (int n = 0; n < 10; ++n) {
        double axis[3] = {};
        if (n == 0) {
            for (int k = 0; k < 3; ++k) axis[k] = N[k];
        } else {
            const int j = (n - 1) / 3, k = (n - 1) % 3, u = (k + 1) % 3, v = (k + 2) % 3;
            axis[u] = edge[j][v]; axis[v] = -edge[j][u];
        }
        double low = 0.0, high = 0.0;
        for (int j = 0; j < 3; ++j) {
            const double projection = vertex[j][0] * axis[0] + vertex[j][1] * axis[1] + vertex[j][2] * axis[2];
            if (j == 0 || projection < low) low = projection;
            if (j == 0 || projection > high) high = projection;
        }
        const double radius = half[0] * fabs(axis[0]) + half[1] * fabs(axis[1]) + half[2] * fabs(axis[2]);
        if (low > radius || high < -radius) return FALSE;
    }
    return TRUE;
#endif
}

} // namespace



