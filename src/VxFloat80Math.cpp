#include "VxMatrix.h"
#include "VxFPUControlWord.h"
#include "VxSIMD.h"

#include <libx87/x87.h>

#if !defined(VX_SIMD_SSE)
static float VxFloat32Add(float first, float second) {
    return x87_add_float(first, second);
}
static float VxFloat32Multiply(float first, float second) {
    return x87_multiply_float(first, second);
}
#endif

// These entry points return only values. Decode the caller's control word once
// and use the stateless software operations throughout the expression.
static x87_float80_t VxExtendedProduct(x87_ctx_t context, float first, float second) {
#if defined(VX_SIMD_X86) && defined(VX_SIMD_SSE2) && !defined(VX_SIMD_USE_SIMDE)
    // Two normal binary32 values have an exact binary64 product (at most
    // 48 bits). Keep denormals, exceptions and 24-bit rounding in libx87.
    if (context.prec != X87_PREC_24) {
        uint32_t a, b;
        memcpy(&a, &first, sizeof(a));
        memcpy(&b, &second, sizeof(b));
        if (((a >> 23) & 255u) - 1u < 254u && ((b >> 23) & 255u) - 1u < 254u)
            return x87_from_f64(double(first) * double(second));
    }
#endif
    return x87_mul(context, x87_from_f32(first), x87_from_f32(second));
}

static x87_float80_t VxExtendedLength(x87_ctx_t math, const VxVector &axis) {
    const x87_float80_t x = VxExtendedProduct(math, axis.x, axis.x);
    const x87_float80_t y = VxExtendedProduct(math, axis.y, axis.y);
    const x87_float80_t z = VxExtendedProduct(math, axis.z, axis.z);
    return x87_sqrt(math, x87_round_f32(math, x87_add(math, x87_add(math, x, y), z)));
}
float Magnitude(const VxVector &axis) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    return x87_to_f32(math, VxExtendedLength(math, axis));
}
const VxVector Normalize(const VxVector &input) {
    VxVector axis = input;
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    const x87_float80_t length = VxExtendedLength(math, axis);
    const float inverse = x87_to_f32(math, x87_div(math, x87_from_f32(1.0f), length));
    axis.Set(x87_to_f32(math, VxExtendedProduct(math, axis.x, inverse)),
             x87_to_f32(math, VxExtendedProduct(math, axis.y, inverse)),
             x87_to_f32(math, VxExtendedProduct(math, axis.z, inverse)));
    return axis;
}
void Vx3DMultiplyMatrix(VxMatrix &result, const VxMatrix &a, const VxMatrix &b) {
    if (&result == &a || &result == &b) {
        VxMatrix out;
        const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
        // The original alias branch uses x87 and a different summation order.
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 3; ++c) {
                const x87_float80_t x = VxExtendedProduct(math, a[0][c], b[r][0]);
                const x87_float80_t y = VxExtendedProduct(math, a[1][c], b[r][1]);
                const x87_float80_t z = VxExtendedProduct(math, a[2][c], b[r][2]);
                x87_float80_t sum;
                if (r == 0 && c == 0)
                    sum = x87_add(math, x87_add(math, z, x), y);
                else if ((r == 0 && c != 0) || (r != 0 && c == 0))
                    sum = x87_add(math, x87_add(math, y, z), x);
                else
                    sum = x87_add(math, x87_add(math, x, z), y);
                if (r == 3)
                    sum = x87_add(math, sum, x87_from_f32(a[3][c]));
                out[r][c] = x87_to_f32(math, sum);
            }
        out[0][3] = out[1][3] = out[2][3] = 0;
        out[3][3] = 1;
        result = out;
    } else {
        // The original evaluates the fourth column too and replaces only [3][3].
#if defined(VX_SIMD_SSE)
        const __m128 a0 = _mm_loadu_ps(a[0]), a1 = _mm_loadu_ps(a[1]);
        const __m128 a2 = _mm_loadu_ps(a[2]), a3 = _mm_loadu_ps(a[3]);
        __m128 rows[4];
        for (int r = 0; r < 4; ++r) {
            const __m128 x = _mm_mul_ps(a0, _mm_set1_ps(b[r][0]));
            const __m128 y = _mm_mul_ps(a1, _mm_set1_ps(b[r][1]));
            const __m128 z = _mm_mul_ps(a2, _mm_set1_ps(b[r][2]));
            const __m128 xy = _mm_add_ps(x, y);
            rows[r] = r == 3 ? _mm_add_ps(_mm_add_ps(z, a3), xy) : _mm_add_ps(xy, z);
        }
        // [3][3] is set in the register: a row stored whole, patched and read back whole at once stalls the processor.
        rows[3] = _mm_shuffle_ps(rows[3], _mm_unpackhi_ps(rows[3], _mm_set1_ps(1.0f)), _MM_SHUFFLE(1, 0, 1, 0));
        for (int r = 0; r < 4; ++r)
            _mm_storeu_ps(&result[r].x, rows[r]);
#else
        VxMatrix out;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) {
                // The operand order selects the NaN that the original returns.
                const float x = VxFloat32Multiply(b[r][0], a[0][c]);
                const float y = VxFloat32Multiply(b[r][1], a[1][c]);
                const float z = VxFloat32Multiply(b[r][2], a[2][c]);
                const float xy = r == 2 ? VxFloat32Add(y, x) : VxFloat32Add(x, y);
                out[r][c] = r == 3 ? VxFloat32Add(VxFloat32Add(z, a[3][c]), xy) : VxFloat32Add(xy, z);
            }
        out[3][3] = 1;
        result = out;
#endif
    }
}

void Vx3DRotateVector(VxVector *out, const VxMatrix &m, const VxVector *in) {
#if defined(VX_SIMD_SSE)
    const __m128 x = _mm_mul_ps(_mm_loadu_ps(m[0]), _mm_set1_ps(in->x));
    const __m128 y = _mm_mul_ps(_mm_loadu_ps(m[1]), _mm_set1_ps(in->y));
    const __m128 z = _mm_mul_ps(_mm_loadu_ps(m[2]), _mm_set1_ps(in->z));
    float values[4];
    _mm_storeu_ps(values, _mm_add_ps(_mm_add_ps(x, y), z));
    out->Set(values[0], values[1], values[2]);
#else
    VxVector result;
    for (int c = 0; c < 3; ++c) {
        const float x = VxFloat32Multiply(m[0][c], in->x);
        const float y = VxFloat32Multiply(m[1][c], in->y);
        const float z = VxFloat32Multiply(m[2][c], in->z);
        result[c] = VxFloat32Add(VxFloat32Add(x, y), z);
    }
    *out = result;
#endif
}
void Vx3DMultiplyMatrixVector(VxVector *out, const VxMatrix &m, const VxVector *in) {
#if defined(VX_SIMD_SSE)
    const __m128 x = _mm_mul_ps(_mm_loadu_ps(m[0]), _mm_set1_ps(in->x));
    const __m128 y = _mm_mul_ps(_mm_loadu_ps(m[1]), _mm_set1_ps(in->y));
    const __m128 z = _mm_mul_ps(_mm_loadu_ps(m[2]), _mm_set1_ps(in->z));
    float values[4];
    _mm_storeu_ps(values, _mm_add_ps(_mm_add_ps(_mm_add_ps(x, y), z), _mm_loadu_ps(m[3])));
    out->Set(values[0], values[1], values[2]);
#else
    VxVector result;
    for (int c = 0; c < 3; ++c) {
        const float x = VxFloat32Multiply(m[0][c], in->x);
        const float y = VxFloat32Multiply(m[1][c], in->y);
        const float z = VxFloat32Multiply(m[2][c], in->z);
        result[c] = VxFloat32Add(VxFloat32Add(VxFloat32Add(x, y), z), m[3][c]);
    }
    *out = result;
#endif
}

void Vx3DInverseMatrix(VxMatrix &result, const VxMatrix &source) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    const VxMatrix m = source;
    const x87_float80_t zero = x87_from_f32(0.0f);
    const x87_float80_t firstPair = VxExtendedProduct(math, m[1][1], m[2][2]);
    const x87_float80_t lastPair = VxExtendedProduct(math, m[1][2], m[2][1]);
    const float firstSaved = x87_to_f32(math, firstPair), lastSaved = x87_to_f32(math, lastPair);
    const x87_float80_t terms[] = {
        x87_round_f32(math, x87_mul(math, firstPair, x87_from_f32(m[0][0]))),
        x87_mul(math, VxExtendedProduct(math, m[1][2], m[2][0]), x87_from_f32(m[0][1])),
        x87_mul(math, VxExtendedProduct(math, m[0][2], m[1][0]), x87_from_f32(m[2][1])),
        x87_neg(x87_mul(math, VxExtendedProduct(math, m[0][2], m[2][0]), x87_from_f32(m[1][1]))),
        x87_neg(x87_mul(math, VxExtendedProduct(math, m[1][0], m[2][2]), x87_from_f32(m[0][1]))),
        x87_neg(x87_mul(math, lastPair, x87_from_f32(m[0][0])))};
    x87_float80_t positive = zero, negative = zero;
    for (int i = 0; i < 6; ++i) {
        if (x87_compare(terms[i], zero) < 0)
            negative = x87_add(math, negative, terms[i]);
        else
            positive = x87_add(math, positive, terms[i]);
    }
    const x87_float80_t determinant = x87_add(math, positive, negative);
    if (!x87_compare(determinant, zero))
        return;
    const float savedDeterminant = x87_to_f32(math, determinant);
    const x87_float80_t ratio =
        x87_div(math, x87_from_f32(savedDeterminant), x87_sub(math, positive, negative));
    const x87_float80_t absolute = x87_abs(ratio);
    if (x87_compare(absolute, x87_from_f64(1.0e-15)) < 0)
        return;
    const x87_float80_t reciprocal =
        x87_div(math, x87_from_f32(1.0f), x87_from_f32(savedDeterminant));
    VxMatrix out;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            const int i = (c + 1) % 3, j = (c + 2) % 3;
            const int k = (r + 1) % 3, l = (r + 2) % 3;
            x87_float80_t cofactor;
            if (r == 0 && c == 0) {
                cofactor = x87_sub(math, x87_from_f32(firstSaved), x87_from_f32(lastSaved));
            } else {
                const x87_float80_t first = VxExtendedProduct(math, m[i][k], m[j][l]);
                const x87_float80_t second = VxExtendedProduct(math, m[i][l], m[j][k]);
                // Preserve the original subtraction followed by negation,
                // including signed zero and directed rounding.
                cofactor = (r + c) & 1 ? x87_neg(x87_sub(math, second, first)) : x87_sub(math, first, second);
            }
            out[r][c] = x87_to_f32(math, x87_mul(math, cofactor, reciprocal));
        }
    for (int c = 0; c < 3; ++c) {
        const x87_float80_t x = VxExtendedProduct(math, m[3][0], out[0][c]);
        const x87_float80_t y = VxExtendedProduct(math, m[3][1], out[1][c]);
        const x87_float80_t z = VxExtendedProduct(math, m[3][2], out[2][c]);
        const x87_float80_t translation =
            c == 2 ? x87_add(math, x87_add(math, z, y), x) : x87_add(math, x87_add(math, y, x), z);
        out[3][c] = x87_to_f32(math, x87_neg(translation));
    }
    out[0][3] = out[1][3] = out[2][3] = 0;
    out[3][3] = 1;
    result = out;
}
