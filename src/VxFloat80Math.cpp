#include "VxMatrix.h"
#include "VxFPUControlWord.h"
#include "VxSIMD.h"

#include <libx87/cert.h>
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
// The stored square of the length, from binary64 with a bound on its distance from the x87's sum. False when not certain.
static bool VxSquareLengthCertified(const VxVector &axis, float &square) {
    const double sum = double(axis.x) * axis.x + double(axis.y) * axis.y + double(axis.z) * axis.z;
    return x87_cert_to_float(sum, 4 * X87_CERT_U53_GUARD * sum, &square);
}

static float VxVectorLength(const VxVector &axis, bool storeRoot) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    float square;
    if (math.fast_64rn && VxSquareLengthCertified(axis, square))
        return sqrtf(square);
    const x87_float80_t root = VxExtendedLength(math, axis);
    return x87_to_f32(math, storeRoot ? x87_round_f64(math, root) : root);
}

float Magnitude(const VxVector &axis) {
    return VxVectorLength(axis, false);
}

float Vx3DVectorLength(const VxVector &axis) {
    return VxVectorLength(axis, true);
}

static VxVector VxScaleVector(x87_ctx_t math, const VxVector &v, float scale) {
    if (math.fast_64rn && x87_cert_round_nearest() && x87_cert_input_safe_f32(scale) &&
        x87_cert_input_safe_f32(v.x) && x87_cert_input_safe_f32(v.y) && x87_cert_input_safe_f32(v.z))
        return VxVector(v.x * scale, v.y * scale, v.z * scale);
    return VxVector(x87_to_f32(math, VxExtendedProduct(math, v.x, scale)),
                    x87_to_f32(math, VxExtendedProduct(math, v.y, scale)),
                    x87_to_f32(math, VxExtendedProduct(math, v.z, scale)));
}

static VxVector VxUnitVector(x87_ctx_t math, const VxVector &axis, bool storeRoot) {
    float square, scale;
    if (math.fast_64rn && VxSquareLengthCertified(axis, square) && square > 0) {
        const double quotient = 1.0 / sqrt(double(square));
        if (x87_cert_to_float(quotient, 4 * X87_CERT_U53_GUARD * quotient, &scale))
            return VxScaleVector(math, axis, scale);
    }
    const x87_float80_t root = VxExtendedLength(math, axis);
    const x87_float80_t length = storeRoot ? x87_round_f64(math, root) : root;
    const float inverse = x87_to_f32(math, x87_div(math, x87_from_f32(1.0f), length));
    return VxScaleVector(math, axis, inverse);
}

const VxVector Normalize(const VxVector &input) {
    return VxUnitVector(x87_ctx_from_cw(VxGetFPUControlWord()), input, false);
}

VxVector Vx3DNormalizeVector(const VxVector &v, float scale) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    return VxScaleVector(math, VxUnitVector(math, v, true), scale);
}

static float VxProductDifference(x87_ctx_t math, float a, float b, float c, float d) {
    if (math.fast_64rn) {
        // Each binary32 product is exact in binary64. Only the subtraction can round.
        const double difference = double(a) * b - double(c) * d;
        float result;
        if (x87_cert_to_float(difference, 2 * X87_CERT_U53_GUARD * fabs(difference), &result))
            return result;
    }
    return x87_to_f32(math, x87_sub(math, VxExtendedProduct(math, a, b), VxExtendedProduct(math, c, d)));
}

VxVector Vx3DCrossProduct(const VxVector &a, const VxVector &b) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    return VxVector(VxProductDifference(math, a.y, b.z, a.z, b.y),
                    VxProductDifference(math, a.z, b.x, a.x, b.z),
                    VxProductDifference(math, a.x, b.y, a.y, b.x));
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
    VxSIMDStoreFloat3(&out->x, _mm_add_ps(_mm_add_ps(x, y), z));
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
    VxSIMDStoreFloat3(&out->x, _mm_add_ps(_mm_add_ps(_mm_add_ps(x, y), z), _mm_loadu_ps(m[3])));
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

// Both take exact values, such as the binary64 product of two binary32 ones.
static x87_cert_dd_t VxCertifiedSum(double first, double second) {
    const x87_cert_pair_t sum = x87_cert_two_sum(first, second);
    return x87_cert_dd_make(sum.hi, sum.lo, x87_cert_rounding(sum.hi, sum.lo, 0.0));
}
static x87_cert_dd_t VxCertifiedDifference(double first, double second) {
    return VxCertifiedSum(first, -second);
}

// Vx3DInverseMatrix at 64 bits and to nearest, in binary64 pairs with a bound on their distance from the x87's values.
// False when a stored value is not certain; the result is then as it was, as it is for a singular matrix.
static bool VxInverseCertified(VxMatrix &result, const VxMatrix &m) {
    bool certain = true;
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 3; ++c)
            certain &= x87_cert_input_safe_f32(m[r][c]);
    const auto store = [&certain](const x87_cert_dd_t &value) {
        float stored = 0.0f;
        certain &= x87_cert_dd_to_float(value, &stored);
        return stored;
    };
    const auto product = [](float first, float second) { return double(first) * second; };

    const double firstPair = product(m[1][1], m[2][2]), lastPair = product(m[1][2], m[2][1]);
    const float firstSaved = store(x87_cert_dd_exact(firstPair)), lastSaved = store(x87_cert_dd_exact(lastPair));
    const x87_cert_dd_t terms[] = {
        x87_cert_dd_exact(store(x87_cert_dd_mul_f64(firstPair, m[0][0]))),
        x87_cert_dd_mul_f64(product(m[1][2], m[2][0]), m[0][1]),
        x87_cert_dd_mul_f64(product(m[0][2], m[1][0]), m[2][1]),
        x87_cert_dd_neg(x87_cert_dd_mul_f64(product(m[0][2], m[2][0]), m[1][1])),
        x87_cert_dd_neg(x87_cert_dd_mul_f64(product(m[1][0], m[2][2]), m[0][1])),
        x87_cert_dd_neg(x87_cert_dd_mul_f64(lastPair, m[0][0]))};
    x87_cert_dd_t positive = x87_cert_dd_exact(0.0), negative = positive;
    for (const x87_cert_dd_t &term : terms) {
        x87_cert_dd_t &sum = term.hi < 0.0 ? negative : positive;
        sum = x87_cert_dd_add(sum, term);
    }
    const x87_cert_dd_t determinant = x87_cert_dd_add(positive, negative);
    if (certain && determinant.hi == 0.0 && determinant.lo == 0.0 && determinant.err == 0.0)
        return true;
    const float savedDeterminant = store(determinant);
    // The x87 calls a matrix singular below 1e-15; the ones near it are left to the extended arithmetic.
    if (!certain || !(fabs(savedDeterminant) > 1.0e-14 * (positive.hi - negative.hi)))
        return false;
    const x87_cert_dd_t reciprocal = x87_cert_dd_recip_f64(savedDeterminant);

    VxMatrix out;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            const int i = (c + 1) % 3, j = (c + 2) % 3;
            const int k = (r + 1) % 3, l = (r + 2) % 3;
            const double first = r + c ? product(m[i][k], m[j][l]) : firstSaved;
            const double second = r + c ? product(m[i][l], m[j][k]) : lastSaved;
            // The original negates the odd ones after the subtraction, which gives a zero its sign.
            out[r][c] = (r + c) & 1
                ? store(x87_cert_dd_neg(x87_cert_dd_mul(VxCertifiedDifference(second, first), reciprocal)))
                : store(x87_cert_dd_mul(VxCertifiedDifference(first, second), reciprocal));
        }
    for (int c = 0; c < 3; ++c) {
        const double x = product(m[3][0], out[0][c]);
        const double y = product(m[3][1], out[1][c]);
        const double z = product(m[3][2], out[2][c]);
        out[3][c] = store(x87_cert_dd_neg(c == 2 ? x87_cert_dd_add_f64(VxCertifiedSum(z, y), x)
                                                 : x87_cert_dd_add_f64(VxCertifiedSum(y, x), z)));
    }
    if (!certain)
        return false;
    out[0][3] = out[1][3] = out[2][3] = 0;
    out[3][3] = 1;
    result = out;
    return true;
}

void Vx3DInverseMatrix(VxMatrix &result, const VxMatrix &source) {
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    if (math.fast_64rn && VxInverseCertified(result, source))
        return;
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

// 0x2429B280. The sines and cosines are stored to float, except the cosine of eaz, which stays in its register until
// its products are stored. An angle of at most 1e-8 (a double) counts as zero.
void Vx3DMatrixFromEulerAngles(VxMatrix &Mat, float eax, float eay, float eaz)
{
    float *const m = &Mat[0][0];
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    const x87_float80_t eps = x87_from_f64(9.99999993922529e-09);   // the qword at 0x242a0238
    float cx = x87_to_f32(math, x87_cos(math, x87_from_f32(eax)));
    float cy = x87_to_f32(math, x87_cos(math, x87_from_f32(eay)));
    x87_float80_t cz = x87_cos(math, x87_from_f32(eaz));
    float sx = x87_to_f32(math, x87_sin(math, x87_from_f32(eax)));
    float sy = x87_to_f32(math, x87_sin(math, x87_from_f32(eay)));
    float sz = x87_to_f32(math, x87_sin(math, x87_from_f32(eaz)));
    auto small = [&](float a) {
        const x87_rel_t r = x87_compare(x87_abs(x87_from_f32(a)), eps);
        return r == X87_LESS || r == X87_EQUAL;   // test ah,0x41; jp
    };
    if (small(eax)) { cx = 1.0f; sx = 0.0f; }
    if (small(eay)) { cy = 1.0f; sy = 0.0f; }
    if (small(eaz)) { cz = x87_from_f32(1.0f); sz = 0.0f; }
    const float t24 = x87_to_f32(math, x87_mul(math, x87_from_f32(cx), cz));
    const float t28 = x87_to_f32(math, x87_mul(math, x87_from_f32(sz), x87_from_f32(cx)));
    const float t14 = x87_to_f32(math, x87_mul(math, x87_from_f32(sx), cz));
    const float t20 = x87_to_f32(math, x87_mul(math, x87_from_f32(sz), x87_from_f32(sx)));
    m[0] = x87_to_f32(math, x87_mul(math, cz, x87_from_f32(cy)));
    m[4] = x87_to_f32(math, x87_sub(math, x87_mul(math, x87_from_f32(t14), x87_from_f32(sy)), x87_from_f32(t28)));
    m[8] = x87_to_f32(math, x87_add(math, x87_mul(math, x87_from_f32(t24), x87_from_f32(sy)), x87_from_f32(t20)));
    m[1] = x87_to_f32(math, x87_mul(math, x87_from_f32(sz), x87_from_f32(cy)));
    m[5] = x87_to_f32(math, x87_add(math, x87_mul(math, x87_from_f32(t20), x87_from_f32(sy)), x87_from_f32(t24)));
    m[9] = x87_to_f32(math, x87_sub(math, x87_mul(math, x87_from_f32(t28), x87_from_f32(sy)), x87_from_f32(t14)));
    m[2] = x87_to_f32(math, x87_neg(x87_from_f32(sy)));
    m[6] = x87_to_f32(math, x87_mul(math, x87_from_f32(sx), x87_from_f32(cy)));
    m[10] = x87_to_f32(math, x87_mul(math, x87_from_f32(cy), x87_from_f32(cx)));
    m[12] = m[13] = m[14] = 0.0f;
    m[3] = m[7] = m[11] = 0.0f;
    m[15] = 1.0f;
}

// 0x2429AF90 after its normalization of the axis. Sine and cosine are stored to float; xx, yy, xy and xz stay in
// registers, zz and yz are stored. No case for small angles.
void vx_x87_matrix_from_rotation(float *m, const float *axis, float angle)
{
    const x87_ctx_t math = x87_ctx_from_cw(VxGetFPUControlWord());
    const x87_float80_t one = x87_from_f32(1.0f);
    const x87_float80_t ax = x87_from_f32(axis[0]), ay = x87_from_f32(axis[1]), az = x87_from_f32(axis[2]);
    const x87_float80_t xx = x87_mul(math, ax, ax), yy = x87_mul(math, ay, ay);
    const float zz = x87_to_f32(math, x87_mul(math, az, az));
    const x87_float80_t xy = x87_mul(math, ay, ax), xz = x87_mul(math, az, ax);
    const float yz = x87_to_f32(math, x87_mul(math, az, ay));
    const float c = x87_to_f32(math, x87_cos(math, x87_from_f32(angle)));
    const float s = x87_to_f32(math, x87_sin(math, x87_from_f32(angle)));
    auto diagonal = [&](const x87_float80_t &q) { return x87_to_f32(math, x87_add(math, x87_mul(math, x87_sub(math, one, q), x87_from_f32(c)), q)); };
    const x87_float80_t t = x87_sub(math, one, x87_from_f32(c));
    const float tf = x87_to_f32(math, t);
    const float xyt = x87_to_f32(math, x87_mul(math, t, xy));
    const x87_float80_t zs = x87_mul(math, x87_from_f32(s), az);
    const float xzt = x87_to_f32(math, x87_mul(math, x87_from_f32(tf), xz));
    const float ys = x87_to_f32(math, x87_mul(math, x87_from_f32(s), ay));
    const x87_float80_t yzt = x87_mul(math, x87_from_f32(tf), x87_from_f32(yz));
    const x87_float80_t xs = x87_mul(math, x87_from_f32(s), ax);
    m[0] = diagonal(xx);
    m[1] = x87_to_f32(math, x87_sub(math, x87_from_f32(xyt), x87_from_f32(x87_to_f32(math, zs))));
    m[2] = x87_to_f32(math, x87_add(math, x87_from_f32(ys), x87_from_f32(xzt)));
    m[4] = x87_to_f32(math, x87_add(math, zs, x87_from_f32(xyt)));
    m[5] = diagonal(yy);
    m[6] = x87_to_f32(math, x87_sub(math, yzt, xs));
    m[8] = x87_to_f32(math, x87_sub(math, x87_from_f32(xzt), x87_from_f32(ys)));
    m[9] = x87_to_f32(math, x87_add(math, xs, yzt));
    m[10] = diagonal(x87_from_f32(zz));
    m[3] = m[7] = m[11] = m[12] = m[13] = m[14] = 0.0f;
    m[15] = 1.0f;
}
