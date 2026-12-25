// BallanceMMO x87-soft headless engine (VX_X87_GAME): the 2002 VxMath.dll routines that run as x87 code, step for step
// in libx87 at the game thread's precision (vx_x87_context(): 24 bits before the process's first hull, 64 after) with
// nearest rounding.  Matrices are 16 floats, row-major [r][c].  Each one was compared bit for bit
// with the 2002 DLL called at 24 and at 64 bits of precision (2e5 / 1e5 inputs, special angles and singular matrices
// included).
#if defined(VX_X87_GAME)
#include <libx87/x87.h>
#include <libx87/cert.h>

#if defined(_MSC_VER) && !defined(__clang__)
#define VX_X87_INLINE __forceinline
#else
#define VX_X87_INLINE inline __attribute__((always_inline))
#endif

// The precision and rounding of the calling thread: supplied by the engine, which also links libx87 (deps/libx87).
x87_ctx_t vx_x87_context();

// The x87's registers and stores, in software.
struct VxX87
{
    typedef x87_float80_t F;
    x87_ctx_t ctx;

    static const F &wide(const F &v) { return v; }
    F load(float v) const { return x87_from_f32(v); }
    F load(double v) const { return x87_from_f64(v); }
    F add(const F &a, const F &b) const { return x87_add(ctx, a, b); }
    F subtract(const F &a, const F &b) const { return x87_sub(ctx, a, b); }
    F multiply(const F &a, const F &b) const { return x87_mul(ctx, a, b); }
    F divide(const F &a, const F &b) const { return x87_div(ctx, a, b); }
    F negate(const F &a) const { return x87_neg(a); }
    F absolute(const F &a) const { return x87_abs(a); }
    F sine(const F &a) const { return x87_sin(ctx, a); }
    F cosine(const F &a) const { return x87_cos(ctx, a); }
    float store_float(const F &a) const { return x87_to_f32(ctx, a); }
    x87_rel_t compare(const F &a, const F &b) const { return x87_compare(a, b); }
};

// The same at 64 bits in doubles with a bound on the distance from the x87's value. When a store or a comparison is not
// certain, `decided` is false and the caller takes VxX87's result. A loaded float stays a float: the product of two is a
// double.
struct VxX87Certified
{
    typedef x87_cert_dd_t F;
    bool decided;

    static VX_X87_INLINE F wide(double v) { return x87_cert_dd_exact(v); }
    static VX_X87_INLINE const F &wide(const F &v) { return v; }
    static VX_X87_INLINE float load(float v) { return v; } // checked by the caller, or a store's result
    VX_X87_INLINE double load(double v) { decided &= x87_cert_input_safe(v); return v; }
    VX_X87_INLINE double multiply(float a, float b) { return (double)a * b; }
    VX_X87_INLINE F multiply(double a, float b) { return x87_cert_dd_mul_f64(a, b); }
    VX_X87_INLINE F multiply(const F &a, float b) { return x87_cert_dd_mul_by_f64(a, b); }
    VX_X87_INLINE F multiply(double a, const F &b) { return x87_cert_dd_mul_by_f64(b, a); }
    VX_X87_INLINE F multiply(const F &a, const F &b) { return x87_cert_dd_mul(a, b); }
    static VX_X87_INLINE F add(double a, double b)
    {
        const x87_cert_pair_t s = x87_cert_two_sum(a, b);
        return x87_cert_dd_make(s.hi, s.lo, x87_cert_rounding(s.hi, s.lo, 0.0));
    }
    static VX_X87_INLINE F add(const F &a, double b) { return x87_cert_dd_add_f64(a, b); }
    static VX_X87_INLINE F add(const F &a, const F &b) { return x87_cert_dd_add(a, b); }
    template <class A, class B> static VX_X87_INLINE F subtract(const A &a, const B &b) { return add(a, negate(b)); }
    VX_X87_INLINE F divide(float a, float b) { return x87_cert_dd_div_f64(wide(a), b); }
    VX_X87_INLINE F divide(float a, const F &b)
    {
        F r = x87_cert_dd_rejected();
        decided &= x87_cert_dd_div_scalar_by_dd(a, b, &r);
        return r;
    }
    static VX_X87_INLINE double negate(double a) { return -a; }
    static VX_X87_INLINE F negate(const F &a) { return x87_cert_dd_neg(a); }
    static VX_X87_INLINE F absolute(const F &a) { return a.hi < 0.0 ? x87_cert_dd_neg(a) : a; }
    VX_X87_INLINE float store_float(double a)
    {
        float r = 0.0f;
        decided &= x87_cert_to_float(a, 0.0, &r);
        return r;
    }
    VX_X87_INLINE float store_float(const F &a)
    {
        float r = 0.0f;
        decided &= x87_cert_dd_to_float(a, &r);
        return r;
    }
    VX_X87_INLINE x87_rel_t compare(double a, double b)
    {
        return a < b ? X87_LESS : a > b ? X87_GREATER : X87_EQUAL; // no NaN: the loaded values are checked
    }
    VX_X87_INLINE x87_rel_t compare(const F &a, double b)
    {
        const F d = b == 0.0 ? a : x87_cert_dd_sub(a, wide(b));
        if (d.hi == 0.0 && d.lo == 0.0 && d.err == 0.0) return X87_EQUAL;
        decided &= fabs(d.hi) > fabs(d.lo) + d.err;
        return d.hi < 0.0 ? X87_LESS : X87_GREATER;
    }
};

typedef VxX87::F F;

// VxMath.dll 0x1B280 Vx3DMatrixFromEulerAngles(VxMatrix&, float eax, float eay, float eaz):
// fcos/fsin of each angle stored to float, except cos(eaz) which stays on the stack (80-bit) until it is consumed by
// the m[0][0] product; |angle| <= 1e-8 (double constant) gives cos 1, sin 0 (cos z then the float constant 1.0).
void vx_x87_matrix_from_euler(float *m, float eax, float eay, float eaz)
{
    const VxX87 x = {vx_x87_context()};
    const F eps = x.load(9.99999993922529e-09);   // the qword at 0x242a0238
    float cx = x.store_float(x.cosine(x.load(eax)));
    float cy = x.store_float(x.cosine(x.load(eay)));
    F cz = x.cosine(x.load(eaz));
    float sx = x.store_float(x.sine(x.load(eax)));
    float sy = x.store_float(x.sine(x.load(eay)));
    float sz = x.store_float(x.sine(x.load(eaz)));
    auto small = [&](float a) {
        const x87_rel_t r = x.compare(x.absolute(x.load(a)), eps);
        return r == X87_LESS || r == X87_EQUAL;   // test ah,0x41; jp
    };
    if (small(eax)) { cx = 1.0f; sx = 0.0f; }
    if (small(eay)) { cy = 1.0f; sy = 0.0f; }
    if (small(eaz)) { cz = x.load(1.0f); sz = 0.0f; }
    const float t24 = x.store_float(x.multiply(x.load(cx), cz));
    const float t28 = x.store_float(x.multiply(x.load(sz), x.load(cx)));
    const float t14 = x.store_float(x.multiply(x.load(sx), cz));
    const float t20 = x.store_float(x.multiply(x.load(sz), x.load(sx)));
    m[0] = x.store_float(x.multiply(cz, x.load(cy)));
    m[4] = x.store_float(x.subtract(x.multiply(x.load(t14), x.load(sy)), x.load(t28)));
    m[8] = x.store_float(x.add(x.multiply(x.load(t24), x.load(sy)), x.load(t20)));
    m[1] = x.store_float(x.multiply(x.load(sz), x.load(cy)));
    m[5] = x.store_float(x.add(x.multiply(x.load(t20), x.load(sy)), x.load(t24)));
    m[9] = x.store_float(x.subtract(x.multiply(x.load(t28), x.load(sy)), x.load(t14)));
    m[2] = x.store_float(x.negate(x.load(sy)));
    m[6] = x.store_float(x.multiply(x.load(sx), x.load(cy)));
    m[10] = x.store_float(x.multiply(x.load(cy), x.load(cx)));
    m[12] = m[13] = m[14] = 0.0f;
    m[3] = m[7] = m[11] = 0.0f;
    m[15] = 1.0f;
}

// Functions and not lambdas, which MSVC does not inline here.
template <class X>
static VX_X87_INLINE auto x87_cofactor(X &x, float a, float b, float c, float d)
{
    return x.subtract(x.multiply(x.load(a), x.load(b)), x.multiply(x.load(c), x.load(d)));
}
template <class X, class T>
static VX_X87_INLINE void x87_accumulate(X &x, typename X::F *pos, typename X::F *neg, const T &t)
{
    if (x.compare(t, x.load(0.0)) == X87_LESS) *neg = x.add(*neg, t); else *pos = x.add(*pos, t);
}

// VxMath.dll 0x1AD50 Vx3DInverseMatrix(VxMatrix &dest, const VxMatrix &m): the 3x3 cofactor inverse with the
// determinant's positive and negative terms summed apart on the stack (the first term through a float store), a
// zero determinant or |det/(pos-neg)| < 1e-15 leaving dest unwritten; the translation row from the stored result.
// True when dest was written.  X: VxX87 or VxX87Certified.
template <class X>
static VX_X87_INLINE bool x87_inverse_matrix(X &x, float *d, const float *m)
{
    typedef typename X::F F;
    const auto zero = x.load(0.0);
    auto negative = [&](const auto &v) { return x.compare(v, zero) == X87_LESS; };
    const auto p0 = x.multiply(x.load(m[5]), x.load(m[10]));
    const float t0 = x.store_float(p0);
    const float s = x.store_float(x.multiply(p0, x.load(m[0])));
    F pos, neg;
    if (negative(x.multiply(p0, x.load(m[0])))) { pos = x.wide(zero); neg = x.wide(x.load((double)s)); }
    else { pos = x.wide(x.load((double)s)); neg = x.wide(zero); }
    x87_accumulate(x, &pos, &neg, x.multiply(x.multiply(x.load(m[6]), x.load(m[8])), x.load(m[1])));
    x87_accumulate(x, &pos, &neg, x.multiply(x.multiply(x.load(m[2]), x.load(m[4])), x.load(m[9])));
    x87_accumulate(x, &pos, &neg, x.negate(x.multiply(x.multiply(x.load(m[2]), x.load(m[8])), x.load(m[5]))));
    x87_accumulate(x, &pos, &neg, x.negate(x.multiply(x.multiply(x.load(m[4]), x.load(m[10])), x.load(m[1]))));
    const auto p4 = x.multiply(x.load(m[6]), x.load(m[9]));
    const float t4 = x.store_float(p4);
    x87_accumulate(x, &pos, &neg, x.negate(x.multiply(p4, x.load(m[0]))));
    const auto det = x.add(neg, pos);
    const float sdet = x.store_float(det);
    if (x.compare(det, zero) == X87_EQUAL) return false;
    const auto ratio = x.absolute(x.divide(x.load(sdet), x.subtract(pos, neg)));
    if (x.compare(ratio, x.load(1e-15)) == X87_LESS) return false;
    const auto inv = x.divide(x.load(1.0f), x.load(sdet));
    d[0] = x.store_float(x.multiply(x.subtract(x.load(t0), x.load(t4)), inv));
    d[4] = x.store_float(x.negate(x.multiply(x87_cofactor(x, m[4], m[10], m[6], m[8]), inv)));
    d[8] = x.store_float(x.multiply(x87_cofactor(x, m[4], m[9], m[8], m[5]), inv));
    d[1] = x.store_float(x.negate(x.multiply(x87_cofactor(x, m[10], m[1], m[2], m[9]), inv)));
    d[5] = x.store_float(x.multiply(x87_cofactor(x, m[0], m[10], m[2], m[8]), inv));
    d[9] = x.store_float(x.negate(x.multiply(x87_cofactor(x, m[0], m[9], m[8], m[1]), inv)));
    d[2] = x.store_float(x.multiply(x87_cofactor(x, m[6], m[1], m[2], m[5]), inv));
    d[6] = x.store_float(x.negate(x.multiply(x87_cofactor(x, m[6], m[0], m[2], m[4]), inv)));
    d[10] = x.store_float(x.multiply(x87_cofactor(x, m[5], m[0], m[4], m[1]), inv));
    d[3] = d[7] = d[11] = 0.0f;
    d[12] = x.store_float(x.negate(x.add(x.add(x.multiply(x.load(m[13]), x.load(d[4])), x.multiply(x.load(d[0]), x.load(m[12]))),
                                         x.multiply(x.load(d[8]), x.load(m[14])))));
    d[13] = x.store_float(x.negate(x.add(x.add(x.multiply(x.load(d[5]), x.load(m[13])), x.multiply(x.load(d[1]), x.load(m[12]))),
                                         x.multiply(x.load(m[14]), x.load(d[9])))));
    d[14] = x.store_float(x.negate(x.add(x.add(x.multiply(x.load(d[10]), x.load(m[14])), x.multiply(x.load(m[13]), x.load(d[6]))),
                                         x.multiply(x.load(m[12]), x.load(d[2])))));
    d[15] = 1.0f;
    return true;
}

void vx_x87_inverse_matrix(float *d, const float *m)
{
    VxX87 x = {vx_x87_context()};
    const bool apart = d + 16 <= m || m + 16 <= d; // else the routine reads what it has written into d
    if (apart && x.ctx.fast_64rn)
    {
        VxX87Certified certified = {true};
        for (int i = 0; i < 15; ++i)
            if ((i & 3) != 3) certified.decided &= x87_cert_input_safe_f32(m[i]);
        float inverse[16];
        const bool written = x87_inverse_matrix(certified, inverse, m);
        if (certified.decided)
        {
            if (written) memcpy(d, inverse, sizeof(inverse));
            return;
        }
    }
    x87_inverse_matrix(x, d, m);
}

// VxMath.dll 0x1AF90 Vx3DMatrixFromRotation(VxMatrix&, const VxVector &axis, float angle) after its VxVector::Normalize
// of the axis (0x2C00, on an SSE CPU rsqrtss: the caller passes the axis as that leaves it).  It is the transpose of
// the inline Vx3DMatrixFromRotation (m[0][1] = xyt - zs), has no small-angle case, and rounds as below: fcos / fsin
// stored to float, xx, yy, xy, xz kept on the stack, zz and yz stored.
void vx_x87_matrix_from_rotation(float *m, const float *axis, float angle)
{
    const VxX87 x = {vx_x87_context()};
    const F one = x.load(1.0f);
    const F ax = x.load(axis[0]), ay = x.load(axis[1]), az = x.load(axis[2]);
    const F xx = x.multiply(ax, ax), yy = x.multiply(ay, ay);
    const float zz = x.store_float(x.multiply(az, az));
    const F xy = x.multiply(ay, ax), xz = x.multiply(az, ax);
    const float yz = x.store_float(x.multiply(az, ay));
    const float c = x.store_float(x.cosine(x.load(angle)));
    const float s = x.store_float(x.sine(x.load(angle)));
    auto diagonal = [&](const F &q) { return x.store_float(x.add(x.multiply(x.subtract(one, q), x.load(c)), q)); };
    const F t = x.subtract(one, x.load(c));
    const float tf = x.store_float(t);
    const float xyt = x.store_float(x.multiply(t, xy));
    const F zs = x.multiply(x.load(s), az);
    const float xzt = x.store_float(x.multiply(x.load(tf), xz));
    const float ys = x.store_float(x.multiply(x.load(s), ay));
    const F yzt = x.multiply(x.load(tf), x.load(yz));
    const F xs = x.multiply(x.load(s), ax);
    m[0] = diagonal(xx);
    m[1] = x.store_float(x.subtract(x.load(xyt), x.load(x.store_float(zs))));
    m[2] = x.store_float(x.add(x.load(ys), x.load(xzt)));
    m[4] = x.store_float(x.add(zs, x.load(xyt)));
    m[5] = diagonal(yy);
    m[6] = x.store_float(x.subtract(yzt, xs));
    m[8] = x.store_float(x.subtract(x.load(xzt), x.load(ys)));
    m[9] = x.store_float(x.add(xs, yzt));
    m[10] = diagonal(x.load(zz));
    m[3] = m[7] = m[11] = m[12] = m[13] = m[14] = 0.0f;
    m[15] = 1.0f;
}
#endif
