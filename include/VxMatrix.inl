/**
 * @file VxMatrix.inl
 * @brief Inline implementations for VxMatrix and related matrix operations.
 *
 * Part 1: Scalar inline bodies (moved from VxMatrix.h).
 * Part 2: SIMD-accelerated high-level operations on VxMatrix.
 *
 * Included automatically at the bottom of VxMatrix.h - do not include directly.
 */

#ifndef VXMATRIX_INL
#define VXMATRIX_INL

#include "VxSIMD.h"

#if defined(VX_SIMD_SSE)
VX_SIMD_INLINE void VxSIMDMultiplyMatrixM(VxMatrix *result, const VxMatrix *a, const VxMatrix *b) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixM4(VxMatrix *result, const VxMatrix *a, const VxMatrix *b) noexcept;
VX_SIMD_INLINE void VxSIMDTransposeMatrixM(VxMatrix *result, const VxMatrix *a) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector(VxVector *result, const VxMatrix *mat, const VxVector *v) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4(VxVector4 *result, const VxMatrix *mat, const VxVector4 *v) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4FromVector3(VxVector4 *result, const VxMatrix *mat, const VxVector *v) noexcept;
VX_SIMD_INLINE void VxSIMDMatrixIdentity(VxMatrix *mat) noexcept;
VX_SIMD_INLINE void VxSIMDRotateVectorM(VxVector *result, const VxMatrix *mat, const VxVector *v) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVectorMany(VxVector *resultVectors, const VxMatrix *mat, const VxVector *vectors, int count, int stride) noexcept;
VX_SIMD_INLINE void VxSIMDRotateVectorMany(VxVector *resultVectors, const VxMatrix *mat, const VxVector *vectors, int count, int stride) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVectorStrided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept;
VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4Strided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept;
VX_SIMD_INLINE void VxSIMDRotateVectorStrided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept;
VX_SIMD_INLINE float VxSIMDDeterminant3x3(const VxMatrix *mat) noexcept;
VX_SIMD_INLINE void VxSIMDInverseAffineMatrix(VxMatrix *result, const VxMatrix *mat) noexcept;
#endif

// =============================================================================
// Part 1 - Scalar Inline Implementations
// =============================================================================

// ---------- VxMatrix member helpers ----------

inline VxMatrix::VxMatrix() : m_Data() {}

inline VxMatrix::VxMatrix(float m[4][4]) {
    memcpy(m_Data, m, sizeof(VxMatrix));
}

inline VxMatrix VxMatrix::Identity() {
   VxMatrix m;
    m.SetIdentity();
    return m;
}

inline void VxMatrix::Clear() {
    memset(m_Data, 0, sizeof(VxMatrix));
}

inline const VxVector4 &VxMatrix::operator[](int i) const {
    return (const VxVector4 &) (*(VxVector4 *) (m_Data + i));
}

inline VxVector4 &VxMatrix::operator[](int i) {
    return (VxVector4 &) (*(VxVector4 *) (m_Data + i));
}

inline VxMatrix::operator const void *() const {
    return &m_Data[0];
}

inline VxMatrix::operator void *() {
    return &m_Data[0];
}

inline XBOOL VxMatrix::operator==(const VxMatrix &mat) const {
#if defined(VX_SIMD_SSE)
    for (int i = 0; i < 4; ++i) {
        __m128 a = _mm_loadu_ps(&m_Data[i][0]);
        __m128 b = _mm_loadu_ps(&mat.m_Data[i][0]);
        if (_mm_movemask_ps(_mm_cmpeq_ps(a, b)) != 0xF) {
            return FALSE;
        }
    }
    return TRUE;
#else
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            if (m_Data[i][j] != mat.m_Data[i][j]) {
                return FALSE;
            }
        }
    }
    return TRUE;
#endif
}

inline XBOOL VxMatrix::operator!=(const VxMatrix &mat) const {
    return !(*this == mat);
}

inline VxMatrix &VxMatrix::operator*=(const VxMatrix &mat) {
    Vx3DMultiplyMatrix(*this, *this, mat);
    return *this;
}

inline VxMatrix VxMatrix::operator*(const VxMatrix &iMat) const {
    VxMatrix temp;
    Vx3DMultiplyMatrix(temp, *this, iMat);
    return temp;
}

inline void VxMatrix::SetIdentity() {
#if defined(VX_SIMD_SSE)
    VxSIMDMatrixIdentity(this);
#else
    m_Data[0][1] = m_Data[0][2] = m_Data[0][3] =
    m_Data[1][0] = m_Data[1][2] = m_Data[1][3] =
    m_Data[2][0] = m_Data[2][1] = m_Data[2][3] =
    m_Data[3][0] = m_Data[3][1] = m_Data[3][2] = 0;
    m_Data[0][0] = m_Data[1][1] = m_Data[2][2] = m_Data[3][3] = 1.0f;
#endif
}

// ---------- Matrix-vector operators ----------
// Both operand orders apply the original XYZ point transform (implicit w=1).
// Vector4 keeps all four result components, but its source w is ignored.

inline VxVector operator*(const VxVector &v, const VxMatrix &m) {
    VxVector result;
    Vx3DMultiplyMatrixVector(&result, m, &v);
    return result;
}

inline VxVector operator*(const VxMatrix &m, const VxVector &v) {
    VxVector result;
    Vx3DMultiplyMatrixVector(&result, m, &v);
    return result;
}

inline VxVector4 operator*(const VxMatrix &m, const VxVector4 &v) {
    VxVector4 result;
    Vx3DMultiplyMatrixVector4(&result, m, static_cast<const VxVector *>(&v));
    return result;
}

inline VxVector4 operator*(const VxVector4 &v, const VxMatrix &m) {
    VxVector4 result;
    Vx3DMultiplyMatrixVector4(&result, m, static_cast<const VxVector *>(&v));
    return result;
}

// ---------- Projection matrices ----------

inline void VxMatrix::Perspective(float Fov, float Aspect, float Near_plane, float Far_plane) {
    Clear();
    const double halfFov = double(Fov) * 0.5;
    const double horizontalScale = cos(halfFov) / sin(halfFov);
    const double depth = double(Far_plane) - Near_plane;
    // Each coefficient is rounded independently; an overflowing scale need not overflow its products.
    m_Data[0][0] = float(horizontalScale);
    m_Data[1][1] = float(horizontalScale * Aspect);
    m_Data[2][2] = float(double(Far_plane) / depth);
    m_Data[3][2] = float(-double(Near_plane) * Far_plane / depth);
    m_Data[2][3] = 1;
}

inline void VxMatrix::PerspectiveRect(float Left, float Right, float Top, float Bottom, float Near_plane, float Far_plane) {
    Clear();
    const double width = double(Right) - Left;
    const double height = double(Top) - Bottom;
    const double depth = double(Far_plane) - Near_plane;
    m_Data[0][0] = float(2.0 * Near_plane / width);
    m_Data[1][1] = float(2.0 * Near_plane / height);
    m_Data[2][0] = float(-(double(Right) + Left) / width);
    m_Data[2][1] = float(-(double(Top) + Bottom) / height);
    m_Data[2][2] = float(double(Far_plane) / depth);
    m_Data[3][2] = float(-double(Near_plane) * Far_plane / depth);
    m_Data[2][3] = 1;
}

inline void VxMatrix::Orthographic(float Zoom, float Aspect, float Near_plane, float Far_plane) {
    Clear();
    const double depth = double(Far_plane) - Near_plane;
    m_Data[0][0] = Zoom;
    m_Data[1][1] = Zoom * Aspect;
    m_Data[2][2] = float(1.0 / depth);
    m_Data[3][2] = float(-double(Near_plane) / depth);
    m_Data[3][3] = 1.0f;
}

inline void VxMatrix::OrthographicRect(float Left, float Right, float Top, float Bottom, float Near_plane, float Far_plane) {
    Clear();
    const double width = double(Right) - Left;
    const double height = double(Top) - Bottom;
    const double depth = double(Far_plane) - Near_plane;
    m_Data[0][0] = float(2.0 / width);
    m_Data[1][1] = float(-2.0 / height);
    m_Data[2][2] = float(1.0 / depth);
    m_Data[3][0] = float(-(double(Left) + Right) / width);
    m_Data[3][1] = float((double(Top) + Bottom) / height);
    m_Data[3][2] = float(-double(Near_plane) / depth);
    m_Data[3][3] = 1.0f;
}

// ---------- Basic matrix-vector transforms ----------

inline void VxVector::Rotate(const VxMatrix &M) {
    Vx3DRotateVector(this, M, this);
}

inline const VxVector Rotate(const VxMatrix &mat, const VxVector &pt) {
    VxVector result;
    Vx3DRotateVector(&result, mat, &pt);
    return result;
}

// ---------- Core matrix operations ----------

inline void Vx3DMatrixIdentity(VxMatrix &Mat) { Mat.SetIdentity(); }

inline float VxMatrixAffineSum(double x, double y, double z, double translation) {
    return static_cast<float>(x + y + z + translation);
}

inline void Vx3DMultiplyMatrixVector4(VxVector4 *ResultVector, const VxMatrix &Mat, const VxVector4 *Vector) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVector4(ResultVector, &Mat, Vector);
#else
    const double vx = Vector->x, vy = Vector->y, vz = Vector->z, vw = Vector->w;
    VxVector4 temp;
    for (int c = 0; c < 4; ++c) {
        const double x = vx * Mat[0][c], y = vy * Mat[1][c], z = vz * Mat[2][c], w = vw * Mat[3][c];
        temp[c] = static_cast<float>(x + y + z + w);
    }
    *ResultVector = temp;
#endif
}

inline void Vx3DMultiplyMatrixVector4(VxVector4 *ResultVector, const VxMatrix &Mat, const VxVector *Vector) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVector4FromVector3(ResultVector, &Mat, Vector);
#else
    const VxVector4 point(Vector->x, Vector->y, Vector->z, 1.0f);
    Vx3DMultiplyMatrixVector4(ResultVector, Mat, &point);
#endif
}

#if !VXMATH_ENABLE_X87_EMULATION
inline void Vx3DRotateVector(VxVector *ResultVector, const VxMatrix &Mat, const VxVector *Vector) {
#if defined(VX_SIMD_SSE)
    VxSIMDRotateVectorM(ResultVector, &Mat, Vector);
#else
    const double vx = Vector->x, vy = Vector->y, vz = Vector->z;
    VxVector temp;
    for (int c = 0; c < 3; ++c) {
        const double x = vx * Mat[0][c], y = vy * Mat[1][c], z = vz * Mat[2][c];
        temp[c] = static_cast<float>(x + y + z);
    }
    *ResultVector = temp;
#endif
}
#endif

#if !VXMATH_ENABLE_X87_EMULATION
inline void Vx3DMultiplyMatrixVector(VxVector *ResultVector, const VxMatrix &Mat, const VxVector *Vector) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVector(ResultVector, &Mat, Vector);
#else
    const double vx = Vector->x, vy = Vector->y, vz = Vector->z;
    VxVector temp;
    for (int c = 0; c < 3; ++c) {
        const double x = vx * Mat[0][c], y = vy * Mat[1][c], z = vz * Mat[2][c], translation = Mat[3][c];
        temp[c] = static_cast<float>(x + y + z + translation);
    }
    *ResultVector = temp;
#endif
}
#endif

#if !VXMATH_ENABLE_X87_EMULATION
inline void Vx3DMultiplyMatrix(VxMatrix &ResultMat, const VxMatrix &MatA, const VxMatrix &MatB) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixM(&ResultMat, &MatA, &MatB);
#else
    VxMatrix temp;
    for (int i = 0; i < 4; i++) {
        const double bi0 = MatB[i][0], bi1 = MatB[i][1], bi2 = MatB[i][2];
        for (int j = 0; j < 3; j++)
            temp[i][j] = VxMatrixAffineSum(double(MatA[0][j]) * bi0,
                double(MatA[1][j]) * bi1, double(MatA[2][j]) * bi2, i == 3 ? MatA[3][j] : 0.0);
    }
    temp[0][3] = 0.0f; temp[1][3] = 0.0f; temp[2][3] = 0.0f; temp[3][3] = 1.0f;
    ResultMat = temp;
#endif
}
#endif

inline void Vx3DMultiplyMatrix4(VxMatrix &ResultMat, const VxMatrix &MatA, const VxMatrix &MatB) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixM4(&ResultMat, &MatA, &MatB);
#else
    VxMatrix temp;
    for (int i = 0; i < 4; i++) {
        const float bi0=MatB[i][0], bi1=MatB[i][1], bi2=MatB[i][2], bi3=MatB[i][3];
        for (int j = 0; j < 4; j++)
            // The original adds pairs, each step a float.
            temp[i][j] = (MatA[0][j]*bi0 + MatA[1][j]*bi1) + (MatA[2][j]*bi2 + MatA[3][j]*bi3);
    }
    ResultMat = temp;
#endif
}

// Keep the determinant in double until the caller stores the result.
inline double VxMatrixInverseDeterminant(const VxMatrix &Mat) {
    const double a00 = Mat[0][0], a01 = Mat[0][1], a02 = Mat[0][2];
    const double a10 = Mat[1][0], a11 = Mat[1][1], a12 = Mat[1][2];
    const double a20 = Mat[2][0], a21 = Mat[2][1], a22 = Mat[2][2];
    return a00 * (a11 * a22 - a12 * a21)
         + a01 * (a12 * a20 - a10 * a22)
         + a02 * (a10 * a21 - a11 * a20);
}

inline float Vx3DMatrixDeterminant(const VxMatrix &Mat) {
#if defined(VX_SIMD_SSE)
    return VxSIMDDeterminant3x3(&Mat);
#else
    return static_cast<float>(VxMatrixInverseDeterminant(Mat));
#endif
}

#if !VXMATH_ENABLE_X87_EMULATION
inline void Vx3DInverseMatrix(VxMatrix &InverseMat, const VxMatrix &Mat) {
#if defined(VX_SIMD_SSE)
    VxSIMDInverseAffineMatrix(&InverseMat, &Mat);
#else
    const double determinant = VxMatrixInverseDeterminant(Mat);
    if (determinant == 0.0) {
        return;
    }
    double linear[3][3];
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            const int i = (column + 1) % 3, j = (column + 2) % 3;
            const int k = (row + 1) % 3, l = (row + 2) % 3;
            linear[row][column] = (double(Mat[i][k]) * Mat[j][l] - double(Mat[i][l]) * Mat[j][k]) / determinant;
        }
    }

    VxMatrix temp;
    temp.SetIdentity();
    for (int column = 0; column < 3; ++column) {
        for (int row = 0; row < 3; ++row) {
            temp[row][column] = static_cast<float>(linear[row][column]);
        }
        const double translation = Mat[3][0] * linear[0][column]
                                 + Mat[3][1] * linear[1][column]
                                 + Mat[3][2] * linear[2][column];
        temp[3][column] = static_cast<float>(-translation);
    }
    InverseMat = temp;
#endif
}
#endif

inline void Vx3DTransposeMatrix(VxMatrix &Result, const VxMatrix &A) {
#if defined(VX_SIMD_SSE)
    VxSIMDTransposeMatrixM(&Result, &A);
#else
    VxMatrix temp;
    temp[0][0]=A[0][0]; temp[0][1]=A[1][0]; temp[0][2]=A[2][0]; temp[0][3]=A[3][0];
    temp[1][0]=A[0][1]; temp[1][1]=A[1][1]; temp[1][2]=A[2][1]; temp[1][3]=A[3][1];
    temp[2][0]=A[0][2]; temp[2][1]=A[1][2]; temp[2][2]=A[2][2]; temp[2][3]=A[3][2];
    temp[3][0]=A[0][3]; temp[3][1]=A[1][3]; temp[3][2]=A[2][3]; temp[3][3]=A[3][3];
    Result = temp;
#endif
}

// ---------- VxQuaternion methods needing VxMatrix ----------

inline VxQuaternion Vx3DQuaternionFromMatrix(const VxMatrix &Mat) {
    VxQuaternion quat;
    quat.FromMatrix(Mat, TRUE, TRUE);
    return quat;
}

inline void VxNormalizeRotationAxis(VxVector &axis) {
    // Finite float squares fit in double even when float arithmetic would
    // underflow or overflow. Zero/nonfinite axes retain their NaN behavior.
    const double inverse = 1.0 / VxQuaternionLength(axis.x, axis.y, axis.z);
    axis.Set(static_cast<float>(axis.x*inverse),
             static_cast<float>(axis.y*inverse),
             static_cast<float>(axis.z*inverse));
}

inline float VxRotationCrossComponent(float a, float b, float c, float d) {
    return static_cast<float>(static_cast<double>(a)*b - static_cast<double>(c)*d);
}

inline void Vx3DNormalizeRotationRows(const VxMatrix &in, VxMatrix &out) {
    out = in;
    VxVector row0(in[0][0], in[0][1], in[0][2]);
    VxVector row1(in[1][0], in[1][1], in[1][2]);
    VxNormalizeRotationAxis(row0);
    VxNormalizeRotationAxis(row1);
    // Keep tiny products until subtraction and the final float store.
    const VxVector row2(VxRotationCrossComponent(row1.z, row0.y, row0.z, row1.y),
                        VxRotationCrossComponent(row0.z, row1.x, row0.x, row1.z),
                        VxRotationCrossComponent(row0.x, row1.y, row1.x, row0.y));
    out[0][0] = row0.x; out[0][1] = row0.y; out[0][2] = row0.z;
    out[1][0] = row1.x; out[1][1] = row1.y; out[1][2] = row1.z;
    out[2][0] = row2.x; out[2][1] = row2.y; out[2][2] = row2.z;
}

inline void VxQuaternion::FromMatrix(const VxMatrix &Mat, XBOOL MatIsUnit, XBOOL RestoreMat) {
    const VxMatrix *matrix = &Mat;
    VxMatrix normalized;
    if (!MatIsUnit) {
        Vx3DNormalizeRotationRows(Mat, normalized);
        matrix = &normalized;
        // The legacy const-reference API leaves normalized rotation rows in
        // the caller's matrix when RestoreMat is false (0x2429C420).
        if (!RestoreMat) {
            VxMatrix &mutableMat = const_cast<VxMatrix &>(Mat);
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                    mutableMat[row][column] = normalized[row][column];
        }
    }

    // 0x2429C420 sums yy,zz,xx and keeps the intermediates in x87 registers.
    // A finite matrix can overflow a float sum while its quaternion is finite.
    const double trace = static_cast<double>((*matrix)[1][1]) + (*matrix)[2][2] + (*matrix)[0][0];
    if (trace >= 0.0) {
        const double root = sqrt(trace + 1.0);
        w = static_cast<float>(root * 0.5);
        const double s = 0.5 / root;
        x = static_cast<float>((static_cast<double>((*matrix)[2][1]) - (*matrix)[1][2]) * s);
        y = static_cast<float>((static_cast<double>((*matrix)[0][2]) - (*matrix)[2][0]) * s);
        z = static_cast<float>((static_cast<double>((*matrix)[1][0]) - (*matrix)[0][1]) * s);
    } else {
        int i = 0;
        if ((*matrix)[1][1] > (*matrix)[0][0]) i = 1;
        if ((*matrix)[2][2] > (*matrix)[i][i]) i = 2;
        static const int next[3] = {1, 2, 0};
        int j = next[i];
        int k = next[j];
        const double other = static_cast<double>((*matrix)[k][k]) + (*matrix)[j][j];
        const double radicand = ((*matrix)[i][i] - other) + 1.0;
        const double root = sqrt(radicand);
        float *q[4] = {&x, &y, &z, &w};
        *q[i] = static_cast<float>(root * 0.5);
        const double s = 0.5 / root;
        *q[j] = static_cast<float>((static_cast<double>((*matrix)[j][i]) + (*matrix)[i][j]) * s);
        *q[k] = static_cast<float>((static_cast<double>((*matrix)[k][i]) + (*matrix)[i][k]) * s);
        *q[3] = static_cast<float>((static_cast<double>((*matrix)[k][j]) - (*matrix)[j][k]) * s);
    }
}

inline void VxQuaternion::ToMatrix(VxMatrix &Mat) const {
    // Keep both the norm and scaled products wide. This is invariant under
    // finite nonzero quaternion scaling across the entire float range.
    const double dx = x, dy = y, dz = z, dw = w;
    const double s = 2.0 / VxQuaternionSquaredLength(x, y, z, w);
    const double xs = dx*s, ys = dy*s, zs = dz*s;
    const double wx = dw*xs, wy = dw*ys, wz = dw*zs;
    const double xx = dx*xs, xy = dx*ys, xz = dx*zs;
    const double yy = dy*ys, yz = dy*zs, zz = dz*zs;
    Mat[0][0] = static_cast<float>(1.0 - (yy+zz));
    Mat[0][1] = static_cast<float>(xy-wz);
    Mat[0][2] = static_cast<float>(xz+wy); Mat[0][3] = 0.0f;
    Mat[1][0] = static_cast<float>(xy+wz);
    Mat[1][1] = static_cast<float>(1.0 - (zz+xx));
    Mat[1][2] = static_cast<float>(yz-wx); Mat[1][3] = 0.0f;
    Mat[2][0] = static_cast<float>(xz-wy);
    Mat[2][1] = static_cast<float>(yz+wx);
    Mat[2][2] = static_cast<float>(1.0 - (yy+xx)); Mat[2][3] = 0.0f;
    Mat[3][0] = Mat[3][1] = Mat[3][2] = 0.0f; Mat[3][3] = 1.0f;
}

inline void VxQuaternion::FromRotation(const VxVector &Vector, float Angle) {
    VxMatrix Mat;
    Vx3DMatrixFromRotation(Mat, Vector, Angle);
    FromMatrix(Mat, TRUE, TRUE);
}

inline void VxQuaternion::FromEulerAngles(float eax, float eay, float eaz) {
    VxMatrix Mat;
    Vx3DMatrixFromEulerAngles(Mat, eax, eay, eaz);
    FromMatrix(Mat, TRUE, TRUE);
}

inline void VxQuaternion::ToEulerAngles(float *eax, float *eay, float *eaz) const {
    VxMatrix Mat;
    ToMatrix(Mat);
    Vx3DMatrixToEulerAngles(Mat, eax, eay, eaz);
}

// ---------- Batch matrix-vector transforms ----------

inline void Vx3DMultiplyMatrixVectorMany(VxVector *ResultVectors, const VxMatrix &Mat, const VxVector *Vectors, int count, int stride) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVectorMany(ResultVectors, &Mat, Vectors, count, stride);
#else
    if (count <= 0) return;
    const VxMatrix matrix = Mat;
    const char *srcPtr = reinterpret_cast<const char *>(Vectors);
    char *dstPtr = reinterpret_cast<char *>(ResultVectors);
    for (;;) {
        Vx3DMultiplyMatrixVector(reinterpret_cast<VxVector *>(dstPtr), matrix, reinterpret_cast<const VxVector *>(srcPtr));
        if (--count == 0) break;
        srcPtr += stride;
        dstPtr += stride;
    }
#endif
}

inline void Vx3DRotateVectorMany(VxVector *ResultVector, const VxMatrix &Mat, const VxVector *Vector, int count, int stride) {
#if defined(VX_SIMD_SSE)
    VxSIMDRotateVectorMany(ResultVector, &Mat, Vector, count, stride);
#else
    if (count <= 0) return;
    const double rows[3][3] = {
        {Mat[0][0], Mat[0][1], Mat[0][2]},
        {Mat[1][0], Mat[1][1], Mat[1][2]},
        {Mat[2][0], Mat[2][1], Mat[2][2]}
    };
    const char *srcPtr = reinterpret_cast<const char *>(Vector);
    char *dstPtr = reinterpret_cast<char *>(ResultVector);
    for (;;) {
        const VxVector *vec = reinterpret_cast<const VxVector *>(srcPtr);
        const double vx = vec->x, vy = vec->y, vz = vec->z;
        VxVector temp;
        for (int c = 0; c < 3; ++c) {
            const double x = vx * rows[0][c], y = vy * rows[1][c], z = vz * rows[2][c];
            temp[c] = static_cast<float>(x + y + z);
        }
        *reinterpret_cast<VxVector *>(dstPtr) = temp;
        if (--count == 0) break;
        srcPtr += stride;
        dstPtr += stride;
    }
#endif
}

inline void Vx3DMultiplyMatrixVectorStrided(VxStridedData *Dest, VxStridedData *Src, const VxMatrix &Mat, int count) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVectorStrided(Dest, Src, &Mat, count);
#else
    if (count <= 0 || !Dest || !Src || !Dest->Ptr || !Src->Ptr) return;
    const unsigned int srcStride = Src->Stride, destStride = Dest->Stride;
    const char *srcPtr = static_cast<const char *>(Src->Ptr);
    char *destPtr = static_cast<char *>(Dest->Ptr);
    const VxMatrix matrix = Mat;
    for (;;) {
        Vx3DMultiplyMatrixVector(reinterpret_cast<VxVector *>(destPtr), matrix, reinterpret_cast<const VxVector *>(srcPtr));
        if (--count == 0) break;
        srcPtr += srcStride;
        destPtr += destStride;
    }
#endif
}

inline void Vx3DMultiplyMatrixVector4Strided(VxStridedData *Dest, VxStridedData *Src, const VxMatrix &Mat, int count) {
#if defined(VX_SIMD_SSE)
    VxSIMDMultiplyMatrixVector4Strided(Dest, Src, &Mat, count);
#else
    if (count <= 0 || !Dest || !Src || !Dest->Ptr || !Src->Ptr) return;
    const unsigned int srcStride = Src->Stride, destStride = Dest->Stride;
    const char *srcPtr = static_cast<const char *>(Src->Ptr);
    char *destPtr = static_cast<char *>(Dest->Ptr);
    const VxMatrix matrix = Mat;
    for (;;) {
        Vx3DMultiplyMatrixVector4(reinterpret_cast<VxVector4 *>(destPtr), matrix, reinterpret_cast<const VxVector *>(srcPtr));
        if (--count == 0) break;
        srcPtr += srcStride;
        destPtr += destStride;
    }
#endif
}

inline void Vx3DRotateVectorStrided(VxStridedData *Dest, VxStridedData *Src, const VxMatrix &Mat, int count) {
#if defined(VX_SIMD_SSE)
    VxSIMDRotateVectorStrided(Dest, Src, &Mat, count);
#else
    if (count <= 0 || !Dest || !Src || !Dest->Ptr || !Src->Ptr) return;
    const unsigned int srcStride = Src->Stride, destStride = Dest->Stride;
    const double rows[3][3] = {
        {Mat[0][0], Mat[0][1], Mat[0][2]},
        {Mat[1][0], Mat[1][1], Mat[1][2]},
        {Mat[2][0], Mat[2][1], Mat[2][2]}
    };
    const char *srcPtr = static_cast<const char *>(Src->Ptr);
    char *dstPtr = static_cast<char *>(Dest->Ptr);
    for (;;) {
        const VxVector *vec = reinterpret_cast<const VxVector *>(srcPtr);
        const double vx = vec->x, vy = vec->y, vz = vec->z;
        VxVector temp;
        for (int c = 0; c < 3; ++c) {
            const double x = vx * rows[0][c], y = vy * rows[1][c], z = vz * rows[2][c];
            temp[c] = static_cast<float>(x + y + z);
        }
        *reinterpret_cast<VxVector *>(dstPtr) = temp;
        if (--count == 0) break;
        srcPtr += srcStride;
        dstPtr += destStride;
    }
#endif
}

// ---------- Matrix rotation / Euler builders ----------

inline float VxMatrixOriginCoordinate(float origin, float a, float x, float b, float y, float c, float z) {
    const double offset = double(a) * x + double(b) * y + double(c) * z;
    return static_cast<float>(origin - offset);
}

inline void Vx3DMatrixFromRotation(VxMatrix &ResultMat, const VxVector &Vector, float Angle) {
    float c, s;
    VxRotationSinCos(Angle, s, c);
    const float t = 1.0f - c;
    VxVector axis = Vector;
    VxNormalizeRotationAxis(axis);
    const float x = axis.x, y = axis.y, z = axis.z;
    const float xx=x*x, yy=y*y, zz=z*z;
    const float xy=x*y, xz=x*z, yz=y*z;
    const float xs=x*s, ys=y*s, zs=z*s;
    const float xyt=xy*t, xzt=xz*t, yzt=yz*t;
    ResultMat[0][0] = (1.0f-xx)*c+xx; ResultMat[0][1] = xyt-zs; ResultMat[0][2] = xzt+ys; ResultMat[0][3] = 0.0f;
    ResultMat[1][0] = xyt+zs; ResultMat[1][1] = (1.0f-yy)*c+yy; ResultMat[1][2] = yzt-xs; ResultMat[1][3] = 0.0f;
    ResultMat[2][0] = xzt-ys; ResultMat[2][1] = yzt+xs; ResultMat[2][2] = (1.0f-zz)*c+zz; ResultMat[2][3] = 0.0f;
    ResultMat[3][0] = 0.0f;    ResultMat[3][1] = 0.0f;    ResultMat[3][2] = 0.0f;    ResultMat[3][3] = 1.0f;
}

inline void Vx3DMatrixFromRotationWithAxisEstimate(VxMatrix &ResultMat, const VxVector &Axis,
                                                   float Angle, float InverseLength) {
#if VXMATH_ENABLE_X87_EMULATION
    VxVector normalized = Axis;
    normalized *= InverseLength;
    vx_x87_matrix_from_rotation(&ResultMat[0][0], &normalized.x, Angle);
#else
    (void) InverseLength;
    Vx3DMatrixFromRotation(ResultMat, Axis, Angle);
#endif
}

inline void Vx3DMatrixFromRotationAndOrigin(VxMatrix &ResultMat, const VxVector &Vector, const VxVector &Origin, float Angle) {
    VxMatrix rotation;
    Vx3DMatrixFromRotation(rotation, Vector, Angle);
    // The original leaves row 3 intact until the translation writes. Origin
    // can refer to that row, and each subsequent component sees prior writes.
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) ResultMat[i][j] = rotation[i][j];
    const float *r0=ResultMat[0], *r1=ResultMat[1], *r2=ResultMat[2];
    ResultMat[3][0] = VxMatrixOriginCoordinate(Origin.x, r2[0], Origin.z, Origin.y, r1[0], r0[0], Origin.x);
    ResultMat[3][1] = VxMatrixOriginCoordinate(Origin.y, r0[1], Origin.x, Origin.z, r2[1], r1[1], Origin.y);
    ResultMat[3][2] = VxMatrixOriginCoordinate(Origin.z, Origin.y, r1[2], Origin.z, r2[2], r0[2], Origin.x);
    ResultMat[0][3] = ResultMat[1][3] = ResultMat[2][3] = 0.0f;
    ResultMat[3][3] = 1.0f;
}

#if !VXMATH_ENABLE_X87_EMULATION
inline void Vx3DMatrixFromEulerAngles(VxMatrix &Mat, float eax, float eay, float eaz) {
    float cx, sx, cy, sy, cz, sz;
    if (fabsf(eax) <= 1e-8f) { cx = 1.0f; sx = 0.0f; } else { VxRotationSinCos(eax, sx, cx); }
    if (fabsf(eay) <= 1e-8f) { cy = 1.0f; sy = 0.0f; } else { VxRotationSinCos(eay, sy, cy); }
    if (fabsf(eaz) <= 1e-8f) { cz = 1.0f; sz = 0.0f; } else { VxRotationSinCos(eaz, sz, cz); }
    // 0x2429B280 stores the x/z products before multiplying by sin(y).
    // Reassociation changes overflow and zero products for large angles.
    const float cxcz=cx*cz, cxsz=cx*sz, sxcz=sx*cz, sxsz=sx*sz;
    Mat[0][0] = cz*cy;            Mat[0][1] = sz*cy;            Mat[0][2] = -sy;    Mat[0][3] = 0.0f;
    Mat[1][0] = sxcz*sy - cxsz;   Mat[1][1] = sxsz*sy + cxcz;   Mat[1][2] = sx*cy;  Mat[1][3] = 0.0f;
    Mat[2][0] = cxcz*sy + sxsz;   Mat[2][1] = cxsz*sy - sxcz;   Mat[2][2] = cx*cy;  Mat[2][3] = 0.0f;
    Mat[3][0] = 0.0f;              Mat[3][1] = 0.0f;              Mat[3][2] = 0.0f;   Mat[3][3] = 1.0f;
}
#endif

inline void Vx3DMatrixToEulerAngles(const VxMatrix &Mat, float *eax, float *eay, float *eaz) {
    const float m00=Mat[0][0], m01=Mat[0][1], m02=Mat[0][2];
    const float m12=Mat[1][2], m22=Mat[2][2], m21=Mat[2][1], m11=Mat[1][1];
    // Binary32 squares fit exactly in double, including subnormal inputs.
    // Keep the length wide through atan2: rounding it to float loses range.
    const double magnitude = sqrt(static_cast<double>(m00)*m00 + static_cast<double>(m01)*m01);
    if (!(magnitude > 16.0f * EPSILON)) {
        if (eax) *eax = atan2f(-m21, m11);
        if (eay) *eay = static_cast<float>(atan2(-static_cast<double>(m02), magnitude));
        if (eaz) *eaz = 0.0f;
    } else {
        if (eax) *eax = atan2f(m12, m22);
        if (eay) *eay = static_cast<float>(atan2(-static_cast<double>(m02), magnitude));
        if (eaz) *eaz = atan2f(m01, m00);
    }
}

// ---------- Internal matrix decomposition helpers ----------

inline void Vx3DMatrixAdjoint(const VxMatrix &in, VxMatrix &out) {
    // Original decomposition uses the cofactor matrix (adjugate transpose), only in the linear 3x3.
    const double m00=in[0][0], m01=in[0][1], m02=in[0][2];
    const double m10=in[1][0], m11=in[1][1], m12=in[1][2];
    const double m20=in[2][0], m21=in[2][1], m22=in[2][2];
    out[0][0] = float(m11*m22 - m12*m21); out[0][1] = float(m12*m20 - m10*m22); out[0][2] = float(m10*m21 - m11*m20);
    out[1][0] = float(m02*m21 - m01*m22); out[1][1] = float(m00*m22 - m02*m20); out[1][2] = float(m01*m20 - m00*m21);
    out[2][0] = float(m01*m12 - m02*m11); out[2][1] = float(m02*m10 - m00*m12); out[2][2] = float(m00*m11 - m01*m10);
}

inline float Vx3DMatrixNorm(const VxMatrix &M, bool isOneNorm) {
    // Only the linear 3x3 participates: columns for one norm, rows for infinity norm.
    double maxNorm = 0.0;
    for (int j = 0; j < 3; ++j) {
        double sum = 0.0;
        for (int i = 0; i < 3; ++i)
            sum += fabsf(isOneNorm ? M[i][j] : M[j][i]);
        if (sum > maxNorm) maxNorm = sum;
    }
    return float(maxNorm);
}

inline double VxMatrixPolarDot3(const double *a, const double *b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline int VxMatrixPolarMaxColumn(const double (&m)[3][3]) {
    double maximum = 0.0;
    int column = -1;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double magnitude = fabs(m[i][j]);
            if (magnitude > maximum) {
                maximum = magnitude;
                column = j;
            }
        }
    }
    return column;
}

inline void VxMatrixPolarMakeReflector(double (&v)[3]) {
    const double length = hypot(hypot(v[0], v[1]), v[2]);
    if (length == 0.0) {
        return;
    }
    const double x = v[0] / length;
    const double y = v[1] / length;
    const double z = v[2] / length + (v[2] < 0.0 ? -1.0 : 1.0);
    const double scale = sqrt(2.0 / (x * x + y * y + z * z));
    v[0] = x * scale;
    v[1] = y * scale;
    v[2] = z * scale;
}

inline void VxMatrixPolarReflectColumns(double (&m)[3][3], const double (&u)[3]) {
    const double vector[3] = {u[0], u[1], u[2]};
    for (int j = 0; j < 3; ++j) {
        const double column[3] = {m[0][j], m[1][j], m[2][j]};
        const double scale = VxMatrixPolarDot3(column, vector);
        for (int i = 0; i < 3; ++i) {
            m[i][j] -= scale * vector[i];
        }
    }
}

inline void VxMatrixPolarReflectRows(double (&m)[3][3], const double (&u)[3]) {
    const double vector[3] = {u[0], u[1], u[2]};
    for (int i = 0; i < 3; ++i) {
        const double scale = VxMatrixPolarDot3(m[i], vector);
        for (int j = 0; j < 3; ++j) {
            m[i][j] -= scale * vector[j];
        }
    }
}

inline void VxMatrixPolarOrthogonalRank1(double (&m)[3][3], double (&q)[3][3]) {
    double work[3][3];
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) work[i][j] = m[i][j];
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) q[i][j] = i == j ? 1.0 : 0.0;
    const int column = VxMatrixPolarMaxColumn(work);
    if (column < 0) return;
    double u[3] = {work[0][column], work[1][column], work[2][column]};
    VxMatrixPolarMakeReflector(u);
    VxMatrixPolarReflectColumns(work, u);
    double v[3] = {work[2][0], work[2][1], work[2][2]};
    VxMatrixPolarMakeReflector(v);
    VxMatrixPolarReflectRows(work, v);
    // Choose a proper completion on the unused axis so quaternion callers can represent Q.
    if (work[2][2] < 0.0) q[0][0] = q[2][2] = -1.0;
    VxMatrixPolarReflectColumns(q, u);
    VxMatrixPolarReflectRows(q, v);
    if (&m != &q) for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m[i][j] = work[i][j];
}

inline void VxMatrixPolarOrthogonalRank2(double (&m)[3][3], const double (&adjointTranspose)[3][3], double (&q)[3][3]) {
    const int column = VxMatrixPolarMaxColumn(adjointTranspose);
    if (column < 0) { VxMatrixPolarOrthogonalRank1(m, q); return; }
    double work[3][3];
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) work[i][j] = m[i][j];
    double u[3] = {adjointTranspose[0][column], adjointTranspose[1][column], adjointTranspose[2][column]};
    VxMatrixPolarMakeReflector(u);
    VxMatrixPolarReflectColumns(work, u);
    double v[3] = {work[0][1]*work[1][2] - work[0][2]*work[1][1],
                   work[0][2]*work[1][0] - work[0][0]*work[1][2],
                   work[0][0]*work[1][1] - work[0][1]*work[1][0]};
    VxMatrixPolarMakeReflector(v);
    VxMatrixPolarReflectRows(work, v);
    const double w = work[0][0], z = work[1][1], x = work[1][0], y = work[0][1];
    if (x*y >= w*z) {
        const double c = z - w, s = x + y, length = hypot(c, s);
        q[1][1] = c/length; q[0][0] = -q[1][1]; q[1][0] = q[0][1] = s/length;
    } else {
        const double c = w + z, s = x - y, length = hypot(c, s);
        q[0][0] = q[1][1] = c/length; q[1][0] = s/length; q[0][1] = -q[1][0];
    }
    q[0][2] = q[1][2] = q[2][0] = q[2][1] = 0.0;
    q[2][2] = x*y >= w*z ? -1.0 : 1.0;
    VxMatrixPolarReflectColumns(q, u);
    VxMatrixPolarReflectRows(q, v);
    if (&m != &q) for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m[i][j] = work[i][j];
}

inline float Vx3DMatrixPolarDecomposition(const VxMatrix &M_in, VxMatrix &Q, VxMatrix &S) {
    // Work on the transposed linear part; neither output may overwrite the input yet.
    double input[3][3], iterate[3][3];
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            input[row][column] = M_in[row][column];
            iterate[column][row] = input[row][column];
        }
    }
    const double originalDeterminant = VxMatrixInverseDeterminant(M_in);
    float determinant = 0.0f;
    bool firstIteration = true;
    for (;;) {
        if (!isfinite(originalDeterminant)) {
            determinant = static_cast<float>(originalDeterminant);
            break;
        }

        double maximum = 0.0;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                const double magnitude = fabs(iterate[row][column]);
                if (magnitude > maximum) {
                    maximum = magnitude;
                }
            }
        }
        // Uniform binary scaling conditions the Newton step without rounding its inputs.
        int exponent = 0;
        frexp(maximum, &exponent);
        double scaled[3][3], cofactors[3][3];
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                scaled[row][column] = ldexp(iterate[row][column], -exponent);
            }
        }
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                const int r0 = (row + 1) % 3, r1 = (row + 2) % 3;
                const int c0 = (column + 1) % 3, c1 = (column + 2) % 3;
                cofactors[row][column] = scaled[r0][c0] * scaled[r1][c1] - scaled[r0][c1] * scaled[r1][c0];
            }
        }
        const double scaledDeterminant = firstIteration
            ? ldexp(originalDeterminant, -3 * exponent)
            : VxMatrixPolarDot3(scaled[0], cofactors[0]);
        if (originalDeterminant == 0.0) {
            VxMatrixPolarOrthogonalRank2(scaled, cofactors, iterate);
            break;
        }

        double oneNorm = 0.0, infinityNorm = 0.0;
        double cofactorOneNorm = 0.0, cofactorInfinityNorm = 0.0;
        for (int i = 0; i < 3; ++i) {
            double columnSum = 0.0, rowSum = 0.0;
            double cofactorColumnSum = 0.0, cofactorRowSum = 0.0;
            for (int j = 0; j < 3; ++j) {
                columnSum += fabs(scaled[j][i]);
                rowSum += fabs(scaled[i][j]);
                cofactorColumnSum += fabs(cofactors[j][i]);
                cofactorRowSum += fabs(cofactors[i][j]);
            }
            if (columnSum > oneNorm) {
                oneNorm = columnSum;
            }
            if (rowSum > infinityNorm) {
                infinityNorm = rowSum;
            }
            if (cofactorColumnSum > cofactorOneNorm) {
                cofactorOneNorm = cofactorColumnSum;
            }
            if (cofactorRowSum > cofactorInfinityNorm) {
                cofactorInfinityNorm = cofactorRowSum;
            }
        }
        const double gamma = sqrt(sqrt(cofactorInfinityNorm / infinityNorm)
                                * sqrt(cofactorOneNorm / oneNorm) / fabs(scaledDeterminant));
        double difference = 0.0, norm = 0.0;
        for (int column = 0; column < 3; ++column) {
            double columnDifference = 0.0, columnNorm = 0.0;
            for (int row = 0; row < 3; ++row) {
                const double next = 0.5 * (gamma * scaled[row][column]
                                         + cofactors[row][column] / (gamma * scaledDeterminant));
                columnDifference += fabs(iterate[row][column] - next);
                columnNorm += fabs(next);
                iterate[row][column] = next;
            }
            if (columnDifference > difference) {
                difference = columnDifference;
            }
            if (columnNorm > norm) {
                norm = columnNorm;
            }
        }
        determinant = static_cast<float>(ldexp(scaledDeterminant, 3 * exponent));
        firstIteration = false;
        if (difference <= norm * 1e-6 || !isfinite(norm)) {
            break;
        }
    }

    double stretch[3][3];
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            const double inputColumn[3] = {input[0][column], input[1][column], input[2][column]};
            stretch[row][column] = VxMatrixPolarDot3(iterate[row], inputColumn);
        }
    }
    Q.SetIdentity();
    S.SetIdentity();
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            Q[row][column] = static_cast<float>(iterate[column][row]);
        }
    }
    for (int row = 0; row < 3; ++row) {
        for (int column = row; column < 3; ++column) {
            S[row][column] = S[column][row] = static_cast<float>(0.5 * (stretch[row][column] + stretch[column][row]));
        }
    }
    return determinant;
}

inline VxVector Vx3DMatrixSpectralDecomposition(const VxMatrix &S_in, VxMatrix &U_out) {
    // 0x2429BC30 uses cyclic off-diagonals [yz,zx,xy] and sweeps 2,1,0.
    // Snapshot before writing U, including when both matrices are the same.
    // Columns of U are eigenvectors; a repeated eigenspace has no unique basis.
    double diagonal[3] = {S_in[0][0], S_in[1][1], S_in[2][2]};
    double off[3] = {S_in[1][2], S_in[2][0], S_in[0][1]};
    double basis[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    for (int sweep = 0; sweep < 20; ++sweep) {
        if (fabs(off[2]) + fabs(off[1]) + fabs(off[0]) == 0.0) break;
        for (int k = 2; k >= 0; --k) {
            const int p = (k+1)%3, q = (p+1)%3;
            const double magnitude = fabs(off[k]);
            if (!(magnitude > 0.0)) continue;
            const double difference = diagonal[q] - diagonal[p];
            double tangent;
            if (magnitude*100.0 + fabs(difference) == fabs(difference)) tangent = off[k] / difference;
            else {
                const double theta = 0.5*difference / off[k];
                tangent = 1.0 / (hypot(theta, 1.0) + fabs(theta));
                if (theta < 0.0) tangent = -tangent;
            }
            const double cosine = 1.0 / hypot(tangent, 1.0);
            const double sine = cosine*tangent;
            const double tau = sine / (cosine+1.0);
            const double shift = tangent*off[k];
            off[k] = 0.0;
            diagonal[p] -= shift;
            diagonal[q] += shift;
            const double oldQ = off[q];
            off[q] = oldQ - (tau*oldQ + off[p])*sine;
            off[p] = (oldQ - tau*off[p])*sine + off[p];
            for (int row = 2; row >= 0; --row) {
                const double a = basis[row][p], b = basis[row][q];
                basis[row][p] = a - (a*tau+b)*sine;
                basis[row][q] = (a-b*tau)*sine+b;
            }
        }
    }
    U_out.SetIdentity();
    for (int row = 0; row < 3; ++row) for (int col = 0; col < 3; ++col) U_out[row][col] = float(basis[row][col]);
    return VxVector(float(diagonal[0]), float(diagonal[1]), float(diagonal[2]));
}

// ---------- Matrix decomposition functions ----------

inline void Vx3DDecomposeMatrix(const VxMatrix &A, VxQuaternion &Quat, VxVector &Pos, VxVector &Scale) {
    Pos = VxVector(A[3][0], A[3][1], A[3][2]);
    VxMatrix unitRows;
    Vx3DNormalizeRotationRows(A, unitRows);
    Quat.FromMatrix(unitRows, TRUE, TRUE);
    // Keep the products until the final row projection: a finite result can
    // follow an overflowing partial sum or several subnormal products.
    for (int row = 0; row < 3; ++row)
        Scale[row] = VxMatrixAffineSum(double(unitRows[row][0])*A[row][0],
                                      double(unitRows[row][1])*A[row][1],
                                      double(unitRows[row][2])*A[row][2], 0.0);
}

inline float Vx3DDecomposeMatrixTotal(const VxMatrix &A, VxQuaternion &Quat, VxVector &Pos, VxVector &Scale, VxQuaternion &URot) {
    Pos = VxVector(A[3][0], A[3][1], A[3][2]);
    VxMatrix Q, S;
    float det = Vx3DMatrixPolarDecomposition(A, Q, S);
    if (det < 0.0f) {
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                Q[i][j] = -Q[i][j];
        det = -1.0f;
    } else {
        det = 1.0f;
    }
    Quat = Vx3DQuaternionFromMatrix(Q);
    VxMatrix U;
    Scale = Vx3DMatrixSpectralDecomposition(S, U);
    URot = Vx3DQuaternionFromMatrix(U);
    // Snuggle rewrites its quaternion argument when exactly two scales are
    // equal. The original multiplies that rewritten value, so the stretch
    // axis no longer matches Scale; compose with the unmodified rotation.
    VxQuaternion snuggleInput = URot;
    VxQuaternion snuggleQuat = Vx3DQuaternionSnuggle(&snuggleInput, &Scale);
    URot = Vx3DQuaternionMultiply(URot, snuggleQuat);
    return det;
}

inline float Vx3DDecomposeMatrixTotalPtr(const VxMatrix &A, VxQuaternion *Quat, VxVector *Pos, VxVector *Scale, VxQuaternion *URot) {
    if (Pos) *Pos = VxVector(A[3][0], A[3][1], A[3][2]);
    if (!Quat && !Scale && !URot) return 1.0f;
    VxMatrix Q, S;
    float det = Vx3DMatrixPolarDecomposition(A, Q, S);
    if (det < 0.0f) {
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                Q[i][j] = -Q[i][j];
        det = -1.0f;
    } else {
        det = 1.0f;
    }
    if (Quat) *Quat = Vx3DQuaternionFromMatrix(Q);
    if (Scale || URot) {
        VxMatrix U;
        VxVector tempScale = Vx3DMatrixSpectralDecomposition(S, U);
        VxQuaternion tempURot = Vx3DQuaternionFromMatrix(U);
        // Compose with the unmodified rotation; see Vx3DDecomposeMatrixTotal.
        VxQuaternion snuggleInput = tempURot;
        VxQuaternion snuggleQuat = Vx3DQuaternionSnuggle(&snuggleInput, &tempScale);
        if (URot) *URot = Vx3DQuaternionMultiply(tempURot, snuggleQuat);
        if (Scale) *Scale = tempScale;
    }
    return det;
}

// ---------- Matrix interpolation ----------

inline void Vx3DInterpolateMatrixNoScale(float step, VxMatrix &Res, const VxMatrix &A, const VxMatrix &B) {
    // Preserve the selected endpoint, including shear and singular matrices,
    // without letting the unused endpoint's decomposition contaminate it.
    if (step == 0.0f) { Res = A; return; }
    if (step == 1.0f) { Res = B; return; }
    VxQuaternion quatA, quatB;
    VxVector posA, posB, scaleA, scaleB;
    Vx3DDecomposeMatrix(A, quatA, posA, scaleA);
    Vx3DDecomposeMatrix(B, quatB, posB, scaleB);
    VxQuaternion rotation = Slerp(step, quatA, quatB);
    VxVector position, scale;
    // Float differences can overflow even when the interpolated value fits.
    // Retain packed SIMD arithmetic for all six interpolated components.
#if defined(VX_SIMD_SSE2)
    const __m128d t = _mm_set1_pd(step);
    const __m128d pa = _mm_cvtps_pd(_mm_castsi128_ps(_mm_loadl_epi64(reinterpret_cast<const __m128i *>(&posA.x))));
    const __m128d pb = _mm_cvtps_pd(_mm_castsi128_ps(_mm_loadl_epi64(reinterpret_cast<const __m128i *>(&posB.x))));
    const __m128d sa = _mm_cvtps_pd(_mm_castsi128_ps(_mm_loadl_epi64(reinterpret_cast<const __m128i *>(&scaleA.x))));
    const __m128d sb = _mm_cvtps_pd(_mm_castsi128_ps(_mm_loadl_epi64(reinterpret_cast<const __m128i *>(&scaleB.x))));
    const __m128d za = _mm_cvtps_pd(_mm_unpacklo_ps(_mm_load_ss(&posA.z), _mm_load_ss(&scaleA.z)));
    const __m128d zb = _mm_cvtps_pd(_mm_unpacklo_ps(_mm_load_ss(&posB.z), _mm_load_ss(&scaleB.z)));
    const __m128 pxy = _mm_cvtpd_ps(_mm_add_pd(pa, _mm_mul_pd(_mm_sub_pd(pb, pa), t)));
    const __m128 sxy = _mm_cvtpd_ps(_mm_add_pd(sa, _mm_mul_pd(_mm_sub_pd(sb, sa), t)));
    const __m128 zPair = _mm_cvtpd_ps(_mm_add_pd(za, _mm_mul_pd(_mm_sub_pd(zb, za), t)));
    VxSIMDStoreFloat3(&position.x, _mm_shuffle_ps(pxy, zPair, _MM_SHUFFLE(0,0,1,0)));
    VxSIMDStoreFloat3(&scale.x, _mm_shuffle_ps(sxy, zPair, _MM_SHUFFLE(1,1,1,0)));
#else
    for (int i = 0; i < 3; ++i) {
        position[i] = float(double(posA[i]) + (double(posB[i])-posA[i])*step);
        scale[i] = float(double(scaleA[i]) + (double(scaleB[i])-scaleA[i])*step);
    }
#endif
    rotation.Normalize();
    const double x=rotation.x, y=rotation.y, z=rotation.z, w=rotation.w;
    const double xx=x*x, yy=y*y, zz=z*z, ww=w*w, xy=y*x, wz=w*z;
    const float xz=static_cast<float>(z*x), wx=static_cast<float>(w*x);
    const float yz=static_cast<float>(z*y), wy=static_cast<float>(w*y);
    Res.SetIdentity();
    Res[0][0]=static_cast<float>(ww+xx-yy-zz); Res[0][1]=static_cast<float>(2*xy-2*wz); Res[0][2]=2*wy+2*xz;
    Res[1][0]=static_cast<float>(2*wz+2*xy); Res[1][1]=static_cast<float>(ww-xx+yy-zz); Res[1][2]=2*yz-2*wx;
    Res[2][0]=2*xz-2*wy; Res[2][1]=2*yz+2*wx; Res[2][2]=static_cast<float>(ww-xx-yy+zz);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) Res[i][j] *= scale[i];
    Res[3][0]=position.x; Res[3][1]=position.y; Res[3][2]=position.z;
}

inline void Vx3DInterpolateMatrix(float step, VxMatrix &Res, const VxMatrix &A, const VxMatrix &B) {
    // Both original exports alias 0x2429A9B0, including scale interpolation.
    Vx3DInterpolateMatrixNoScale(step, Res, A, B);
}

// =============================================================================
// Part 2 - SIMD-Accelerated Matrix Operations
// =============================================================================

#if defined(VX_SIMD_SSE)

#include "VxSIMD.h"

VX_SIMD_INLINE __m128 VxSIMDTransformVec3Rows(__m128 m0, __m128 m1, __m128 m2, __m128 m3, const VxVector *src) noexcept {
    alignas(16) float rows[16];
    _mm_storeu_ps(rows, m0);
    _mm_storeu_ps(rows + 4, m1);
    _mm_storeu_ps(rows + 8, m2);
    _mm_storeu_ps(rows + 12, m3);
    return VxSIMDMatrixMultiplyVector3(rows, VxSIMDLoadFloat3(&src->x));
}

VX_SIMD_INLINE __m128 VxSIMDRotateVec3Rows(__m128 m0, __m128 m1, __m128 m2, const VxVector *src) noexcept {
    alignas(16) float rows[12];
    _mm_storeu_ps(rows, m0);
    _mm_storeu_ps(rows + 4, m1);
    _mm_storeu_ps(rows + 8, m2);
    return VxSIMDMatrixRotateVector3(rows, VxSIMDLoadFloat3(&src->x));
}

VX_SIMD_INLINE XBOOL VxSIMDIsPureTranslationMatrix(const VxMatrix *mat) noexcept {
    const __m128 row0 = _mm_loadu_ps(&(*mat)[0][0]);
    const __m128 row1 = _mm_loadu_ps(&(*mat)[1][0]);
    const __m128 row2 = _mm_loadu_ps(&(*mat)[2][0]);
    const __m128 row3 = _mm_loadu_ps(&(*mat)[3][0]);

    const __m128 eq0 = _mm_cmpeq_ps(row0, VX_SIMD_IDENTITY_R0);
    const __m128 eq1 = _mm_cmpeq_ps(row1, VX_SIMD_IDENTITY_R1);
    const __m128 eq2 = _mm_cmpeq_ps(row2, VX_SIMD_IDENTITY_R2);
    const __m128 wEq = _mm_cmpeq_ps(
        _mm_shuffle_ps(row3, row3, _MM_SHUFFLE(3, 3, 3, 3)),
        _mm_set1_ps(1.0f));

    return (_mm_movemask_ps(eq0) == 0xF) &&
           (_mm_movemask_ps(eq1) == 0xF) &&
           (_mm_movemask_ps(eq2) == 0xF) &&
           ((_mm_movemask_ps(wEq) & 0x1) != 0);
}

VX_SIMD_INLINE __m128d VxSIMDMatrixAffineSum(__m128d x, __m128d y, __m128d z, __m128d translation) noexcept {
    return _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), translation);
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixM(VxMatrix *result, const VxMatrix *a, const VxMatrix *b) noexcept {
    if (VxSIMDIsPureTranslationMatrix(a) && VxSIMDIsPureTranslationMatrix(b)) {
        const float tx = (*a)[3][0] + (*b)[3][0];
        const float ty = (*a)[3][1] + (*b)[3][1];
        const float tz = (*a)[3][2] + (*b)[3][2];

        _mm_storeu_ps(&(*result)[0][0], VX_SIMD_IDENTITY_R0);
        _mm_storeu_ps(&(*result)[1][0], VX_SIMD_IDENTITY_R1);
        _mm_storeu_ps(&(*result)[2][0], VX_SIMD_IDENTITY_R2);
        _mm_storeu_ps(&(*result)[3][0], _mm_set_ps(1.0f, tz, ty, tx));
        return;
    }

    const __m128d a0xy = _mm_cvtps_pd(_mm_loadu_ps(&(*a)[0][0]));
    const __m128d a1xy = _mm_cvtps_pd(_mm_loadu_ps(&(*a)[1][0]));
    const __m128d a2xy = _mm_cvtps_pd(_mm_loadu_ps(&(*a)[2][0]));
    const __m128d a3xy = _mm_cvtps_pd(_mm_loadu_ps(&(*a)[3][0]));
    const __m128d a0z = _mm_set_pd(0.0, double((*a)[0][2]));
    const __m128d a1z = _mm_set_pd(0.0, double((*a)[1][2]));
    const __m128d a2z = _mm_set_pd(0.0, double((*a)[2][2]));
    const __m128d a3z = _mm_set_pd(0.0, double((*a)[3][2]));
    VxMatrix temp;
    VxMatrix *out = ((result == a) || (result == b)) ? &temp : result;

    for (int i = 0; i < 4; ++i) {
        const __m128d bx = _mm_set1_pd(double((*b)[i][0]));
        const __m128d by = _mm_set1_pd(double((*b)[i][1]));
        const __m128d bz = _mm_set1_pd(double((*b)[i][2]));
        const __m128d xy = VxSIMDMatrixAffineSum(_mm_mul_pd(a0xy, bx), _mm_mul_pd(a1xy, by),
            _mm_mul_pd(a2xy, bz), i == 3 ? a3xy : _mm_setzero_pd());
        const __m128d z = VxSIMDMatrixAffineSum(_mm_mul_pd(a0z, bx), _mm_mul_pd(a1z, by),
            _mm_mul_pd(a2z, bz), i == 3 ? a3z : _mm_setzero_pd());
        _mm_storeu_ps(&(*out)[i][0], _mm_movelh_ps(_mm_cvtpd_ps(xy), _mm_cvtpd_ps(z)));
    }

    // Enforce 3D transformation constraints
    (*out)[0][3] = 0.0f;
    (*out)[1][3] = 0.0f;
    (*out)[2][3] = 0.0f;
    (*out)[3][3] = 1.0f;

    if (out != result) {
        *result = *out;
    }
}

VX_SIMD_INLINE double VxSIMDInverseDeterminant(const VxMatrix *mat) noexcept {
    // Evaluate the first two cofactors together; the third occupies one lane.
    const __m128d positiveXY = _mm_mul_pd(
        _mm_set_pd((*mat)[1][2], (*mat)[1][1]),
        _mm_set_pd((*mat)[2][0], (*mat)[2][2]));
    const __m128d negativeXY = _mm_mul_pd(
        _mm_set_pd((*mat)[1][0], (*mat)[1][2]),
        _mm_set_pd((*mat)[2][2], (*mat)[2][1]));
    const __m128d cofactorXY = _mm_sub_pd(positiveXY, negativeXY);
    const __m128d termsXY = _mm_mul_pd(cofactorXY, _mm_set_pd((*mat)[0][1], (*mat)[0][0]));
    const __m128d cofactorZ = _mm_sub_sd(
        _mm_mul_sd(_mm_set_sd((*mat)[1][0]), _mm_set_sd((*mat)[2][1])),
        _mm_mul_sd(_mm_set_sd((*mat)[1][1]), _mm_set_sd((*mat)[2][0])));
    const __m128d sumXY = _mm_add_sd(termsXY, _mm_unpackhi_pd(termsXY, termsXY));
    return _mm_cvtsd_f64(_mm_add_sd(sumXY, _mm_mul_sd(_mm_set_sd((*mat)[0][2]), cofactorZ)));
}

VX_SIMD_INLINE float VxSIMDDeterminant3x3(const VxMatrix *mat) noexcept {
    return static_cast<float>(VxSIMDInverseDeterminant(mat));
}

VX_SIMD_INLINE void VxSIMDInverseAffineMatrix(VxMatrix *result, const VxMatrix *mat) noexcept {
    const double determinant = VxSIMDInverseDeterminant(mat);
    if (determinant == 0.0) {
        return;
    }
    double x[10] = {}, y[10] = {}, z[10] = {}, w[10] = {};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            const int i = (column + 1) % 3, j = (column + 2) % 3;
            const int k = (row + 1) % 3, l = (row + 2) % 3;
            const int index = row * 3 + column;
            x[index] = (*mat)[i][k];
            y[index] = (*mat)[j][l];
            z[index] = (*mat)[i][l];
            w[index] = (*mat)[j][k];
        }
    }
    const __m128d divisor = _mm_set1_pd(determinant);
    double linear[10];
    for (int i = 0; i < 10; i += 2) {
        const __m128d cofactor = _mm_sub_pd(_mm_mul_pd(_mm_loadu_pd(x + i), _mm_loadu_pd(y + i)),
            _mm_mul_pd(_mm_loadu_pd(z + i), _mm_loadu_pd(w + i)));
        _mm_storeu_pd(linear + i, _mm_div_pd(cofactor, divisor));
    }
    const __m128d translatedXY = _mm_add_pd(
        _mm_add_pd(_mm_mul_pd(_mm_set1_pd((*mat)[3][0]), _mm_loadu_pd(linear)),
                   _mm_mul_pd(_mm_set1_pd((*mat)[3][1]), _mm_loadu_pd(linear + 3))),
        _mm_mul_pd(_mm_set1_pd((*mat)[3][2]), _mm_loadu_pd(linear + 6)));
    const double translatedZ = (*mat)[3][0] * linear[2] + (*mat)[3][1] * linear[5] + (*mat)[3][2] * linear[8];
    VxMatrix temp;
    temp.SetIdentity();
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            temp[row][column] = static_cast<float>(linear[row * 3 + column]);
        }
    }
    const __m128 translationXY = _mm_cvtpd_ps(_mm_sub_pd(_mm_setzero_pd(), translatedXY));
    _mm_storel_pi(reinterpret_cast<__m64 *>(&temp[3][0]), translationXY);
    temp[3][2] = static_cast<float>(-translatedZ);
    *result = temp;
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixM4(VxMatrix *result, const VxMatrix *a, const VxMatrix *b) noexcept {
    const float *ap = static_cast<const float *>(static_cast<const void *>(*a));
    const float *bp = static_cast<const float *>(static_cast<const void *>(*b));

    const __m128 a0 = _mm_loadu_ps(ap + 0);
    const __m128 a1 = _mm_loadu_ps(ap + 4);
    const __m128 a2 = _mm_loadu_ps(ap + 8);
    const __m128 a3 = _mm_loadu_ps(ap + 12);

    VxMatrix temp;
    VxMatrix *out = ((result == a) || (result == b)) ? &temp : result;
    for (int i = 0; i < 4; ++i) {
        const __m128 bRow = _mm_loadu_ps(bp + i * 4);
        const __m128 b_x = _mm_shuffle_ps(bRow, bRow, _MM_SHUFFLE(0, 0, 0, 0));
        const __m128 b_y = _mm_shuffle_ps(bRow, bRow, _MM_SHUFFLE(1, 1, 1, 1));
        const __m128 b_z = _mm_shuffle_ps(bRow, bRow, _MM_SHUFFLE(2, 2, 2, 2));
        const __m128 b_w = _mm_shuffle_ps(bRow, bRow, _MM_SHUFFLE(3, 3, 3, 3));

        // The original adds pairs, each step a float.
        const __m128 lo = _mm_add_ps(_mm_mul_ps(a0, b_x), _mm_mul_ps(a1, b_y));
        const __m128 hi = _mm_add_ps(_mm_mul_ps(a2, b_z), _mm_mul_ps(a3, b_w));
        _mm_storeu_ps(&(*out)[i][0], _mm_add_ps(lo, hi));
    }

    if (out != result) {
        *result = *out;
    }
}

VX_SIMD_INLINE void VxSIMDTransposeMatrixM(VxMatrix *result, const VxMatrix *a) noexcept {
    __m128 r0 = _mm_loadu_ps((const float *) &(*a)[0][0]);
    __m128 r1 = _mm_loadu_ps((const float *) &(*a)[1][0]);
    __m128 r2 = _mm_loadu_ps((const float *) &(*a)[2][0]);
    __m128 r3 = _mm_loadu_ps((const float *) &(*a)[3][0]);

    _MM_TRANSPOSE4_PS(r0, r1, r2, r3);

    VxMatrix temp;
    _mm_storeu_ps((float *) &temp[0][0], r0);
    _mm_storeu_ps((float *) &temp[1][0], r1);
    _mm_storeu_ps((float *) &temp[2][0], r2);
    _mm_storeu_ps((float *) &temp[3][0], r3);

    *result = temp;
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector(VxVector *result, const VxMatrix *mat, const VxVector *v) noexcept {
    const __m128d vx = _mm_set1_pd(double(v->x)), vy = _mm_set1_pd(double(v->y)), vz = _mm_set1_pd(double(v->z));
    const __m128d rows[4][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[3][0])), _mm_set_pd(0.0, double((*mat)[3][2]))}
    };
    __m128 parts[2];
    for (int half = 0; half < 2; ++half) {
        const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
        const __m128d sum = _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), rows[3][half]);
        parts[half] = _mm_cvtpd_ps(sum);
    }
    VxSIMDStoreFloat3(&result->x, _mm_movelh_ps(parts[0], parts[1]));
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4(VxVector4 *result, const VxMatrix *mat, const VxVector4 *v) noexcept {
    const __m128d vx = _mm_set1_pd(double(v->x)), vy = _mm_set1_pd(double(v->y));
    const __m128d vz = _mm_set1_pd(double(v->z)), vw = _mm_set1_pd(double(v->w));
    __m128d rows[4][2];
    for (int r = 0; r < 4; ++r) {
        const __m128 row = _mm_loadu_ps(&(*mat)[r][0]);
        rows[r][0] = _mm_cvtps_pd(row);
        rows[r][1] = _mm_cvtps_pd(_mm_movehl_ps(row, row));
    }
    __m128 parts[2];
    for (int half = 0; half < 2; ++half) {
        const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy);
        const __m128d z = _mm_mul_pd(rows[2][half], vz), w = _mm_mul_pd(rows[3][half], vw);
        const __m128d sum = _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), w);
        parts[half] = _mm_cvtpd_ps(sum);
    }
    VxSIMDStoreFloat4(&result->x, _mm_movelh_ps(parts[0], parts[1]));
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4FromVector3(VxVector4 *result, const VxMatrix *mat, const VxVector *v) noexcept {
    const VxVector4 point(v->x, v->y, v->z, 1.0f);
    VxSIMDMultiplyMatrixVector4(result, mat, &point);
}

VX_SIMD_INLINE void VxSIMDMatrixIdentity(VxMatrix *mat) noexcept {
    _mm_storeu_ps(&(*mat)[0][0], VX_SIMD_IDENTITY_R0);
    _mm_storeu_ps(&(*mat)[1][0], VX_SIMD_IDENTITY_R1);
    _mm_storeu_ps(&(*mat)[2][0], VX_SIMD_IDENTITY_R2);
    _mm_storeu_ps(&(*mat)[3][0], VX_SIMD_IDENTITY_R3);
}

VX_SIMD_INLINE void VxSIMDRotateVectorM(VxVector *result, const VxMatrix *mat, const VxVector *v) noexcept {
    const __m128d vx = _mm_set1_pd(double(v->x)), vy = _mm_set1_pd(double(v->y)), vz = _mm_set1_pd(double(v->z));
    const __m128d rows[3][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))}
    };
    __m128 parts[2];
    for (int half = 0; half < 2; ++half) {
        const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
        const __m128d sum = _mm_add_pd(_mm_add_pd(x, y), z);
        parts[half] = _mm_cvtpd_ps(sum);
    }
    VxSIMDStoreFloat3(&result->x, _mm_movelh_ps(parts[0], parts[1]));
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVectorMany(VxVector *resultVectors, const VxMatrix *mat, const VxVector *vectors, int count, int stride) noexcept {
    if (count <= 0) return;
    const __m128d rows[4][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[3][0])), _mm_set_pd(0.0, double((*mat)[3][2]))}
    };
    const char *srcPtr = reinterpret_cast<const char *>(vectors);
    char *dstPtr = reinterpret_cast<char *>(resultVectors);
    for (;;) {
        const VxVector *srcVec = reinterpret_cast<const VxVector *>(srcPtr);
        VxVector *dstVec = reinterpret_cast<VxVector *>(dstPtr);
        const __m128d vx = _mm_set1_pd(double(srcVec->x)), vy = _mm_set1_pd(double(srcVec->y)), vz = _mm_set1_pd(double(srcVec->z));
        __m128 parts[2];
        for (int half = 0; half < 2; ++half) {
            const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
            const __m128d sum = _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), rows[3][half]);
            parts[half] = _mm_cvtpd_ps(sum);
        }
        VxSIMDStoreFloat3(&dstVec->x, _mm_movelh_ps(parts[0], parts[1]));
        if (--count == 0) break;
        srcPtr += stride;
        dstPtr += stride;
    }
}

VX_SIMD_INLINE void VxSIMDRotateVectorMany(VxVector *resultVectors, const VxMatrix *mat, const VxVector *vectors, int count, int stride) noexcept {
    if (count <= 0) return;
    const __m128d rows[3][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))}
    };
    const char *srcPtr = reinterpret_cast<const char *>(vectors);
    char *dstPtr = reinterpret_cast<char *>(resultVectors);
    for (;;) {
        const VxVector *srcVec = reinterpret_cast<const VxVector *>(srcPtr);
        VxVector *dstVec = reinterpret_cast<VxVector *>(dstPtr);
        const __m128d vx = _mm_set1_pd(double(srcVec->x)), vy = _mm_set1_pd(double(srcVec->y)), vz = _mm_set1_pd(double(srcVec->z));
        __m128 parts[2];
        for (int half = 0; half < 2; ++half) {
            const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
            const __m128d sum = _mm_add_pd(_mm_add_pd(x, y), z);
            parts[half] = _mm_cvtpd_ps(sum);
        }
        VxSIMDStoreFloat3(&dstVec->x, _mm_movelh_ps(parts[0], parts[1]));
        if (--count == 0) break;
        srcPtr += stride;
        dstPtr += stride;
    }
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVectorStrided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept {
    if (count <= 0 || !dest || !src || !dest->Ptr || !src->Ptr) return;
    const unsigned int srcStride = src->Stride, destStride = dest->Stride;
    const char *srcPtr = static_cast<const char *>(src->Ptr);
    char *destPtr = static_cast<char *>(dest->Ptr);
    if (srcStride == sizeof(VxVector) && destStride == sizeof(VxVector)) {
        VxSIMDMultiplyMatrixVectorMany(
            reinterpret_cast<VxVector *>(destPtr),
            mat,
            reinterpret_cast<const VxVector *>(srcPtr),
            count,
            static_cast<int>(sizeof(VxVector)));
        return;
    }

    const __m128d rows[4][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[3][0])), _mm_set_pd(0.0, double((*mat)[3][2]))}
    };
    for (;;) {
        const VxVector *srcVec = reinterpret_cast<const VxVector *>(srcPtr);
        VxVector *dstVec = reinterpret_cast<VxVector *>(destPtr);
        const __m128d vx = _mm_set1_pd(double(srcVec->x)), vy = _mm_set1_pd(double(srcVec->y)), vz = _mm_set1_pd(double(srcVec->z));
        __m128 parts[2];
        for (int half = 0; half < 2; ++half) {
            const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
            const __m128d sum = _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), rows[3][half]);
            parts[half] = _mm_cvtpd_ps(sum);
        }
        VxSIMDStoreFloat3(&dstVec->x, _mm_movelh_ps(parts[0], parts[1]));
        if (--count == 0) break;
        srcPtr += srcStride;
        destPtr += destStride;
    }
}

VX_SIMD_INLINE void VxSIMDMultiplyMatrixVector4Strided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept {
    if (count <= 0 || !dest || !src || !dest->Ptr || !src->Ptr) return;
    const unsigned int srcStride = src->Stride, destStride = dest->Stride;
    const char *srcPtr = static_cast<const char *>(src->Ptr);
    char *destPtr = static_cast<char *>(dest->Ptr);
    __m128d rows[4][2];
    for (int r = 0; r < 4; ++r) {
        const __m128 row = _mm_loadu_ps(&(*mat)[r][0]);
        rows[r][0] = _mm_cvtps_pd(row);
        rows[r][1] = _mm_cvtps_pd(_mm_movehl_ps(row, row));
    }
    for (;;) {
        const VxVector *srcVec = reinterpret_cast<const VxVector *>(srcPtr);
        VxVector4 *dstVec = reinterpret_cast<VxVector4 *>(destPtr);
        const __m128d vx = _mm_set1_pd(double(srcVec->x)), vy = _mm_set1_pd(double(srcVec->y)), vz = _mm_set1_pd(double(srcVec->z));
        __m128 parts[2];
        for (int half = 0; half < 2; ++half) {
            const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
            const __m128d sum = _mm_add_pd(_mm_add_pd(_mm_add_pd(x, y), z), rows[3][half]);
            parts[half] = _mm_cvtpd_ps(sum);
        }
        VxSIMDStoreFloat4(&dstVec->x, _mm_movelh_ps(parts[0], parts[1]));
        if (--count == 0) break;
        srcPtr += srcStride;
        destPtr += destStride;
    }
}

VX_SIMD_INLINE void VxSIMDRotateVectorStrided(VxStridedData *dest, const VxStridedData *src, const VxMatrix *mat, int count) noexcept {
    if (count <= 0 || !dest || !src || !dest->Ptr || !src->Ptr) return;
    const unsigned int srcStride = src->Stride, destStride = dest->Stride;
    const char *source = static_cast<const char *>(src->Ptr);
    char *destination = static_cast<char *>(dest->Ptr);
    if (srcStride == sizeof(VxVector) && destStride == sizeof(VxVector)) {
        VxSIMDRotateVectorMany(reinterpret_cast<VxVector *>(destination), mat,
                              reinterpret_cast<const VxVector *>(source), count, sizeof(VxVector));
        return;
    }
    const __m128d rows[3][2] = {
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[0][0])), _mm_set_pd(0.0, double((*mat)[0][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[1][0])), _mm_set_pd(0.0, double((*mat)[1][2]))},
        {_mm_cvtps_pd(_mm_loadu_ps(&(*mat)[2][0])), _mm_set_pd(0.0, double((*mat)[2][2]))}
    };
    const char *srcPtr = source;
    char *dstPtr = destination;
    for (;;) {
        const VxVector *srcVec = reinterpret_cast<const VxVector *>(srcPtr);
        VxVector *dstVec = reinterpret_cast<VxVector *>(dstPtr);
        const __m128d vx = _mm_set1_pd(double(srcVec->x)), vy = _mm_set1_pd(double(srcVec->y)), vz = _mm_set1_pd(double(srcVec->z));
        __m128 parts[2];
        for (int half = 0; half < 2; ++half) {
            const __m128d x = _mm_mul_pd(rows[0][half], vx), y = _mm_mul_pd(rows[1][half], vy), z = _mm_mul_pd(rows[2][half], vz);
            const __m128d sum = _mm_add_pd(_mm_add_pd(x, y), z);
            parts[half] = _mm_cvtpd_ps(sum);
        }
        VxSIMDStoreFloat3(&dstVec->x, _mm_movelh_ps(parts[0], parts[1]));
        if (--count == 0) break;
        srcPtr += srcStride;
        dstPtr += destStride;
    }
}

#endif // VX_SIMD_SSE

#endif // VXMATRIX_INL
