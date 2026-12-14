/**
 * @file SIMDFeatureTest.cpp
 * @brief Tests for SIMD feature detection and infrastructure.
 *
 * Tests cover:
 * - CPU feature detection (VxDetectSIMDFeatures)
 * - Feature caching (VxGetSIMDFeatures)
 * - Aligned memory allocation (VxNewAligned/VxDeleteAligned)
 * - Dispatch table validity
 */

#include "XBuffer.h"
#include <gtest/gtest.h>
#include <cstdint>
#include <cstring>
#include "VxSIMD.h"
#include "VxAtomic.h"
#include "SIMDTestCommon.h"

//=============================================================================
// Feature Detection Tests
//=============================================================================

TEST(SIMDFeatureDetection, VxDetectSIMDFeatures_ReturnsValidStruct) {
    VxSIMDFeatures features = VxDetectSIMDFeatures();

    // On x86/x64, at minimum SSE/SSE2 should be available (baseline for 64-bit)
#if defined(VX_SIMD_X64)
    EXPECT_TRUE(features.SSE) << "SSE should be available on x64";
    EXPECT_TRUE(features.SSE2) << "SSE2 should be available on x64";
#endif

    // Advanced features imply their prerequisites
    if (features.SSE4_2) {
        EXPECT_TRUE(features.SSE4_1) << "SSE4.2 implies SSE4.1";
    }
    if (features.SSE4_1) {
        EXPECT_TRUE(features.SSSE3) << "SSE4.1 implies SSSE3";
    }
    if (features.SSSE3) {
        EXPECT_TRUE(features.SSE3) << "SSSE3 implies SSE3";
    }
    if (features.SSE3) {
        EXPECT_TRUE(features.SSE2) << "SSE3 implies SSE2";
    }
    if (features.AVX2) {
        EXPECT_TRUE(features.AVX) << "AVX2 implies AVX";
    }
    if (features.AVX512F) {
        EXPECT_TRUE(features.AVX2) << "AVX512F implies AVX2";
        EXPECT_TRUE(features.AVX) << "AVX512F implies AVX";
    }
}

TEST(SIMDFeatureDetection, VxGetSIMDFeatures_ReturnsCachedValue) {
    // Call multiple times - should return same reference
    const VxSIMDFeatures& ref1 = VxGetSIMDFeatures();
    const VxSIMDFeatures& ref2 = VxGetSIMDFeatures();

    EXPECT_EQ(&ref1, &ref2) << "VxGetSIMDFeatures should return cached reference";

    // Values should be identical
    EXPECT_EQ(ref1.SSE, ref2.SSE);
    EXPECT_EQ(ref1.SSE2, ref2.SSE2);
    EXPECT_EQ(ref1.SSE3, ref2.SSE3);
    EXPECT_EQ(ref1.AVX, ref2.AVX);
    EXPECT_EQ(ref1.AVX2, ref2.AVX2);
    EXPECT_EQ(ref1.FMA, ref2.FMA);
}

TEST(SIMDProvider, HardwareFeaturesStayIndependentOfExecutableModes) {
    const int saved = VxGetSIMDOverride();
    const VxSIMDFeatures features = VxDetectSIMDFeatures();
#if !defined(VX_SIMD_X86)
    EXPECT_FALSE(features.SSE);
    EXPECT_FALSE(features.SSE2);
    EXPECT_FALSE(features.SSSE3);
    EXPECT_FALSE(features.SSE4_1);
    EXPECT_FALSE(features.AVX);
    EXPECT_FALSE(features.AVX2);
#endif
    const int modes[] = {VX_SIMD_MODE_NONE, VX_SIMD_MODE_SSE2, VX_SIMD_MODE_SSSE3,
                         VX_SIMD_MODE_SSE4_1, VX_SIMD_MODE_AVX, VX_SIMD_MODE_AVX2, VX_SIMD_MODE_AUTO};
    const bool VxSIMDFeatures::*fields[] = {&VxSIMDFeatures::SSE, &VxSIMDFeatures::SSE2,
        &VxSIMDFeatures::SSE3, &VxSIMDFeatures::SSSE3, &VxSIMDFeatures::SSE4_1, &VxSIMDFeatures::SSE4_2,
        &VxSIMDFeatures::AVX, &VxSIMDFeatures::AVX2, &VxSIMDFeatures::FMA, &VxSIMDFeatures::AVX512F,
        &VxSIMDFeatures::XSAVE, &VxSIMDFeatures::OSXSAVE};
    for (int mode : modes) {
        EXPECT_TRUE(VxSetSIMDOverride(mode));
        EXPECT_EQ(VxGetSIMDOverride(), mode);
        const VxSIMDFeatures actual = VxDetectSIMDFeatures();
        for (const auto field : fields)
            EXPECT_EQ(actual.*field, features.*field) << mode;
        const int effective = VxGetSIMDEffectiveBackend();
        if (mode == VX_SIMD_MODE_NONE) {
            EXPECT_EQ(effective, VX_SIMD_MODE_NONE);
        } else {
#if defined(VX_SIMD_USE_SIMDE) && defined(VX_SIMD_SSE2)
            EXPECT_NE(effective, VX_SIMD_MODE_NONE);
            // Portable modes come from the compiled API, not CPUID.
            switch (effective) {
                case VX_SIMD_MODE_SSE2: break;
#if defined(VX_SIMD_SSSE3)
                case VX_SIMD_MODE_SSSE3: break;
#endif
#if defined(VX_SIMD_SSE4_1)
                case VX_SIMD_MODE_SSE4_1: break;
#endif
#if defined(VX_SIMD_AVX)
                case VX_SIMD_MODE_AVX: break;
#endif
#if defined(VX_SIMD_AVX2)
                case VX_SIMD_MODE_AVX2: break;
#endif
                default: ADD_FAILURE() << "Uncompiled portable mode " << effective;
            }
#else
            switch (effective) {
                case VX_SIMD_MODE_NONE: break;
                case VX_SIMD_MODE_SSE2: EXPECT_TRUE(features.SSE2); break;
                case VX_SIMD_MODE_SSSE3: EXPECT_TRUE(features.SSSE3); break;
                case VX_SIMD_MODE_SSE4_1: EXPECT_TRUE(features.SSE4_1); break;
                case VX_SIMD_MODE_AVX: EXPECT_TRUE(features.AVX); break;
                case VX_SIMD_MODE_AVX2: EXPECT_TRUE(features.AVX2); break;
                default: ADD_FAILURE() << "Invalid native mode " << effective;
            }
#endif
        }
    }
    EXPECT_TRUE(VxSetSIMDOverride(saved));
}

//=============================================================================
// Aligned Memory Tests
//=============================================================================

class SIMDAlignedMemoryTest : public ::testing::Test {
protected:
    void TearDown() override {
        for (void* ptr : m_allocated) {
            VxDeleteAligned(ptr);
        }
        m_allocated.Clear();
    }

    void* AllocAndTrack(size_t size, size_t alignment) {
        void* ptr = VxNewAligned(size, alignment);
        if (ptr) m_allocated.PushBack(ptr);
        return ptr;
    }

    XBuffer<void*> m_allocated;
};

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_ReturnsAligned16) {
    void* ptr = AllocAndTrack(64, 16);

    ASSERT_NE(ptr, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(ptr) % 16, 0)
        << "Pointer should be 16-byte aligned";
}

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_ReturnsAligned32) {
    void* ptr = AllocAndTrack(128, 32);

    ASSERT_NE(ptr, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(ptr) % 32, 0)
        << "Pointer should be 32-byte aligned";
}

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_ReturnsAligned64) {
    void* ptr = AllocAndTrack(256, 64);

    ASSERT_NE(ptr, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(ptr) % 64, 0)
        << "Pointer should be 64-byte aligned";
}

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_VariousSizes) {
    const size_t sizes[] = {1, 7, 15, 16, 31, 32, 63, 64, 100, 1000, 4096};
    const size_t alignments[] = {16, 32, 64};

    for (size_t align : alignments) {
        for (size_t size : sizes) {
            void* ptr = AllocAndTrack(size, align);
            ASSERT_NE(ptr, nullptr) << "Allocation failed for size=" << size << ", align=" << align;
            EXPECT_EQ(reinterpret_cast<uintptr_t>(ptr) % align, 0)
                << "Misaligned for size=" << size << ", align=" << align;

            // Write to all bytes to verify memory is usable
            std::memset(ptr, 0xAB, size);
        }
    }
}

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_ZeroSize) {
    // Zero size allocation behavior is implementation-defined
    // But we should not crash
    void* ptr = VxNewAligned(0, 16);
    // If returns non-null, it should still be aligned
    if (ptr) {
        EXPECT_EQ(reinterpret_cast<uintptr_t>(ptr) % 16, 0);
        VxDeleteAligned(ptr);
    }
}

TEST_F(SIMDAlignedMemoryTest, VxDeleteAligned_HandleNull) {
    void *before = VxNewAligned(32, 16);
    ASSERT_NE(before, nullptr);
    memset(before, 0x5a, 32);
    VxDeleteAligned(nullptr);
    for (int i = 0; i < 32; ++i)
        EXPECT_EQ(static_cast<unsigned char *>(before)[i], 0x5a);
    VxDeleteAligned(before);
    void *after = VxNewAligned(32, 16);
    ASSERT_NE(after, nullptr);
    EXPECT_EQ(reinterpret_cast<uintptr_t>(after) % 16, 0);
    VxDeleteAligned(after);
}

TEST_F(SIMDAlignedMemoryTest, VxNewAligned_MemoryIsWritable) {
    const size_t size = 1024;
    float* ptr = static_cast<float*>(AllocAndTrack(size * sizeof(float), 32));
    ASSERT_NE(ptr, nullptr);

    // Write pattern
    for (size_t i = 0; i < size; ++i) {
        ptr[i] = static_cast<float>(i * 1.5);
    }

    // Verify
    for (size_t i = 0; i < size; ++i) {
        EXPECT_FLOAT_EQ(ptr[i], static_cast<float>(i * 1.5));
    }
}

//=============================================================================
// SIMD Inline Function Availability Tests
// (Replaces the old dispatch table tests - verifies inline SIMD functions work)
//=============================================================================

#if defined(VX_SIMD_SSE)

TEST(SIMDInlineFunctions, VectorOperationsWork) {
    // Test that the inline SIMD vector functions are available and work correctly
    VxVector a(1.0f, 2.0f, 3.0f);
    VxVector b(4.0f, 5.0f, 6.0f);
    VxVector result;

    VxSIMDAddVector(&result, &a, &b);
    EXPECT_FLOAT_EQ(result.x, 5.0f);
    EXPECT_FLOAT_EQ(result.y, 7.0f);
    EXPECT_FLOAT_EQ(result.z, 9.0f);

    VxSIMDSubtractVector(&result, &a, &b);
    EXPECT_FLOAT_EQ(result.x, -3.0f);
    EXPECT_FLOAT_EQ(result.y, -3.0f);
    EXPECT_FLOAT_EQ(result.z, -3.0f);

    VxSIMDScaleVector(&result, &a, 2.0f);
    EXPECT_FLOAT_EQ(result.x, 2.0f);
    EXPECT_FLOAT_EQ(result.y, 4.0f);
    EXPECT_FLOAT_EQ(result.z, 6.0f);

    float dot = VxSIMDDotVector(&a, &b);
    EXPECT_FLOAT_EQ(dot, 32.0f);  // 1*4 + 2*5 + 3*6 = 32

    float len = VxSIMDLengthVector(&a);
    EXPECT_NEAR(len, std::sqrt(14.0f), 1e-5f);  // sqrt(1+4+9)
}

TEST(SIMDInlineFunctions, MatrixOperationsWork) {
    VxMatrix identity;
    VxSIMDMatrixIdentity(&identity);

    // Verify identity matrix
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            float expected = (i == j) ? 1.0f : 0.0f;
            EXPECT_FLOAT_EQ(identity[i][j], expected);
        }
    }

    // Test matrix-vector multiply with identity
    VxVector v(1.0f, 2.0f, 3.0f);
    VxVector result;
    VxSIMDMultiplyMatrixVector(&result, &identity, &v);
    EXPECT_FLOAT_EQ(result.x, v.x);
    EXPECT_FLOAT_EQ(result.y, v.y);
    EXPECT_FLOAT_EQ(result.z, v.z);
}

TEST(SIMDInlineFunctions, QuaternionOperationsWork) {
    VxQuaternion identity(0.0f, 0.0f, 0.0f, 1.0f);
    VxQuaternion q = identity;

    VxSIMDNormalizeQuaternion(&q);
    float len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    EXPECT_NEAR(len, 1.0f, 1e-5f);

    // Test quaternion multiplication with identity
    VxQuaternion a(0.5f, 0.5f, 0.5f, 0.5f);
    VxQuaternion result;
    VxSIMDMultiplyQuaternion(&result, &identity, &a);
    EXPECT_NEAR(result.x, a.x, 1e-5f);
    EXPECT_NEAR(result.y, a.y, 1e-5f);
    EXPECT_NEAR(result.z, a.z, 1e-5f);
    EXPECT_NEAR(result.w, a.w, 1e-5f);
}

TEST(SIMDInlineFunctions, Vector4OperationsWork) {
    VxVector4 a(1.0f, 2.0f, 3.0f, 4.0f);
    VxVector4 b(5.0f, 6.0f, 7.0f, 8.0f);
    VxVector4 result;

    VxSIMDAddVector4(&result, &a, &b);
    EXPECT_FLOAT_EQ(result.x, 6.0f);
    EXPECT_FLOAT_EQ(result.y, 8.0f);
    EXPECT_FLOAT_EQ(result.z, 10.0f);
    EXPECT_FLOAT_EQ(result.w, 12.0f);

    float dot = VxSIMDDotVector4(&a, &b);
    EXPECT_FLOAT_EQ(dot, 70.0f);  // 1*5 + 2*6 + 3*7 + 4*8 = 70
}

#endif // VX_SIMD_SSE

#if defined(VX_SIMD_SSE2)
TEST(SIMDConversions, DoubleNarrowingUsesNearestRoundingAndPreservesOtherLanes) {
    const struct { double input; uint32_t expected; } samples[] = {
        {1e300, 0x7f800000u}, {-1e300, 0xff800000u}, {1e-300, 0u}, {-1e-300, 0x80000000u},
        {0x1.000001p0, 0x3f800000u}, {0x1.000003p0, 0x3f800002u}
    };
    const uint32_t original[] = {0x3f800000u, 0x7fc12345u, 0x80000000u, 0x7f800000u};
    float lanes[4];
    memcpy(lanes, original, sizeof(lanes));
    for (const auto &sample : samples) {
        const __m128 result = VxSIMDConvertScalarDoubleToFloat(_mm_loadu_ps(lanes), _mm_set_sd(sample.input));
        float values[4];
        _mm_storeu_ps(values, result);
        uint32_t bits[4];
        memcpy(bits, values, sizeof(bits));
        EXPECT_EQ(bits[0], sample.expected);
        for (int i = 1; i < 4; ++i) EXPECT_EQ(bits[i], original[i]);
    }
}
#endif
