#include <gtest/gtest.h>

#include "VxBbox.h"
#include "VxFPUControlWord.h"
#include "VxVector.h"

#include <string.h>

VxVector VxTestLibraryNormalize(const VxVector &value);
float VxTestLibraryMagnitude(const VxVector &value);

TEST(ScalarConsumerTest, Ia32CallerUsesLibraryVectorEvaluation) {
    struct RestoreControl {
        XWORD Word = VxGetFPUControlWord();
        ~RestoreControl() { VxSetFPUControlWord(Word); }
    } restore;
    VxVector (*volatile referenceNormalize)(const VxVector &) = VxTestLibraryNormalize;
    float (*volatile referenceMagnitude)(const VxVector &) = VxTestLibraryMagnitude;
    const VxVector inputs[] = {VxVector(.9848077297f, .1736481637f, 0), VxVector(-.963630438f, 0, .267238319f),
                               VxVector(.968147635f, 0, .250380158f)};
    const XWORD precisions[] = {0, 0x0200, 0x0300};
    for (XWORD precision : precisions) {
        VxSetFPUControlWord(static_cast<XWORD>((restore.Word & ~0x0f00) | precision | 0x003f));
        for (const VxVector &input : inputs) {
            const VxVector expected = referenceNormalize(input);
            const VxVector actual = Normalize(input);
            for (int component = 0; component < 3; ++component)
                EXPECT_EQ(expected[component], actual[component]);
            EXPECT_EQ(referenceMagnitude(input), Magnitude(input));
        }
    }
}

TEST(ScalarConsumerTest, Ia32BoxTransformRoundsEveryStep) {
    struct RestoreControl {
        XWORD Word = VxGetFPUControlWord();
        ~RestoreControl() { VxSetFPUControlWord(Word); }
    } restore;
    const VxBbox box(VxVector(-1.1f, -0.3f, 2.7f), VxVector(1.3f, 0.9f, 3.1f));
    VxMatrix matrix = VxMatrix::Identity();
    matrix[0].Set(0.6f, 0, -0.8f, 0);
    matrix[2].Set(0.8f, 0, 0.6f, 0);
    matrix[3].Set(10.1f, 20.2f, 30.3f, 1);
    // Max then Min; the expected bits are the original VxMath.dll's.
    const uint32_t expected[6] = {0x4155c291, 0x41a8cccd, 0x420428f6, 0x4139999b, 0x419f3333, 0x41f70a3d};
    const XWORD precisions[] = {0, 0x0200, 0x0300};
    for (XWORD precision : precisions) {
        VxSetFPUControlWord(static_cast<XWORD>((restore.Word & ~0x0f00) | precision | 0x003f));
        VxBbox actual;
        actual.TransformFrom(box, matrix);
        EXPECT_EQ(0, memcmp(&actual, expected, sizeof(expected))) << precision;
    }
}
