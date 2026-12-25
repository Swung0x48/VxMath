// Built with FMA enabled for the compiler. VxMath's inline functions must give the same results as without it: two
// roundings, one after the product and one after the sum.
#include "VxMath.h"

#include <gtest/gtest.h>

TEST(FusedConsumer, InterpolationRoundsAfterTheProduct) {
    volatile float one = 1.0f, small = 0x1p-12f;
    // (1 + 2^-12)^2 = 1 + 2^-11 + 2^-24, and 2^-24 is lost when the product is rounded.
    const float step = one + small;
    const VxVector a(-1.0f, -1.0f, -1.0f), b(small, small, small);
    const VxVector result = Interpolate(step, a, b);
    EXPECT_EQ(result.x, 0x1p-11f);
    EXPECT_EQ(result.y, 0x1p-11f);
    EXPECT_EQ(result.z, 0x1p-11f);
}
