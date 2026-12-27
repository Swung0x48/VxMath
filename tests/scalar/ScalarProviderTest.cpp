#include "VxFPUControlWord.h"
#include "VxScalar.h"
#include "VxParameterMath.h"

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// A scalar-only host supplies its environment without the full VxMath library.
XWORD VxGetFPUControlWord() { return 0x037f; }

int main() {
    VxScalarContext arithmetic;
    VxScalarInitContext(arithmetic);
    const VxScalar first = VxScalarLoad(arithmetic, 16777217);
    const VxScalar second = VxScalarLoad(arithmetic, 0.25);
    const VxScalar sum = VxScalarAdd(arithmetic, first, second);
    unsigned failures = VxScalarStoreDouble(arithmetic, sum) != 16777217.25;
#ifdef VX_HAS_PARAMETER_MATH
    failures += VxParameterMath::Scale(6.0f, 0.5f) != 3.0f;
    failures += VxParameterMath::Subtract(1.0f, ldexpf(1.0f, -25)) != 1.0f;               // a tie, to even
    failures += VxParameterMath::Subtract(1.5f * FLT_MIN, FLT_MIN) != 0.5f * FLT_MIN;  // subnormal
    failures += VxParameterMath::Add(FLT_MAX, FLT_MAX) != INFINITY;
    const float invalid = VxParameterMath::Subtract(INFINITY, INFINITY);
    uint32_t word;
    memcpy(&word, &invalid, sizeof(word));
    failures += word != 0xffc00000u;
#if defined(FE_UPWARD) && defined(FE_DOWNWARD)
    const int saved = fegetround();
    failures += fesetround(FE_UPWARD) != 0;
    failures += VxParameterMath::Add(1.0f, ldexpf(1.0f, -24)) != 1.0f;
    failures += fesetround(FE_DOWNWARD) != 0;
    failures += VxParameterMath::Subtract(1.0f, ldexpf(1.0f, -25)) != 1.0f;
    failures += fesetround(saved) != 0;
#endif
#endif
    printf("scalar provider failures=%u value_size=%u context_size=%u\n", failures,
           static_cast<unsigned>(sizeof(VxScalar)), static_cast<unsigned>(sizeof(VxScalarContext)));
    return failures ? 1 : 0;
}
