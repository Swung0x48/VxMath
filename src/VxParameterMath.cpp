#include "VxParameterMath.h"
#include "VxFloat80.h"

#include <libx87/cert.h>

#include <cfloat>
#include <cmath>
#include <cstring>

// CK2's scalar parameter bindings use single significand precision before
// storing each result to FLOAT. Use the VxMath numerical backend for both steps.
namespace {
struct Arithmetic {
    VxFloatContext context;
    Arithmetic() { VxFloatInitContext(context, VXFLOAT_PRECISION_24); }
    template<class T> VxFloat80 load(T value) { return VxFloat80Load(context, value); }
    float store(const VxFloat80 &value) { return VxFloat80StoreFloat(context, value); }
};

uint32_t bits(float value) {
    uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}

float fromBits(uint32_t word) {
    float value;
    std::memcpy(&value, &word, sizeof(value));
    return value;
}

// A binary32 memory operand retains its signaling bit until the arithmetic
// instruction. A register operand has already been quieted by its load.
float arithmeticResult(float result, float reg, float mem) {
    if (!std::isnan(result)) return result;
    const uint32_t r = bits(reg) | 0x00400000u;
    const uint32_t m = bits(mem);
    if (std::isnan(reg)) {
        const uint32_t rm = r & 0x7fffffffu, mm = m & 0x7fffffffu;
        return fromBits(mm > rm || (mm == rm && m < r) ? m : r);
    }
    return fromBits(std::isnan(mem) ? m | 0x00400000u : 0xffc00000u);
}

// A binary32 sum or difference has no second rounding on store. Keep subnormal
// inputs and results in software because the host may flush them to zero.
bool CanAddFloats(float a, float b) {
    const uint32_t x = bits(a) & 0x7fffffffu;
    const uint32_t y = bits(b) & 0x7fffffffu;
    return FLT_EVAL_METHOD == 0 && x87_cert_round_nearest() &&
           (x == 0 || x >= 0x00800000u) && (y == 0 || y >= 0x00800000u) &&
           x < 0x7f800000u && y < 0x7f800000u;
}
} // namespace

namespace VxParameterMath {
float Add(float a, float b) {
    if (CanAddFloats(a, b)) {
        const float sum = a + b;
        if (std::fabs(sum) >= FLT_MIN) return sum;
    }
    Arithmetic fp;
    return arithmeticResult(fp.store(VxFloat80Add(fp.context, fp.load(a), fp.load(b))), b, a);
}
float Subtract(float a, float b) {
    if (CanAddFloats(a, b)) {
        const float difference = a - b;
        if (std::fabs(difference) >= FLT_MIN) return difference;
    }
    Arithmetic fp;
    return arithmeticResult(fp.store(VxFloat80Subtract(fp.context, fp.load(a), fp.load(b))), a, b);
}
float Multiply(float a, float b) {
    Arithmetic fp;
    return arithmeticResult(fp.store(VxFloat80Multiply(fp.context, fp.load(a), fp.load(b))), b, a);
}
float Divide(float a, float b) {
    Arithmetic fp;
    return arithmeticResult(fp.store(VxFloat80Divide(fp.context, fp.load(a), fp.load(b))), a, b);
}
float Scale(float a, float b) {
    Arithmetic fp;
    return arithmeticResult(fp.store(VxFloat80Multiply(fp.context, fp.load(a), fp.load(b))), a, b);
}
float MixedDifference(double a, double b) {
    Arithmetic fp;
    return fp.store(VxFloat80Subtract(fp.context, fp.load(a), fp.load(b)));
}
float MixedProduct(int32_t a, float b) {
    Arithmetic fp;
    return fp.store(VxFloat80Multiply(fp.context, fp.load(a), fp.load(b)));
}
float MixedQuotient(double a, double b) {
    Arithmetic fp;
    return fp.store(VxFloat80Divide(fp.context, fp.load(a), fp.load(b)));
}
float Atan2(float a, float b) {
    Arithmetic fp;
    return fp.store(VxFloat80Arctangent(fp.context, fp.load(a), fp.load(b)));
}
float Sqrt(float value) {
    Arithmetic fp;
    return fp.store(VxFloat80SquareRoot(fp.context, fp.load(value)));
}
float Absolute(float value) {
    Arithmetic fp;
    return fp.store(VxFloat80Absolute(fp.context, fp.load(value)));
}
float Negate(float value) {
    Arithmetic fp;
    return fp.store(VxFloat80Negate(fp.context, fp.load(value)));
}
float Sin(float value) {
    Arithmetic fp;
    return fp.store(VxFloat80Sine(fp.context, fp.load(value)));
}
float Cos(float value) {
    Arithmetic fp;
    return fp.store(VxFloat80Cosine(fp.context, fp.load(value)));
}
float Tan(float value) {
    Arithmetic fp;
    bool outOfRange = false;
    const VxFloat80 result = VxFloat80Tangent(fp.context, fp.load(value), &outOfRange);
    // On range failure the stock callback pops the missing second stack entry.
    return outOfRange ? fromBits(0xffc00000u) : fp.store(result);
}
float Asin(float value) {
    return std::fabs(value) > 1.0f ? fromBits(0xffc00000u) : static_cast<float>(std::asin(static_cast<double>(value)));
}
float Acos(float value) {
    if (std::isnan(value)) return fromBits(bits(value) | 0x00400000u);
    if (std::fabs(value) > 1.0f) return fromBits(0xffc00000u);
    return static_cast<float>(std::acos(static_cast<double>(value)));
}
} // namespace VxParameterMath
