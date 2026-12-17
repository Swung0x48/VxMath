#include "VxFloat80.h"
#include <libx87/x87.h>
#include <assert.h>

static x87_float80_t VxFloatInput(const VxFloat80 &value) {
    return x87_from_bits(value.SignExponent, value.Significand);
}

static VxFloat80 VxFloatOutput(x87_float80_t value) {
    return VxFloat80FromBits(value.se, value.sig);
}

static x87_ctx_t VxFloatControl(const VxFloatContext &context) {
    return x87_ctx_make(static_cast<x87_prec_t>(context.Precision), static_cast<x87_round_t>(context.Rounding));
}

// Keep the public context independent of libx87's layout. The inline fast
// paths accumulate inexact separately from the other exception flags.
class VxFloatArithmetic {
public:
    explicit VxFloatArithmetic(VxFloatContext &context)
        : State{VxFloatControl(context), context.ExceptionFlags, false, false, false}, Context(context) {}

    ~VxFloatArithmetic() { Context.ExceptionFlags = x87_state_get_exceptions(&State); }

    x87_state_t State;

private:
    VxFloatContext &Context;
};

VxFloat80 VxFloat80FromBits(uint16_t signExponent, uint64_t significand) {
    const VxFloat80 result = {significand, signExponent};
    return result;
}
VxFloat80 VxFloat80FromBytes(const unsigned char *bytes) {
    return VxFloatOutput(x87_from_bytes(bytes));
}
void VxFloat80ToBytes(const VxFloat80 &value, unsigned char *bytes) {
    x87_to_bytes(VxFloatInput(value), bytes);
}

void VxFloatInitContext(VxFloatContext &context, VxFloatPrecision precision, VxFloatRounding rounding) {
    context.ExceptionFlags = 0;
    VxFloatSetPrecision(context, precision);
    VxFloatSetRounding(context, rounding);
}
void VxFloatInitContext(VxFloatContext &context, XWORD controlWord) {
    const x87_ctx_t control = x87_ctx_from_cw(controlWord);
    VxFloatInitContext(context, static_cast<VxFloatPrecision>(control.prec), static_cast<VxFloatRounding>(control.round));
}

void VxFloatSetPrecision(VxFloatContext &context, VxFloatPrecision precision) {
    assert(precision == VXFLOAT_PRECISION_24 || precision == VXFLOAT_PRECISION_53 || precision == VXFLOAT_PRECISION_64);
    context.Precision = precision;
}

void VxFloatSetRounding(VxFloatContext &context, VxFloatRounding rounding) {
    assert(rounding >= VXFLOAT_ROUND_NEAREST && rounding <= VXFLOAT_ROUND_TO_ZERO);
    context.Rounding = rounding;
}

unsigned VxFloatGetExceptionFlags(const VxFloatContext &context) {
    return context.ExceptionFlags;
}

void VxFloatClearExceptionFlags(VxFloatContext &context) {
    context.ExceptionFlags = 0;
}

VxFloat80 VxFloat80Load(VxFloatContext &context, float value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_load_f32(&fp.State, value));
}
VxFloat80 VxFloat80Load(VxFloatContext &context, double value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_load_f64(&fp.State, value));
}
VxFloat80 VxFloat80Load(VxFloatContext &context, int32_t value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_load_i32(&fp.State, value));
}
float VxFloat80StoreFloat(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return x87_state_store_f32(&fp.State, VxFloatInput(value));
}
double VxFloat80StoreDouble(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return x87_state_store_f64(&fp.State, VxFloatInput(value));
}
VxFloat80 VxFloat80Add(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_add(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Subtract(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_sub(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Multiply(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_mul(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Divide(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_div(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Tangent(VxFloatContext &context, const VxFloat80 &value, bool *outOfRange) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_tan(&fp.State, VxFloatInput(value), outOfRange));
}
VxFloat80 VxFloat80Arctangent(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_atan2(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Log2Multiply(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_fyl2x(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80Scale(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_scale(&fp.State, VxFloatInput(first), VxFloatInput(second)));
}
VxFloat80 VxFloat80SquareRoot(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_sqrt(&fp.State, VxFloatInput(value)));
}
VxFloat80 VxFloat80Absolute(VxFloatContext &, const VxFloat80 &value) {
    return VxFloatOutput(x87_abs(VxFloatInput(value)));
}
VxFloat80 VxFloat80Negate(VxFloatContext &, const VxFloat80 &value) {
    return VxFloatOutput(x87_neg(VxFloatInput(value)));
}
VxFloat80 VxFloat80Power2Minus1(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_f2xm1(&fp.State, VxFloatInput(value)));
}
VxFloat80 VxFloat80RoundInteger(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_round_int(&fp.State, VxFloatInput(value)));
}
VxFloat80 VxFloat80Exponential(VxFloatContext &context, const VxFloat80 &value) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_exp(&fp.State, VxFloatInput(value)));
}
VxFloatRelation VxFloat80Compare(VxFloatContext &context, const VxFloat80 &first, const VxFloat80 &second, bool quiet) {
    VxFloatArithmetic fp(context);
    return static_cast<VxFloatRelation>(
        x87_state_compare(&fp.State, VxFloatInput(first), VxFloatInput(second), quiet));
}
VxFloat80 VxFloat80Sine(VxFloatContext &context, const VxFloat80 &value, bool *outOfRange) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_sin(&fp.State, VxFloatInput(value), outOfRange));
}
VxFloat80 VxFloat80Cosine(VxFloatContext &context, const VxFloat80 &value, bool *outOfRange) {
    VxFloatArithmetic fp(context);
    return VxFloatOutput(x87_state_cos(&fp.State, VxFloatInput(value), outOfRange));
}
VxFloat80 VxFloat80NaturalLogarithmOfTwo(const VxFloatContext &context) {
    return VxFloatOutput(x87_ln2(VxFloatControl(context)));
}
VxFloat80 VxFloat80Logarithm2OfE(const VxFloatContext &context) {
    return VxFloatOutput(x87_log2e(VxFloatControl(context)));
}
