#ifndef VXFPUCONTROLWORD_H
#define VXFPUCONTROLWORD_H

#include "VxMathDefines.h"

// Get/set the control used by native callers and software extended arithmetic.
// With VXMATH_HOST_FPU_CONTROL_WORD the program defines these three: an engine
// whose arithmetic mode is part of its own state answers from there, and VxMath
// computes with the same mode on every platform.
VX_EXPORT XWORD VxGetFPUControlWord();
VX_EXPORT void VxSetFPUControlWord(XWORD Fpu);
VX_EXPORT void VxSetBaseFPUControlWord();

// Initialize the current thread's default arithmetic environment before
// constructing runtime objects and after initializing external render drivers.
VX_EXPORT void VxInitializeMathEnvironment();

#endif
