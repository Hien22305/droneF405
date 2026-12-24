#pragma once

// STM32F405 CCM is CPU-only. Never pass these objects or their subobjects
// to DMA. GCC rejects non-zero static initializers in a .bss.* input.
#if defined(STM32F405xx)
#define CCM_ZERO __attribute__((section(".bss.ccmram"),aligned(8)))
#else
// Keep native tests of navigation code independent of the ARM linker.
#define CCM_ZERO
#endif

// Force C++ default initialization in place after the CCM preinit clear.
// In particular, quaternions, noise parameters and event defaults are
// not all zero. No second copy or large temporary on the startup stack.
template<class T> struct CcmInitialized {
    T value;
    CcmInitialized() : value{} {}
};
