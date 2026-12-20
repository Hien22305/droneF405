#pragma once

// STM32SD 1.5.1 with PlatformIO FatFs 2.0.3 (R0.12c).
#include "ffconf_default_68300.h"
#define f_unmount(path) f_mount(NULL, (path), 0)

// Only the logger owns FatFs. Keep the LFN scratch area out of the heap.
#undef _USE_LFN
#define _USE_LFN 1
