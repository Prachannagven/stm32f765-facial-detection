// Target/host shims: memory placement, SIMD intrinsics, cycle counter.
#pragma once
#include <stdint.h>
#include <string.h>
#include "fd_config.h"

// FD_TARGET forces the target branch (used to syntax-check the glue with a host compiler).
#if (defined(__arm__) || defined(FD_TARGET)) && !defined(FD_HOST)
#include "stm32f7xx.h"   // CMSIS core: __USADA8, DWT, SCB cache ops
// Linker must provide these output sections (see README "Memory plan"):
//   .dtcm_bss (NOLOAD) in DTCM 0x20000000, .dtcm_data (copied) optional.
#ifdef FD_NO_DTCM   // linker script without a DTCM region: everything stays in SRAM
#define FD_DTCM __attribute__((aligned(4)))
#else
#define FD_DTCM __attribute__((section(".dtcm_bss"), aligned(4)))
#endif
#define FD_ALIGN32 __attribute__((aligned(32)))   // cache-line aligned (DMA buffers)
static inline uint32_t fd_usada8(uint32_t a, uint32_t b, uint32_t acc) { return __USADA8(a, b, acc); }
static inline uint32_t fd_cycles(void) { return DWT->CYCCNT; }
static inline void fd_cycles_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;   // unlock on M7
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
#else
#include <chrono>
#define FD_DTCM __attribute__((aligned(4)))
#define FD_ALIGN32 __attribute__((aligned(32)))
static inline uint32_t fd_usada8(uint32_t a, uint32_t b, uint32_t acc) {
    for (int i = 0; i < 4; i++) {
        int d = (int)((a >> (8 * i)) & 255) - (int)((b >> (8 * i)) & 255);
        acc += (uint32_t)(d < 0 ? -d : d);
    }
    return acc;
}
// Host "cycles": wall time scaled to FD_CPU_HZ so budgets have the same units.
static inline uint32_t fd_cycles(void) {
    using namespace std::chrono;
    return (uint32_t)(duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count() * (FD_CPU_HZ / 1000000u) / 1000u);
}
static inline void fd_cycles_init(void) {}
#endif

static inline uint32_t fd_load32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
