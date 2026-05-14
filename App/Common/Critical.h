#ifndef CRITICAL_H
#define CRITICAL_H

/*
 * Critical section wrappers.
 * On Cortex-M4 these disable/restore the global interrupt mask (PRIMASK).
 * Usage:
 *     uint32 saved = Enter_Critical();
 *     // ... atomic read-modify-write ...
 *     Exit_Critical(saved);
 */

#include "Std_Types.h"

static inline uint32 Enter_Critical(void) {
    uint32 primask;
    __asm volatile (
        "MRS %0, PRIMASK \n"
        "CPSID I         \n"
        : "=r"(primask)
        :
        : "memory"
    );
    return primask;
}

static inline void Exit_Critical(uint32 saved) {
    __asm volatile (
        "MSR PRIMASK, %0 \n"
        :
        : "r"(saved)
        : "memory"
    );
}

#endif /* CRITICAL_H */
