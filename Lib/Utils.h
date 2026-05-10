#ifndef UTILS_H
#define UTILS_H

#include "Std_Types.h"

/* Approximate delays — assumes 16 MHz HSI, no PLL.
 * Calibration: 16 MHz / 5 cycles per loop iteration ≈ 3200 iterations per ms.
 * Adjust the multipliers if the clock changes.
 */

static inline void delay_ms(uint32 ms)
{
    volatile uint32 i;
    for (i = 0U; i < ms * 3200UL; i++);
}

static inline void delay_us(uint32 us)
{
    volatile uint32 i;
    for (i = 0U; i < us * 3UL; i++);  /* ~3 iterations/µs at 16 MHz */
}

#endif /* UTILS_H */