#ifndef UTIL_H
#define UTIL_H
#include <stdint.h>

/* _delay_ms() needs a compile-time constant; these take a variable. */
void delay_ms_var(uint16_t ms);

/* Free-running millisecond counter driven by Timer2. */
void     clock_init(void);
uint32_t millis(void);

#endif
