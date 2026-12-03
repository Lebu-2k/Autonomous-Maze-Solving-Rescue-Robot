#include "config.h"
#include "util.h"
#include <avr/interrupt.h>
#include <util/delay.h>

void delay_ms_var(uint16_t ms) {
    while (ms--) _delay_ms(1);
}

/* Timer2 in CTC mode ticks every millisecond. Timer0 and Timer1 are both
 * taken by the motor PWM, so the time base lives here. */
static volatile uint32_t ms_counter = 0;

ISR(TIMER2_COMP_vect) { ms_counter++; }

void clock_init(void) {
    /* Pick the prescaler/compare pair that lands closest to 1 kHz.
     * Timer2 prescaler encoding differs from Timer0/1: 1,8,32,64,128,256,1024 */
#if F_CPU >= 8000000UL
    TCCR2 = (1 << WGM21) | (1 << CS22);                 /* /64 */
    OCR2  = (uint8_t)((F_CPU / 64UL / 1000UL) - 1);     /* 16 MHz -> 249, exact */
#else
    TCCR2 = (1 << WGM21) | (1 << CS21);                 /* /8  */
    OCR2  = (uint8_t)((F_CPU / 8UL / 1000UL) - 1);      /* 1 MHz -> 124, exact */
#endif
    TIMSK |= (1 << OCIE2);
    sei();
}

uint32_t millis(void) {
    uint32_t v;
    uint8_t sreg = SREG;
    cli();
    v = ms_counter;
    SREG = sreg;
    return v;
}
