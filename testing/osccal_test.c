/*
 * osccal_test.c - find a working serial clock when the output is garbage.
 *
 *   make TARGET=osccal_test
 *   make flash TARGET=osccal_test
 *
 * READ THIS FIRST. Garbage on the HC-05 has two common causes and only the
 * second one needs this program:
 *
 * 1. F_CPU DOES NOT MATCH THE FUSES. This is by far the more likely, and it
 *    costs nothing to rule out. `make readfuses` and compare:
 *        lfuse 0x21 -> the chip runs at 1 MHz -> F_CPU = 1000000UL
 *        lfuse 0x24 -> the chip runs at 8 MHz -> F_CPU = 8000000UL
 *    Out by a factor of eight, every byte is unreadable. Fix the F_CPU line
 *    in the makefile, reflash, and stop here.
 *
 * 2. THE INTERNAL RC OSCILLATOR IS OFF. There is no crystal on this board, so
 *    the clock is an on-chip RC oscillator, factory trimmed at 5 V and 25 C
 *    and free to drift several percent away from that with voltage and
 *    temperature. Asynchronous serial tolerates about 2 percent end to end.
 *    Past that the receiver samples in the wrong place and every byte is
 *    wrong - steadily wrong, not occasionally, and it does not improve when
 *    you slow the baud rate down, because the error is a percentage.
 *
 * WHAT THIS DOES
 * OSCCAL trims that oscillator. This sweeps it across its whole range and
 * sends the same line at every step:
 *
 *     OSCCAL=132 the quick brown fox 0123456789
 *
 * Most of the sweep comes out as rubbish. Somewhere in it a run of lines is
 * perfectly readable - those are the values where the clock is right. Take
 * the MIDDLE of that run, not an edge, so drift has somewhere to go.
 *
 * Leave your terminal at the project's usual 9600 8N1. One pass takes about
 * fifteen seconds and it repeats forever; the LED on PC7 flashes twice at the
 * start of each pass, so you can tell where a pass begins even while the text
 * is unreadable.
 *
 * THEN WHAT
 * Put the number you picked into OSCCAL_TRIM in the black-lines config.h and
 * it is applied at every boot. Nothing else changes.
 *
 * A CAVEAT WORTH KNOWING
 * OSCCAL also changes every timing the chip derives from the clock - delays,
 * PWM frequency, the ADC clock. Trimming it to fix the serial is trimming the
 * whole chip back to nominal, which is what you want. What you must not do is
 * pick a value from an edge of the readable run: it will work on the bench
 * and fail as the board warms up.
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)   /* U2X: F_CPU/(8*baud)-1 */

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

/* The step. 2 keeps a pass to about fifteen seconds and still cannot skip
 * over a usable window - the readable run is typically ten or more counts
 * wide. Set it to 1 if you want every value. */
#define STEP 2

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);   /* 8N1 */
}

static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

static void uart_print_num(uint8_t n) {
    char buf[4];
    utoa(n, buf, 10);
    uart_puts(buf);
}

int main(void) {
    LED_DDR |= (1 << LED_PIN);
    uart_init();

    for (;;) {
        /* Two flashes mark the start of a pass. They are visible whatever the
         * serial is doing, which is the point - at most OSCCAL values you
         * cannot read a word of the output. */
        for (uint8_t i = 0; i < 2; i++) {
            LED_PORT |=  (1 << LED_PIN); _delay_ms(60);
            LED_PORT &= ~(1 << LED_PIN); _delay_ms(120);
        }

        for (uint16_t v = 0; v < 256; v += STEP) {
            OSCCAL = (uint8_t)v;

            /* The oscillator needs a moment after a large step, and the byte
             * already in the transmit shift register was clocked out at the
             * OLD frequency. Both are why the first line after a change can
             * be mangled even at a good value - read the run, not one line. */
            _delay_ms(2);

            uart_puts("OSCCAL=");
            uart_print_num((uint8_t)v);
            uart_puts(" the quick brown fox 0123456789\r\n");

            _delay_ms(40);
        }
    }
    return 0;
}
