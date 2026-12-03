/*
 * driver_test.c - is the L298N healthy, or is it eating your battery?
 *
 *   make TARGET=driver_test
 *   make flash TARGET=driver_test
 *
 * NO PWM ANYWHERE. Both enables are plain outputs held HIGH, so every node is
 * steady DC that a multimeter reads directly. On a PWM output a meter shows
 * the average, which makes the drop impossible to measure.
 *
 * WHAT TO MEASURE, black probe on the L298N's GND terminal:
 *
 *   1. Vs      - the L298N's "+12V" screw terminal. This is your battery, and
 *                it must be the PACK, not the 5 V logic rail.
 *   2. OUT     - the two output terminals of whichever channel is driving.
 *                One sits near Vs, the other near 0.
 *
 *   BRIDGE DROP = Vs - (the higher OUT reading - the lower OUT reading)
 *
 * WHAT IT MEANS
 *   drop under ~2.0 V     healthy L298N
 *   drop 2-3 V            tired, or drawing a lot of current
 *   drop over 4 V         DAMAGED. That is voltage burned as heat inside the
 *                         chip instead of reaching the motor - it is why the
 *                         motors feel weak and why the two wheels differ.
 *
 * Compare the two channels. A healthy pair drops within about 0.3 V of each
 * other; a difference much bigger than that is the mismatch you have been
 * trying to trim out in software, and no trim fixes the wasted power.
 *
 * Measure with the wheels FREE (car on a box) and then again ON THE FLOOR. The
 * drop grows with current, so a driver that looks fine unloaded can still be
 * the problem under load.
 *
 * KEYS  n next state   h hold   a auto-cycle   s stop
 */

#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

/* Motor A : IN1 = PB0, IN2 = PB1, ENA = PB3
 * Motor B : IN3 = PB2, IN4 = PD4, ENB = PD5 */
#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define ENA PB3
#define IN4 PD4
#define ENB PD5

#define HOLD_MS 6000

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (unsigned char)(UBRR_VALUE >> 8);
    UBRRL = (unsigned char)UBRR_VALUE;
    UCSRB = (1 << RXEN) | (1 << TXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static unsigned char key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }
static void delay_var(unsigned int ms) { while (ms--) _delay_ms(1); }

/* Timer0 and Timer1 are left at reset, so OC0 and OC1A stay disconnected and
 * PB3/PD5 behave as ordinary output pins. */
static void pins_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA);
    DDRD |= (1 << IN4) | (1 << ENB);
    PORTB &= (unsigned char)~((1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA));
    PORTD &= (unsigned char)~((1 << IN4) | (1 << ENB));
}

static void all_off(void) {
    PORTB &= (unsigned char)~((1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA));
    PORTD &= (unsigned char)~((1 << IN4) | (1 << ENB));
}
static void drive_a(unsigned char fwd) {
    all_off();
    PORTB |= (1 << ENA);
    if (fwd) PORTB |= (1 << IN1);
    else     PORTB |= (1 << IN2);
}
static void drive_b(unsigned char fwd) {
    all_off();
    PORTD |= (1 << ENB);
    if (fwd) PORTB |= (1 << IN3);
    else     PORTD |= (1 << IN4);
}

static void state(unsigned char n) {
    switch (n) {
        case 0: all_off();
            uart_puts("\r\n[0] ALL OFF        - every terminal should read ~0 V\r\n"); break;
        case 1: drive_a(1);
            uart_puts("\r\n[1] MOTOR A FORWARD - measure OUT1 and OUT2\r\n"); break;
        case 2: drive_a(0);
            uart_puts("\r\n[2] MOTOR A REVERSE - OUT1/OUT2 should swap over\r\n"); break;
        case 3: drive_b(1);
            uart_puts("\r\n[3] MOTOR B FORWARD - measure OUT3 and OUT4\r\n"); break;
        case 4: drive_b(0);
            uart_puts("\r\n[4] MOTOR B REVERSE - OUT3/OUT4 should swap over\r\n"); break;
        default: break;
    }
    if (n) uart_puts("    drop = Vs - (higher OUT - lower OUT).  "
                     "under 2V good, over 4V damaged\r\n");
}

int main(void) {
    unsigned char n = 0, autorun = 1;

    pins_init();
    uart_init();
    all_off();

    uart_puts("\r\n=== L298N health check (no PWM, steady DC) ===\r\n"
              "Measure Vs at the +12V terminal first - it must be the BATTERY,\r\n"
              "not the 5V rail. Then the OUT pair of the driving channel.\r\n"
              "Keys: n next   h hold   a auto   s stop\r\n");
    _delay_ms(2000);

    for (;;) {
        state(n);

        unsigned int t = 0;
        for (;;) {
            unsigned char k = key();
            if (k == 's' || k == 'S') { all_off(); uart_puts("stopped\r\n"); autorun = 0; }
            if (k == 'h' || k == 'H') { autorun = 0; uart_puts("    holding\r\n"); }
            if (k == 'a' || k == 'A') { autorun = 1; uart_puts("    auto\r\n"); }
            if (k == 'n' || k == 'N') break;
            if (autorun && ++t >= HOLD_MS) break;
            delay_var(1);
        }
        n = (unsigned char)((n + 1) % 5);
    }
    return 0;
}
