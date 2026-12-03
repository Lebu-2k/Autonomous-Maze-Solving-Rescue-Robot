/*
 * motor_pins_test.c - static DC test of the L298N right/left channels.
 *
 *   make legacy LEGACY=motor_pins_test
 *   make flash TARGET=motor_pins_test
 *
 * NO PWM ANYWHERE. The enable pins are plain GPIO held HIGH, so every node is
 * a steady DC level a multimeter can read directly. On a PWM output a meter
 * shows the average, which makes a healthy channel look weak and hides the
 * real fault - that is what this test removes.
 *
 * Each state is held for 4 s, or indefinitely in manual mode, so you have time
 * to probe. Measure at THREE points per signal, in this order:
 *
 *   1. the ATmega pin        (PB0 PB1 PB2 PB3 / PD4 PD5)   - is the MCU driving?
 *   2. the L298N screw/pin   (IN1 IN2 ENA / IN3 IN4 ENB)   - does the wire carry it?
 *   3. the motor terminals   (OUT1/OUT2 / OUT3/OUT4)       - does the bridge switch?
 *
 * Expected with a 7.4 V motor supply:
 *   logic pins           0 V  or ~5 V
 *   driven OUT terminal  ~5.5-6 V   (the L298N drops roughly 2 V)
 *   other OUT terminal   ~0 V
 *
 * Inputs correct but outputs wrong  -> the L298N is damaged.
 * Inputs wrong at the module but right at the MCU -> that jumper wire.
 * Inputs wrong at the MCU pin itself -> firmware or a shorted pin.
 *
 * Keys (HC-05): 1/2 left fwd/rev  3/4 right fwd/rev  0 all off
 *               a ENA only  e ENB only  q/w PB0/PB1 alone  r/t PB2/PD4 alone
 *               g resume the automatic sweep
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

/* Left: IN1=PB0 IN2=PB1 ENA=PB3.  Right: IN3=PB2 IN4=PD4 ENB=PD5. */
#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define ENA PB3
#define IN4 PD4
#define ENB PD5

#define HOLD_MS 4000

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts(b); }

/* Timer0/Timer1 are left at their reset values, so OC0 and OC1A stay
 * disconnected and PB3/PD5 behave as ordinary output pins. */
static void pins_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA);
    DDRD |= (1 << IN4) | (1 << ENB);
    PORTB &= (uint8_t)~((1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA));
    PORTD &= (uint8_t)~((1 << IN4) | (1 << ENB));
}

/* b3..b0 = ENA IN2 IN1 for the left, ENB IN4 IN3 for the right. */
static void set_left(uint8_t en, uint8_t in1, uint8_t in2) {
    if (en)  PORTB |= (1 << ENA); else PORTB &= (uint8_t)~(1 << ENA);
    if (in1) PORTB |= (1 << IN1); else PORTB &= (uint8_t)~(1 << IN1);
    if (in2) PORTB |= (1 << IN2); else PORTB &= (uint8_t)~(1 << IN2);
}
static void set_right(uint8_t en, uint8_t in3, uint8_t in4) {
    if (en)  PORTD |= (1 << ENB); else PORTD &= (uint8_t)~(1 << ENB);
    if (in3) PORTB |= (1 << IN3); else PORTB &= (uint8_t)~(1 << IN3);
    if (in4) PORTD |= (1 << IN4); else PORTD &= (uint8_t)~(1 << IN4);
}
static void all_off(void) { set_left(0, 0, 0); set_right(0, 0, 0); }

static uint8_t key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

static uint8_t hold(uint16_t ms) {
    while (ms--) { uint8_t k = key(); if (k) return k; _delay_ms(1); }
    return 0;
}

static void banner(const char *title, const char *expect) {
    uart_puts("\r\n"); uart_puts(title);
    uart_puts("\r\n    expect: "); uart_puts(expect); uart_puts("\r\n");
}

static void apply(uint8_t k) {
    switch (k) {
        case '1': all_off(); set_left(1, 1, 0);
                  banner("HOLD LEFT FORWARD",  "ENA=5V IN1=5V IN2=0V, OUT1~6V OUT2~0V"); break;
        case '2': all_off(); set_left(1, 0, 1);
                  banner("HOLD LEFT REVERSE",  "ENA=5V IN1=0V IN2=5V, OUT1~0V OUT2~6V"); break;
        case '3': all_off(); set_right(1, 1, 0);
                  banner("HOLD RIGHT FORWARD", "ENB=5V IN3=5V IN4=0V, OUT3~6V OUT4~0V"); break;
        case '4': all_off(); set_right(1, 0, 1);
                  banner("HOLD RIGHT REVERSE", "ENB=5V IN3=0V IN4=5V, OUT3~0V OUT4~6V"); break;
        case '0': all_off(); banner("ALL OFF", "every pin 0V"); break;
        case 'a': all_off(); set_left(1, 0, 0);  banner("ENA ONLY", "PB3=5V, all else 0V"); break;
        case 'e': all_off(); set_right(1, 0, 0); banner("ENB ONLY", "PD5=5V, all else 0V"); break;
        case 'q': all_off(); set_left(0, 1, 0);  banner("PB0 (IN1) ONLY", "PB0=5V, all else 0V"); break;
        case 'w': all_off(); set_left(0, 0, 1);  banner("PB1 (IN2) ONLY", "PB1=5V, all else 0V"); break;
        case 'r': all_off(); set_right(0, 1, 0); banner("PB2 (IN3) ONLY", "PB2=5V, all else 0V"); break;
        case 't': all_off(); set_right(0, 0, 1); banner("PD4 (IN4) ONLY", "PD4=5V, all else 0V"); break;
        default: break;
    }
}

int main(void) {
    uart_init();
    pins_init();
    all_off();

    uart_puts("\r\n=== L298N static DC test (no PWM) ===\r\n");
    uart_puts("F_CPU="); uart_num(F_CPU); uart_puts("\r\n");
    uart_puts("Probe at 1) the ATmega pin  2) the L298N terminal  3) OUT3/OUT4.\r\n");
    uart_puts("Keys: 1/2 left  3/4 right  0 off  a/e enables  q/w/r/t single pins  g resume\r\n");
    _delay_ms(2500);

    for (;;) {
        uint8_t k;

        all_off();
        banner("ALL OFF", "every pin 0V, both motors still");
        if ((k = hold(2000))) { apply(k); goto paused; }

        all_off(); set_left(1, 1, 0);
        banner("LEFT FORWARD  (known good channel - use as reference)",
               "ENA=5V IN1=5V IN2=0V, OUT1~6V OUT2~0V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        all_off(); set_left(1, 0, 1);
        banner("LEFT REVERSE", "ENA=5V IN1=0V IN2=5V, OUT1~0V OUT2~6V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        all_off(); set_right(1, 1, 0);
        banner("RIGHT FORWARD", "ENB=5V IN3=5V IN4=0V, OUT3~6V OUT4~0V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        all_off(); set_right(1, 0, 1);
        banner("RIGHT REVERSE  <-- the one giving no voltage at all",
               "ENB=5V IN3=0V IN4=5V, OUT3~0V OUT4~6V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        uart_puts("\r\n-- single pins, both enables LOW: checks the MCU and its wire --\r\n");
        all_off(); set_right(0, 1, 0);
        banner("PB2 (IN3) ONLY", "PB2=5V and IN3 on the module=5V, everything else 0V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        all_off(); set_right(0, 0, 1);
        banner("PD4 (IN4) ONLY  <-- suspect pin",
               "PD4=5V and IN4 on the module=5V, everything else 0V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        all_off(); set_right(1, 0, 0);
        banner("ENB ONLY", "PD5=5V and ENB on the module=5V, everything else 0V");
        if ((k = hold(HOLD_MS))) { apply(k); goto paused; }

        uart_puts("\r\n=== sweep complete, repeating ===\r\n");
        continue;

    paused:
        uart_puts("(paused - 'g' resumes the sweep)\r\n");
        for (;;) {
            uint8_t c = key();
            if (c == 'g' || c == 'G') { uart_puts("resuming\r\n"); break; }
            if (c) apply(c);
        }
    }
    return 0;
}
