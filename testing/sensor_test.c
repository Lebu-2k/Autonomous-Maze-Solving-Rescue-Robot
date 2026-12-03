/*
 * sensor_test.c - TCRT5000 array bring-up. Reads nothing but the sensors and
 * streams them, so you can set the array height with live numbers in front of
 * you. Motors are never driven.
 *
 *   make legacy LEGACY=sensor_test
 *   make flash TARGET=sensor_test
 *
 * Hold the robot still over WHITE, then over the BLACK tape, and watch SPAN.
 * Send 'r' to reset the running min/max after you move the array.
 *
 * A TCRT5000 sitting 3 mm over the surface swings several hundred counts.
 * Under ~150 the channel is unusable; under ~20 it is seeing nothing at all.
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#define NUM_SENSORS 8
#define GOOD_SPAN   150

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#if   F_CPU >= 12000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0))
#elif F_CPU >= 6000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS1))
#elif F_CPU >= 3000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS0))
#elif F_CPU >= 1500000UL
#  define ADC_PRESCALER_BITS  (1 << ADPS2)
#else
#  define ADC_PRESCALER_BITS ((1 << ADPS1) | (1 << ADPS0))
#endif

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
/* Right-aligned in a 4-column field so the output lines up. */
static void uart_num4(int16_t n) {
    if (n < 1000) uart_putc(' ');
    if (n < 100)  uart_putc(' ');
    if (n < 10)   uart_putc(' ');
    uart_num(n);
}

static void adc_init(void) {
    DDRA  = 0x00;
    PORTA = 0x00;
    ADMUX  = (1 << REFS0);
    ADCSRA = (1 << ADEN) | ADC_PRESCALER_BITS;
}
static uint16_t adc_read(uint8_t ch) {
    ADMUX = (ADMUX & 0xF0) | (ch & 0x0F);
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

int main(void) {
    uint16_t mn[NUM_SENSORS], mx[NUM_SENSORS];

    uart_init();
    adc_init();

    uart_puts("\r\n=== TCRT5000 array test ===\r\n");
    uart_puts("F_CPU=");  uart_num(F_CPU);
    uart_puts("  good span >= "); uart_num(GOOD_SPAN); uart_puts("\r\n");
    uart_puts("Move the array between WHITE and BLACK. 'r' resets min/max.\r\n\r\n");

    for (uint8_t i = 0; i < NUM_SENSORS; i++) { mn[i] = 1023; mx[i] = 0; }

    for (;;) {
        if ((UCSRA & (1 << RXC))) {
            uint8_t c = UDR;
            if (c == 'r' || c == 'R') {
                for (uint8_t i = 0; i < NUM_SENSORS; i++) { mn[i] = 1023; mx[i] = 0; }
                uart_puts("-- min/max reset --\r\n");
            }
        }

        uart_puts("RAW ");
        uint8_t good = 0;
        for (uint8_t i = 0; i < NUM_SENSORS; i++) {
            uint16_t v = adc_read(i);
            if (v < mn[i]) mn[i] = v;
            if (v > mx[i]) mx[i] = v;
            uart_num4((int16_t)v);
            uart_putc(' ');
        }

        uart_puts("| SPAN ");
        for (uint8_t i = 0; i < NUM_SENSORS; i++) {
            uint16_t span = mx[i] - mn[i];
            if (span >= GOOD_SPAN) good++;
            uart_num4((int16_t)span);
            uart_putc(' ');
        }

        uart_puts("| OK ");
        uart_num(good);
        uart_puts("/8\r\n");

        _delay_ms(200);
    }
    return 0;
}
