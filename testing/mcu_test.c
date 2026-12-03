/*
 * mcu_test.c - is the ATmega32A itself healthy?
 *
 *   make TARGET=mcu_test
 *   make flash TARGET=mcu_test
 *
 * Exercises only what is inside the chip, so nothing but power and the ISP
 * header needs to be connected. Results come out on the LED, because the UART
 * is one of the things under suspicion; the same results also go to the serial
 * port for when that is trustworthy again.
 *
 * WIRING: LED anode -> PC7 (pin 29) through 220 ohm -> GND. That is all.
 *
 * READING THE LED
 *   startup     3 quick flashes = code is running
 *   then        ONE LONG FLASH  = every test passed
 *               or N short flashes = test N failed (see the list below)
 *   afterwards  a 1 Hz heartbeat, 100 ms on / 900 ms off, forever
 *
 * TESTS
 *   1  RAM        - walking pattern through a 256-byte buffer
 *   2  EEPROM     - write, read back, restore the original byte
 *   3  ADC        - the internal 1.22 V bandgap must land in a plausible range
 *   4  Timer2     - its millisecond tick must agree with the delay loop
 *   5  GPIO regs  - DDR and PORT registers must hold what is written
 *
 * THE HEARTBEAT IS THE IMPORTANT ONE. Time 10 flashes with a stopwatch: it
 * should take 10.0 s. Tests 4 and 5 only check the chip against itself, and
 * both the timer and the delay loop derive from F_CPU, so neither can detect a
 * clock running at a different speed than the firmware was built for. The
 * stopwatch can. If 10 flashes take about 1.2 s you are running 8x fast, and
 * every baud rate in every program is wrong by the same factor.
 */

#include <avr/io.h>
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#if   F_CPU >= 12000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0))
#elif F_CPU >= 6000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1))
#elif F_CPU >= 3000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS0))
#elif F_CPU >= 1500000UL
#  define ADC_PRESCALER  (1 << ADPS2)
#else
#  define ADC_PRESCALER ((1 << ADPS1) | (1 << ADPS0))
#endif

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

#define EE_SCRATCH ((uint8_t *)1000)   /* high address, away from real data */
#define MUX_BANDGAP 0x1E

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts(b); }

static void delay_var(uint16_t ms) { while (ms--) _delay_ms(1); }
static void led(uint8_t on) {
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= (uint8_t)~(1 << LED_PIN);
}
static void flash(uint8_t n, uint16_t on_ms, uint16_t off_ms) {
    while (n--) { led(1); delay_var(on_ms); led(0); delay_var(off_ms); }
}

/* ---- 1. RAM ---- */
static uint8_t buf[256];
static uint8_t test_ram(void) {
    for (uint16_t i = 0; i < sizeof buf; i++) buf[i] = (uint8_t)(i ^ 0xA5);
    for (uint16_t i = 0; i < sizeof buf; i++)
        if (buf[i] != (uint8_t)(i ^ 0xA5)) return 0;
    for (uint16_t i = 0; i < sizeof buf; i++) buf[i] = (uint8_t)~(i ^ 0xA5);
    for (uint16_t i = 0; i < sizeof buf; i++)
        if (buf[i] != (uint8_t)~(i ^ 0xA5)) return 0;
    return 1;
}

/* ---- 2. EEPROM ---- */
static uint8_t test_eeprom(void) {
    uint8_t saved = eeprom_read_byte(EE_SCRATCH);
    uint8_t ok = 1;
    eeprom_write_byte(EE_SCRATCH, 0x5A);
    if (eeprom_read_byte(EE_SCRATCH) != 0x5A) ok = 0;
    eeprom_write_byte(EE_SCRATCH, 0xA5);
    if (eeprom_read_byte(EE_SCRATCH) != 0xA5) ok = 0;
    eeprom_write_byte(EE_SCRATCH, saved);      /* put it back */
    return ok;
}

/* ---- 3. ADC via the internal bandgap ---- */
static uint16_t bandgap_counts(void) {
    ADMUX = (1 << REFS0) | MUX_BANDGAP;
    _delay_ms(2);
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));   /* discard */
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    return ADC;
}
static uint8_t test_adc(uint16_t *counts, uint16_t *mv) {
    ADCSRA = (1 << ADEN) | ADC_PRESCALER;
    *counts = bandgap_counts();
    if (*counts == 0) { *mv = 0; return 0; }
    *mv = (uint16_t)((1220UL * 1024UL) / *counts);
    /* 1.22 V against a 3-6 V supply lands between about 208 and 417 counts.
     * Outside that the ADC, the reference, or the supply is wrong. */
    return (*counts > 190 && *counts < 440);
}

/* ---- 4. Timer2 millisecond tick ---- */
static volatile uint32_t ticks;
ISR(TIMER2_COMP_vect) { ticks++; }

static uint8_t test_timer(uint32_t *measured) {
#if F_CPU >= 8000000UL
    TCCR2 = (1 << WGM21) | (1 << CS22);              /* /64 */
    OCR2  = (uint8_t)((F_CPU / 64UL / 1000UL) - 1);
#else
    TCCR2 = (1 << WGM21) | (1 << CS21);              /* /8  */
    OCR2  = (uint8_t)((F_CPU / 8UL / 1000UL) - 1);
#endif
    TIMSK |= (1 << OCIE2);
    sei();

    ticks = 0;
    delay_var(1000);                 /* one second by the delay loop */
    uint32_t t = ticks;
    *measured = t;
    /* Both sides come from F_CPU, so this checks the timer's configuration,
     * not the absolute clock. 5% either way is ample for that. */
    return (t > 950 && t < 1050);
}

/* ---- 5. GPIO registers ---- */
static uint8_t test_gpio(void) {
    uint8_t sd = DDRB, sp = PORTB;
    uint8_t ok = 1;
    DDRB = 0x00; if (DDRB != 0x00) ok = 0;
    DDRB = 0xFF; if (DDRB != 0xFF) ok = 0;
    DDRB = 0x00;
    PORTB = 0x55; if (PORTB != 0x55) ok = 0;
    PORTB = 0xAA; if (PORTB != 0xAA) ok = 0;
    PORTB = sp; DDRB = sd;           /* restore */
    return ok;
}

static void say(const char *name, uint8_t ok) {
    uart_puts("  "); uart_puts(name);
    uart_puts(ok ? " ... PASS\r\n" : " ... FAIL\r\n");
}

int main(void) {
    LED_DDR |= (1 << LED_PIN);
    uart_init();
    flash(3, 80, 120);

    uart_puts("\r\n=== ATmega32A self test ===\r\n");
    uart_puts("F_CPU="); uart_num(F_CPU); uart_puts("\r\n");

    uint8_t  failed = 0;
    uint16_t counts = 0, mv = 0;
    uint32_t tk = 0;

    if (!test_ram())              { failed = 1; }
    say("1 RAM", failed != 1);

    if (!failed && !test_eeprom()) { failed = 2; }
    say("2 EEPROM", failed != 2);

    uint8_t adc_ok = test_adc(&counts, &mv);
    if (!failed && !adc_ok)        { failed = 3; }
    uart_puts("  3 ADC bandgap = "); uart_num(counts);
    uart_puts(" counts -> VCC ");    uart_num(mv / 1000);
    uart_putc('.');                  uart_num((mv / 100) % 10);
    uart_puts(adc_ok ? " V ... PASS\r\n" : " V ... FAIL\r\n");

    uint8_t tmr_ok = test_timer(&tk);
    if (!failed && !tmr_ok)        { failed = 4; }
    uart_puts("  4 Timer2 = "); uart_num((int32_t)tk);
    uart_puts(tmr_ok ? " ticks/s ... PASS\r\n" : " ticks/s ... FAIL\r\n");

    if (!failed && !test_gpio())   { failed = 5; }
    say("5 GPIO regs", failed != 5);

    delay_var(800);
    if (failed) {
        uart_puts("\r\nFAILED test "); uart_num(failed); uart_puts("\r\n");
        flash(failed, 200, 300);
    } else {
        uart_puts("\r\nALL PASS\r\n");
        flash(1, 1200, 400);          /* one long flash */
    }

    uart_puts("Heartbeat now 1 Hz - time 10 flashes, expect 10.0 s.\r\n"
              "That is the only check of the ABSOLUTE clock: tests 4 and 5\r\n"
              "compare the chip against itself and cannot see a clock running\r\n"
              "at a different speed than the firmware was built for.\r\n");

    for (;;) { led(1); delay_var(100); led(0); delay_var(900); }
    return 0;
}
