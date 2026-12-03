/*
 * pin_test.c - is this AVR pin actually connected to its breadboard column?
 *
 *   make flash TARGET=pin_test
 *
 * Probing a seated DIP with a meter is unreliable: only a sliver of each pin
 * shows above the board, so you are as likely to be touching the plastic body
 * as the metal, and the result alternates between pins for no real reason.
 *
 * This drives the pin instead. Pick one over serial and it is driven HIGH for
 * two seconds and LOW for two seconds, forever, announcing each change. Put
 * the meter's black probe on GND and the red one anywhere in that pin's
 * BREADBOARD COLUMN - not on the pin - and watch:
 *
 *   swings 0 V <-> 5 V   the pin reaches the column. Connection is good.
 *   sits still           the pin does not reach the column. That is the fault.
 *
 * The column is the thing you care about, it has four spare holes to probe,
 * and you never have to touch the chip.
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts_p(const char *s) {
    char c;
    while ((c = (char)pgm_read_byte(s++))) uart_putc(c);
}
#define uart_puts(lit) uart_puts_p(PSTR(lit))
static void uart_puts_ram(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts_ram(b); }
static uint8_t key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

/* DIP-40 pin number for each port bit, so the report names what is printed on
 * the chip rather than only the port bit. */
static const uint8_t PIN_A[8] PROGMEM = { 40, 39, 38, 37, 36, 35, 34, 33 };
static const uint8_t PIN_B[8] PROGMEM = {  1,  2,  3,  4,  5,  6,  7,  8 };
static const uint8_t PIN_C[8] PROGMEM = { 22, 23, 24, 25, 26, 27, 28, 29 };
static const uint8_t PIN_D[8] PROGMEM = { 14, 15, 16, 17, 18, 19, 20, 21 };

static char    sel_port = 'd';
static uint8_t sel_bit  = 7;

static void describe(void) {
    const uint8_t *tbl;
    switch (sel_port) {
        case 'a': tbl = PIN_A; break;
        case 'b': tbl = PIN_B; break;
        case 'c': tbl = PIN_C; break;
        default:  tbl = PIN_D; break;
    }
    uart_puts("\r\nDriving P");
    uart_putc((char)(sel_port - 32));           /* upper case */
    uart_num(sel_bit);
    uart_puts("  = DIP pin ");
    uart_num((int32_t)pgm_read_byte(&tbl[sel_bit]));
    uart_puts("\r\n  Meter: black on GND, red in that pin's breadboard COLUMN.\r\n");
    uart_puts("  Swinging 0 <-> 5 V means connected. Sitting still means not.\r\n\r\n");
}

static void set_pin(uint8_t high) {
    switch (sel_port) {
        case 'a': DDRA |= (uint8_t)(1 << sel_bit);
                  if (high) PORTA |= (uint8_t)(1 << sel_bit);
                  else      PORTA &= (uint8_t)~(1 << sel_bit);
                  break;
        case 'b': DDRB |= (uint8_t)(1 << sel_bit);
                  if (high) PORTB |= (uint8_t)(1 << sel_bit);
                  else      PORTB &= (uint8_t)~(1 << sel_bit);
                  break;
        case 'c': DDRC |= (uint8_t)(1 << sel_bit);
                  if (high) PORTC |= (uint8_t)(1 << sel_bit);
                  else      PORTC &= (uint8_t)~(1 << sel_bit);
                  break;
        default:  DDRD |= (uint8_t)(1 << sel_bit);
                  if (high) PORTD |= (uint8_t)(1 << sel_bit);
                  else      PORTD &= (uint8_t)~(1 << sel_bit);
                  break;
    }
}

/* Release whatever was selected before moving on, so an old pin is not left
 * driving into whatever is wired to it. */
static void release_pin(void) {
    switch (sel_port) {
        case 'a': DDRA &= (uint8_t)~(1 << sel_bit); PORTA &= (uint8_t)~(1 << sel_bit); break;
        case 'b': DDRB &= (uint8_t)~(1 << sel_bit); PORTB &= (uint8_t)~(1 << sel_bit); break;
        case 'c': DDRC &= (uint8_t)~(1 << sel_bit); PORTC &= (uint8_t)~(1 << sel_bit); break;
        default:  DDRD &= (uint8_t)~(1 << sel_bit); PORTD &= (uint8_t)~(1 << sel_bit); break;
    }
}

/* Waits ms while watching for a new selection. Returns 1 if one arrived. */
static uint8_t wait_ms(uint16_t ms) {
    static char pending_port = 0;
    while (ms--) {
        uint8_t k = key();
        if (k >= 'A' && k <= 'Z') k = (uint8_t)(k + 32);
        if (k >= 'a' && k <= 'd') { pending_port = (char)k; }
        else if (k >= '0' && k <= '7' && pending_port) {
            uint8_t b = (uint8_t)(k - '0');
            if (pending_port == 'd' && (b == 0 || b == 1)) {
                uart_puts("\r\n  PD0 and PD1 are this serial link - refusing.\r\n");
                pending_port = 0;
                continue;
            }
            release_pin();
            sel_port = pending_port;
            sel_bit  = b;
            pending_port = 0;
            describe();
            return 1;
        }
        _delay_ms(1);
    }
    return 0;
}

int main(void) {
    uart_init();
    uart_puts("\r\n=== pin_test - does this pin reach its breadboard column? ===\r\n");
    uart_puts("Type a port letter then a digit, e.g.  d7  or  c1\r\n");
    uart_puts("  a = PORTA (sensors)   b = PORTB (motors, ISP)\r\n");
    uart_puts("  c = PORTC (TWI, JTAG) d = PORTD (serial, motor)\r\n");
    uart_puts("PD0 and PD1 are refused - they are this serial link.\r\n");
    uart_puts("Motor pins will twitch the wheels. Lift the robot first.\r\n");
    describe();

    for (;;) {
        set_pin(1);
        uart_puts("  HIGH  (expect about 5 V in the column)\r\n");
        if (wait_ms(2000)) continue;
        set_pin(0);
        uart_puts("  LOW   (expect about 0 V in the column)\r\n");
        wait_ms(2000);
    }
    return 0;
}
