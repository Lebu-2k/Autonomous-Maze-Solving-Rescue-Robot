/*
 * hc05_test.c - get an HC-05 talking, when you cannot see its output yet.
 *
 *   make TARGET=hc05_test
 *   make flash TARGET=hc05_test
 *
 * WIRING FIRST - this is where it usually goes wrong:
 *
 *   pin 14 = PD0 = RXD  is the MCU's INPUT.  HC-05 TXD -> here, direct.
 *   pin 15 = PD1 = TXD  is the MCU's OUTPUT. The DIVIDER starts here.
 *
 *     pin 15 --[ R1 ]--+--> HC-05 RXD        R1 = 10k (or 10k||10k = 5k)
 *                      |                     R2 = 20k (or 10k)
 *                    [ R2 ]                  any pair with R2 = 2 x R1
 *                      |                     gives 3.33 V, which clears the
 *                     GND                    module's ~2.31 V threshold
 *
 * Running the divider from pin 14 drives nothing - it is an input - and if the
 * module's TXD lands there too, the HC-05's own transmit is fed back into its
 * own receive through the divider. That is a loopback, and it produces the odd
 * stray character rather than real output.
 *
 * WHAT THIS DOES
 * The module's baud rate is often the unknown, so it SWEEPS: it announces
 * itself at 9600, 19200, 38400, 57600 and 115200 in turn, about two seconds
 * each, over and over. Leave your terminal on one setting and wait - whichever
 * line comes out readable tells you the module's actual baud.
 *
 *     === HC-05 OK AT 9600 ===
 *
 * Anything you send back is ECHOED, and also TWITCHES THE MOTORS - so even
 * with nothing readable on screen, a twitch proves the receive path works.
 * Put the car on a box.
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

#if F_CPU >= 8000000UL
#  define PWM_CS_T0 ((1 << CS01) | (1 << CS00))
#  define PWM_CS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_T0  (1 << CS01)
#  define PWM_CS_T1  (1 << CS11)
#endif

#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define IN4 PD4
#define TWITCH_SPEED 100
#define TWITCH_MS     70

static const uint32_t BAUDS[] = { 9600, 19200, 38400, 57600, 115200 };
#define NUM_BAUDS (sizeof BAUDS / sizeof BAUDS[0])

static void uart_set_baud(uint32_t baud) {
    while (!(UCSRA & (1 << UDRE)));          /* let the last byte finish */
    _delay_ms(2);
    uint16_t ubrr = (uint16_t)((F_CPU / (8UL * baud)) - 1UL);
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(ubrr >> 8);
    UBRRL = (uint8_t)(ubrr);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(uint32_t n) { char b[12]; ultoa(n, b, 10); uart_puts(b); }

static void motors_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}
static void motors_raw(int16_t l, int16_t r) {
    if (l >= 0) { PORTB |=  (1 << IN1); PORTB &= (uint8_t)~(1 << IN2); }
    else        { PORTB &= (uint8_t)~(1 << IN1); PORTB |= (1 << IN2); l = (int16_t)-l; }
    if (r >= 0) { PORTB |=  (1 << IN3); PORTD &= (uint8_t)~(1 << IN4); }
    else        { PORTB &= (uint8_t)~(1 << IN3); PORTD |= (1 << IN4); r = (int16_t)-r; }
    OCR0 = (uint8_t)(l > 255 ? 255 : l);
    OCR1A = (uint8_t)(r > 255 ? 255 : r);
}

/* Shake on the spot, so a received byte is visible without any display. */
static void twitch(void) {
    motors_raw(TWITCH_SPEED, -TWITCH_SPEED);
    _delay_ms(TWITCH_MS);
    motors_raw(-TWITCH_SPEED, TWITCH_SPEED);
    _delay_ms(TWITCH_MS);
    motors_raw(0, 0);
}

/* Echo anything that arrives, and twitch. Returns 1 if a byte was seen. */
static uint8_t service_rx(void) {
    if (!(UCSRA & (1 << RXC))) return 0;
    uint8_t c = UDR;
    uart_puts("\r\nRX got: '");
    uart_putc((c >= 32 && c < 127) ? (char)c : '?');
    uart_puts("' = 0x");
    const char *h = "0123456789ABCDEF";
    uart_putc(h[(c >> 4) & 0xF]);
    uart_putc(h[c & 0xF]);
    uart_puts("\r\n");
    twitch();
    return 1;
}

int main(void) {
    motors_init();
    motors_raw(0, 0);
    uart_set_baud(9600);

    /* Three twitches on reset: the code is running even if nothing is
     * readable yet. */
    for (uint8_t i = 0; i < 3; i++) { twitch(); _delay_ms(150); }

    for (;;) {
        for (uint8_t b = 0; b < NUM_BAUDS; b++) {
            uart_set_baud(BAUDS[b]);

            /* Sent three times so a terminal that joins mid-line still gets a
             * clean one. */
            for (uint8_t rep = 0; rep < 3; rep++) {
                uart_puts("\r\n=== HC-05 OK AT ");
                uart_num(BAUDS[b]);
                uart_puts(" ===\r\n");
                uart_puts("If you can read this, set your terminal to this "
                          "baud and use it everywhere.\r\n");

                for (uint8_t t = 0; t < 60; t++) {   /* ~600 ms, watching RX */
                    service_rx();
                    _delay_ms(10);
                }
            }
        }
    }
    return 0;
}
