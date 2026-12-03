/*
 * uart_tx_test.c - is the ATmega actually transmitting, and does it reach the
 * HC-05? Diagnoses a dead TX path with nothing but a multimeter.
 *
 *   make TARGET=uart_tx_test
 *   make flash TARGET=uart_tx_test
 *
 * HOW IT WORKS
 * It alternates two phases you can tell apart without reading any serial:
 *
 *   STREAM (5 s) - transmits 0x55 back to back. In 8N1 that frame is
 *                  0 1 0 1 0 1 0 1 0 1 - exactly five low bits and five high,
 *                  so the TX line sits at a steady 50% duty and a multimeter
 *                  reads about HALF the idle voltage.
 *   IDLE   (3 s) - transmits nothing. An idle UART line is held HIGH.
 *
 * The difference between those two numbers is the whole test. LED on PC7
 * (through 220 ohm to GND) is lit during STREAM if you have one wired, but the
 * 5 s / 3 s rhythm is easy enough to follow without it.
 *
 * WHAT TO MEASURE, black probe on GND:
 *
 *   point                     idle      streaming   meaning
 *   ------------------------- --------- ----------- -------------------------
 *   ATmega PD1, pin 15        ~5.0 V    ~2.5 V      MCU is transmitting
 *   HC-05 RXD pin             ~3.3 V    ~1.7 V      divider is passing it
 *
 * READING IT
 *   PD1 does not move          -> the MCU is not transmitting: firmware, or a
 *                                 damaged PD1. Try another pin.
 *   PD1 moves, HC-05 RXD does not -> the divider between them is open or
 *                                 shorted. Check both resistors.
 *   Both move, still nothing arrives -> the HC-05's RX input is damaged, or
 *                                 the module is in AT mode (38400 baud) rather
 *                                 than pass-through. Swap the module to
 *                                 confirm.
 *
 * The HC-05's own LED is worth a glance too: slow ~2 s blink means paired and
 * connected, fast blink means it is not.
 */

#include <avr/io.h>
#include <util/delay.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

#define STREAM_MS 5000
#define IDLE_MS   3000

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

static void led(uint8_t on) {
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= (uint8_t)~(1 << LED_PIN);
}

/* Phase is held indefinitely, not timed.
 *
 * The first version alternated 5 s of streaming with 3 s of idle, and a
 * multimeter that averages over a second or more never settles on either
 * level - it shows the duty-weighted mean, (5 x 2.5 + 3 x 5.0) / 8 = 3.44 V,
 * which looks exactly like a pin stuck at 3.44 V. Holding one phase until a
 * key arrives gives the meter a steady DC level to read.
 *
 * MODES
 *   0   drive PD1 LOW  as a plain pin   -> PD1 0.00 V, RXD 0.00 V
 *   1   drive PD1 HIGH as a plain pin   -> PD1 5.00 V, RXD 3.33 V
 *   q   square wave, 1 s low / 1 s high -> watch the meter swing between them
 *   s   stream 0x55 over the USART      -> PD1 ~2.5 V, RXD ~1.7 V
 *   i   USART idle                      -> PD1 5.0 V,  RXD 3.3 V
 *
 * Modes 0, 1 and q are the cleanest test of the divider because they put a
 * steady DC level on the line with no framing involved - exactly 0 V and
 * exactly VCC, so the divider ratio is all you are measuring.
 *
 * Driving PD1 by hand means taking it back from the USART: while TXEN is set
 * the transmitter owns the pin regardless of DDRD, so TXEN is cleared in the
 * GPIO modes and restored in the USART ones. RXEN stays on throughout, so keys
 * keep working. */
typedef enum { PIN_LOW, PIN_HIGH, PIN_SQUARE, UART_STREAM, UART_IDLE } mode_t;

/* Take PD1 from the USART and drive it directly. */
static void pd1_gpio(uint8_t high) {
    UCSRB &= (uint8_t)~(1 << TXEN);
    DDRD  |= (1 << PD1);
    if (high) PORTD |=  (1 << PD1);
    else      PORTD &= (uint8_t)~(1 << PD1);
}
/* Hand PD1 back to the transmitter. */
static void pd1_uart(void) { UCSRB |= (1 << TXEN); }

static void banner(mode_t m) {
    pd1_uart();
    switch (m) {
        case PIN_LOW:     uart_puts("\r\n[PIN LOW]    PD1 0.00 V   RXD 0.00 V\r\n"); break;
        case PIN_HIGH:    uart_puts("\r\n[PIN HIGH]   PD1 5.00 V   RXD 3.33 V\r\n"); break;
        case PIN_SQUARE:  uart_puts("\r\n[SQUARE 1Hz] swings 0 <-> 5 V at PD1\r\n");  break;
        case UART_STREAM: uart_puts("\r\n[STREAM]     PD1 ~2.5 V   RXD ~1.7 V\r\n");  break;
        case UART_IDLE:   uart_puts("\r\n[IDLE]       PD1 5.0 V    RXD 3.3 V\r\n");   break;
    }
    uart_puts("  0 low | 1 high | q square | s stream | i idle\r\n");
}

int main(void) {
    mode_t mode = PIN_SQUARE;
    uint8_t sq = 0;

    LED_DDR |= (1 << LED_PIN);
    uart_init();

    uart_puts("\r\n=== UART TX path test ===\r\n"
              "Probe ATmega PD1 (pin 15) and the HC-05 RXD, black on GND.\r\n"
              "NOTE: the HC-05's TXD is its OUTPUT to the MCU and idles at\r\n"
              "~3.3 V constantly - correct, and unaffected by the divider.\r\n");
    banner(mode);

    for (;;) {
        uint8_t k = (UCSRA & (1 << RXC)) ? UDR : 0;
        switch (k) {
            case '0': mode = PIN_LOW;     banner(mode); break;
            case '1': mode = PIN_HIGH;    banner(mode); break;
            case 'q': case 'Q': mode = PIN_SQUARE;  banner(mode); break;
            case 's': case 'S': mode = UART_STREAM; banner(mode); break;
            case 'i': case 'I': mode = UART_IDLE;   banner(mode); break;
            default: break;
        }

        switch (mode) {
            case PIN_LOW:  pd1_gpio(0); led(0); _delay_ms(5); break;
            case PIN_HIGH: pd1_gpio(1); led(1); _delay_ms(5); break;

            case PIN_SQUARE:
                sq = !sq;
                pd1_gpio(sq);
                led(sq);
                _delay_ms(1000);       /* 1 s per level, easy to follow */
                break;

            case UART_STREAM:
                pd1_uart(); led(1);
                uart_putc(0x55);       /* 0 1 0 1 0 1 0 1 0 1 -> steady 50% */
                break;

            case UART_IDLE:
                pd1_uart(); led(0);
                _delay_ms(1);
                break;
        }
    }
    return 0;
}
