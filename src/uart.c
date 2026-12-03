#include "config.h"
#include "uart.h"
#include <avr/pgmspace.h>
#include <stdlib.h>

void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);   /* 8N1 */

    /* Pull RXD up. An idle serial line sits HIGH; an unplugged one floats,
     * and a floating input picks up enough noise from the motors to look
     * like incoming bytes - which the key parser would happily obey, so a
     * robot with no radio attached could stop itself or rewrite its own
     * settings mid-run. The pull-up makes "nothing attached" read as
     * "nothing being sent". */
    DDRD  &= (uint8_t)~(1 << PD0);
    PORTD |=  (uint8_t)(1 << PD0);
}

void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }

/* Strings live in FLASH. On an ATmega32 with 2 KB of RAM the diagnostic text
 * in this firmware reached 1.5 KB of .data, leaving barely 240 bytes of stack
 * for a call chain that runs run -> scan_for_path -> turn_by_deg ->
 * poll_keys -> handle_key -> print_settings -> uart_print_num, with a line_t
 * at several levels. The stack ran into .bss and nothing worked. uart_puts()
 * is a macro wrapping the literal in PSTR; uart_puts_ram() is for buffers,
 * which is only uart_print_num. */
void uart_puts_p(const char *s) {
    char c;
    while ((c = (char)pgm_read_byte(s++))) uart_putc(c);
}
void uart_puts_ram(const char *s) { while (*s) uart_putc(*s++); }

/* 32-bit worst case is "-2147483648": 11 chars plus the terminator. */
void uart_print_num(int32_t n) { char buf[12]; ltoa(n, buf, 10); uart_puts_ram(buf); }

void uart_print_hex(uint8_t v) {
    const char *h = "0123456789ABCDEF";
    uart_putc(h[(v >> 4) & 0xF]);
    uart_putc(h[v & 0xF]);
}

/* Returns 0 when there is nothing to read, and also when what arrived was
 * malformed. A byte with a framing or overrun error is noise (bad baud rate,
 * a half-connected radio, a brownout on the HC-05), never a command, so it is
 * read to clear the flag and thrown away. Parity is not checked: the link is
 * 8N1, so there is none, and the bit is spelled PE on some avr-libc versions
 * and UPE on others. */
uint8_t uart_getc_nonblock(void) {
    uint8_t st = UCSRA;
    if (!(st & (1 << RXC))) return 0;
    uint8_t c = UDR;
    if (st & ((1 << FE) | (1 << DOR))) return 0;
    return c;
}
