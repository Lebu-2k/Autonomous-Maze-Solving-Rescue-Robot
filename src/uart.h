#ifndef UART_H
#define UART_H
#include <stdint.h>
#include <avr/pgmspace.h>

void    uart_init(void);
void    uart_putc(char c);
/* Literals only - the macro puts them in flash. uart_puts_ram() for buffers.
 * See uart.c: this is not optional on a 2 KB part. */
void    uart_puts_p(const char *s);
void    uart_puts_ram(const char *s);
#define uart_puts(lit) uart_puts_p(PSTR(lit))
void    uart_print_num(int32_t n);
/* Two hex digits, for register values. */
void    uart_print_hex(uint8_t v);
/* Returns 0 when nothing has arrived, otherwise the byte. */
uint8_t uart_getc_nonblock(void);

#endif
