/*
 * deadband_test.c - find the duty at which each wheel actually starts turning,
 * and match the two wheels to each other.
 *
 *   make TARGET=deadband_test
 *   make flash TARGET=deadband_test
 *
 * Two identical motors never start at the same duty. Below its deadband a
 * motor only buzzes, and if the two wheels differ the car curves at low speed
 * and the PID has to fight a constant bias. Measuring it is the fix.
 *
 * MODES
 *   d  Discover. Ramps ONE wheel at a time from 0 in steps of 2, holding each
 *      for 300 ms. PRESS ANY KEY the instant that wheel begins to turn. Runs
 *      left forward, left reverse, right forward, right reverse, then prints
 *      a summary. Wheels must spin FREE - put the car on a box.
 *   c  Compensated drive. Both wheels, each remapped through its own measured
 *      deadband so they start together and track each other. +/- changes the
 *      commanded speed. Run this after 'd' to check the numbers are right.
 *   t  Live trim. Both wheels forward at one duty, +/- shifts the right wheel
 *      only. Drive it on the floor and trim until it runs straight.
 *   p  Print the results as #defines to paste into src/config.h.
 *   s  Stop.
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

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

#define STEP      2      /* duty increment while ramping        */
#define DWELL_MS  300    /* time at each step                   */
#define NOT_FOUND 255    /* wheel never moved                   */

static uint8_t db_lf = NOT_FOUND, db_lr = NOT_FOUND;
static uint8_t db_rf = NOT_FOUND, db_rr = NOT_FOUND;
static uint8_t have_results = 0;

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

static void motors_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}

/* Raw duty - no floor, no trim. Measuring the deadband means not hiding it. */
static void motors_set(int16_t left, int16_t right) {
    if (left >= 0) { PORTB |=  (1 << IN1); PORTB &= ~(1 << IN2); }
    else           { PORTB &= ~(1 << IN1); PORTB |=  (1 << IN2); left = -left; }
    if (right >= 0) { PORTB |=  (1 << IN3); PORTD &= ~(1 << IN4); }
    else            { PORTB &= ~(1 << IN3); PORTD |=  (1 << IN4); right = -right; }
    if (left  > 255) left  = 255;
    if (right > 255) right = 255;
    OCR0 = (uint8_t)left; OCR1A = (uint8_t)right;
}

static uint8_t key(void)       { return (UCSRA & (1 << RXC)) ? UDR : 0; }
static void    flush_keys(void){ while (UCSRA & (1 << RXC)) (void)UDR; }
static uint8_t wait_key(uint16_t ms) {
    while (ms--) { uint8_t k = key(); if (k) return k; _delay_ms(1); }
    return 0;
}

/* Ramp one wheel and return the duty at which the user reported movement. */
static uint8_t find_start(const char *label, int8_t which, int8_t sign) {
    uart_puts("\r\n--- "); uart_puts(label);
    uart_puts(" --- press ANY KEY the moment it moves\r\n");
    flush_keys();

    for (int16_t d = 0; d <= 255; d += STEP) {
        int16_t v = (int16_t)(sign > 0 ? d : -d);
        if (which < 0) motors_set(v, 0); else motors_set(0, v);

        uart_puts("  duty="); uart_num(d); uart_puts("\r\n");

        if (wait_key(DWELL_MS)) {
            motors_set(0, 0);
            uart_puts("  -> starts at "); uart_num(d); uart_puts("\r\n");
            flush_keys();
            _delay_ms(600);
            return (uint8_t)d;
        }
    }
    motors_set(0, 0);
    uart_puts("  -> NEVER MOVED\r\n");
    return NOT_FOUND;
}

static uint8_t umax(uint8_t a, uint8_t b) { return a > b ? a : b; }

static void print_results(void) {
    if (!have_results) { uart_puts("\r\nRun 'd' first.\r\n"); return; }

    uart_puts("\r\n================ RESULTS ================\r\n");
    uart_puts("  LEFT  forward starts at "); uart_num(db_lf); uart_puts("\r\n");
    uart_puts("  LEFT  reverse starts at "); uart_num(db_lr); uart_puts("\r\n");
    uart_puts("  RIGHT forward starts at "); uart_num(db_rf); uart_puts("\r\n");
    uart_puts("  RIGHT reverse starts at "); uart_num(db_rr); uart_puts("\r\n");

    int16_t diff = (int16_t)db_rf - (int16_t)db_lf;
    uart_puts("\r\n  right-minus-left (forward) = "); uart_num(diff);
    uart_puts(diff > 0 ? "  (right is the lazy one)\r\n"
                       : "  (left is the lazy one)\r\n");

    uint8_t floor_v = umax(umax(db_lf, db_lr), umax(db_rf, db_rr));
    uart_puts("\r\n  Paste into src/config.h:\r\n");
    uart_puts("    #define MIN_PWM          "); uart_num(floor_v);
    uart_puts("   /* highest of the four */\r\n");
    uart_puts("    #define DEADBAND_LEFT    "); uart_num(db_lf); uart_puts("\r\n");
    uart_puts("    #define DEADBAND_RIGHT   "); uart_num(db_rf); uart_puts("\r\n");
    uart_puts("\r\n  BASE_SPEED must sit well above "); uart_num(floor_v);
    uart_puts(" or a wheel stalls mid-correction.\r\n");
    uart_puts("=========================================\r\n");
}

static void discover(void) {
    uart_puts("\r\n### DEADBAND DISCOVERY ###\r\n");
    uart_puts("Put the car on a box - wheels must spin free.\r\n");
    uart_puts("Watch ONE wheel at a time and press a key the instant it turns.\r\n");
    _delay_ms(2500);

    db_lf = find_start("LEFT  FORWARD", -1, +1);
    db_lr = find_start("LEFT  REVERSE", -1, -1);
    db_rf = find_start("RIGHT FORWARD", +1, +1);
    db_rr = find_start("RIGHT REVERSE", +1, -1);

    have_results = 1;
    print_results();
}

/* Map 0..255 onto deadband..255 so both wheels break away together. */
static int16_t compensate(int16_t cmd, uint8_t deadband) {
    if (cmd <= 0) return 0;
    if (deadband >= 255) return cmd;
    return (int16_t)(deadband + ((int32_t)cmd * (255 - deadband)) / 255);
}

static void compensated_drive(void) {
    if (!have_results) { uart_puts("\r\nRun 'd' first.\r\n"); return; }
    int16_t cmd = 40;
    uart_puts("\r\n### COMPENSATED DRIVE ###  +/- speed, s stops\r\n");
    for (;;) {
        int16_t l = compensate(cmd, db_lf);
        int16_t r = compensate(cmd, db_rf);
        motors_set(l, r);
        uart_puts("  cmd="); uart_num(cmd);
        uart_puts("  ->  L="); uart_num(l);
        uart_puts(" R=");      uart_num(r); uart_puts("\r\n");

        uint8_t k = wait_key(500);
        if (k == '+' && cmd < 245) cmd += 5;
        if (k == '-' && cmd >   0) cmd -= 5;
        if (k == 's' || k == 'S') { motors_set(0, 0); uart_puts("stopped\r\n"); return; }
    }
}

static void trim_drive(void) {
    int16_t base = 60, trim = 0;
    uart_puts("\r\n### LIVE TRIM ###  +/- trims RIGHT, </> change base, s stops\r\n");
    for (;;) {
        motors_set(base, base + trim);
        uart_puts("  base="); uart_num(base);
        uart_puts(" trim=");  uart_num(trim);
        uart_puts("  ->  L="); uart_num(base);
        uart_puts(" R=");      uart_num(base + trim); uart_puts("\r\n");

        uint8_t k = wait_key(500);
        if (k == '+') trim += 2;
        if (k == '-') trim -= 2;
        if (k == '>' && base < 240) base += 5;
        if (k == '<' && base >  10) base -= 5;
        if (k == 's' || k == 'S') {
            motors_set(0, 0);
            uart_puts("stopped. final trim = "); uart_num(trim); uart_puts("\r\n");
            return;
        }
    }
}

static void menu(void) {
    uart_puts("\r\n d = discover deadbands   c = compensated drive\r\n");
    uart_puts(  " t = live trim            p = print results    s = stop\r\n> ");
}

int main(void) {
    uart_init();
    motors_init();
    motors_set(0, 0);

    uart_puts("\r\n=== wheel deadband / match test ===\r\n");
    uart_puts("F_CPU="); uart_num(F_CPU); uart_puts("\r\n");
    menu();

    for (;;) {
        uint8_t k = key();
        if (!k) continue;
        switch (k) {
            case 'd': case 'D': discover();          menu(); break;
            case 'c': case 'C': compensated_drive(); menu(); break;
            case 't': case 'T': trim_drive();        menu(); break;
            case 'p': case 'P': print_results();     menu(); break;
            case 's': case 'S': motors_set(0, 0); uart_puts("stopped\r\n"); menu(); break;
            default: break;
        }
    }
    return 0;
}
