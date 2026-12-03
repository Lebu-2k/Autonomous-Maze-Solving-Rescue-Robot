/*
 * motor_test.c - L298N and motor bring-up. No sensors are read.
 *
 *   make legacy LEGACY=motor_test
 *   make flash TARGET=motor_test
 *
 * PUT THE CAR ON A BOX so the wheels spin free, or it will drive off the table.
 *
 * Runs an automatic sequence, narrating each step over UART so you can see
 * what SHOULD be happening while you watch what actually happens:
 *
 *   1. LEFT  motor forward, then reverse
 *   2. RIGHT motor forward, then reverse
 *   3. Both ramp 0 -> 150 duty, so you can read off where each wheel starts
 *   4. Both forward - the straight-line test
 *
 * Keys (over the HC-05, optional):
 *   1/2  left forward / reverse      3/4  right forward / reverse
 *   f/b  both forward / reverse      s    stop and hold
 *   g    resume the automatic sequence
 *   +/-  change the manual speed
 *
 * Unlike the flight firmware this applies NO minimum-PWM floor: duty goes out
 * exactly as commanded, so the ramp shows each motor's true deadband.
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
#  define PWM_CS_T0 ((1 << CS01) | (1 << CS00))   /* /64 */
#  define PWM_CS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_T0  (1 << CS01)                  /* /8  */
#  define PWM_CS_T1  (1 << CS11)
#endif

/* Left: IN1=PB0 IN2=PB1 ENA=PB3(OC0).  Right: IN3=PB2 IN4=PD4 ENB=PD5(OC1A) */
#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define IN4 PD4

#define TEST_SPEED  90      /* duty for the individual motor steps */
#define STRAIGHT    90      /* duty for the straight-line test     */

/* If the car veers during the straight test, one motor is weaker. Trim it:
 * positive numbers speed the RIGHT wheel up relative to the left. */
#define RIGHT_TRIM  0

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
    OCR0  = 0;
    OCR1A = 0;
}

/* Raw: no deadband floor, no clamping beyond the 8-bit range. */
static void motors_set(int16_t left, int16_t right) {
    if (left >= 0) { PORTB |=  (1 << IN1); PORTB &= ~(1 << IN2); }
    else           { PORTB &= ~(1 << IN1); PORTB |=  (1 << IN2); left = -left; }
    if (right >= 0) { PORTB |=  (1 << IN3); PORTD &= ~(1 << IN4); }
    else            { PORTB &= ~(1 << IN3); PORTD |=  (1 << IN4); right = -right; }
    if (left  > 255) left  = 255;
    if (right > 255) right = 255;
    OCR0  = (uint8_t)left;
    OCR1A = (uint8_t)right;
}

static uint8_t key(void) {
    if (!(UCSRA & (1 << RXC))) return 0;
    return UDR;
}

/* Waits ms, but bails out early and returns the key if one arrives. */
static uint8_t wait_ms(uint16_t ms) {
    while (ms--) {
        uint8_t k = key();
        if (k) return k;
        _delay_ms(1);
    }
    return 0;
}

static int16_t manual_speed = TEST_SPEED;

/* Returns 1 if a key interrupted the sequence. */
static uint8_t step(const char *what, int16_t l, int16_t r, uint16_t ms, uint8_t *k) {
    uart_puts(what);
    uart_puts("  [L="); uart_num(l);
    uart_puts(" R=");   uart_num(r);
    uart_puts("]\r\n");
    motors_set(l, r);
    *k = wait_ms(ms);
    return (*k != 0);
}

static void manual(uint8_t k) {
    switch (k) {
        case '1': uart_puts("MANUAL: left forward\r\n");  motors_set( manual_speed, 0); break;
        case '2': uart_puts("MANUAL: left reverse\r\n");  motors_set(-manual_speed, 0); break;
        case '3': uart_puts("MANUAL: right forward\r\n"); motors_set(0,  manual_speed); break;
        case '4': uart_puts("MANUAL: right reverse\r\n"); motors_set(0, -manual_speed); break;
        case 'f': uart_puts("MANUAL: both forward\r\n");  motors_set( manual_speed,  manual_speed + RIGHT_TRIM); break;
        case 'b': uart_puts("MANUAL: both reverse\r\n");  motors_set(-manual_speed, -manual_speed - RIGHT_TRIM); break;
        case 's': uart_puts("MANUAL: stop\r\n");          motors_set(0, 0); break;
        case '+': if (manual_speed < 245) manual_speed += 10;
                  uart_puts("speed="); uart_num(manual_speed); uart_puts("\r\n"); break;
        case '-': if (manual_speed >  15) manual_speed -= 10;
                  uart_puts("speed="); uart_num(manual_speed); uart_puts("\r\n"); break;
        default: break;
    }
}

int main(void) {
    uart_init();
    motors_init();
    motors_set(0, 0);

    uart_puts("\r\n=== L298N / motor test ===\r\n");
    uart_puts("F_CPU="); uart_num(F_CPU); uart_puts("\r\n");
    uart_puts("PUT THE CAR ON A BOX - the wheels must spin free.\r\n");
    uart_puts("Keys: 1/2 left fwd/rev  3/4 right fwd/rev  f/b both  s stop  g resume  +/- speed\r\n");
    uart_puts("Starting in 3 s...\r\n");
    _delay_ms(3000);

    for (;;) {
        uint8_t k = 0;

        if (step("STOP                       ", 0, 0, 1500, &k)) { manual(k); goto paused; }

        uart_puts("\r\n-- individual motors --\r\n");
        if (step("LEFT  forward  (right still)",  TEST_SPEED, 0, 2000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 800,  &k)) { manual(k); goto paused; }
        if (step("LEFT  reverse  (right still)", -TEST_SPEED, 0, 2000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 800,  &k)) { manual(k); goto paused; }
        if (step("RIGHT forward  (left still) ", 0,  TEST_SPEED, 2000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 800,  &k)) { manual(k); goto paused; }
        if (step("RIGHT reverse  (left still) ", 0, -TEST_SPEED, 2000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 800,  &k)) { manual(k); goto paused; }

        uart_puts("\r\n-- ramp: note the duty where each wheel STARTS turning --\r\n");
        for (int16_t d = 0; d <= 150; d += 5) {
            uart_puts("  duty="); uart_num(d); uart_puts("\r\n");
            motors_set(d, d);
            k = wait_ms(250);
            if (k) { manual(k); goto paused; }
        }
        if (step("STOP                       ", 0, 0, 1000, &k)) { manual(k); goto paused; }

        uart_puts("\r\n-- straight line: both wheels, equal duty --\r\n");
        if (step("BOTH  forward              ", STRAIGHT, STRAIGHT + RIGHT_TRIM, 4000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 1500, &k)) { manual(k); goto paused; }
        if (step("BOTH  reverse              ", -STRAIGHT, -(STRAIGHT + RIGHT_TRIM), 4000, &k)) { manual(k); goto paused; }
        if (step("STOP                       ", 0, 0, 1500, &k)) { manual(k); goto paused; }

        uart_puts("\r\n=== sequence complete, repeating ===\r\n");
        continue;

    paused:
        uart_puts("(sequence paused - press 'g' to resume)\r\n");
        for (;;) {
            uint8_t c = key();
            if (c == 'g' || c == 'G') { uart_puts("resuming\r\n"); break; }
            if (c) manual(c);
        }
    }
    return 0;
}
