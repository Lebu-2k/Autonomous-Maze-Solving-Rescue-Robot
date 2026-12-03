/*
 * rc_test.c - drive the robot from the keyboard, with a trim that can actually
 * straighten it.
 *
 *   make TARGET=rc_test
 *   make flash TARGET=rc_test
 *
 * WHY THE PLAIN VERSION CURVES
 * Holding ENA and ENB HIGH as ordinary outputs gives both wheels 100% duty.
 * Two DC motors are never identical - gearbox friction, brush wear and winding
 * resistance all differ - so one turns faster and the robot arcs. At 100% there
 * is no headroom left to slow the faster one, so no amount of code can correct
 * it. The enables have to be PWM.
 *
 * ENA is PB3 = OC0 (Timer0) and ENB is PD5 = OC1A (Timer1), so both timers are
 * used, one per wheel.
 *
 * KEYS
 *   f b l r s   forward, back, left, right, stop
 *   + -         base speed
 *   , .         TRIM: ',' slows motor A, '.' slows motor B.
 *               Drive forward and press whichever straightens it.
 *   z           zero the trim
 *   ?           print the current values
 *
 * TRIM IS A PERCENTAGE, NOT AN OFFSET. Measured on this robot, one wheel ran
 * about 40% stronger than the other at the same duty - that is a difference in
 * GAIN, so the correction has to scale with speed. A fixed offset tuned at one
 * speed is wrong at every other speed; a percentage holds everywhere.
 */

#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#if F_CPU >= 8000000UL
#  define PWM_CS_T0 ((1 << CS01) | (1 << CS00))
#  define PWM_CS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_T0  (1 << CS01)
#  define PWM_CS_T1  (1 << CS11)
#endif

/* Motor A : IN1 = PB0, IN2 = PB1, ENA = PB3 (OC0)
 * Motor B : IN3 = PB2, IN4 = PD4, ENB = PD5 (OC1A) */
#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define IN4 PD4

#define BASE_INIT 120
#define TRIM_MAX   60           /* percent */

static int16_t base = BASE_INIT;
static int16_t trim = 0;        /* percent: + slows motor A, - slows motor B */

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (unsigned char)(UBRR_VALUE >> 8);
    UBRRL = (unsigned char)UBRR_VALUE;
    UCSRB = (1 << RXEN) | (1 << TXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts(b); }
/* Non-blocking, unlike a plain uart_receive() that waits forever - the trim
 * has to be adjustable while the wheels are turning. */
static unsigned char key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

static void pwm_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);

    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}

static unsigned char clamp(int16_t v) {
    if (v < 0)   return 0;
    if (v > 255) return 255;
    return (unsigned char)v;
}

/* Scale the stronger wheel down by a percentage. Because it is a ratio it
 * stays correct as the base speed changes, which a fixed offset would not. */
static int16_t duty_a(void) {
    int16_t g = (trim > 0) ? (int16_t)(100 - trim) : 100;
    return (int16_t)(((int32_t)base * g) / 100);
}
static int16_t duty_b(void) {
    int16_t g = (trim < 0) ? (int16_t)(100 + trim) : 100;
    return (int16_t)(((int32_t)base * g) / 100);
}
static void apply_duty(void) {
    OCR0  = clamp(duty_a());
    OCR1A = clamp(duty_b());
}

static void stop_car(void) {
    OCR0 = 0; OCR1A = 0;
    PORTB &= (unsigned char)~((1 << IN1) | (1 << IN2) | (1 << IN3));
    PORTD &= (unsigned char)~(1 << IN4);
}
static void forward(void) {
    PORTB |=  (1 << IN1); PORTB &= (unsigned char)~(1 << IN2);
    PORTB |=  (1 << IN3); PORTD &= (unsigned char)~(1 << IN4);
    apply_duty();
}
static void reverse(void) {
    PORTB &= (unsigned char)~(1 << IN1); PORTB |= (1 << IN2);
    PORTB &= (unsigned char)~(1 << IN3); PORTD |= (1 << IN4);
    apply_duty();
}
static void spin_a(void) {   /* motor A forward, motor B back */
    PORTB |=  (1 << IN1); PORTB &= (unsigned char)~(1 << IN2);
    PORTB &= (unsigned char)~(1 << IN3); PORTD |= (1 << IN4);
    apply_duty();
}
static void spin_b(void) {
    PORTB &= (unsigned char)~(1 << IN1); PORTB |= (1 << IN2);
    PORTB |=  (1 << IN3); PORTD &= (unsigned char)~(1 << IN4);
    apply_duty();
}

static void show(void) {
    uart_puts("\r\n  base="); uart_num(base);
    uart_puts("  trim=");     uart_num(trim);
    uart_puts("%   ->  A=");  uart_num(clamp(duty_a()));
    uart_puts("  B=");        uart_num(clamp(duty_b()));
    uart_puts("\r\n  f b l r s | + - speed | , . trim | z zero | ?\r\n");
}

int main(void) {
    pwm_init();
    uart_init();
    stop_car();

    uart_puts("\r\n=== drive test with trim ===\r\n"
              "Drive forward and press ',' or '.' until it runs straight.\r\n"
              "Whichever key straightens it is slowing the faster wheel.\r\n");
    show();

    for (;;) {
        unsigned char cmd = key();
        if (!cmd) { _delay_ms(5); continue; }

        switch (cmd) {
            case 'f': case 'F': forward();  break;
            case 'b': case 'B': reverse();  break;
            case 'l': case 'L': spin_b();   break;
            case 'r': case 'R': spin_a();   break;
            case 's': case 'S': stop_car(); break;

            case '+': if (base < 250) base += 5;  apply_duty(); show(); break;
            case '-': if (base >  40) base -= 5;  apply_duty(); show(); break;
            case ',': if (trim > -TRIM_MAX) trim -= 2; apply_duty(); show(); break;   /* A down 2% */
            case '.': if (trim <  TRIM_MAX) trim += 2; apply_duty(); show(); break;   /* B down 2% */
            case 'z': case 'Z': trim = 0; apply_duty(); show(); break;
            case '?': show(); break;
            default: break;
        }
    }
    return 0;
}
