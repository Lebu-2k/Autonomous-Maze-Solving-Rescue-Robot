/*
 * turn_test.c - why a turn on the spot comes out as a forward arc.
 *
 *   make TARGET=turn_test
 *   make flash TARGET=turn_test
 *
 * WHAT IT IS FOR
 * A robot that arcs instead of rotating has one wheel doing less than the
 * other, and there are only three reasons: that wheel cannot go backwards at
 * all (a wiring or bridge fault), it can but needs far more duty (the
 * reverse deadband), or both wheels are fine and the floor is the problem.
 * Tuning cannot tell those apart. This can, because it drives ONE direction
 * at a time and names it before it moves.
 *
 * PUT THE CAR ON A BOX first, wheels clear of the table. Watch the wheels,
 * not the car. Then put it on the floor and run it again - a pair that
 * passes in the air and fails on the ground is a traction or caster problem,
 * not an electrical one.
 *
 * WHAT YOU SHOULD SEE
 * Six steps, each announced, 1.2 s of movement and a pause:
 *
 *   LEFT  forward      left wheel turns forward,  right still
 *   LEFT  reverse      left wheel turns backward, right still
 *   RIGHT forward      right wheel turns forward, left still
 *   RIGHT reverse      right wheel turns backward, left still
 *   SPIN RIGHT         left forward, right backward, on the spot
 *   SPIN LEFT          left backward, right forward, on the spot
 *
 * READING IT
 *   a wheel dead in ONE direction only  -> that half-bridge or its IN pin.
 *       Swap the two motor wires at the L298N: if the dead direction follows
 *       the motor, the motor is at fault; if it stays with the terminal, the
 *       board is. OUT1/OUT2 is driven by IN1/IN2 and gated by ENA; OUT3/OUT4
 *       by IN3/IN4 and ENB. A motor on one pair with its enable on the other
 *       behaves exactly like this.
 *   a wheel dead in BOTH directions     -> its enable, its PWM pin, or a wire.
 *   both turn but reverse is much slower -> the reverse deadband. Raise the
 *       duty with + until reverse matches forward, and carry the difference
 *       into REV_BOOST in the black-lines config.h.
 *   both fine in the air, arcs on the floor -> weight over one wheel, or a
 *       caster that will not swivel. Nothing in the firmware fixes that.
 *
 * KEYS (9600 8N1)
 *   + -   duty up / down by 10
 *   b B   reverse boost down / up by 5 - extra duty for a reversing wheel
 *   space pause / resume
 *   1-6   jump straight to that step and hold it there
 *   0     back to the cycle
 *
 * WIRING, as on the robot:
 *   Left  : IN1=PB0 IN2=PB1  ENA=PB3 (OC0)
 *   Right : IN3=PB2 IN4=PD4  ENB=PD5 (OC1A)
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#define L_IN1 PB0
#define L_IN2 PB1
#define R_IN3 PB2
#define R_IN4 PD4
#define L_EN  PB3      /* OC0,  OCR0  */
#define R_EN  PD5      /* OC1A, OCR1A */

#define LED_PIN PC7

#define STEP_MS   1200
#define PAUSE_MS   700

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int16_t n) { char b[8]; itoa(n, b, 10); uart_puts(b); }
static uint8_t uart_getc(void) {
    if (!(UCSRA & (1 << RXC))) return 0;
    return UDR;
}

static void pwm_init(void) {
    DDRB |= (1 << L_IN1) | (1 << L_IN2) | (1 << R_IN3) | (1 << L_EN);
    DDRD |= (1 << R_IN4) | (1 << R_EN);
    DDRC |= (1 << LED_PIN);

    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | (1 << CS01) | (1 << CS00);
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
    OCR0 = 0; OCR1A = 0;
}

static int16_t duty  = 140;   /* the firmware's TURN_SPEED_INIT */
static int16_t boost = 0;     /* extra for a reversing wheel     */

/* dir: +1 forward, -1 reverse, 0 off. */
static void wheel_left(int8_t dir) {
    int16_t d = duty;
    if (dir > 0)      { PORTB |=  (1 << L_IN1); PORTB &= ~(1 << L_IN2); }
    else if (dir < 0) { PORTB &= ~(1 << L_IN1); PORTB |=  (1 << L_IN2);
                        d += boost; if (d > 255) d = 255; }
    else              { PORTB &= ~(1 << L_IN1); PORTB &= ~(1 << L_IN2); d = 0; }
    OCR0 = (uint8_t)(dir ? d : 0);
}

static void wheel_right(int8_t dir) {
    int16_t d = duty;
    if (dir > 0)      { PORTB |=  (1 << R_IN3); PORTD &= ~(1 << R_IN4); }
    else if (dir < 0) { PORTB &= ~(1 << R_IN3); PORTD |=  (1 << R_IN4);
                        d += boost; if (d > 255) d = 255; }
    else              { PORTB &= ~(1 << R_IN3); PORTD &= ~(1 << R_IN4); d = 0; }
    OCR1A = (uint8_t)(dir ? d : 0);
}

static void all_off(void) { wheel_left(0); wheel_right(0); }

static void report(void) {
    uart_puts("  duty=");  uart_num(duty);
    uart_puts("  boost="); uart_num(boost);
    uart_puts("  (reversing wheel gets ");
    uart_num(duty + boost > 255 ? 255 : duty + boost);
    uart_puts(")\r\n");
}

/* Returns 0 normally, or 1-6 if a key asked to pin one step. Polled in small
 * slices so a keypress lands during a step rather than after it. */
static uint8_t wait_ms(uint16_t ms, uint8_t *pinned) {
    while (ms >= 10) {
        uint8_t k = uart_getc();
        if (k) {
            switch (k) {
                case '+': if (duty < 250) duty += 10; report(); break;
                case '-': if (duty >  30) duty -= 10; report(); break;
                case 'B': if (boost < 200) boost += 5; report(); break;
                case 'b': if (boost >   0) boost -= 5; report(); break;
                case ' ':
                    all_off();
                    uart_puts("  paused - any key to go on\r\n");
                    while (!uart_getc()) { }
                    break;
                case '0': *pinned = 0; uart_puts("  cycling\r\n"); break;
                default:
                    if (k >= '1' && k <= '6') {
                        *pinned = (uint8_t)(k - '0');
                        uart_puts("  holding step ");
                        uart_num(*pinned); uart_puts("\r\n");
                        return 1;
                    }
            }
        }
        _delay_ms(10);
        ms = (uint16_t)(ms - 10);
    }
    return 0;
}

static void run_step(uint8_t n) {
    switch (n) {
        case 1: uart_puts("LEFT  forward   - left wheel FORWARD, right still\r\n");
                wheel_left(+1);  wheel_right(0);  break;
        case 2: uart_puts("LEFT  reverse   - left wheel BACKWARD, right still\r\n");
                wheel_left(-1);  wheel_right(0);  break;
        case 3: uart_puts("RIGHT forward   - right wheel FORWARD, left still\r\n");
                wheel_left(0);   wheel_right(+1); break;
        case 4: uart_puts("RIGHT reverse   - right wheel BACKWARD, left still\r\n");
                wheel_left(0);   wheel_right(-1); break;
        case 5: uart_puts("SPIN RIGHT      - left fwd, right back, ON THE SPOT\r\n");
                wheel_left(+1);  wheel_right(-1); break;
        case 6: uart_puts("SPIN LEFT       - left back, right fwd, ON THE SPOT\r\n");
                wheel_left(-1);  wheel_right(+1); break;
        default: all_off(); break;
    }
}

int main(void) {
    pwm_init();
    uart_init();
    all_off();

    uart_puts("\r\n=== turn_test ===\r\n"
              "Car ON A BOX, wheels clear. Watch the WHEELS.\r\n"
              "+ - duty   B b boost   space pause   1-6 hold a step   0 cycle\r\n");
    report();

    uint8_t pinned = 0, n = 1;
    for (;;) {
        run_step(pinned ? pinned : n);
        PORTC |= (1 << LED_PIN);
        wait_ms(STEP_MS, &pinned);

        all_off();
        PORTC &= ~(1 << LED_PIN);
        wait_ms(PAUSE_MS, &pinned);

        if (!pinned && ++n > 6) { n = 1; uart_puts("\r\n"); }
    }
    return 0;
}
