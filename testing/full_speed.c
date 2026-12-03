/*
 * full_speed.c - both motors forward, full speed, nothing else.
 *
 *   make TARGET=full_speed
 *   make flash TARGET=full_speed
 *
 * The simplest possible check that both wheels turn the same way at the same
 * command. Enables are held high as plain outputs - full duty, no PWM - and
 * both channels are set forward.
 *
 * PUT THE CAR ON A BOX. It starts after three seconds and does not stop.
 *
 * WHAT TO LOOK FOR
 *   both wheels turning the SAME way   wiring is consistent
 *   one turning backwards              swap that motor's two leads at the
 *                                      L298N OUT terminals
 *   one clearly slower                 that is the mismatch - driver_test
 *                                      will tell you whether the driver or
 *                                      the motor is responsible
 *
 * "Same way" means both wheels carry the car in the same direction. Looking at
 * the robot from the side, the left and right wheels spin OPPOSITE ways as you
 * see them, because you are looking at opposite faces - judge it by which way
 * the car would travel, not by the wheels alone.
 */

#ifndef F_CPU
#define F_CPU 1000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>

/* Motor A : IN1 = PB0, IN2 = PB1, ENA = PB3
 * Motor B : IN3 = PB2, IN4 = PD4, ENB = PD5 */
#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define ENA PB3
#define IN4 PD4
#define ENB PD5

int main(void)
{
    /* every motor pin an output */
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA);
    DDRD |= (1 << IN4) | (1 << ENB);

    /* everything off while you let go of the car */
    PORTB &= (unsigned char)~((1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << ENA));
    PORTD &= (unsigned char)~((1 << IN4) | (1 << ENB));

    _delay_ms(3000);

    /* Both channels forward. IN1 high with IN2 low drives one way; IN2 high
     * with IN1 low drives the other. Both high or both low is a brake. */
    PORTB |=  (1 << IN1);
    PORTB &= (unsigned char)~(1 << IN2);

    PORTB |=  (1 << IN3);
    PORTD &= (unsigned char)~(1 << IN4);

    /* Enables high = 100% duty. The L298N drives nothing at all while these
     * are low, however the direction pins are set - which is why a sketch that
     * never touches them looks dead. */
    PORTB |= (1 << ENA);
    PORTD |= (1 << ENB);

    for (;;) { }

    return 0;
}
