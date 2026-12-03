#include "config.h"
#include "motors.h"
#include "util.h"

void motors_init(void) {
    DDRB |= (1 << M_LEFT_IN1) | (1 << M_LEFT_IN2) | (1 << M_RIGHT_IN3) | (1 << PB3);
    DDRD |= (1 << M_RIGHT_IN4) | (1 << PD5);

    /* Fast PWM, non-inverting, TOP = 255 on both timers so the two wheels
     * share one duty scale. */
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_BITS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_BITS_T1;
    OCR0  = 0;
    OCR1A = 0;
}

/* No minimum-PWM floor. Steering is differential: the inner wheel HAS to be
 * able to fall below its deadband and stop, which is what it does physically
 * anyway. Clamping every output up to MIN_PWM (72) would pin the inner wheel
 * there across most of the correction range, so the robot would barely steer
 * until the correction was large enough to drive the value to zero outright.
 *
 * MIN_PWM instead sets the floor for BASE_SPEED, CREEP_SPEED and TURN_SPEED in
 * config.h, which is where a wheel genuinely needs to keep turning. */
static uint8_t pwm_clamp(int16_t v) {
    if (v <= 0)  return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

/* A wheel needs more duty to turn backwards than forwards: the gearbox, the
 * brush timing and the caster all favour one direction. Left uncompensated,
 * an in-place turn - one wheel forward, one back at the SAME number - only
 * turns the forward wheel, and the robot swings through a forward arc instead
 * of rotating on the spot. REV_BOOST is added to the magnitude of any wheel
 * driven backwards, here, so every manoeuvre gets it and no caller has to
 * remember. */
static int16_t rev_boost = REV_BOOST;

void motors_set_rev_boost(int16_t v) { rev_boost = v; }
int16_t motors_rev_boost(void)       { return rev_boost; }

static int16_t reverse_duty(int16_t mag) {
    mag += rev_boost;
    if (mag > 255) return 255;
    return (mag < 0) ? 0 : mag;
}

static void apply(int16_t left, int16_t right) {
    if (left >= 0) { PORTB |=  (1 << M_LEFT_IN1); PORTB &= ~(1 << M_LEFT_IN2); }
    else           { PORTB &= ~(1 << M_LEFT_IN1); PORTB |=  (1 << M_LEFT_IN2);
                     left = reverse_duty((int16_t)-left); }

    if (right >= 0) { PORTB |=  (1 << M_RIGHT_IN3); PORTD &= ~(1 << M_RIGHT_IN4); }
    else            { PORTB &= ~(1 << M_RIGHT_IN3); PORTD |=  (1 << M_RIGHT_IN4);
                      right = reverse_duty((int16_t)-right); }

    OCR0  = pwm_clamp(left);
    OCR1A = pwm_clamp(right);
}

#if KICK_MS > 0
static int16_t last_left, last_right;

/* Worth a kick: starting from rest, reversing direction, or climbing back up
 * through the deadband.
 *
 * That last case is the one that used to be missed. Through a curve the inner
 * wheel sits at a duty too low to turn it - stopped on the floor, but never
 * commanded 0, so the old rule saw no start. Coming out onto the straight it
 * was handed a duty that can keep a turning wheel going but cannot break a
 * stopped one loose, and the robot sat there humming. Crossing MIN_PWM upward
 * now counts as a start. */
static uint8_t starting(int16_t prev, int16_t now) {
    if (now == 0) return 0;
    if (prev != 0 && ((prev > 0) != (now > 0))) return 1;      /* reversal */
    int16_t p = (prev < 0) ? (int16_t)-prev : prev;
    int16_t n = (now  < 0) ? (int16_t)-now  : now;
    return (uint8_t)(p < MIN_PWM && n >= MIN_PWM);
}
#endif

void motors_set(int16_t left, int16_t right) {
#if KICK_MS > 0
    uint8_t kl = starting(last_left, left);
    uint8_t kr = starting(last_right, right);
    last_left = left; last_right = right;

    /* Steering walks the inner wheel up and down across MIN_PWM, and a kick
     * on every crossing would both jerk the robot and block the control loop
     * for KICK_MS each time. One kick per cooldown is enough to break a
     * stopped wheel loose. */
    static uint32_t last_kick = 0;
    if ((kl || kr) && last_kick && (millis() - last_kick) < KICK_COOLDOWN_MS) {
        kl = kr = 0;
    }

    if (kl || kr) {
        last_kick = millis();
        apply(kl ? (left  > 0 ? KICK_PWM : -KICK_PWM) : left,
              kr ? (right > 0 ? KICK_PWM : -KICK_PWM) : right);
        delay_ms_var(KICK_MS);
    }
#endif
    apply(left, right);
}

void motors_stop(void) { motors_set(0, 0); }   /* also zeroes the kick state */

/* L298N short brake: both inputs of a bridge LOW with its enable fully on
 * shorts the motor terminals through the low-side switches, and the motor's
 * own back-EMF stops it in a fraction of the coasting distance. */
void motors_brake(uint16_t ms) {
    PORTB &= (uint8_t)~((1 << M_LEFT_IN1) | (1 << M_LEFT_IN2) | (1 << M_RIGHT_IN3));
    PORTD &= (uint8_t)~(1 << M_RIGHT_IN4);
    OCR0  = 255;
    OCR1A = 255;
    delay_ms_var(ms);
    motors_stop();
}
