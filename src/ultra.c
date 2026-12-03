#include "config.h"
#include "ultra.h"
#include "util.h"
#include <util/delay.h>

#if ULTRA_FITTED

/* ---- timing ----
 *
 * The echo pulse is 350 us wide at 60 mm and needs measuring to a fraction of
 * that, so millis() is far too coarse; Timer0 and Timer1 are both taken by the
 * motor PWM, so there is no spare timer to claim either. What there is, is
 * Timer2's COUNTER: clock_init() runs it in CTC at F_CPU/64 with OCR2 set for a
 * 1 ms period, so TCNT2 advances every ULTRA_TICK_NS nanoseconds (8 us at
 * 8 MHz) and is already running. Reading it costs one instruction and steals
 * nothing from anything else.
 *
 * TCNT2 wraps at OCR2 every millisecond, which is shorter than the longest
 * echo we wait for, so the wrap has to be counted rather than ignored: each
 * pass adds the DIFFERENCE since the previous sample, and a sample that came
 * out lower than the one before it wrapped. That is safe as long as the poll
 * loop runs faster than one Timer2 period, which at ~20 cycles a pass it does
 * by a factor of fifty.
 *
 * The 1 kHz millis interrupt lands inside the measurement and adds a couple of
 * microseconds to it. At the 6 cm threshold that is well under a millimetre of
 * error, so it is left alone rather than measured with interrupts disabled -
 * blocking the millisecond clock for milliseconds at a time would cost every
 * timed manoeuvre in the firmware. */

/* ---- compile-time checks on the tick maths ----
 *
 * These exist because the first version of ULTRA_TICK_NS overflowed a 32-bit
 * unsigned long and silently became 483 instead of 8000. Nothing warned: the
 * build was clean, the robot reported 24 mm for an object 400 mm away, decided
 * it was permanently walled in, and dead-ended on the spot. A wrong scale
 * factor is invisible in a diff and obvious in an assertion, so assert it.
 *
 * The negative-array-size trick rather than _Static_assert, because the build
 * is -std=gnu99. If either line fails to compile, the arithmetic above is
 * wrong - do not "fix" it by widening the bound. */
typedef char ultra_tick_ns_is_sane[
    (ULTRA_TICK_NS >= 500UL && ULTRA_TICK_NS <= 20000UL) ? 1 : -1];

/* And the round trip, which is what actually matters: 200 mm converted to ticks
 * and back must still be 200 mm, give or take the 1.4 mm a tick is worth. */
typedef char ultra_scale_round_trips[
    (ULTRA_MM_FROM_TICKS(ULTRA_TICKS_FROM_MM(200)) >= 197 &&
     ULTRA_MM_FROM_TICKS(ULTRA_TICKS_FROM_MM(200)) <= 203) ? 1 : -1];

static uint16_t last_mm;

static uint8_t echo_high(void) {
    return (uint8_t)((ULTRA_ECHO_PINR >> ULTRA_ECHO_BIT) & 1u);
}

void ultra_init(void) {
    ULTRA_TRIG_DDR  |=  (uint8_t)(1 << ULTRA_TRIG_BIT);      /* output      */
    ULTRA_TRIG_PORT &= (uint8_t)~(1 << ULTRA_TRIG_BIT);      /* idle low    */

    ULTRA_ECHO_DDR  &= (uint8_t)~(1 << ULTRA_ECHO_BIT);      /* input       */
    /* Pull-up on ECHO on purpose. An unplugged sensor then reads stuck HIGH,
     * the width loop below runs out its timeout and returns "no reading",
     * which is the harmless answer. Left floating it would pick up the motor
     * noise instead and invent obstacles. */
    ULTRA_ECHO_PORT |=  (uint8_t)(1 << ULTRA_ECHO_BIT);

    last_mm = 0;
}

uint16_t ultra_ping_mm(void) {
    /* ECHO MUST BE IDLE LOW BEFORE THE TRIGGER, and it is not when:
     *
     *   - no module is fitted, and the pull-up in ultra_init() holds the pin
     *     high by itself;
     *   - the previous burst found nothing, and the module is part-way through
     *     holding its ~38 ms "no object" pulse high. That outlasts the 3.5 ms
     *     this code is willing to wait, so the pulse is still up when the next
     *     ping is fired.
     *
     * Measuring from here would time whatever is LEFT of that pulse. A tail is
     * short, and a short echo means a close obstacle - so the robot would brake
     * and turn round for something that was never there. That is the false
     * positive that matters, because it is the one that stops the robot.
     *
     * Report "no reading" instead, and pick it up on the next poll. It also
     * makes the no-module case free rather than costing a 3.5 ms timeout on
     * every ping. */
    if (echo_high()) { last_mm = 0; return 0; }

    /* 10 us on TRIG is what the module asks for; 12 covers the rounding. */
    ULTRA_TRIG_PORT |=  (uint8_t)(1 << ULTRA_TRIG_BIT);
    _delay_us(12);
    ULTRA_TRIG_PORT &= (uint8_t)~(1 << ULTRA_TRIG_BIT);

    const uint8_t mod = (uint8_t)(OCR2 + 1);   /* Timer2 wraps here */
    uint8_t  prev = TCNT2;
    uint16_t ticks = 0;

    /* The module takes a few hundred microseconds to raise ECHO. Bounded, so a
     * missing or dead sensor costs a timeout rather than the whole run. */
    while (!echo_high()) {
        uint8_t now = TCNT2;
        ticks = (uint16_t)(ticks + (uint8_t)((now >= prev) ? (now - prev)
                                                          : (mod - prev + now)));
        prev = now;
        if (ticks > ULTRA_RISE_MAX_TICKS) { last_mm = 0; return 0; }
    }

    /* ECHO stays high for the round trip. */
    ticks = 0;
    while (echo_high()) {
        uint8_t now = TCNT2;
        ticks = (uint16_t)(ticks + (uint8_t)((now >= prev) ? (now - prev)
                                                          : (mod - prev + now)));
        prev = now;
        if (ticks > ULTRA_ECHO_MAX_TICKS) { last_mm = 0; return 0; }
    }

    uint16_t mm = ULTRA_MM_FROM_TICKS(ticks);
    if (mm == 0) mm = 1;               /* 0 is reserved for "no reading" */
    last_mm = mm;
    return mm;
}

uint8_t ultra_blocked(uint16_t within_mm) {
    for (uint8_t i = 0; i < ULTRA_CONFIRM_READS; i++) {
        if (i) delay_ms_var(ULTRA_GAP_MS);     /* let the last burst die away */
        uint16_t mm = ultra_ping_mm();
        if (mm == 0 || mm > within_mm) return 0;
    }
    return 1;
}

uint16_t ultra_last_mm(void) { return last_mm; }

#else   /* no module fitted - every reading is "nothing there" */

void     ultra_init(void)    { }
uint16_t ultra_ping_mm(void) { return 0; }
uint16_t ultra_last_mm(void) { return 0; }
uint8_t  ultra_blocked(uint16_t within_mm) { (void)within_mm; return 0; }

#endif
