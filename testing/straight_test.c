/*
 * straight_test.c - match the two wheels so the car runs straight.
 *
 *   make TARGET=straight_test
 *   make flash TARGET=straight_test
 *
 * DESIGNED TO WORK WITH NO SERIAL OUTPUT. Keys go in over the HC-05; all
 * feedback comes back through the LED and the car's own behaviour, so a module
 * that receives but cannot display is enough to drive this.
 *
 * WHY A RATIO, NOT AN OFFSET
 * Both wheels start at the same duty (deadbands measured equal at 48), so what
 * differs is the GAIN above that point - one motor simply turns faster per
 * unit of duty. Correcting that needs a proportional trim on the part of the
 * drive above the deadband, not a constant added to it:
 *
 *     left  = B
 *     right = DB_RIGHT + (B - DB_RIGHT) * (1 + trim/100)
 *
 * MEASURING THE TRIM
 *   Slow-mo video, wheels free: stick a tape marker on each tyre, press 'g',
 *   film the RUN window (LED lit), count each wheel's revolutions.
 *       trim% = (N_left / N_right - 1) * 100
 *
 *   Floor drift, no video: chalk a straight line, press 'g', measure how far
 *   the car ends up sideways (y) over the distance travelled (D).
 *       trim% = 2 * w * y / D^2 * 100      w = track width (~120 mm)
 *   Sign: drifting LEFT means the right wheel is faster, so trim goes NEGATIVE.
 *
 * Then dial that in with +/- and press 'g' again to check.
 *
 * KEYS   g run a burst   + / - trim by 2%   [ / ] base duty by 5   z zero trim
 * LED    lit during the run window; afterwards it blinks the trim back:
 *        one LONG flash first means negative, then one short flash per 2%.
 */

#include <avr/io.h>
#include <util/delay.h>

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

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

/* Measured with deadband_test on the 15.9 V pack. */
#define DB_LEFT   48
#define DB_RIGHT  48

/* At 15.9 V the motors see ~13.9 V at full duty. Duty 110 keeps a 6 V motor at
 * its rating; the cap stops a stray keypress cooking them. */
#define BASE_INIT  90
#define BASE_CAP  110

#define RUN_MS 4000     /* the measurement window */

static int16_t base = BASE_INIT;
static int16_t trim = 0;        /* percent, applied to the right wheel */

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static uint8_t key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

static void delay_var(uint16_t ms) { while (ms--) _delay_ms(1); }
static void led(uint8_t on) {
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= (uint8_t)~(1 << LED_PIN);
}
static void flash(uint8_t n, uint16_t on_ms, uint16_t off_ms) {
    while (n--) { led(1); delay_var(on_ms); led(0); delay_var(off_ms); }
}

static void motors_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}
static void motors_fwd(uint8_t l, uint8_t r) {
    PORTB |= (1 << IN1); PORTB &= (uint8_t)~(1 << IN2);
    PORTB |= (1 << IN3); PORTD &= (uint8_t)~(1 << IN4);
    OCR0 = l; OCR1A = r;
}

/* Trim scales only the drive ABOVE the deadband, which is the part that
 * actually sets speed. */
static uint8_t right_duty(void) {
    int32_t above = (int32_t)base - DB_RIGHT;
    if (above < 0) above = 0;
    int32_t v = DB_RIGHT + (above * (100 + trim)) / 100;
    if (v < 0)   v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

/* Blink the trim back, since there is no readable serial. */
static void report_trim(void) {
    delay_var(600);
    if (trim < 0) { flash(1, 700, 500); }        /* long flash = negative */
    uint8_t n = (uint8_t)((trim < 0 ? -trim : trim) / 2);
    flash(n, 150, 250);
    delay_var(900);
}

static void run_burst(void) {
    uint8_t l = (uint8_t)(base > 255 ? 255 : base);
    uint8_t r = right_duty();

    delay_var(1500);          /* time to start filming */
    led(1);                   /* window marker, visible in the same frame */
    motors_fwd(l, r);
    delay_var(RUN_MS);
    motors_fwd(0, 0);
    led(0);
}

int main(void) {
    LED_DDR |= (1 << LED_PIN);
    uart_init();
    motors_init();
    motors_fwd(0, 0);

    flash(3, 80, 120);        /* alive */
    report_trim();

    for (;;) {
        uint8_t k = key();
        switch (k) {
            case 'g': case 'G': run_burst(); report_trim(); break;
            case '+': if (trim <  60) trim += 2; report_trim(); break;
            case '-': if (trim > -60) trim -= 2; report_trim(); break;
            case ']': if (base < BASE_CAP) base += 5; flash(2, 100, 150); break;
            case '[': if (base > 40)       base -= 5; flash(2, 100, 150); break;
            case 'z': case 'Z': trim = 0; report_trim(); break;
            default: break;
        }
        _delay_ms(10);
    }
    return 0;
}
