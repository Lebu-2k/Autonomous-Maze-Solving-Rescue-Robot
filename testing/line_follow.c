/*
 * line_follow.c - 8-channel TCRT5000 line follower
 * Target: ATmega32 @ 1 MHz internal RC
 *
 * Wiring (unchanged):
 *   Sensors : TCRT5000 x8 -> ADC0..ADC7 (PORTA)
 *   Left    : PB0/PB1 direction, PB3 = OC0  PWM (L298N ENA)
 *   Right   : PB2/PD4 direction, PD5 = OC1A PWM (L298N ENB)
 *   Telemetry: PD1 (TX) @ 9600 8N1
 */

#define F_CPU 1000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#define NUM_SENSORS 8

/* Telemetry is BLOCKING. One line at 9600 baud costs ~25 ms, which is several
 * control cycles. Leave this on to check calibration, then set it to 0 before
 * you time a real run. */
#define DEBUG_STREAM 1
#define DEBUG_EVERY  200          /* print one line per N control cycles */

/* ================= SPEED / TUNING =================
 * Deliberately slow. Raise BASE_SPEED only after the robot tracks the line
 * cleanly at this speed; raise MAX_CORRECTION with it, keeping them equal. */
#define BASE_SPEED      45        /* 0..255 PWM duty for straight running */
#define MAX_CORRECTION  45        /* cap on steering differential          */
#define PIVOT_SPEED     40        /* in-place turn for sharp corners       */
#define SEARCH_SPEED    38        /* in-place turn while hunting the line  */
#define MIN_PWM         30        /* below this a motor buzzes but stalls  */

/* PID gains as num/den so everything stays in integer maths.
 * error is in position units: +-3500 full scale, ~1000 per sensor. */
#define KP_NUM   25
#define KP_DEN   1000
#define KI_NUM   1
#define KI_DEN   4000
#define KD_NUM   90
#define KD_DEN   1000
#define INTEGRAL_MAX 20000

#define LOOP_DELAY_MS 3           /* + ~0.9 ms of ADC => ~250 Hz control loop */

/* Line further out than this and PID can't turn hard enough - pivot instead. */
#define SHARP_ERROR 2500

/* Normalised sensor levels: 1000 = fully over the black line, 0 = background. */
#define LINE_ON_LEVEL 500         /* counts as "on the line"                 */
#define NOISE_FLOOR   250         /* counts toward the position centroid     */

#define POS_CENTER ((NUM_SENSORS - 1) * 1000 / 2)   /* 3500 for 8 sensors */

/* ================= UART TELEMETRY (PD0/PD1) ================= */
void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = 0;
    UBRRL = 12;                   /* 9615 baud @ 1 MHz with U2X (0.16% error) */
    UCSRB = (1 << TXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
/* 32-bit worst case is "-2147483648" = 11 chars + NUL. */
void uart_print_num(int32_t num) { char buf[12]; ltoa(num, buf, 10); uart_puts(buf); }

/* ================= MOTOR DRIVER (L298N) ================= */
void motors_init(void) {
    DDRB |= (1 << PB0) | (1 << PB1) | (1 << PB2) | (1 << PB3);
    DDRD |= (1 << PD4) | (1 << PD5);

    /* Fast PWM, non-inverting, clk/8 -> 1 MHz / 8 / 256 = 488 Hz.
     * clk/64 gave 61 Hz, where a low duty cycle is a train of long pulses and
     * the motors cog instead of turning smoothly. */
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | (1 << CS01);
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | (1 << CS11);
    OCR0  = 0;
    OCR1A = 0;
}

static uint8_t pwm_clamp(int16_t v) {
    if (v <= 0)      return 0;            /* commanded stop stays stopped */
    if (v > 255)     return 255;
    if (v < MIN_PWM) return MIN_PWM;      /* push through the motor deadband */
    return (uint8_t)v;
}

void set_motors(int16_t left_speed, int16_t right_speed) {
    if (left_speed >= 0) { PORTB |= (1 << PB0); PORTB &= ~(1 << PB1); }
    else { PORTB &= ~(1 << PB0); PORTB |= (1 << PB1); left_speed = -left_speed; }

    if (right_speed >= 0) { PORTB |= (1 << PB2); PORTD &= ~(1 << PD4); }
    else { PORTB &= ~(1 << PB2); PORTD |= (1 << PD4); right_speed = -right_speed; }

    OCR0  = pwm_clamp(left_speed);
    OCR1A = pwm_clamp(right_speed);
}

/* ================= ADC ================= */
void adc_init(void) {
    DDRA  = 0x00;                 /* ADC0..7 as inputs */
    PORTA = 0x00;                 /* pull-ups off      */
    ADMUX = (1 << REFS0);         /* AVCC reference    */
    /* clk/8 -> 125 kHz ADC clock, inside the 50-200 kHz window for full
     * 10-bit accuracy. clk/128 gave 7.8 kHz: 1.7 ms per conversion, so one
     * 8-channel sweep alone took 13 ms. */
    ADCSRA = (1 << ADEN) | (1 << ADPS1) | (1 << ADPS0);
}

uint16_t adc_read(uint8_t channel) {
    ADMUX = (ADMUX & 0xF0) | (channel & 0x0F);
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

/* ================= SENSORS ================= */
uint16_t raw_values[NUM_SENSORS];
uint16_t chan_min[NUM_SENSORS];
uint16_t chan_max[NUM_SENSORS];
uint16_t chan_threshold[NUM_SENSORS];
int16_t  norm_values[NUM_SENSORS];

/* Black line absorbs IR -> LOW reflectance -> LOW ADC reading, so the
 * normalised value is inverted: 1000 means "fully over the line". */
static void read_sensors(void) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        raw_values[i] = adc_read(i);
        uint16_t span = chan_max[i] - chan_min[i];
        if (span < 30) { norm_values[i] = 0; continue; }  /* dead/uncalibrated */
        int32_t n = ((int32_t)(chan_max[i] - raw_values[i]) * 1000) / span;
        if (n < 0)    n = 0;
        if (n > 1000) n = 1000;
        norm_values[i] = (int16_t)n;
    }
}

/* norm >= 500 is exactly the old midpoint threshold, just expressed per-unit. */
static uint8_t line_mask(void) {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (norm_values[i] >= LINE_ON_LEVEL) mask |= (1 << i);
    return mask;
}

/* Centroid weighted by how strongly each sensor sees the line. This is
 * continuous rather than the old whole-sensor steps, so the error signal
 * doesn't jump by 1000 every time a sensor crosses the edge. */
static uint8_t compute_position(int16_t *out_position) {
    int32_t weighted = 0;
    int32_t total = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (norm_values[i] >= NOISE_FLOOR) {
            weighted += (int32_t)norm_values[i] * ((int32_t)i * 1000);
            total    += norm_values[i];
        }
    }
    if (total == 0) return 0;
    *out_position = (int16_t)(weighted / total);
    return 1;
}

void calibrate_sensors(void) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { chan_min[i] = 1023; chan_max[i] = 0; }

    uart_puts("CALIBRATING - sweep the array across the BLACK LINE and the "
              "BROWN surface for the next 5 seconds...\r\n");
    /* ~0.9 ms of ADC + 5 ms delay per pass, 800 passes ~= 4.7 s */
    for (uint16_t t = 0; t < 800; t++) {
        for (uint8_t i = 0; i < NUM_SENSORS; i++) {
            uint16_t v = adc_read(i);
            if (v < chan_min[i]) chan_min[i] = v;
            if (v > chan_max[i]) chan_max[i] = v;
        }
        _delay_ms(5);
    }

    uint8_t bad = 0;
    uart_puts("Calibration done. Per-channel min/max/threshold:\r\n");
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        chan_threshold[i] = (chan_min[i] + chan_max[i]) / 2;
        uart_puts("CH"); uart_print_num(i);
        uart_puts(": min="); uart_print_num(chan_min[i]);
        uart_puts(" max="); uart_print_num(chan_max[i]);
        uart_puts(" thr="); uart_print_num(chan_threshold[i]);
        uart_puts("\r\n");

        if ((chan_max[i] - chan_min[i]) < 150) {
            bad++;
            uart_puts("  WARNING: low contrast on CH"); uart_print_num(i);
            uart_puts(" - check sensor height (2-8 mm) and alignment\r\n");
        }
    }
    if (bad == NUM_SENSORS)
        uart_puts("ALL channels low contrast - calibration failed, the robot "
                  "will not see the line.\r\n");
}

void print_debug(uint8_t mask, int16_t position, int16_t error, int32_t correction) {
    uart_puts("M=0x");
    char hex[3];
    hex[0] = "0123456789ABCDEF"[(mask >> 4) & 0xF];
    hex[1] = "0123456789ABCDEF"[mask & 0xF];
    hex[2] = 0;
    uart_puts(hex);
    uart_puts(" POS=");  uart_print_num(position);
    uart_puts(" ERR=");  uart_print_num(error);
    uart_puts(" CORR="); uart_print_num(correction);
    uart_puts("\r\n");
}

/* ================= LINE FOLLOWING CONTROL (PID) ================= */
int16_t last_error    = 0;
int16_t last_position = POS_CENTER;
int32_t integral      = 0;
int32_t d_filtered    = 0;
uint8_t skip_d        = 0;        /* set after a blocking debug print */

void follow_line(void) {
    int16_t position;
    if (!compute_position(&position)) return;   /* caller checked, belt and braces */
    last_position = position;

    int16_t error = position - POS_CENTER;

    /* Line is off the end of the array - PID can't out-steer this, pivot. */
    if (error > SHARP_ERROR || error < -SHARP_ERROR) {
        integral = 0;
        d_filtered = 0;
        last_error = error;
        if (error > 0) set_motors(PIVOT_SPEED, -PIVOT_SPEED);
        else           set_motors(-PIVOT_SPEED, PIVOT_SPEED);
        return;
    }

    integral += error;
    if (integral >  INTEGRAL_MAX) integral =  INTEGRAL_MAX;
    if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;

    /* A debug print stalls the loop for ~25 ms; the derivative across that gap
     * is meaningless, so drop it for one cycle instead of kicking the motors. */
    int16_t d_raw = skip_d ? 0 : (int16_t)(error - last_error);
    skip_d = 0;
    d_filtered = (d_filtered * 3 + d_raw) / 4;     /* light low-pass on D */

    /* int32_t throughout: on AVR `int` is 16 bits, and KP_NUM * error
     * overflowed it for |error| > 1310, which inverted the steering. */
    int32_t p_term = ((int32_t)KP_NUM * error)      / KP_DEN;
    int32_t i_term = ((int32_t)KI_NUM * integral)   / KI_DEN;
    int32_t d_term = ((int32_t)KD_NUM * d_filtered) / KD_DEN;

    int32_t correction = p_term + i_term + d_term;
    if (correction >  MAX_CORRECTION) correction =  MAX_CORRECTION;
    if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;

    last_error = error;

#if DEBUG_STREAM
    static uint16_t tick = 0;
    if (++tick >= DEBUG_EVERY) {
        tick = 0;
        print_debug(line_mask(), position, error, correction);
        skip_d = 1;
    }
#endif

    set_motors((int16_t)(BASE_SPEED + correction),
               (int16_t)(BASE_SPEED - correction));
}

/* Sweep toward the side the line was last seen, widening each pass. */
void handle_lost_line(void) {
    uart_puts("Line lost - searching...\r\n");
    integral   = 0;
    d_filtered = 0;
    skip_d     = 1;

    int8_t   dir   = (last_position >= POS_CENTER) ? 1 : -1;
    uint16_t leg   = 30;
    uint16_t total = 0;

    while (total < 600) {
        for (uint16_t s = 0; s < leg && total < 600; s++, total++) {
            if (dir > 0) set_motors(SEARCH_SPEED, -SEARCH_SPEED);
            else         set_motors(-SEARCH_SPEED, SEARCH_SPEED);
            _delay_ms(6);
            read_sensors();
            if (line_mask() != 0) {
                uart_puts("Line reacquired.\r\n");
                return;
            }
        }
        dir = -dir;                /* try the other way, twice as far */
        leg *= 2;
    }

    set_motors(0, 0);
    uart_puts("Line not found - stopped. Place the robot on the line.\r\n");
    for (;;) {
        read_sensors();
        if (line_mask() != 0) break;
        _delay_ms(100);
    }
    uart_puts("Line detected - resuming.\r\n");
    last_position = POS_CENTER;
}

/* ================= MAIN ================= */
int main(void) {
    uart_init();
    motors_init();
    adc_init();

    set_motors(0, 0);
    uart_puts("Line follower initialised.\r\n");
    _delay_ms(1000);

    calibrate_sensors();

    uart_puts("Starting in 2 s - put the robot on the line and let go.\r\n");
    _delay_ms(2000);

    for (;;) {
        read_sensors();                 /* one ADC sweep per cycle, not two */

        if (line_mask() == 0) {
            handle_lost_line();
            continue;
        }

        follow_line();
        _delay_ms(LOOP_DELAY_MS);
    }
    return 0;
}
