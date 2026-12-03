/*
 * follow.c - plain black-line follower for the ATmega32A. No calibration.
 *
 *   make TARGET=follow
 *   make flash TARGET=follow
 *
 * A raw ADC reading above LINE_THRESHOLD is black, below it is white. This
 * array reads low over white and high over black, so no calibration sweep and
 * no polarity detection: power it up, put it on the line, and it goes.
 *
 * Position still moves smoothly rather than jumping a whole sensor at a time,
 * because each channel is weighted by HOW FAR above the threshold it sits - a
 * sensor half over the line pulls half as hard as one squarely on it.
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

/* ---------------- the one tuning decision ----------------
 * Above this a channel is over the line, below it is white. Nothing is
 * calibrated: power up, put the robot on the tape, and it goes.
 *
 * Sitting this low means a channel counts as "on the line" as soon as it sees
 * appreciably more than bare paint, which picks the line up sooner at the edges
 * of the array. The trade is that any channel whose WHITE reading exceeds 100
 * claims to be on the line permanently and drags the centroid to its end -
 * which is exactly what A0 does, and why it is masked below. If the robot
 * starts pulling steadily to one side after this change, run sensor_test and
 * look for another channel whose white reading has crept over 100. */
#define LINE_THRESHOLD 100

/* ---------------- sensors ---------------- */
#define NUM_SENSORS 8

/* Channels to ignore, by ADC number: bit 0 = A0, bit 7 = A7.
 * A0 reads high permanently on this array, so it would claim to be on the line
 * at all times and drag the centroid to its end. Excluding it costs the outer
 * 38 mm on that side; the centroid itself stays correct, because position is
 * computed from each live sensor's real millimetre offset rather than from an
 * assumed array centre.
 *
 * This is a workaround, not a fix - check that channel's emitter, its resistor
 * and the PA0 pin when you get a chance. */
#define DISABLED_CHANNELS ((1u << 0))

/* Which side is channel A0 on? 0 = A0 on the RIGHT, so logical index 0 - the
 * leftmost sensor - reads A7.
 *
 * SETTLED ON THE ROBOT. Viewed from above with the front pointing away, the
 * array reads left to right A7 A6 A5 A4 | A3 A2 A1 A0, matching the measured
 * geometry in SENSOR_MM10 below and where the caster ball touches down.
 *
 * This matters more here than in the bang-bang programs, because position is
 * computed from each sensor's real offset from the chassis centre. Reversed,
 * every sensor sits on the wrong side and the error arrives with the wrong
 * sign - the robot steers away from the line.
 *
 * 'm' flips it live over serial; with no calibration to carry across, it is
 * just a different channel order. */
#define A0_ON_LEFT_INIT 0

/* Where each sensor sits, in TENTHS OF A MILLIMETRE from the CHASSIS centre,
 * left negative. The array is not symmetric about the chassis: A4 is 10 mm
 * left of centre and A3 is 8 mm right, so the middle gap is 18 mm against
 * 15 mm elsewhere. Index 0 is the LEFTMOST sensor, which is A7.
 *
 * The caster ball touches down between A4 and A3, which is the chassis centre
 * line - independent confirmation that the zero point here is in the right
 * place. A ball also has no trail, unlike a swivel caster, so it no longer
 * pulls to one side as the robot turns. */
static const int16_t SENSOR_MM10[NUM_SENSORS] = {
    -550, -400, -250, -100, 80, 230, 380, 530
};

/* ---------------- motors ---------------- */
#define IN1 PB0     /* left  dir - bridge A, OUT1/OUT2 */
#define IN2 PB1
#define IN3 PB2     /* right dir - bridge B, OUT3/OUT4 */
#define IN4 PD4
/* ENA = PB3 = OC0, ENB = PD5 = OC1A */

/* Set to 1 when the two motors are swapped between the driver's output pairs -
 * left motor on OUT3/OUT4, right motor on OUT1/OUT2. The firmware then swaps
 * them back, so left stays left without moving the six control wires.
 *
 * Swapping the outputs is how you find out whether a weak wheel is the motor's
 * fault or the bridge's. If the weakness follows the BRIDGE, the driver is
 * damaged; if it follows the WHEEL, the motor or its leads are. Keep each
 * motor's own two leads in the same relative order across the swap, or that
 * motor also runs backwards and the result tells you nothing. */
#define SWAP_MOTORS 0

/* Measured: a loaded wheel needs about 72 duty, so BASE must clear it with
 * room for the PID to steer inside. No floor is applied to the outputs - the
 * inner wheel has to be able to drop below its deadband and stop, which is
 * what it does physically anyway. */
#define BASE_SPEED_INIT 90
#define MAX_CORRECTION  60
#define TURN_SPEED      85          /* pivot when the line runs off the array */

/* Constant left/right bias on top of the PID, in PWM counts. Cancels a steady
 * pull such as a dragging caster. NEGATIVE sends more to the LEFT wheel, so on
 * a leftward drift make this negative. */
#define TRIM_INIT 0
#define TRIM_MAX  40
#define TRIM_STEP 2

/* error is in tenths of a mm, about +-550 across the array */
#define KP_INIT 150
#define KD_INIT 600
#define KP_DEN  1000
#define KD_DEN  1000
#define KI_NUM  1
#define KI_DEN  400
#define INTEGRAL_MAX 3000
#define SHARP_ERROR  400            /* 40 mm off centre - pivot, do not creep */
#define LOOP_DELAY_MS 3

/* ---- losing the line, and right-angle corners ----
 *
 * A gap in the tape and a 90-degree corner look identical for the first few
 * milliseconds: the line is simply gone. They need opposite responses - carry
 * straight on for a gap, pivot hard for a corner - so the grace period is
 * short and the search that follows has to be good.
 *
 * WHICH WAY TO LOOK. The old code pivoted by the sign of the last position,
 * which is exactly the wrong thing to use. Coming into a square corner the
 * line stays CENTRED until the instant it vanishes, so that sign reads ~0,
 * and ">= 0 means right" sent the robot the wrong way on every left corner -
 * it searched right, found nothing, and stopped. What does carry the
 * information is the last time the line was meaningfully off centre, which is
 * the corner sweeping under the array. That sign is remembered and, crucially,
 * survives the line going away. */
#define LOST_GRACE_MS     60    /* a gap in the tape: hold the heading */
#define SIDE_MEMORY_MM10 120    /* 12 mm off centre updates the memory */

/* The memory can still be wrong - a corner taken fast, a dead channel on the
 * turn side - so the search sweeps the remembered way first and then the other
 * way for longer, instead of committing to one guess until it times out. */
#define SWEEP_FIRST_MS   500
#define SWEEP_SECOND_MS 1400

/* Slow down as the line runs off centre. At speed the robot drives clean past
 * a right-angle corner before the array has swept it, and no amount of gain
 * recovers a corner that is already behind the wheels. */
#define CORNER_SLOW_FROM 200    /* 20 mm off centre: start easing off */
#define CORNER_MIN_BASE   60    /* floor for the eased-off base speed */

/* ---- crossing a bar of black ----
 * Driving ACROSS the crossbar rather than stopping on it. Bounded, so a robot
 * that really has been picked up does not drive off the table looking for
 * white that is never coming. */
#define CROSS_SPEED     70
#define CROSS_STEP_MS   25
#define CROSS_MAX_STEPS 12      /* 300 ms of crossing before calling it lost */

/* ---------------- clock-derived ---------------- */
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#if   F_CPU >= 12000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0))
#elif F_CPU >= 6000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1))
#elif F_CPU >= 3000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS0))
#elif F_CPU >= 1500000UL
#  define ADC_PRESCALER  (1 << ADPS2)
#else
#  define ADC_PRESCALER ((1 << ADPS1) | (1 << ADPS0))
#endif

#if F_CPU >= 8000000UL
#  define PWM_CS_T0 ((1 << CS01) | (1 << CS00))
#  define PWM_CS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_T0  (1 << CS01)
#  define PWM_CS_T1  (1 << CS11)
#endif

/* ================= UART (only used if a device is attached) ================= */
/* Received bytes are buffered by an interrupt rather than polled.
 *
 * The control loop runs about every 4 ms - 3 ms of delay plus eight ADC
 * conversions - and used to read at most ONE byte per pass. At 9600 baud a
 * byte lands every 1.04 ms, so four arrive for every one consumed, and the
 * receiver holds only two (UDR plus the shift register) before it overruns and
 * throws bytes away. Single keypresses survived because they are seconds
 * apart. A multi-byte command did not: "B100" arrived as "B1", and 1 clamped
 * up to the minimum of 40, which is why the base speed jumped to 40 whenever
 * the value needed three digits.
 *
 * 64 bytes covers the worst case, which is the periodic telemetry line: about
 * 30 characters of blocking transmit at 9600 baud is 31 ms, and a host typing
 * flat out could deliver 30 bytes in that window. */
#define RX_BUF_SIZE 64                      /* must be a power of two */
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0, rx_tail = 0;

ISR(USART_RXC_vect) {
    uint8_t c = UDR;                        /* always read, or RXC stays set */
    uint8_t next = (uint8_t)((rx_head + 1u) & (RX_BUF_SIZE - 1u));
    /* When full, drop the newcomer. Overwriting the tail would corrupt a
     * command already half-parsed, which is worse than losing this byte. */
    if (next != rx_tail) { rx_buf[rx_head] = c; rx_head = next; }
}

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN) | (1 << RXCIE);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts(b); }
/* One byte from the buffer, or 0 when empty. rx_tail is only touched here, so
 * no guard is needed around the read - the ISR advances rx_head alone. */
static uint8_t key(void) {
    if (rx_head == rx_tail) return 0;
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1u) & (RX_BUF_SIZE - 1u));
    return c;
}
static void delay_var(uint16_t ms) { while (ms--) _delay_ms(1); }

/* ================= motors ================= */
static void motors_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}
static void motors_set(int16_t left, int16_t right) {
#if SWAP_MOTORS
    /* Everything below drives bridge A from `left` and bridge B from `right`,
     * so exchanging the two here is all that is needed. */
    { int16_t swap_tmp = left; left = right; right = swap_tmp; }
#endif
    if (left >= 0) { PORTB |=  (1 << IN1); PORTB &= ~(1 << IN2); }
    else           { PORTB &= ~(1 << IN1); PORTB |=  (1 << IN2); left = -left; }
    if (right >= 0) { PORTB |=  (1 << IN3); PORTD &= ~(1 << IN4); }
    else            { PORTB &= ~(1 << IN3); PORTD |=  (1 << IN4); right = -right; }
    if (left  > 255) left  = 255;
    if (right > 255) right = 255;
    OCR0  = (uint8_t)(left  < 0 ? 0 : left);
    OCR1A = (uint8_t)(right < 0 ? 0 : right);
}
static void motors_stop(void) { motors_set(0, 0); }

/* ================= ADC ================= */
static uint8_t a0_on_left = A0_ON_LEFT_INIT;

static void adc_init(void) {
    DDRA = 0x00; PORTA = 0x00;
    ADMUX  = (1 << REFS0);
    ADCSRA = (1 << ADEN) | ADC_PRESCALER;
}
static uint16_t adc_read(uint8_t ch) {
    ADMUX = (1 << REFS0) | (ch & 0x0F);
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}
/* logical index 0 = leftmost sensor */
static uint8_t chan_of(uint8_t i) {
    return a0_on_left ? i : (uint8_t)(NUM_SENSORS - 1 - i);
}

static uint8_t chan_disabled(uint8_t adc_ch) {
    return (uint8_t)((DISABLED_CHANNELS >> adc_ch) & 1u);
}

/* How many channels are actually in play. The all-dark check compares against
 * this rather than NUM_SENSORS, or it could never trigger with one masked. */
static uint8_t active_sensors(void) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (!chan_disabled(i)) n++;
    return n;
}

/* ================= reading the line ================= */
typedef struct { uint8_t mask, count, on_line; int16_t position; } line_t;

static void read_line(line_t *out) {
    int32_t weighted = 0, total = 0;
    uint8_t mask = 0, count = 0;

    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        uint8_t ch = chan_of(i);
        if (chan_disabled(ch)) continue;            /* dead channel, ignored */

        int16_t raw = (int16_t)adc_read(ch);
        if (raw <= LINE_THRESHOLD) continue;        /* white */

        /* Weight by how far past the threshold it reads, so a sensor half over
         * the line pulls half as hard and the position stays continuous. */
        int16_t w = (int16_t)(raw - LINE_THRESHOLD);
        weighted += (int32_t)w * SENSOR_MM10[i];
        total    += w;
        mask |= (uint8_t)(1u << i);
        count++;
    }

    out->mask     = mask;
    out->count    = count;
    out->on_line  = (count > 0);
    out->position = total ? (int16_t)(weighted / total) : 0;
}

/* ================= runtime tuning, if serial works ================= */
static int16_t base_speed = BASE_SPEED_INIT;
static int16_t trim       = TRIM_INIT;
static int16_t kp         = KP_INIT;
static int16_t kd         = KD_INIT;
static uint8_t running    = 1;

/* Machine-readable status, for the tuning UI to parse. One line, fixed order:
 *   #S <base> <trim> <kp> <kd> <running> <a0_on_left>
 * Kept separate from the human-readable block so changing the pretty output
 * cannot silently break the UI. */
static void print_status(void) {
    uart_puts("#S ");
    uart_num(base_speed); uart_putc(' ');
    uart_num(trim);       uart_putc(' ');
    uart_num(kp);         uart_putc(' ');
    uart_num(kd);         uart_putc(' ');
    uart_num(running);    uart_putc(' ');
    uart_num(a0_on_left);
    uart_puts("\r\n");
}

static void print_settings(void) {
    uart_puts("\r\n  base="); uart_num(base_speed);
    uart_puts("  trim=");     uart_num(trim);
    uart_puts("  KP=");       uart_num(kp);
    uart_puts("  KD=");       uart_num(kd);
    uart_puts("  A0=");       uart_puts(a0_on_left ? "left" : "right");
    uart_puts(running ? "  [run]" : "  [STOP]");
    uart_puts("\r\n  + - speed | , . trim | 9 0 KP | 7 8 KD | m mirror"
              " | z zero | s stop | ? show\r\n");
}
static void handle_key(uint8_t k) {
    switch (k) {
        case '+': if (base_speed < 240) base_speed += 5; break;
        case '-': if (base_speed >  40) base_speed -= 5; break;
        case ',': if (trim > -TRIM_MAX) trim -= TRIM_STEP; break;
        case '.': if (trim <  TRIM_MAX) trim += TRIM_STEP; break;
        case 'z': case 'Z': trim = 0; break;
        case '9': if (kp >  10) kp -= 10; break;
        case '0': if (kp < 900) kp += 10; break;
        case '7': if (kd >    0) kd -= 50; break;
        case '8': if (kd < 2000) kd += 50; break;
        /* With no calibration there is nothing to swap - mirroring is just a
         * different channel order now. */
        case 'm': case 'M': a0_on_left = !a0_on_left; break;
        case 's': case 'S': running = !running; break;
        /* A bare '?' just reprints. The tuning UI sends one the moment it
         * connects, so the sliders can show what the chip is actually holding
         * instead of whatever the page happened to open with. Any app that can
         * send a single character can ask the same question. */
        case '?': break;
        default: return;
    }
    print_settings();
    print_status();
}

/* Direct-set commands, so a slider can jump straight to a value instead of
 * sending thirty keypresses to step there:
 *
 *   B<n>   base speed      T<n>  trim (may be negative)
 *   P<n>   KP              D<n>  KD
 *
 * Terminated by anything that is not a digit or minus - newline, semicolon,
 * or the next command letter. The single-key controls still work unchanged. */
static int16_t clampi(int16_t v, int16_t lo, int16_t hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static void apply_set(char what, int16_t val) {
    switch (what) {
        case 'B': base_speed = clampi(val,  40, 250); break;
        case 'T': trim       = clampi(val, -TRIM_MAX, TRIM_MAX); break;
        case 'P': kp         = clampi(val,  10, 900); break;
        case 'D': kd         = clampi(val,   0, 2000); break;
        default: return;
    }
    print_status();
}

/* Returns 1 if the byte was consumed as part of a set-command. */
static uint8_t feed_parser(uint8_t c) {
    static char    pending = 0;
    static int16_t acc = 0;
    static uint8_t neg = 0, have_digits = 0;

    if (!pending) {
        if (c == 'B' || c == 'T' || c == 'P' || c == 'D') {
            pending = (char)c; acc = 0; neg = 0; have_digits = 0;
            return 1;
        }
        return 0;
    }

    if (c == '-' && !have_digits) { neg = 1; return 1; }

    if (c >= '0' && c <= '9') {
        if (acc < 3000) acc = (int16_t)(acc * 10 + (c - '0'));
        have_digits = 1;
        return 1;
    }

    /* anything else ends the number */
    if (have_digits) apply_set(pending, neg ? (int16_t)-acc : acc);
    pending = 0;

    /* A command letter both ENDS the previous number and STARTS the next, so
     * "B95P200D800" works as well as "B95;P200;D800;". Without this the letter
     * is swallowed as a mere terminator and its digits fall through to the
     * single-key handler - where '0' and '7'-'9' are themselves KP/KD controls,
     * so one run-on line would nudge KP by a few counts instead of setting it.
     * Anyone typing commands into a phone terminal hits that immediately. */
    if (c == 'B' || c == 'T' || c == 'P' || c == 'D') {
        pending = (char)c; acc = 0; neg = 0; have_digits = 0;
    }
    return 1;
}

/* Drain everything the interrupt has buffered. Emptying the buffer on every
 * pass is the point: one byte per loop is what lost the command in the first
 * place. */
static void pump_serial(void) {
    uint8_t k;
    while ((k = key())) {
        if (!feed_parser(k)) handle_key(k);
    }
}

/* ================= main ================= */
int main(void) {
    /* Why did we start? Read it before anything else touches the chip, and
     * clear it so the next boot reports its own cause rather than this one's.
     *
     * A banner appearing over and over means the chip is RESETTING - the
     * tuning values go back to their defaults every time because main() runs
     * again from the top. This says whether the cause was the supply dipping
     * (BOD), the reset pin, the watchdog, or a genuine power-up.
     *
     * BOD only ever appears if brown-out detection is actually fused on. With
     * lfuse 0xE1 it is OFF, and a dipping supply produces corrupted execution
     * and garbage on the serial line instead of a clean reset. `make fuses_bod`
     * turns it on at 4.0 V, which is what makes this readout meaningful. */
    uint8_t reset_src = MCUCSR;
    MCUCSR = 0;

    int16_t  last_error = 0, hold_position = 0;
    int8_t   last_side = 0;         /* -1 left, +1 right, 0 nothing yet */
    int32_t  integral = 0, d_filt = 0;
    uint8_t  skip_d = 1;
    uint16_t lost_ms = 0, tick = 0;

    uart_init();
    sei();                          /* the receive ISR does the buffering */
    motors_init();
    adc_init();
    motors_stop();

    uart_puts("\r\n=== line follower (no calibration) ===\r\n");
    uart_puts("F_CPU=");     uart_num(F_CPU);
    uart_puts("  threshold="); uart_num(LINE_THRESHOLD);
    uart_puts("  active=");    uart_num(active_sensors());
    uart_puts("/");            uart_num(NUM_SENSORS);
    uart_puts("  reset=");
    if (reset_src & (1 << PORF))  uart_puts("POR ");   /* power came up */
    if (reset_src & (1 << BORF))  uart_puts("BOD ");   /* supply dipped */
    if (reset_src & (1 << EXTRF)) uart_puts("EXT ");   /* reset pin */
    if (reset_src & (1 << WDRF))  uart_puts("WDT ");
    if (!(reset_src & ((1 << PORF)|(1 << BORF)|(1 << EXTRF)|(1 << WDRF))))
        uart_puts("none ");
    uart_puts("\r\n");
    print_settings();
    print_status();

    uart_puts("Place the robot on the line - starting in 3 s.\r\n");
    delay_var(3000);

    for (;;) {
        pump_serial();
        if (!running) { motors_stop(); delay_var(20); continue; }

        line_t ln;
        read_line(&ln);

        /* The whole array black means a BAR of black lying across it, and on a
         * map with square corners that is overwhelmingly a corner or a
         * junction - the crossbar runs parallel to the array, so every channel
         * goes black in the same instant. It can also be a lifted array, since
         * "no IR came back" reads high exactly like black does.
         *
         * The two are told apart by moving, not by waiting. Stopping was the
         * bug: standing still holds the sensors over the same black paint, so
         * the condition never cleared and the robot parked on the corner
         * forever. Drive across instead, and only call it lost if the black is
         * still there after more than a crossbar's worth of travel. */
        if (ln.count >= active_sensors()) {
            uint8_t steps = 0;
            while (ln.count >= active_sensors()) {
                if (++steps > CROSS_MAX_STEPS) {
                    motors_stop();
                    uart_puts("all sensors dark - lost the floor\r\n");
                    while (ln.count >= active_sensors()) {
                        pump_serial();  /* 's' and the set-commands still land */
                        read_line(&ln);
                        delay_var(50);
                    }
                    break;
                }
                motors_set(CROSS_SPEED, CROSS_SPEED);
                delay_var(CROSS_STEP_MS);
                pump_serial();
                read_line(&ln);
            }
            /* Out the far side. If the line turned, it is off to one side now
             * and the sweep below will go and find it - which is why last_side
             * is left alone here. */
            integral = 0; d_filt = 0; skip_d = 1;
            lost_ms = 0;
            continue;
        }

        if (ln.on_line) {
            lost_ms = 0;
            hold_position = ln.position;
            /* Remember the side, and do NOT clear it when the line comes back
             * to centre - that memory is the whole point of it. */
            if (ln.position >  SIDE_MEMORY_MM10) last_side = +1;
            if (ln.position < -SIDE_MEMORY_MM10) last_side = -1;
        } else {
            lost_ms = (uint16_t)(lost_ms + LOOP_DELAY_MS + 1);

            if (lost_ms >= LOST_GRACE_MS) {
                /* Fall back on the last position only when nothing was ever
                 * recorded, which is the very first corner after a restart. */
                int8_t look = last_side ? last_side
                                        : (hold_position >= 0 ? (int8_t)1 : (int8_t)-1);

                if (lost_ms < (LOST_GRACE_MS + SWEEP_FIRST_MS)) {
                    if (look > 0) motors_set(TURN_SPEED, -TURN_SPEED);
                    else          motors_set(-TURN_SPEED, TURN_SPEED);
                    continue;
                }
                if (lost_ms < (LOST_GRACE_MS + SWEEP_FIRST_MS + SWEEP_SECOND_MS)) {
                    /* Guessed wrong. Sweep back the other way, far enough to
                     * cover the ground the first sweep gave up. */
                    if (look > 0) motors_set(-TURN_SPEED, TURN_SPEED);
                    else          motors_set(TURN_SPEED, -TURN_SPEED);
                    continue;
                }

                motors_stop();
                uart_puts("line lost - stopped\r\n");
                while (!ln.on_line) {
                    pump_serial();
                    read_line(&ln);
                    delay_var(50);
                }
                lost_ms = 0; integral = 0; d_filt = 0; skip_d = 1;
                last_side = 0;
                hold_position = ln.position;
            }
            /* inside the grace window: carry on using the held position */
        }

        int16_t error = hold_position;      /* the target is the centre, 0 */

        if (error > SHARP_ERROR || error < -SHARP_ERROR) {
            integral = 0; d_filt = 0; last_error = error; skip_d = 1;
            if (error > 0) motors_set(TURN_SPEED, -TURN_SPEED);
            else           motors_set(-TURN_SPEED, TURN_SPEED);
            delay_var(LOOP_DELAY_MS);
            continue;
        }

        integral += error;
        if (integral >  INTEGRAL_MAX) integral =  INTEGRAL_MAX;
        if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;

        int16_t d_raw = skip_d ? 0 : (int16_t)(error - last_error);
        skip_d = 0;
        d_filt = (d_filt * 3 + d_raw) / 4;

        /* int32_t: AVR's 16-bit int overflows kp * error inside the normal
         * range of error. */
        int32_t corr = ((int32_t)kp     * error)    / KP_DEN
                     + ((int32_t)KI_NUM * integral) / KI_DEN
                     + ((int32_t)kd     * d_filt)   / KD_DEN;
        if (corr >  MAX_CORRECTION) corr =  MAX_CORRECTION;
        if (corr < -MAX_CORRECTION) corr = -MAX_CORRECTION;
        last_error = error;

        if (++tick >= 200) {
            tick = 0;
            uart_puts("M=0x");
            const char *h = "0123456789ABCDEF";
            uart_putc(h[(ln.mask >> 4) & 0xF]); uart_putc(h[ln.mask & 0xF]);
            uart_puts(" mm10="); uart_num(error);
            uart_puts(" C=");    uart_num(corr);
            uart_puts("\r\n");
            skip_d = 1;
        }

        /* Ease off as the line runs out toward the edge of the array, so a
         * square corner is still under the sensors when the pivot starts. */
        int16_t mag = (error < 0) ? (int16_t)-error : error;
        int16_t base_now = base_speed;
        if (mag > CORNER_SLOW_FROM && base_speed > CORNER_MIN_BASE) {
            int32_t span = SHARP_ERROR - CORNER_SLOW_FROM;
            int32_t over = mag - CORNER_SLOW_FROM;
            if (over > span) over = span;
            base_now = (int16_t)(base_speed
                       - ((int32_t)(base_speed - CORNER_MIN_BASE) * over) / span);
        }

        motors_set((int16_t)(base_now + corr - trim),
                   (int16_t)(base_now - corr + trim));
        delay_var(LOOP_DELAY_MS);
    }
    return 0;
}
