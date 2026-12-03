/*
 * Line follower + maze solver for the ATmega32A.
 *
 * Black line on white. Junction logic ported from
 * asmaaadel0/Maze-Solver-and-Line-Follower onto this robot's 8-channel analog
 * TCRT5000 array, with the calibration, geometry and live tuning that the
 * hardware turned out to need.
 *
 * KEYS over the HC-05, while running:
 *   + -   speed up / down
 *   , .   TRIM: ',' more to the LEFT wheel (steers RIGHT), '.' more to the
 *         RIGHT wheel (steers LEFT). On a leftward drift press ','.
 *   9 0   KP down / up   - how hard it corrects for being off the line
 *   7 8   KD down / up   - damping, cures wobble on straights
 *   5 6   turn speed down / up - how fast it pivots at a junction
 *   u     one HC-SR04 ping, printed in mm
 *   m     mirror the sensor array left/right
 *   z     zero the trim
 *   s     stop / go
 *   ?     blink the settings out on the LED (while stopped)
 *   r     run the optimised path (after the finish is reached)
 *
 * SETTINGS, as a letter followed by a number, e.g. B110 or J35:
 *   B base  T trim  P kp  D kd  R turn  C creep  U uturn ms  V stall quiet
 *   O obstacle mm       - HC-SR04 range at which the corridor counts blocked
 *   W obstacle wait ms  - how long a blocked corridor gets to clear itself
 *   K backup speed      - how hard it reverses after losing the line
 *   J reverse boost     - extra duty for a wheel driven BACKWARDS. Raise it
 *                         if a turn on the spot still arcs forward.
 *
 * LED on PC7: solid on the line, dark when lost, slow blink when stopped,
 * double blink acknowledging a key, rapid stutter when a search gives up.
 */

#include "config.h"
#include "motors.h"
#include "sensors.h"
#include "side.h"
#include "maze.h"
#include "imu.h"
#include "ultra.h"
#include "uart.h"
#include "util.h"

#define CENTRE_MASK 0x18        /* logical bits 3 and 4 */
/* Line gone this long, with neither side sensor having fired, is a dead end.
 * The robot keeps rolling until then: at a corner the array runs off the end
 * of the line BEFORE the side sensors reach the branch, and stopping early
 * would call every corner a dead end. It is also what brings the wheel axis
 * up to the end of the line, so the about-turn happens on it. */
#define DEAD_END_MS 300

/* ================= tuning, live over the HC-05 ================= */
static int16_t base_speed = BASE_SPEED_INIT;
static int16_t trim       = TRIM_INIT;
static int16_t kp         = KP_INIT;
static int16_t kd         = KD_INIT;
static int16_t turn_speed  = TURN_SPEED_INIT;
static int16_t creep_speed = CREEP_SPEED;
static uint8_t running     = 1;

/* How long to spin BLIND before looking for the line during an about-turn.
 *
 * pivot_turn stops the moment the centre pair sees black, and at a dead end
 * the first black it meets is the line it arrived on - a few degrees in, once
 * TURN_ESCAPE_MS (180 ms, maybe 30 degrees) is up. So the robot "turned
 * around", drove straight back into the dead end, and did it again. An
 * about-turn has to spin past most of a half-turn before it starts looking.
 *
 * Tune it live: too short and it never leaves the dead end, too long and it
 * sails past the line and falls back to the sweep. */
static int16_t uturn_ms = UTURN_MS_INIT;

/* How hard to back up when the line is lost - see BACKUP_SPEED. */
static int16_t backup_speed = BACKUP_SPEED;

/* Obstacle detection, live over the radio. stop_mm is how close something has
 * to be to count; obstacle_wait_ms is how long it is given to move before the
 * robot gives up on the corridor. See ULTRA_STOP_MM / ULTRA_WAIT_MS. */
static int16_t stop_mm          = ULTRA_STOP_MM;
static int16_t obstacle_wait_ms = ULTRA_WAIT_MS;

/* A ranger that keeps stopping the robot for obstacles that are not there is
 * worse than no ranger at all: every close reading costs a brake. After
 * ULTRA_MAX_FALSE_ALARMS unconfirmed stops in a row it is ignored for the rest
 * of the run, so the robot finishes the maze without it instead of stuttering
 * on the spot. Any reading that agrees with the corridor clears the count. */
#if ULTRA_FITTED
static uint8_t ultra_false_alarms = 0;
static uint8_t ultra_ignored      = 0;
#endif

/* Stop DEAD, then wait. Every manoeuvre starts from here. */
static void halt(void) {
    motors_brake(BRAKE_MS);
    delay_ms_var(SETTLE_MS);
}

/* Set when the forward array sees a wide patch of black: a junction is about
 * to reach the side sensors, so drive slowly until it has. */
static uint32_t approach_until = 0;

/* Temporary extra duty to break out of a high-grip patch. Raised when
 * something says the robot is not moving, and bled back down straight away -
 * carrying the extra speed into the next corner is how it leaves the line. */
static int16_t stall_boost = 0;
static int16_t stall_quiet = STALL_QUIET;

static void boost_kick(void) {
    stall_boost += BOOST_STEP;
    if (stall_boost > BOOST_MAX) stall_boost = BOOST_MAX;
}
/* Called once per control cycle; ms is roughly how long that cycle took. */
static void boost_decay(uint16_t ms) {
    if (stall_boost <= 0) { stall_boost = 0; return; }
    int16_t step = (int16_t)(((int32_t)BOOST_MAX * ms) / BOOST_DECAY_MS);
    if (step < 1) step = 1;
    stall_boost -= step;
    if (stall_boost < 0) stall_boost = 0;
}

/* ================= PID state ================= */
static int16_t last_error;
static int16_t hold_position;
static int32_t integral;
static int32_t d_filt;
static uint8_t skip_d = 1;

static void pid_reset(void) {
    last_error = 0; integral = 0; d_filt = 0; skip_d = 1;
}

/* ================= signalling =================
 * With no LED and no serial, the motors are the only output device. One
 * "twitch" is a brief nudge one way then the other, so the robot shakes on the
 * spot rather than creeping across the floor while it talks.
 *
 * Counted twitches carry every message - see the table above main(). */
static void led(uint8_t on) {
#if SIGNAL_WITH_LED
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= (uint8_t)~(1 << LED_PIN);
#else
    (void)on;
#endif
}

static void twitch(uint16_t ms) {
#if SIGNAL_WITH_MOTORS
    motors_set(SIGNAL_SPEED, -SIGNAL_SPEED);
    delay_ms_var(ms);
    motors_set(-SIGNAL_SPEED, SIGNAL_SPEED);
    delay_ms_var(ms);
    motors_stop();
#else
    delay_ms_var(ms * 2);
#endif
}

/* n signals. `long_sig` picks the slow, obviously-different variant used for
 * headline messages, so a count of two longs is never mistaken for two shorts.
 * The LED mirrors it when one is fitted. */
static void sig(uint8_t n, uint8_t long_sig) {
    uint16_t ms = long_sig ? SIG_LONG_MS : SIG_SHORT_MS;
    while (n--) {
        led(1);
        twitch(ms);
        led(0);
        delay_ms_var(SIG_GAP_MS);
    }
}

/* kept for the in-run status indication, which only lights an LED if present */
static void led_flash(uint8_t n, uint16_t on_ms, uint16_t off_ms) {
#if SIGNAL_WITH_LED
    while (n--) { led(1); delay_ms_var(on_ms); led(0); delay_ms_var(off_ms); }
#else
    (void)n; (void)on_ms; (void)off_ms;
#endif
}
static void blink_value(int16_t v, int16_t per) {
    delay_ms_var(500);
    if (v < 0) { sig(1, 1); v = (int16_t)-v; }   /* one long = negative */
    sig((uint8_t)(v / per), 0);
    delay_ms_var(800);
}

static void print_settings(void) {
    uart_puts("\r\n  base=");  uart_print_num(base_speed);
    uart_puts("  trim=");      uart_print_num(trim);
    uart_puts("  KP=");        uart_print_num(kp);
    uart_puts("  KD=");        uart_print_num(kd);
    uart_puts("  turn=");      uart_print_num(turn_speed);
    uart_puts("  creep=");     uart_print_num(creep_speed);
    uart_puts("  uturn=");     uart_print_num(uturn_ms);
    uart_puts("  backup=");    uart_print_num(backup_speed);
    uart_puts("  stopmm=");    uart_print_num(stop_mm);
    uart_puts("  wait=");      uart_print_num(obstacle_wait_ms);
    uart_puts("  revboost="); uart_print_num(motors_rev_boost());
    uart_puts("  imu=");
    if (imu_ok()) uart_puts("yes"); else uart_puts("no");
    uart_puts("  quiet=");     uart_print_num(stall_quiet);
    uart_puts("  activity=");  uart_print_num(imu_activity());
    uart_puts("  A0=");
    if (sensors_a0_on_left()) uart_puts("left"); else uart_puts("right");
    if (base_speed < MIN_PWM) uart_puts("  <-- BELOW MIN_PWM, wheels may stall");
    if (running) uart_puts("  [running]"); else uart_puts("  [STOPPED]");
    uart_puts("\r\n  + - speed | , . trim | 9 0 KP | 7 8 KD | 5 6 turn"
              " | 3 4 creep | 1 2 uturn | m mirror | z zero | s stop"
              " | g live heading | h zero heading | i side sensors | ? show\r\n");
}

/* Machine-readable status for the tuning UI. One line, fixed order. The first
 * six fields are exactly follow.c's, so a page written for that firmware still
 * reads this one; the maze-only values are appended after them. */
static void print_status(void) {
    uart_puts("#S ");
    uart_print_num(base_speed);              uart_putc(' ');
    uart_print_num(trim);                    uart_putc(' ');
    uart_print_num(kp);                      uart_putc(' ');
    uart_print_num(kd);                      uart_putc(' ');
    uart_print_num(running);                 uart_putc(' ');
    uart_print_num(sensors_a0_on_left());    uart_putc(' ');
    uart_print_num(turn_speed);              uart_putc(' ');
    uart_print_num(creep_speed);             uart_putc(' ');
    uart_print_num(uturn_ms);                uart_putc(' ');
    uart_print_num(imu_ok());
    uart_puts("\r\n");
}

static int16_t clampi(int16_t v, int16_t lo, int16_t hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* Direct-set commands, so a slider can jump straight to a value:
 *   B base   T trim   P KP   D KD   R turn speed   C creep speed   U u-turn ms
 *   K reverse ms on line loss
 * Terminated by anything that is not a digit or minus. */
static void apply_set(char what, int16_t val) {
    switch (what) {
        case 'B': base_speed  = clampi(val,  40, 250); break;
        case 'T': trim        = clampi(val, -TRIM_MAX, TRIM_MAX); break;
        case 'P': kp          = clampi(val,  10, 900); break;
        case 'D': kd          = clampi(val,   0, 2000); break;
        case 'R': turn_speed  = clampi(val,  25, 200); break;
        case 'C': creep_speed = clampi(val,  25, 200); break;
        case 'U': uturn_ms    = clampi(val, 100, 2500); break;
        case 'V': stall_quiet = clampi(val,   0,  500); break;
        case 'K': backup_speed = clampi(val,  MIN_PWM, 255); break;
        case 'O': stop_mm          = clampi(val,  20, ULTRA_RANGE_MAX_MM); break;
        case 'W': obstacle_wait_ms = clampi(val, 200, 10000); break;
        case 'J': motors_set_rev_boost(clampi(val, 0, 120)); break;
        default: return;
    }
    print_status();
}

static uint8_t is_cmd_letter(uint8_t c) {
    return (c=='B'||c=='T'||c=='P'||c=='D'||c=='R'||c=='C'||c=='U'||c=='V'||c=='K'
            ||c=='J'||c=='O'||c=='W');
}

/* Returns 1 if the byte was consumed as part of a set-command. */
static uint8_t feed_parser(uint8_t c) {
    static char    pending = 0;
    static int16_t acc = 0;
    static uint8_t neg = 0, have_digits = 0;

    if (!pending) {
        if (is_cmd_letter(c)) {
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
    if (have_digits) apply_set(pending, neg ? (int16_t)-acc : acc);
    pending = 0;
    /* A command letter both ends the previous number and starts the next, so
     * "B95P200" works as well as "B95;P200;". Without this the letter is eaten
     * as a terminator and its digits fall through to the single-key handler,
     * where several digits are themselves controls. */
    if (is_cmd_letter(c)) { pending = (char)c; acc = 0; neg = 0; have_digits = 0; }
    return 1;
}

static void handle_key(uint8_t k) {
    switch (k) {
        case '+': if (base_speed < 250) base_speed += 5; break;
        case '-': if (base_speed >  40) base_speed -= 5; break;
        case ',': if (trim > -TRIM_MAX) trim -= TRIM_STEP; break;
        case '.': if (trim <  TRIM_MAX) trim += TRIM_STEP; break;
        case 'z': case 'Z': trim = 0; break;
        case '9': if (kp >  10) kp -= 10; break;
        case '0': if (kp < 900) kp += 10; break;
        case '7': if (kd >    0) kd -= 50; break;
        case '8': if (kd < 2000) kd += 50; break;
        case '5': if (turn_speed  >  25) turn_speed  -= 5; break;
        case '6': if (turn_speed  < 200) turn_speed  += 5; break;
        case '3': if (creep_speed >  25) creep_speed -= 5; break;
        case '4': if (creep_speed < 200) creep_speed += 5; break;
        case '1': if (uturn_ms > 100)  uturn_ms -= 50; break;
        case '2': if (uturn_ms < 2500) uturn_ms += 50; break;
        case 'g': case 'G': {
            /* LIVE, not a single sample.
             *
             * A gyro measures a RATE, not an angle, and a heading only exists
             * because the rate is integrated. Sampling once per keypress
             * cannot do that: by the time anyone has turned the robot and
             * reached for the keyboard the rotation is over, the instantaneous
             * rate really is zero, and the heading shows nothing but the
             * noise that accumulated between presses. Which is exactly what
             * the one-shot version of this reported.
             *
             * So integrate continuously here and print at a readable rate,
             * the way every manoeuvre in this firmware already does. */
            if (!imu_ok()) { uart_puts("\r\n  no IMU\r\n"); break; }
            uart_puts("\r\n  Live heading. Turn the robot RIGHT: the number"
                      " must RISE.\r\n  Any key stops.\r\n");
            imu_reset_heading();
            uint32_t t0 = millis();
            for (;;) {
                /* Integrate as fast as the bus allows, print far slower. */
                for (uint8_t i = 0; i < 20; i++) {
                    imu_update();
                    delay_ms_var(5);
                }
                uart_puts("   heading="); uart_print_num(imu_heading_deg());
                uart_puts(" deg   rate="); uart_print_num(imu_rate_dps());
                uart_puts(" dps\r\n");
                if (uart_getc_nonblock()) break;
                if ((millis() - t0) > 60000UL) break;
                if (!imu_ok()) { uart_puts("   IMU stopped answering\r\n"); break; }
            }
            uart_puts("  done\r\n");
            return;                     /* no settings changed */
        }
        case 'h': case 'H': imu_reset_heading(); break;
        case 'i': case 'I': {
            /* Aiming the side sensors: hold each one over white, then over
             * the tape, and check the reading flips. Set the module's pot so
             * its own LED does the same. */
            uart_puts("\r\n  side L=");
            if (side_left_raw())  uart_puts("BLACK"); else uart_puts("white");
            uart_puts("   side R=");
            if (side_right_raw()) uart_puts("BLACK"); else uart_puts("white");
            uart_puts("   (black over the tape, white over the paint)\r\n");
            return;
        }
        case 'u': {
            /* Aiming the ranger, and checking it is wired at all. Lowercase
             * only: 'U' is the u-turn setting and the parser takes it first. */
            uart_puts("\r\n  range=");
            uint16_t mm = ultra_ping_mm();
            if (mm) { uart_print_num(mm); uart_puts(" mm"); }
            else      uart_puts("no echo (check TRIG PC3 / ECHO PD3, and +5V)");
            uart_puts("   blocked at <= "); uart_print_num(stop_mm);
            uart_puts(" mm\r\n");
            return;
        }
        case 'm': case 'M': sensors_mirror(); pid_reset(); break;
        case 's': case 'S': running = !running; break;
        case '?':
            /* The tuning page sends one on connect to learn what the chip is
             * actually holding, so this must always answer. The blink readout
             * is only for when no serial device is attached. */
            if (!running) { blink_value(base_speed, 5); delay_ms_var(600);
                            blink_value(trim, TRIM_STEP); }
            break;
        default: return;
    }
    led_flash(2, 60, 80);
    print_settings();
    print_status();
}

/* Drain everything the receive interrupt has buffered. One byte per call was
 * what lost multi-byte commands: at 9600 baud a byte lands every 1.04 ms. */
static void poll_keys(void) {
    uint8_t k;
    while ((k = uart_getc_nonblock())) {
        if (!feed_parser(k)) handle_key(k);
    }
}

/* ================= following ================= */
static void follow_step(const line_t *ln) {
    int16_t error = hold_position;          /* target is the chassis centre */

    if (error > SHARP_ERROR || error < -SHARP_ERROR) {
        integral = 0; d_filt = 0; last_error = error; skip_d = 1;
        if (error > 0) motors_set(turn_speed, -turn_speed);
        else           motors_set(-turn_speed, turn_speed);
        return;
    }

    integral += error;
    if (integral >  INTEGRAL_MAX) integral =  INTEGRAL_MAX;
    if (integral < -INTEGRAL_MAX) integral = -INTEGRAL_MAX;

    int16_t d_raw = skip_d ? 0 : (int16_t)(error - last_error);
    skip_d = 0;
    d_filt = (d_filt * 3 + d_raw) / 4;

    /* int32_t: AVR's 16-bit int overflows kp * error inside the normal range */
    int32_t corr = ((int32_t)kp     * error)    / KP_DEN
                 + ((int32_t)KI_NUM * integral) / KI_DEN
                 + ((int32_t)kd     * d_filt)   / KD_DEN;
    if (corr >  MAX_CORRECTION) corr =  MAX_CORRECTION;
    if (corr < -MAX_CORRECTION) corr = -MAX_CORRECTION;
    last_error = error;

    /* trim is a constant bias on top of the correction */
    /* Is it actually moving? The accelerometer cannot say so directly -
     * acceleration is zero at a steady speed and zero when stopped - but a
     * robot rolling over a surface shakes and a stalled one goes quiet, and
     * that difference is visible. Polled every MOTION_POLL_EVERY cycles
     * because each read costs 6 ms on the software bus, and a stall lasts far
     * longer than that. */
    static uint16_t motion_tick = 0;
    static uint32_t quiet_since = 0;
    if (imu_ok() && ++motion_tick >= MOTION_POLL_EVERY) {
        motion_tick = 0;
        imu_poll_motion();
        if (imu_activity() < stall_quiet && base_speed > MIN_PWM) {
            if (!quiet_since) quiet_since = millis();
            else if ((millis() - quiet_since) > STALL_CONFIRM_MS) {
                boost_kick();
                quiet_since = millis();
            }
        } else {
            quiet_since = 0;
        }
    }
    boost_decay(LOOP_DELAY_MS + 4);

    int16_t drive = (int16_t)(base_speed + stall_boost);
    if (approach_until && (int32_t)(approach_until - millis()) > 0) {
        /* Slow for the junction, but keep the anti-stall boost: overwriting
         * the whole value here meant a robot that bogged down during the
         * approach had no way to dig itself out. And never creep below the
         * duty a loaded wheel needs, whatever 'C' has been set to. */
        int16_t slow = (int16_t)(creep_speed + stall_boost);
        if (slow < MIN_PWM + 20) slow = MIN_PWM + 20;
        if (slow < drive) drive = slow;
    }
    if (drive > 250) drive = 250;

    motors_set((int16_t)(drive + corr - trim),
               (int16_t)(drive - corr + trim));
    led(ln->on_line);
}

/* ================= manoeuvres ================= */
static void creep(uint16_t ms) {
    motors_set(creep_speed, creep_speed);
    delay_ms_var(ms);
    motors_stop();
}

/* Reverse until something is found, polling as it goes. Returns what stopped
 * it: 'L' or 'R' if a side sensor passed over a branch, 'S' if the array came
 * back onto the line with no branch seen, 0 if nothing turned up at all.
 *
 * The old reverse_a_bit() ran blind for a fixed 200 ms, never looked at a
 * sensor, and was followed by "DEAD END" whatever had happened - so a short
 * weak reverse after a forward creep looked like no reverse at all, and an
 * overshot corner was recorded as a dead end.
 *
 * It stops the moment a side sensor confirms a branch rather than carrying on
 * until the array is back on the line. Going backwards the side sensors reach
 * the branch first, with the axis about 50 mm past the junction - close
 * enough for pivot_turn to find the branch. Waiting for the array would put
 * the axis 75 mm or more past it, where the pivot can no longer reach. */
static char back_up(void) {
    line_t ln;
    char found = 0;

    halt();
    side_clear();
    if (imu_ok()) imu_reset_heading();
    uart_puts("BACKING UP\r\n");

    uint32_t t0 = millis(), last = t0;
    while ((millis() - t0) < BACKUP_MAX_MS) {
        /* Hold the heading so it retraces its path instead of curving off.
         * Reversed, the correction's sign is the opposite of forward. */
        int16_t corr = 0;
        if (imu_ok()) {
            imu_update();
            corr = (int16_t)(imu_heading_deg() * BACKUP_YAW_KP);
            if (corr >  BACKUP_YAW_MAX) corr =  BACKUP_YAW_MAX;
            if (corr < -BACKUP_YAW_MAX) corr = -BACKUP_YAW_MAX;
        }
        motors_set((int16_t)(-(backup_speed - trim) - corr),
                   (int16_t)(-(backup_speed + trim) + corr));

        uint32_t now = millis();
        side_poll((uint16_t)(now - last));
        last = now;
        if (side_left())  { found = 'L'; break; }   /* left first: left-hand rule */
        if (side_right()) { found = 'R'; break; }

        sensors_read(&ln);
        if (ln.on_line && !ln.all_dark) { found = 'S'; break; }
        poll_keys();
    }
    halt();
    if      (found == 'L') uart_puts("  branch LEFT on the way back\r\n");
    else if (found == 'R') uart_puts("  branch RIGHT on the way back\r\n");
    else if (found == 'S') uart_puts("  back on the line, no branch\r\n");
    else                   uart_puts("  found nothing\r\n");
    return found;
}

/* Sweep for the line: one leg toward `dir`, then back the other way for twice
 * as long, widening each time. BOUNDED - it always stops rather than spinning
 * on the spot indefinitely, which is what an open-ended "rotate until found"
 * does when the line simply is not there. */
static uint8_t search_for_line(int8_t dir) {
    line_t ln;
    for (uint8_t leg = 1; leg <= TURN_MAX_LEGS; leg++) {
        uint32_t t0 = millis();
        uint32_t dur = (uint32_t)TURN_LEG_MS * leg;
        while ((millis() - t0) < dur) {
            motors_set(dir > 0 ?  turn_speed : -turn_speed,
                       dir > 0 ? -turn_speed :  turn_speed);
            sensors_read(&ln);
            if (ln.on_line && !ln.all_dark) {
                motors_stop();
                pid_reset();
                hold_position = ln.position;
                return 1;
            }
            poll_keys();
        }
        dir = (int8_t)-dir;
    }
    motors_stop();
    uart_puts("search gave up - line not found\r\n");
    sig(6, 0);                         /* gave up */
    return 0;
}

/* A deliberate turn at a junction: clear the line we are on, then look for the
 * new one. Falls back to the sweep rather than spinning if it overshoots. */
static uint8_t pivot_turn(int8_t dir) {
    line_t ln;
    motors_set(dir > 0 ?  turn_speed : -turn_speed,
               dir > 0 ? -turn_speed :  turn_speed);
    delay_ms_var(TURN_ESCAPE_MS);

    uint32_t t0 = millis();
    while ((millis() - t0) < TURN_LEG_MS) {
        sensors_read(&ln);
        if (ln.mask & CENTRE_MASK) {
            motors_stop();
            pid_reset();
            hold_position = ln.position;
            return 1;
        }
        poll_keys();
    }
    return search_for_line(dir);
}

/* Defined below, with the rest of the heading-based manoeuvres. */
static uint8_t turn_by_deg(int16_t want);

static void turn_around(void) {
    line_t ln;

    /* Stationary first. Starting the 180 while still rolling is what made it
     * turn AND drive forward. */
    halt();

    /* With a gyro this is simply a 180, which is what a dead end needs: turn
     * round and drive back out the way you came. No guessing at how long half
     * a turn takes on this battery with this much weight on it. */
    if (imu_ok()) {
        turn_by_deg(180);
        sensors_read(&ln);
        if (ln.mask & CENTRE_MASK) {
            pid_reset();
            hold_position = ln.position;
            return;
        }
        /* 180 degrees and no line under the middle: the turn came out a
         * little off. Sweep for it - reversing would only drag the array off
         * the end of the line again. */
        search_for_line(-1);
        return;
    }

    /* Spin blind through most of the half-turn first. Looking for a line
     * before this is finished just re-acquires the one we arrived on. */
    motors_set(turn_speed, -turn_speed);
    uint32_t t0 = millis();
    while ((millis() - t0) < (uint32_t)uturn_ms) poll_keys();

    /* Now look for the line on the way through the rest of the turn. */
    t0 = millis();
    while ((millis() - t0) < TURN_LEG_MS) {
        sensors_read(&ln);
        if (ln.mask & CENTRE_MASK) {
            motors_stop();
            pid_reset();
            hold_position = ln.position;
            return;
        }
        poll_keys();
    }
    /* Overshot, or the line is not where it should be. Sweep for it. */
    search_for_line(-1);
}

/* ================= manoeuvres by heading =================
 * Both fall back to the old timed behaviour when no MPU-6050 answered,
 * so the robot still runs with nothing on the TWI bus. */

/* Rotate by a given angle. Positive is a right turn. */
static uint8_t turn_by_deg(int16_t want) {
    if (!imu_ok()) {                        /* no gyro: the timed version */
        int8_t dir = (want >= 0) ? +1 : -1;
        motors_set(dir > 0 ? turn_speed : -turn_speed,
                   dir > 0 ? -turn_speed : turn_speed);
        delay_ms_var((uint16_t)uturn_ms);
        motors_stop();
        return 1;
    }

    int8_t dir = (want >= 0) ? +1 : -1;
    int16_t target = (want >= 0) ? want : (int16_t)-want;

    imu_reset_heading();
    uint32_t t0 = millis();
    uint32_t stuck_since = 0;

    for (;;) {
        imu_update();
        int16_t done = imu_heading_deg();
        if (done < 0) done = (int16_t)-done;

        int16_t left = (int16_t)(target - done);
        if (left <= TURN_TOLERANCE) break;
        if ((millis() - t0) > TURN_BY_TIMEOUT_MS) {
            motors_stop();
            uart_puts("  turn timed out\r\n");
            return 0;
        }

        /* Commanded to pivot and not pivoting is a stall, and the gyro says
         * so unambiguously - no proxy needed here. Kick the duty until it
         * breaks loose. */
        int16_t rate = imu_rate_dps();
        if (rate < 0) rate = (int16_t)-rate;
        if (rate < TURN_STALL_DPS) {
            if (!stuck_since) stuck_since = millis();
            else if ((millis() - stuck_since) > STALL_CONFIRM_MS) {
                boost_kick();
                stuck_since = millis();
            }
        } else {
            stuck_since = 0;
            boost_decay(10);
        }

        /* Ease off near the target, or the robot carries past it and every
         * manoeuvre after this one starts from the wrong heading. */
        int16_t sp = (left < TURN_SLOW_WITHIN) ? TURN_SLOW_SPEED : turn_speed;
        sp = (int16_t)(sp + stall_boost);
        if (sp > 255) sp = 255;
        motors_set(dir > 0 ?  sp : (int16_t)-sp,
                   dir > 0 ? (int16_t)-sp :  sp);
        poll_keys();
    }
    motors_stop();
    return 1;
}

/* scan_for_path() lived here: a sweep that rotated the robot looking for a
 * branch, because nothing on this robot could see one directly. The side
 * sensors can, so the sweep and every rule that grew around it - a minimum
 * escape angle, a "has the centre gone clear" flag, a timed fallback for when
 * the gyro dropped out - are all gone. That whole family of bugs existed only
 * to compensate for missing hardware. */

#if ULTRA_FITTED
/* ================= obstacles =================
 * Something solid in front of the robot, close enough that driving on would
 * hit it. The corridor might only be blocked for a moment - another robot, a
 * hand, a marker being moved - so the first answer is to STOP AND WAIT rather
 * than to give up on it.
 *
 * Waiting is also what makes the decision safe to get wrong. A wall is still
 * there after obstacle_wait_ms and nothing is lost by the pause; anything that
 * was passing through has gone, and the robot carries on with its map intact.
 *
 * Still blocked afterwards means the corridor does not go anywhere, which is
 * exactly what a dead end is - so it takes the dead end's own manoeuvre and
 * records the same 'B'. maze.c then collapses the detour on the way back out
 * like any other, which it could not do if this invented a move of its own.
 *
 * Returns 'B' if it gave up on the corridor, 0 if the way cleared. */
static char handle_obstacle(uint8_t replay_path) {
    /* Stationary first, like every other manoeuvre here. */
    halt();

    /* Say it FIRST. The twitch below costs 580 ms, and a line that arrives
     * after the robot has finished shaking reads like a report of something
     * that already happened rather than the reason it is happening. Forty
     * characters at 9600 baud is 40 ms. */
    uart_puts("OBSTACLE at ");
    uart_print_num(ultra_last_mm());
    uart_puts(" mm - waiting ");
    uart_print_num(obstacle_wait_ms);
    uart_puts(" ms\r\n");

    /* Then one long twitch, so that with no radio attached it is still obvious
     * that the RANGER stopped the robot and not a lost line or a stall. Off by
     * default - it is 580 ms of motor current for something the line above
     * already said, and on a marginal pack that is a brown-out reset. */
#if ULTRA_SIGNAL
    sig(1, 1);
#endif

    /* Keys keep working through the wait, and they have to be polled FAST.
     *
     * There is no receive interrupt in this firmware: uart_getc_nonblock()
     * reads UDR directly, and the ATmega32's receive FIFO is two bytes deep.
     * At 9600 baud a byte lands every 1.04 ms, so polling on the LED's blink
     * cadence would throw away all but the last two bytes of anything sent
     * during these three seconds - and half of a "B120" is worse than none of
     * it, because the digits it loses are themselves single-key controls
     * ('1' and '2' are the u-turn time). One millisecond a pass is faster than
     * the follow loop itself manages, so nothing is lost here that would not
     * also be lost while driving. */
    uint32_t t0 = millis();
    uint16_t phase = 0;
    led(1);
    while ((millis() - t0) < (uint32_t)obstacle_wait_ms) {
        poll_keys();
        delay_ms_var(1);

        /* 's' during the wait means stop, and stopping must not be followed by
         * a 180. Hand back to run(), which parks in its stopped loop. */
        if (!running) {
            led(0);
            motors_stop();
            uart_puts("  stopped while waiting\r\n");
            return 0;
        }

        if (++phase == 80) led(0);              /* the 80/220 blink, unchanged */
        else if (phase >= 300) { phase = 0; led(1); }
    }
    led(0);

    if (!ultra_blocked((uint16_t)stop_mm)) {
        uart_puts("  clear now - carrying on\r\n");
        pid_reset();
        side_clear();
        return 0;
    }

    uart_puts("  still there - DEAD END\r\n");
    turn_around();
    if (!replay_path) {
        maze_record('B');
        maze_print();
    }
    pid_reset();
    side_clear();
    return 'B';
}
#endif  /* ULTRA_FITTED */

/* ================= junctions ================= */
static uint8_t confirm_finish(void) {
    line_t ln;
    creep(CREEP_ACROSS_MS);
    sensors_read(&ln);
    if (!ln.all_dark) return 0;
    creep(CREEP_ACROSS_MS);
    sensors_read(&ln);
    return ln.all_dark;
}

/* Roll the wheel axis onto the junction the side sensors just saw.
 *
 * The side sensors are 50 mm ahead of the axis, so on the first sighting the
 * turning centre is still 50 mm short. Drive straight for SIDE_CREEP_MS,
 * ORing in both side sensors the whole way: the two arms of a T rarely reach
 * their sensors in the same millisecond, and a branch only passes under a
 * sensor for a moment, so a single look at the trigger misses the other arm. */
static void approach_junction(uint8_t *saw_left, uint8_t *saw_right) {
    /* Kill the momentum first. Coasting from full speed carried the axis well
     * past the branch before the creep even began. */
    motors_brake(BRAKE_MS);
    motors_set((int16_t)(creep_speed - trim), (int16_t)(creep_speed + trim));
    uint32_t t0 = millis();
    while ((millis() - t0) < SIDE_CREEP_MS) {
#if SIDE_SENSORS_FITTED
        if (side_left_raw())  *saw_left  = 1;
        if (side_right_raw()) *saw_right = 1;
#endif
    }
    halt();
    approach_until = 0;
}

/* The junction decision, taken from the SIDE sensors rather than inferred
 * from the width of black under the forward array.
 *
 * The old version asked whether several forward channels were dark at once and
 * guessed a branch from that. It could not tell a branch from a thick line,
 * from crossing a junction at an angle, or from meeting the line diagonally
 * after a recovery - and every junction bug traced back to that. A sensor
 * aimed at where a branch would be answers the question instead of estimating
 * it, which is the whole reason the reference design works. */
static char handle_junction(uint8_t saw_left, uint8_t saw_right) {
    line_t after;

    approach_junction(&saw_left, &saw_right);

    /* Axis on the junction, array 50+ mm past it. A crossing bar is 20 mm
     * wide, so black under the whole array now is the finish pad. */
    sensors_read(&after);
    if (after.all_dark && saw_left && saw_right && confirm_finish()) return 'F';

    /* Is there anything straight ahead? Look before turning, because the
     * left-hand rule needs to know. */
    uint8_t straight = after.on_line && !after.all_dark;

    char move;
    if      (saw_left)  { if (pivot_turn(-1)) move = 'L'; else move = 0; }
    else if (straight)  {                     move = 'S'; }
    else if (saw_right) { if (pivot_turn(+1)) move = 'R'; else move = 0; }
    else                { turn_around();      move = 'B'; }

    if (!move) {                        /* the branch was there and the pivot
                                           could not find it - let the caller
                                           carry on rather than record a turn
                                           that did not happen */
        uart_puts("  pivot failed\r\n");
        return 0;
    }
    pid_reset();
    return move;
}

/* ================= runs ================= */
/* Shared inner loop. `replay_path` selects stored moves instead of the
 * left-hand rule. Returns when the finish is reached or the run is abandoned. */
static void run(uint8_t replay_path) {
    line_t   ln;
    uint8_t  idx = 0;
    uint32_t lost_since = 0;
#if ULTRA_FITTED
    uint8_t  ultra_tick = 0;
#endif

    if (replay_path) uart_puts("REPLAY\r\n"); else uart_puts("EXPLORE\r\n");
    if (!replay_path) maze_reset();
    pid_reset();

    for (;;) {
        poll_keys();
        if (!running) {
            motors_stop();
            led(1); delay_ms_var(120); led(0); delay_ms_var(380);
            continue;
        }

        sensors_read(&ln);
        side_poll(LOOP_DELAY_MS + 4);

        /* Every channel dark is a lost floor, not a line - lifted, tilted, or
         * off the edge of the board. Its centroid sits near centre, so without
         * this the robot drives on confidently while blind. */
        if (ln.all_dark && !ln.left_branch && !ln.right_branch) {
            motors_stop();
            uart_puts("ALL SENSORS DARK - array has lost the floor. Stopped.\r\n");
            while (ln.all_dark) {
                poll_keys();
                led(1); delay_ms_var(80); led(0); delay_ms_var(80);
                sensors_read(&ln);
            }
            pid_reset();
            continue;
        }

        /* Side sensors decide, and they are checked BEFORE the lost-line
         * test. At a plain corner the array (in front) runs off the end of
         * the line first, and the side sensors only reach the branch a moment
         * later, with the array already on white. Checking them only while
         * the array was on the line threw every corner away and turned it
         * into a "dead end". The forward array's own branch flags are the
         * fallback for a robot without the modules fitted. */
        /* A wide patch of black under the array means a junction is 25 mm
         * from the side sensors. Slow down now, not after they see it. */
        if (ln.count >= APPROACH_COUNT) approach_until = millis() + APPROACH_MS;

        uint8_t saw_left  = SIDE_SENSORS_FITTED ? side_left()  : ln.left_branch;
        uint8_t saw_right = SIDE_SENSORS_FITTED ? side_right() : ln.right_branch;

        if (saw_left || saw_right) {
            lost_since = 0;

            if (replay_path) {
                approach_junction(&saw_left, &saw_right);
                sensors_read(&ln);
                if (ln.all_dark && confirm_finish()) {
                    uart_puts("REPLAY DONE\r\n"); return;
                }
                if (idx >= maze_len()) { uart_puts("path exhausted\r\n"); return; }
                char m = maze_at(idx++);
                uart_puts("REPLAY -> "); uart_putc(m); uart_puts("\r\n");
                if      (m == 'L') pivot_turn(-1);
                else if (m == 'R') pivot_turn(+1);
                else if (m == 'B') turn_around();
                pid_reset();
                side_clear();
                continue;
            }

            char move = handle_junction(saw_left, saw_right);
            side_clear();
            if (move == 'F') {
                motors_stop();
                uart_puts("FINISH REACHED\r\n");
                maze_print();
                return;
            }
            if (move) {
                uart_puts("JUNCTION -> "); uart_putc(move); uart_puts("\r\n");
                maze_record(move);
                maze_print();
            }
            continue;
        }

#if ULTRA_FITTED
        /* Nothing to do with the line: is the corridor itself blocked?
         *
         * AFTER the junction test on purpose. A wall straight ahead at a T is
         * not an obstacle, it is the reason the T exists, and the left-hand
         * rule already knows what to do about it. Only a corridor that goes
         * nowhere reaches this.
         *
         * One ping per ULTRA_POLL_EVERY cycles - a ping that finds nothing
         * costs the full timeout, and the module needs ~60 ms between bursts
         * anyway. The first close reading only brakes; ultra_blocked() has to
         * agree before the robot commits to waiting. */
        if (!ultra_ignored && ++ultra_tick >= ULTRA_POLL_EVERY) {
            ultra_tick = 0;
            uint16_t mm = ultra_ping_mm();

            /* Watch it close in. Without this the only range the radio ever
             * sees is the one that already stopped the robot, so there is no
             * way to tell "the ranger never saw it" from "the ranger saw it at
             * 80 mm and the threshold is 60". Quiet until something is within
             * ULTRA_REPORT_MM, because a line per poll for an empty corridor is
             * both noise and 8 ms of blocking transmit each time.
             *
             * Machine-readable prefix, deliberately NOT #S: that line has a
             * fixed ten fields the dashboard depends on. */
#if DEBUG_STREAM && (ULTRA_REPORT_MM > 0)
            if (mm && mm <= (uint16_t)ULTRA_REPORT_MM) {
                uart_puts("#U "); uart_print_num(mm); uart_puts("\r\n");
            }
#endif

            /* Below ULTRA_MIN_MM the module physically cannot measure, so such a
             * reading is a glitch on the ECHO line, not a very close obstacle,
             * and it must not stop the robot - the log showed "#U 2" turning
             * into a dead end. */
            if (mm && mm < (uint16_t)ULTRA_MIN_MM) {
                uart_puts("RANGER: "); uart_print_num(mm);
                uart_puts(" mm is below the module's minimum - ignored\r\n");
                mm = 0;
            }

            if (!mm || mm > (uint16_t)stop_mm) {
                ultra_false_alarms = 0;     /* ranger and corridor agree */
            } else {
                /* Brake FIRST and confirm afterwards. Confirming first would
                 * mean ULTRA_GAP_MS of driving at base speed towards something
                 * already inside the stopping distance. */
                motors_brake(BRAKE_MS);

                if (ultra_blocked((uint16_t)stop_mm)) {
                    ultra_false_alarms = 0;
                    handle_obstacle(replay_path);
                    lost_since = 0;
                    continue;
                }

                /* Close once, then gone. One of those is a stray echo. Several
                 * in a row is a module aimed at the floor, or one with no
                 * ground in common with the AVR - and braking for each of them
                 * is what a robot that will not drive forward looks like.
                 *
                 * This used to be silent, which was the worst of both: the
                 * robot visibly lurched and the log said nothing, so a braking
                 * robot looked like a stalling one. Say it every time, with the
                 * count, so the run up to being dropped is visible. */
                uart_puts("RANGER: "); uart_print_num(mm);
                uart_puts(" mm, gone on recheck (");
                uart_print_num((int16_t)(ultra_false_alarms + 1));
                uart_putc('/');
                uart_print_num(ULTRA_MAX_FALSE_ALARMS);
                uart_puts(")\r\n");

                if (++ultra_false_alarms >= ULTRA_MAX_FALSE_ALARMS) {
                    ultra_ignored = 1;
                    uart_puts("RANGER: "); uart_print_num(ultra_false_alarms);
                    uart_puts(" stops in a row that would not confirm -"
                              " ignoring it for the rest of the run."
                              " Check the aim, the ground and +5V.\r\n");
#if ULTRA_SIGNAL
                    sig(4, 1);      /* four long: the ranger was dropped */
#endif
                }

                /* The brake has already taken the speed off. Drop the PID
                 * history - its last error predates the stop - and take the
                 * next pass fresh. */
                pid_reset();
                continue;
            }
        }
#endif

        if (!ln.on_line) {
            if (!lost_since) lost_since = millis();
            uint32_t gone = millis() - lost_since;

            /* Ride out a blind spot from a dead channel or a scuffed line
             * before doing anything dramatic. */
            if (gone < LOST_HOLD_MS) {
                follow_step(&ln);
                delay_ms_var(LOOP_DELAY_MS);
                continue;
            }

            /* Keep rolling straight, NOT blocking, so the side sensors are
             * still polled every pass: a corner's branch shows up here. */
            if (gone < DEAD_END_MS) {
                motors_set((int16_t)(creep_speed - trim),
                           (int16_t)(creep_speed + trim));
                delay_ms_var(LOOP_DELAY_MS);
                continue;
            }
            char back = back_up();

            if (replay_path) {
                if (!search_for_line(hold_position >= 0 ? 1 : -1)) return;
                lost_since = 0;
                side_clear();
                continue;
            }

            /* A branch passed under a side sensor on the way back: this was a
             * turn taken too fast, not a dead end. Take it. */
            if (back == 'L' || back == 'R') {
                if (pivot_turn(back == 'L' ? -1 : +1)) {
                    uart_puts("RECOVERED -> "); uart_putc(back); uart_puts("\r\n");
                    maze_record(back);
                    maze_print();
                    pid_reset();
                    lost_since = 0;
                    side_clear();
                    continue;
                }
            }

            /* Back on the line and nothing either side: a genuine dead end.
             * Stop, turn round IN PLACE, record it. */
            uart_puts("DEAD END\r\n");
            turn_around();
            maze_record('B');
            maze_print();
            lost_since = 0;
            side_clear();
            continue;
        }
        lost_since = 0;

        /* A branch passing under the array drags the centroid towards it, and
         * the PID would swerve into the branch before the side sensors got
         * there - cutting the corner and missing the junction. Hold the last
         * clean position while the array reads a wide patch of black. */
        if (!ln.left_branch && !ln.right_branch) hold_position = ln.position;

        follow_step(&ln);
        delay_ms_var(LOOP_DELAY_MS);
    }
}

/* ================= main =================
 * Fully autonomous: no LED, no serial, no buttons. The MOTORS do the talking -
 * each message is a count of brief shakes on the spot.
 *
 *   3 short          booting
 *   1 long           get ready
 *   1 or 2 long      orientation: 1 = A0 RIGHT, 2 = A0 LEFT
 *                    (jumper PC6 to GND and reset to flip it)
 *   3 short          START SWEEPING the array across the line
 *     ...one short each time another channel picks up the line...
 *   2 long           calibration done - stop sweeping
 *   N short          N usable channels (want 8, refuses under 3)
 *   3 short, 3 s     put it on the line; it drives when the pause ends
 *
 *   6 short          a search gave up and it has stopped
 *   5 long           finish reached
 *   1 long, repeating   refusing to drive, too few usable channels
 *
 * Keys still work if a USB-to-serial adapter is ever put on PD0/PD1; nothing
 * blocks waiting for one.
 */
/* ================= autostart =================
 * The HC-05 is not a dependency. With no radio there is no 's' to press, so
 * the line itself is the start button: on the tape it leaves immediately;
 * short of it, it creeps until it finds black and goes straight on into the
 * run from there - no stop, no countdown, the creep simply becomes the
 * follow. It only ever gives up into a blinking wait, never into driving
 * blind. */
static void wait_for_line(void) {
    line_t ln;

    /* Hands off first, and nothing moves until they are. */
    sig(3, 0);
    delay_ms_var(START_HANDS_OFF_MS);

    sensors_read(&ln);
    if (ln.on_line && !ln.all_dark) {
        uart_puts("ON THE LINE - GO\r\n");
        return;
    }

    /* Not on it. Creep forward and look. */
    if (START_HUNT_MS > 0) {
        uart_puts("Looking for the line...\r\n");
        uint32_t t0 = millis();
        while ((millis() - t0) < START_HUNT_MS) {
            motors_set((int16_t)(creep_speed - trim),
                       (int16_t)(creep_speed + trim));
            sensors_read(&ln);
            if (ln.on_line && !ln.all_dark) {
                uart_puts("LINE FOUND - GO\r\n");
                return;          /* still rolling: run() picks it up as is */
            }
            poll_keys();
        }
        motors_brake(BRAKE_MS);
    }

    /* Nothing ahead. Wait to be put on the tape rather than wander off. */
    uart_puts("No line ahead - waiting. Put me on one.\r\n");
    for (;;) {
        sensors_read(&ln);
        if (ln.on_line && !ln.all_dark) {
            delay_ms_var(START_SETTLE_MS);       /* let go of it */
            sensors_read(&ln);
            if (ln.on_line && !ln.all_dark) break;
        }
        led(1); delay_ms_var(80); led(0); delay_ms_var(320);
        poll_keys();
    }
    uart_puts("LINE FOUND - GO\r\n");
}

int main(void) {
#if SIGNAL_WITH_LED
    LED_DDR |= (1 << LED_PIN);
#endif
    clock_init();
    uart_init();
    motors_init();
    sensors_init();
    side_init();
    ultra_init();
    motors_stop();

    sig(3, 0);                                /* booting */

    uart_puts("\r\n=== LFR-316 maze solver (black line on white) ===\r\n");
    uart_puts("F_CPU="); uart_print_num(F_CPU); uart_puts("\r\n");

    delay_ms_var(700);
    sig(1, 1);                                /* get ready */

    /* Orientation, since the PC6 jumper is the only way to change it and you
     * need to know which way it came up. */
    sig(sensors_a0_on_left() ? 2 : 1, 1);
    uart_puts("  A0 on the ");
    if (sensors_a0_on_left()) uart_puts("LEFT"); else uart_puts("RIGHT");
    uart_puts("  (jumper PC6 to GND and reset to flip)\r\n");
    delay_ms_var(900);

    /* No calibration: a raw reading past LINE_THRESHOLD is the line. Nothing
     * to sweep, nothing to press, nothing that can fail to converge. */
    sensors_report();
    uint8_t usable = sensors_enabled_count();
    sig(usable, 0);                           /* how many channels are live */

    if (usable < 3) {
        uart_puts("\r\nToo few usable channels - not driving.\r\n");
        for (;;) { sig(1, 1); delay_ms_var(1500); }
    }

#if ULTRA_FITTED
    /* Say up front whether the ranger answers. A silent module reads as "the
     * way is always clear", which looks exactly like no obstacle handling at
     * all - so it is worth one line at boot rather than a mystery mid-run. */
    uart_puts("HC-SR04: ");
    {
        /* Two pings: the first can be thrown away by a module still holding a
         * previous pulse, and at boot there is time to be sure. */
        uint16_t mm = ultra_ping_mm();
        if (!mm) { delay_ms_var(ULTRA_GAP_MS); mm = ultra_ping_mm(); }

        if (mm) {
            uart_print_num(mm);
            uart_puts(" mm ahead, stopping at ");
            uart_print_num(stop_mm);
            uart_puts(" mm\r\n");
            /* 2 short = answering and the way is clear; 3 short = answering,
             * but something is ALREADY inside the stopping distance, which at
             * boot is usually the module aimed at the floor. */
#if ULTRA_SIGNAL
            sig((mm <= (uint16_t)stop_mm) ? 3 : 2, 0);
#endif
        } else {
            uart_puts("no echo - check TRIG on PC3 (25), ECHO on PD3 (17)"
                      " and +5V. Driving without it.\r\n");
#if ULTRA_SIGNAL
            sig(4, 0);                  /* 4 short = no ranger */
#endif
        }
    }
#endif

    /* The gyro zero must be measured while the robot is STILL, so this
     * happens before the start delay and before anything drives. */
    if (imu_init()) {
        uart_puts("IMU: hold the robot still...\r\n");
        imu_zero();
    } else {
        uart_puts("IMU: none found - manoeuvres fall back to timed turns\r\n");
    }

    print_settings();
    uart_puts("\r\nPlace the robot on or just behind the line.\r\n");
    delay_ms_var(700);
    wait_for_line();

    run(0);                                   /* explore */
    motors_stop();

    sig(5, 1);                                /* finish reached */

    uart_puts("Optimised path follows in 5 s ('r' to start it now).\r\n");
    uint8_t start_now = 0;
    for (uint8_t i = 0; i < 50 && !start_now; i++) {
        uint8_t k;
        while ((k = uart_getc_nonblock())) {
            if (k == 'r' || k == 'R') { start_now = 1; break; }
            if (!feed_parser(k)) handle_key(k);
        }
        delay_ms_var(100);
    }

    running = 1;
    run(1);                                   /* replay */
    motors_stop();

    for (;;) {                                /* done */
        sig(2, 1);
        delay_ms_var(3000);
        poll_keys();
    }
    return 0;
}
