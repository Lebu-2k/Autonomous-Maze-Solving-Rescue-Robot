/*
 * config.h - pin map, clock-derived timing and tuning constants.
 * Hardware per "Wiring Plan.md" (ATmega32A, DIP-40).
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <avr/io.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile. Do not define it in a source file."
#endif

/* ==========================================================
 * Sensor array - TCRT5000 x8 on PA0..PA7 (ADC0..ADC7)
 * ========================================================== */
#define NUM_SENSORS 8

/* Which side is channel A0 on? 1 = A0 on the LEFT. Confirmed on the robot:
 * A7 is the leftmost sensor, confirmed from above with the front pointing
 * away. A wrong value makes the robot steer
 * AWAY from the line and run off it - position comes from each sensor's real
 * offset from the chassis centre, so a reversed mapping puts every one on the
 * wrong side and inverts the sign of the error.
 *
 * With no serial there is no 'm' key, so there is a hardware override instead:
 * jumper MIRROR_PIN (PC6, pin 28) to GND and the array is mirrored at reset.
 * The startup blink tells you which way it came up - see main.c. That saves a
 * reflash when the guess is wrong. */
#define A0_ON_LEFT_INIT 0
#define MIRROR_DDR   DDRC
#define MIRROR_PORT  PORTC
#define MIRROR_PINR  PINC
#define MIRROR_PIN   PC6

/* This array reads LOW over white and HIGH over black - confirmed on the
 * hardware. Knowing the polarity up front means calibration is a single sweep
 * with no white-reference phase and no keypress to end it: the minimum each
 * channel sees is white and the maximum is black.
 *
 * Set to 0 only if a board wired the other way is ever fitted. */
#define BLACK_READS_HIGH 1

/* Calibration ends when enough channels have seen real contrast, rather than
 * after a fixed time - so you sweep until it tells you to stop instead of
 * counting seconds in your head. The timeout is a backstop. */
#define CALIBRATE_MAX_MS  25000

/* ==========================================================
 * Signalling - how the robot talks back with no LED and no serial
 * ==========================================================
 * The only output devices on this robot are the two motors, so counted
 * WHEEL TWITCHES carry the messages: a brief left-forward/right-back nudge
 * followed by its opposite, which shakes in place instead of creeping away.
 * Visible and audible, and needs no parts.
 *
 * Set SIGNAL_WITH_LED to 1 as well if an LED ever goes on PC7. */
#define SIGNAL_WITH_MOTORS 1
#define SIGNAL_WITH_LED    0

#define SIGNAL_SPEED  100     /* must clear MIN_PWM or nothing moves */
#define SIG_SHORT_MS   70
#define SIG_LONG_MS   180
#define SIG_GAP_MS    220

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

/* Normalised sensor scale: 1000 = squarely over the black line, 0 = white. */
/* Raw ADC threshold: above this a channel is over the black line, below it is
 * white. NO CALIBRATION - power up, put the robot on the tape, and it goes.
 * Readings run ~30 over white paint and ~750-900 over the tape.
 *
 * Any channel whose WHITE reading exceeds this claims to be on the line
 * permanently and drags the centroid to its end - which is exactly what A0
 * does, hence DISABLED_CHANNELS below. If the robot develops a steady pull to
 * one side, run sensor_test and look for another channel that has crept over. */
#define LINE_THRESHOLD 100

/* Channels to ignore, by ADC number: bit 0 = A0, bit 7 = A7.
 * Position is computed from each live sensor's real millimetre offset, so
 * masking one costs reach on that side but leaves the centroid correct. */
#define DISABLED_CHANNELS ((1u << 0))

/* Where each sensor sits, in TENTHS OF A MILLIMETRE from the CHASSIS centre
 * line, left negative. The array is not symmetric about the chassis: A4 is
 * 10 mm left of centre and A3 is 8 mm right, so the middle gap is 18 mm while
 * the rest are 15 mm. Index 0 is the LEFTMOST sensor. Measure yours. */
extern const int16_t SENSOR_MM10[NUM_SENSORS];
#define POS_CENTER 0                 /* the target is the chassis centre */
#define POS_EDGE   550               /* roughly the outermost sensor     */

/* ==========================================================
 * Motors - L298N
 *   Left  : IN1=PB0 IN2=PB1  ENA=PB3 (OC0)
 *   Right : IN3=PB2 IN4=PD4  ENB=PD5 (OC1A)
 * ========================================================== */
#define M_LEFT_IN1  PB0
#define M_LEFT_IN2  PB1
#define M_RIGHT_IN3 PB2
#define M_RIGHT_IN4 PD4

/* Measured on the robot. DEADBAND_* are the free-spinning figures from
 * deadband_test; MIN_PWM is the higher duty a LOADED wheel actually needs.
 *
 * MIN_PWM is a reference value, NOT a floor applied to every output. Clamping
 * each wheel up to 72 would pin the inner wheel there across most of the
 * correction range and leave almost no steering resolution - see the comment
 * in motors.c. It is used instead to set the speeds below, which all have to
 * clear it to move at all. */
#define MIN_PWM 72
#define DEADBAND_LEFT    48
#define DEADBAND_RIGHT   48

/* ==========================================================
 * Speeds and PID
 * Deliberately slow. Raise BASE_SPEED only once tracking is clean, and raise
 * MAX_CORRECTION with it (keep them equal).
 * ========================================================== */
/* All of these must clear MIN_PWM (72) or the wheel simply will not turn.
 * BASE_SPEED also needs headroom above it so the PID has somewhere to steer. */
/* Raised from 90/60/85/80. The L298N drops 2-3 V, so of an 8 V pack the
 * motors see ~5.5 V at FULL duty, and less once the pack sags under load.
 * At 85-90 (a third duty) that left ~2 V: enough to make the motors hum,
 * not enough to move a loaded chassis or to skid it round in a pivot.
 * Lower them only if the robot is now too fast to track. */
#define BASE_SPEED_INIT 115     /* tune live with + and -           */
#define MAX_CORRECTION  70      /* inner wheel drops to 45, outer 185 */
#define TURN_SPEED_INIT 140     /* pivot speed for junction turns - a
                                   pivot drags the caster sideways and
                                   runs one wheel in reverse, so it needs
                                   far more than driving straight     */
#define CREEP_SPEED     105     /* nudging across a junction        */

/* START-UP KICK. A wheel starting from rest (or reversing) needs much more
 * torque to break loose than to keep turning. Every junction stops the robot,
 * so each restart used to stall at cruise duty. Now any wheel starting from
 * stopped, or changing direction, gets KICK_PWM for KICK_MS first, then drops
 * to the commanded speed. KICK_MS 0 turns it off. */
#define KICK_PWM 255
#define KICK_MS   35

/* A wheel is also kicked when its duty climbs back up through MIN_PWM, which
 * is the inner wheel coming out of a curve: stopped on the floor but never
 * commanded 0, so it was never treated as a restart and sat there humming on
 * the straight. Steering crosses MIN_PWM often, so a cooldown keeps it to one
 * kick at a time - raise it if the robot feels jerky, lower it if a wheel
 * still needs a shove. */
#define KICK_COOLDOWN_MS 200

/* REVERSE COMPENSATION. A wheel needs more duty backwards than forwards, so
 * motors_set(+n, -n) only turned the forward wheel and the robot swung
 * through an arc instead of rotating on the spot. This is added to the
 * magnitude of ANY wheel driven backwards.
 *
 * TUNE: send the robot into a dead end and watch the 180.
 *   still arcs forward, one wheel barely moving -> raise it (5 at a time)
 *   the reversing wheel clearly outruns the forward one -> lower it
 * Set it to 0 to go back to no compensation. */
#define REV_BOOST 30

/* ---- stopping properly ----
 * The reference firmware does `SpeedLogic(0,0); delay(500);` before EVERY
 * decision - junction, dead end, turn. That pause is most of why it works:
 * the robot is actually stationary when it turns. Ours coasted straight into
 * each manoeuvre, so a dead-end 180 started while still rolling forward (the
 * "turning but going forward" in the video) and junctions were overshot. */
#define BRAKE_MS   60      /* active short-brake, kills the momentum */
#define SETTLE_MS 250      /* then sit still before doing anything  */

/* ---- slowing BEFORE a junction ----
 * The array is 25 mm ahead of the side sensors, so it sees a junction first,
 * as a wide patch of black. Drop to creep speed for a while when it does, so
 * the side sensors reach the branch slowly enough to stop on it. */
/* APPROACH_COUNT was 4, which a CURVE also trips: the array crosses the tape
 * diagonally there and 4 of 7 channels go black at about 45 degrees. The
 * robot then dropped to creep speed on the straight after every curve - the
 * stall coming out of curves. A junction bar covers 6 or more. */
#define APPROACH_COUNT 6     /* this many array channels black at once */
#define APPROACH_MS  350

/* ---- losing the line ----
 * Reverse until the array is back on the line, polling the side sensors the
 * whole way: an overshot corner's branch passes under them on the way back.
 * Branch seen -> it was a turn. Nothing seen -> a genuine dead end. */

/* Constant left/right bias on top of the PID, in PWM counts. Cancels a steady
 * pull such as a dragging caster. Positive sends more to the RIGHT wheel,
 * steering the car LEFT; so on a leftward drift, press ','. */
#define TRIM_INIT 0
#define TRIM_MAX  40
#define TRIM_STEP 2

/* error is in tenths of a millimetre, about +-550 across the array.
 * KP and KD are tunable at runtime. */
#define KP_INIT 150
#define KD_INIT 600
#define KP_DEN  1000
#define KD_DEN  1000
#define KI_NUM  1
#define KI_DEN  400
#define INTEGRAL_MAX 3000

#define LOOP_DELAY_MS 3         /* plus the ADC sweep => ~200-250 Hz */

/* Line further out than this cannot be corrected by PID - pivot instead. */
#define SHARP_ERROR 400         /* 40 mm off centre */

/* ==========================================================
 * Junction geometry - TUNE THESE ON THE ROBOT
 * ========================================================== */
/* Time to drive from "array is over the junction" to "wheel axis is over the
 * junction", so a pivot turns about the junction rather than short of it.
 * Measure: mark the floor, drive at CREEP_SPEED, time it. */
#define CREEP_ACROSS_MS 260
/* A pivot first has to leave the current line before it can look for the new
 * one, or it stops again immediately. */
#define TURN_ESCAPE_MS  180
/* A pivot that cannot find the line must STOP, not keep spinning. Each leg of
 * the search runs this long before reversing and widening. */
#define TURN_LEG_MS     700

/* Blind part of an about-turn at a dead end, before the robot starts looking
 * for the line again. Roughly the time to spin 150 degrees at TURN_SPEED_INIT.
 * Heavier robot, flatter battery or a damaged bridge all make this longer, so
 * it is tunable live (keys 1 and 2, or U<n> from the tuner). */
#define UTURN_MS_INIT   700
#define TURN_MAX_LEGS   4
/* Line gone for this long before the search starts - rides out the blind spot
 * left by a dead channel, and the gap in a dashed or scuffed line. */
#define LOST_HOLD_MS    150
/* All eight sensors black for this long means the finish pad, not a cross. */
#define FINISH_HOLD_MS  180

/* ==========================================================
 * Side-looking IR modules - real junction detection
 * ==========================================================
 * Two MH-Sensor-Series "Flying-Fish" boards, one each side, looking DOWN at
 * where a branch would be. See side.h for the mounting geometry - the fore/aft
 * position is the part that decides whether this works.
 *
 *   module VCC -> +5V,  GND -> GND,  OUT -> the pins below
 *
 * PB4 and PD2 are free and are NOT JTAG pins, so this wiring survives whatever
 * the JTAGEN fuse is set to. (PC2-PC5 are also free now that JTAG is off, but
 * tying the sensors to a fuse setting invites a bad afternoon.) */
#define SIDE_L_DDR   DDRB
#define SIDE_L_PORT  PORTB
#define SIDE_L_PINR  PINB
#define SIDE_L_BIT   PB4        /* DIP pin 5  */

#define SIDE_R_DDR   DDRD
#define SIDE_R_PORT  PORTD
#define SIDE_R_PINR  PIND
#define SIDE_R_BIT   PD2        /* DIP pin 16 */

/* 1 if OUT goes HIGH over black. These modules pull OUT low on a strong
 * reflection, which is white paint, so black reads high - the same sense as
 * the TCRT array. Check with the 'i' readout before driving. */
#define SIDE_ACTIVE_HIGH 1

/* Time to drive from "side sensor sees the branch" to "wheel axis is over the
 * junction", at creep_speed. ALWAYS applied before a junction decision.
 *
 * The side sensors sit 50 mm ahead of the wheel contact points. The pivot
 * turns about those contact points, so turning the moment a branch is seen
 * turns 50 mm SHORT of the junction. The escape phase of pivot_turn
 * (TURN_ESCAPE_MS, blind) then swings the array straight past the one angle
 * at which it would cross the new branch, and the turn comes out wrong.
 * Creeping those 50 mm first puts the turning centre on the junction.
 *
 * The creep also keeps watching both side sensors, so the second arm of a
 * T or a cross is caught even when it reaches its sensor a few ms later.
 *
 * TUNE: mark the floor, drive at creep_speed for this long, measure. It
 * should travel 50 mm.
 *   turn comes out short / beside the new line  -> raise it
 *   robot runs past the junction before turning -> lower it */
#define SIDE_CREEP_MS 160

/* A branch must persist this long to count. The robot crosses a 20 mm branch
 * in roughly 60 ms at base speed, so this has to stay well under that. */
#define SIDE_CONFIRM_MS 12

/* 0 falls back to inferring branches from the forward array, for a robot
 * without the modules fitted. */
#define SIDE_SENSORS_FITTED 1

/* ==========================================================
 * MPU-6050 - heading, on the TWI bus
 * ==========================================================
 * WIRING (ATmega32 DIP-40). PC0 and PC1 are the only TWI pins, and they are
 * clear of the JTAG block that holds PC2-PC5 while JTAGEN is fused on.
 *
 *   MPU-6050 (GY-521)      ATmega32
 *     VCC  ---------------- +5V    (the module has its own 3.3 V regulator)
 *     GND  ---------------- GND
 *     SCL  ---------------- PC0  pin 22
 *     SDA  ---------------- PC1  pin 23
 *     AD0  ---------------- GND   (sets the address to 0x68)
 *     INT, XCL, XDA          not connected
 *
 * No level shifting and no external pull-ups: the module pulls SDA and SCL up
 * to 3.3 V itself, the AVR reads 3.3 V as a high, and TWI only ever pulls the
 * lines DOWN, so nothing puts 5 V on a 3.3 V pin.
 *
 * Everything degrades safely if the part is absent or miswired - imu_init()
 * returns 0 and every manoeuvre falls back to the timed version it used
 * before. The robot does not need this chip to run. */
#define MPU_ADDR 0x68

/* ---- which pins, and which I2C ----
 *
 * 0 = the hardware TWI, which is WIRED to PC0 and PC1 and cannot be moved.
 *     Losing either of those pins means losing hardware I2C entirely.
 *
 * 1 = software I2C, bit-banged on any two pins. Slower - about 10 kHz against
 *     the TWI's 28 kHz, so a gyro read costs roughly 6 ms instead of 2 - but
 *     the IMU is only read during manoeuvres, never inside the line-following
 *     loop, so that cost does not show up anywhere that matters.
 *
 * Use this if PC1 is unusable. Note that PC2-PC5 are NOT available as an
 * alternative while JTAGEN is programmed (hfuse 0x99 has it on), which rules
 * out pins 24 to 27. PORTD is where the free pins are: PD0/PD1 go to the
 * HC-05 and PD4/PD5 to the right motor, leaving PD2, PD3, PD6 and PD7. */
#define IMU_USE_SOFT_I2C 1

/* Only used when IMU_USE_SOFT_I2C is 1. The two lines are declared separately
 * so they can sit on different ports - there is no reason a bit-banged bus
 * should need a matching pair, and insisting on one throws away half the
 * usable pins.
 *
 * The default keeps SCL on PC0 (pin 22), where the hardware TWI had it and
 * where a working wire already is, and moves SDA to PD6 (pin 20). Only the
 * SDA wire moves.
 *
 * Choosing replacements: PORTA is the sensor array and PORTB the motors and
 * the ISP header. PORTC has PC1 next door, PC2-PC5 held by JTAG while JTAGEN
 * is programmed, PC6 the mirror jumper and PC7 the LED. On PORTD, PD0/PD1 are
 * the HC-05 and PD4/PD5 the right motor, which leaves PD2 (pin 16), PD3
 * (pin 17), PD6 (pin 20) and PD7 (pin 21). Check any candidate with pin_test
 * before wiring to it. */
#define SI2C_SCL_DDR   DDRC
#define SI2C_SCL_PORT  PORTC
#define SI2C_SCL_PIN   PINC
#define SI2C_SCL_BIT   PC0         /* DIP pin 22 */

#define SI2C_SDA_DDR   DDRD
#define SI2C_SDA_PORT  PORTD
#define SI2C_SDA_PIN   PIND
#define SI2C_SDA_BIT   PD6         /* DIP pin 20 */

#define SI2C_DELAY_US 50           /* about 10 kHz */

/* Gyro full scale. A pivot at TURN_SPEED spins this chassis at roughly
 * 340 deg/s, which SATURATES the default +-250 range and would silently read
 * low for the whole fast part of every turn. +-500 clears it. Raise to
 * FS_SEL 2 (+-1000) if a turn ever reads short at high turn_speed.
 *   FS_SEL 0: +-250,  131 LSB/dps     FS_SEL 1: +-500,  65.5 LSB/dps
 *   FS_SEL 2: +-1000, 32.8 LSB/dps    FS_SEL 3: +-2000, 16.4 LSB/dps */
#define IMU_FS_BITS         (1 << 3)    /* FS_SEL = 1, +-500 dps */
#define IMU_LSB_PER_DPS_X10 655         /* 65.5, times ten */

/* Which way round the chip is mounted. +1 or -1 so that a RIGHT turn
 * (clockwise from above) reads POSITIVE, matching motors_set(+turn, -turn).
 * Press 'g', turn the robot right by hand, and check the number rises. */
#define IMU_YAW_SIGN (-1)

/* ---- traction: getting unstuck without driving off the track ----
 *
 * A patch of high-grip track stalls the wheels at a duty that was fine
 * everywhere else. The fix is a temporary KICK - raise the duty until it moves
 * again, then decay straight back down, because carrying that speed into the
 * next corner is how the robot leaves the line.
 *
 * WHAT DETECTS A STALL. During a turn, the gyro: commanded to pivot and
 * reading no rotation is unambiguous, and it is the reliable half of this.
 * Driving straight is harder, and an accelerometer CANNOT simply answer "am I
 * moving" - it measures acceleration, which is zero at a steady speed and zero
 * when stopped. What it can see is VIBRATION: a robot rolling over a surface
 * shakes, and a stalled one goes quiet. That is what imu_activity() measures,
 * and it is a good enough signal for this, but it is a proxy - expect to tune
 * STALL_QUIET on the actual track rather than trusting the default. */
#define STALL_QUIET        12   /* activity below this looks like "not moving" */
#define STALL_CONFIRM_MS  250   /* ...for this long before it counts          */
#define TURN_STALL_DPS     15   /* pivot rate below this while commanded      */
#define BOOST_STEP         25   /* how hard each kick is                      */
#define BOOST_MAX          70
#define BOOST_DECAY_MS    400   /* time to bleed a full kick back to nothing  */

/* How often the follow loop reads the accelerometer. Every pass would cost
 * 6 ms on the software bus and halve the control rate for no benefit - a
 * stall lasts far longer than this. */
#define MOTION_POLL_EVERY  20   /* control cycles */

/* ---- manoeuvres that use the heading ---- */
/* Hold a straight line while reversing out of trouble. */
#define BACKUP_SPEED      120   /* REV_BOOST is added on top of this */
#define BACKUP_MAX_MS     3000

/* ================= AUTOSTART =================
 * No radio, no buttons: the robot decides for itself when to go.
 *
 * Put it down and it waits HANDS_OFF for your hand to clear. If the array is
 * already over black it leaves at once. If it is not, it creeps forward for
 * up to HUNT looking for the tape, and the moment it finds black it goes
 * straight into the run - it does not stop first, the creep just turns into
 * the follow. Find nothing in HUNT and it stops and blinks until you set it
 * down on a line, then leaves SETTLE later so you can take your hand away.
 *
 * YOUR SETTINGS:
 *   START_HANDS_OFF_MS - pause after boot before a wheel turns.
 *   START_HUNT_MS      - how far forward to look. At creep speed this is
 *                        roughly 100 mm per second, so 2000 is about 200 mm.
 *                        Set it to 0 to never creep: it then only ever starts
 *                        from a line already under the array.
 *   START_SETTLE_MS    - grace period after you place it on the tape. */
#define START_HANDS_OFF_MS 1500
#define START_HUNT_MS      2000
#define START_SETTLE_MS     800
#define BACKUP_YAW_KP        4  /* PWM counts per degree of heading error */
#define BACKUP_YAW_MAX      40

/* Turning by angle. The last stretch is taken slowly, or the robot carries
 * past the target and the next manoeuvre starts from the wrong place. */
#define TURN_SLOW_WITHIN    20  /* degrees from target where it eases off   */
/* MUST clear MIN_PWM (72) or the wheel stops dead instead of easing off, and
 * the turn crawls the last stretch on nothing until it times out. It was 55,
 * below the stall point, which is why every turn took so long and why the
 * short ones never finished at all. */
#define TURN_SLOW_SPEED    110
#define TURN_TOLERANCE       4  /* degrees: close enough, stop              */
#define TURN_BY_TIMEOUT_MS 4000

/* Scanning a junction: rotate a step, stop, look, repeat. Stopping to look
 * matters - the array sweeps past a line in a few milliseconds at pivot speed,
 * and a scan that never stops walks straight over the path it is hunting. */
/* The scan sweeps CONTINUOUSLY and watches the sensors as it goes, rather
 * than stepping, stopping and looking. I had it stepping on the theory that a
 * moving array would skim over a line, and the arithmetic says otherwise: the
 * array sits 51 mm ahead of the axis, so even a 340 deg/s pivot moves it about
 * 300 mm/s, and a sensor sweep every 7 ms covers ~2 mm of that. The tape is
 * 20 mm wide, so a line gets about ten looks on the way past. Stepping bought
 * nothing and cost a separate accelerate-decelerate cycle per step - nine of
 * them per side, which is where the junction time went. */
#define SCAN_SPEED          80  /* clears MIN_PWM; slower than a full pivot */
#define SCAN_LEFT_LIMIT    110  /* degrees to sweep left before giving up   */
#define SCAN_RIGHT_LIMIT   110  /* then right, from straight ahead          */
#define SCAN_TIMEOUT_MS   4000

/* ==========================================================
 * HC-SR04 ultrasonic ranger - is the corridor blocked?
 * ==========================================================
 * See ultra.h for the wiring and the mounting, which is the part that decides
 * whether this works. Pin choice in one line: PD3 is free and is NOT a JTAG
 * pin, so the timing-critical ECHO input does not depend on a fuse; PC3 is free
 * only because hfuse 0xD9 turned JTAG off, and TRIG can afford that.
 *
 * DEAD PINS ON THIS BOARD: PC1 (23), PD7 (21) and - measured, not assumed -
 * PC2 (24), which is why TRIG is on PC3 (25) rather than the PC2 this was first
 * written for. PC2 was checked and does not reach its breadboard column, the
 * same fault as the other two. That makes three, so check a pin with pin_test
 * on the main branch BEFORE wiring to it, not after. PC4 (26) and PC5 (27) are
 * the next candidates, and PC7 (29) is free because the LED was never fitted.
 *
 * Set ULTRA_FITTED to 0 and the module, the polling and the obstacle handler
 * all compile out - the robot is exactly what it was before. */
#define ULTRA_FITTED 1

/* Report the ranger by twitching the motors as well as over the radio. OFF.
 *
 * SIGNAL_WITH_MOTORS above makes the robot talk by twitching, because for a
 * long time there was no radio. Every twitch runs both motors, and on a pack
 * shared with the logic that can trip the 4.0 V brown-out and RESET THE CHIP -
 * which is exactly what a boot that prints its banner over and over is doing.
 * These would have added 2-4 more twitches to that sequence, saying nothing the
 * serial log does not now that the ESP32 link works.
 *
 * If the boot ever loops on the banner again, SIGNAL_WITH_MOTORS 0 is the first
 * thing to try: sig() then costs the same TIME (twitch() becomes a plain delay)
 * so every boot pause is unchanged, the robot simply stops shaking itself into
 * a brown-out. Turn this on only together with it, and only if the radio comes
 * off again. */
#define ULTRA_SIGNAL 0

#define ULTRA_TRIG_DDR   DDRC
#define ULTRA_TRIG_PORT  PORTC
#define ULTRA_TRIG_BIT   PC3        /* DIP pin 25 - PC2/24 is dead, see above */

#define ULTRA_ECHO_DDR   DDRD
#define ULTRA_ECHO_PORT  PORTD
#define ULTRA_ECHO_PINR  PIND
#define ULTRA_ECHO_BIT   PD3        /* DIP pin 17 */

/* Range at or inside which something counts as an obstacle, in MILLIMETRES.
 * 60 mm is close: the sensor sits at the front of the chassis, so this is
 * 60 mm from the bumper, not from the wheel axis.
 *
 * TUNE (live, with O<n>):
 *   it nudges the obstacle before stopping -> raise it. At base speed the
 *   robot covers roughly 25 mm between pings (see ULTRA_POLL_EVERY), so the
 *   true stopping distance is this minus that.
 *   it stops for walls it is driving PAST -> lower it, or aim the module more
 *   carefully: the cone is about 15 degrees either side. */
#define ULTRA_STOP_MM 60

/* How long to give the obstacle to move before treating it as a wall. The
 * robot is stopped and braked for all of it. Live with W<n>. */
#define ULTRA_WAIT_MS 3000

/* ULTRA_STOP_MM must be inside the range the sensor is asked to report at all,
 * or a close obstacle is measured and then thrown away as out of range. */
#define ULTRA_RANGE_MAX_MM 600

/* Readings BELOW this are discarded as noise rather than believed.
 *
 * The HC-SR04 cannot measure closer than about 20 mm - inside that the echo
 * comes back while the transmitter is still ringing. So a reported 2 mm is not
 * a very close obstacle, it is a glitch on the ECHO line, and the log showed
 * exactly that: "#U 2" followed by OBSTACLE and a dead end. An impossible
 * reading must not be allowed to stop the robot. */
#define ULTRA_MIN_MM 20

/* How often the control loop pings, in cycles. A ping that finds something
 * close returns in under a millisecond, but one that finds NOTHING costs the
 * full timeout, so pinging every pass would halve the control rate for no
 * benefit. The module also needs ~60 ms between bursts, which puts a floor
 * under this: at LOOP_DELAY_MS + the ADC sweep, 20 cycles is about 90 ms. */
#define ULTRA_POLL_EVERY 20

/* A single close reading stops the robot but does not commit it - these many
 * pings, this far apart, must ALL come back close before the wait starts, and
 * again before the dead-end manoeuvre. One stray echo off a wall met at an
 * angle is not an obstacle. */
#define ULTRA_CONFIRM_READS 2
#define ULTRA_GAP_MS       70

/* Report the range over the radio once it is inside this, in mm, so the
 * approach is visible instead of only the stop. 0 silences the stream, and so
 * does DEBUG_STREAM 0.
 *
 * Quiet above it on purpose: one line per poll costs 8 ms of BLOCKING transmit
 * at 9600 baud, which is twice LOOP_DELAY_MS, and an empty corridor has nothing
 * to say. Inside the window that cost buys the one number you cannot otherwise
 * get - whether the ranger saw the obstacle at all, and at what range, as
 * opposed to never having seen it. Printed as "#U <mm>", NOT as a field on #S:
 * that line has ten fields the dashboard depends on. */
#define ULTRA_REPORT_MM 250

/* How many close readings in a row may fail to confirm before the ranger is
 * ignored for the rest of the run. Each one costs a brake, so a module aimed
 * at the floor - or one sharing no ground with the AVR - would otherwise brake
 * the robot every ULTRA_POLL_EVERY cycles and it would never get anywhere.
 * Dropping the sensor and finishing the maze without it beats stuttering on
 * the spot. Reported as four LONG twitches, and over the radio. */
#define ULTRA_MAX_FALSE_ALARMS 4

/* ---- clock-derived, do not hand-edit ----
 * The echo is timed off Timer2's counter, because Timer0 and Timer1 are the
 * motor PWM and there is no third timer free. clock_init() in util.c picks the
 * prescaler; THIS MUST MATCH IT. Both branches happen to land on 8 us a tick. */
#if F_CPU >= 8000000UL
#  define ULTRA_T2_PRESCALE 64UL
#else
#  define ULTRA_T2_PRESCALE  8UL
#endif
/* Nanoseconds per tick. Written as (prescale * 1e6) / (F_CPU / 1e3) and NOT as
 * (prescale * 1e9) / F_CPU, which is the obvious form and is WRONG on this
 * part: unsigned long is 32 bits here, 64 * 1000000000 is 6.4e10, and it wraps
 * to 3870457856. That divided by 8000000 gave 483 instead of 8000, so every
 * range read 16.56x too small - 400 mm reported as 24 - and, because the
 * timeouts derive from the same constant, the "3.5 ms" echo bound was really
 * 58 ms. Two bugs from one overflow, and neither one warned.
 *
 * This form keeps the largest intermediate at 64e6, which fits, and stays exact
 * for any F_CPU that is a whole number of kHz. The static assertions in ultra.c
 * check the result rather than trusting this comment. */
#define ULTRA_TICK_NS ((ULTRA_T2_PRESCALE * 1000000UL) / (F_CPU / 1000UL))

/* Sound covers 2 mm of round trip per 5.8 us, so one millimetre of RANGE is
 * 5800 ns of echo. Both conversions are integer and both are exact enough at
 * these distances - a tick is 1.4 mm. */
#define ULTRA_MM_FROM_TICKS(t)  ((uint16_t)(((uint32_t)(t) * ULTRA_TICK_NS) / 5800UL))
#define ULTRA_TICKS_FROM_MM(mm) ((uint16_t)(((uint32_t)(mm) * 5800UL) / ULTRA_TICK_NS))

#define ULTRA_ECHO_MAX_TICKS  ULTRA_TICKS_FROM_MM(ULTRA_RANGE_MAX_MM)
/* The module raises ECHO within about 460 us of the trigger. Past this there
 * is nothing on the pin - unplugged, wrong pin, or a dead module. */
#define ULTRA_RISE_MAX_TICKS  ((uint16_t)(1500UL * 1000UL / ULTRA_TICK_NS))

/* ==========================================================
 * Telemetry - UART on PD0/PD1 to the HC-05
 * ========================================================== */
#define BAUD 9600UL
/* U2X (double speed) mode: UBRR = F_CPU/(8*baud) - 1 */
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

/* Telemetry is blocking. Set to 0 for timed runs. */
#define DEBUG_STREAM 1
#define DEBUG_EVERY  200        /* one line per N control cycles */

/* ==========================================================
 * Clock-derived peripheral prescalers
 * Everything below adapts to F_CPU so the firmware is correct whether the
 * fuses select the internal 1 MHz RC or the 16 MHz crystal.
 * ========================================================== */

/* ADC clock wants to land in 50-200 kHz for full 10-bit accuracy. */
#if   F_CPU >= 12000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0))  /* /128 */
#elif F_CPU >= 6000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS1))                 /* /64  */
#elif F_CPU >= 3000000UL
#  define ADC_PRESCALER_BITS ((1 << ADPS2) | (1 << ADPS0))                 /* /32  */
#elif F_CPU >= 1500000UL
#  define ADC_PRESCALER_BITS  (1 << ADPS2)                                 /* /16  */
#else
#  define ADC_PRESCALER_BITS ((1 << ADPS1) | (1 << ADPS0))                 /* /8   */
#endif

/* Motor PWM: aim for a few hundred Hz to ~1 kHz. Too low and the motors cog;
 * too high and the L298N's switching losses climb. */
#if F_CPU >= 8000000UL
#  define PWM_CS_BITS_T0 ((1 << CS01) | (1 << CS00))   /* /64 -> 977 Hz @ 16 MHz */
#  define PWM_CS_BITS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_BITS_T0  (1 << CS01)                  /* /8  -> 488 Hz @ 1 MHz  */
#  define PWM_CS_BITS_T1  (1 << CS11)
#endif

#endif /* CONFIG_H */
