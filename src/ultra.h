#ifndef ULTRA_H
#define ULTRA_H
#include <stdint.h>

/* HC-SR04 ultrasonic ranger, looking FORWARD along the corridor.
 *
 * WHY IT IS HERE. The line tells the robot where the floor goes; it says
 * nothing about whether the corridor is walled off. Until now a blocked
 * corridor was only discovered by the line running out (or not at all, if the
 * tape carries on under an object), and the only sensor pointed forward was
 * the array, 75 mm ahead of the axis and aimed at the floor. This answers the
 * question directly instead: "is there something solid in front of me."
 *
 * WIRING (ATmega32A, DIP-40). The module is a 5 V part and the AVR runs at
 * 5 V, so ECHO needs no divider in this direction.
 *
 *   HC-SR04 VCC  ---- +5 V  (see the note on current below)
 *   HC-SR04 GND  ---- GND
 *   HC-SR04 TRIG ---- PC3, DIP pin 25
 *   HC-SR04 ECHO ---- PD3, DIP pin 17
 *
 * WHY THOSE TWO PINS. PD3 is free and, unlike PC2-PC5, it is not a JTAG pin,
 * so the timing-critical input survives whatever JTAGEN is set to. PC3 is only
 * free because hfuse 0xD9 disabled JTAG - if JTAG is ever turned back on, TRIG
 * stops working and the robot reports "no echo". PC4 (26), PC5 (27) and PC7
 * (29) are the fallbacks; the status LED PC7 would use was never fitted.
 *
 * TRIG was on PC2 (24) first. PC2 turned out to be DEAD - it does not reach its
 * breadboard column, the same fault as PC1 (23) and PD7 (21), which makes three
 * on this chip. None of them must be used, and a new pin is worth checking with
 * pin_test on the main branch before soldering to it.
 *
 * MOUNTING. Level, at the front of the chassis, aimed straight ahead and clear
 * of the wheels. The cone is roughly 15 degrees either side, so anything
 * pointed at the floor picks the floor up as an obstacle - tilt it up very
 * slightly rather than down.
 *
 * POWER. The module draws about 15 mA and pulses its transmitter, so it can
 * feed off the 5 V rail, but put 100 nF at its own pins: the 40 kHz burst on a
 * rail already shared with the array is the kind of noise that makes a channel
 * read over LINE_THRESHOLD for a moment.
 *
 * DEGRADES SAFELY. A module that is absent, unplugged or miswired never pulls
 * ECHO down, so ultra_ping_mm() sees the pin already high, returns 0, and 0 is
 * not "close" - the robot behaves exactly as it did before the sensor was
 * fitted. Setting ULTRA_FITTED to 0 compiles the whole thing out.
 *
 * NO UART NEEDED, by any of this. The telemetry here is a convenience: the AVR
 * transmits into an unplugged pin perfectly happily (its own UDRE clears with
 * nothing on the far end), and uart_init() pulls RXD up so a missing radio
 * cannot inject a keypress. What the ranger reports with no radio attached is
 * counted MOTOR TWITCHES, like everything else on this robot - see the signal
 * table above main(). */

void     ultra_init(void);

/* One ping. Returns the range in MILLIMETRES, or 0 for "no reading": nothing
 * within ULTRA_RANGE_MAX_MM, or no module answering at all. BLOCKING - up to
 * ULTRA_RISE_MAX_TICKS + ULTRA_ECHO_MAX_TICKS of Timer2 ticks, which is why
 * the control loop pings every ULTRA_POLL_EVERY cycles rather than every pass.
 *
 * The module also needs roughly 60 ms between pings for the previous burst to
 * die away; ping it faster and it answers with the tail of the last one. */
uint16_t ultra_ping_mm(void);

/* ULTRA_CONFIRM_READS pings, ULTRA_GAP_MS apart, all of which must come back
 * at or inside within_mm. One stray echo off a wall met at an angle is not an
 * obstacle, and stopping the robot for one is worse than missing it. */
uint8_t  ultra_blocked(uint16_t within_mm);

/* The last range ultra_ping_mm() measured, for telemetry. 0 = no reading. */
uint16_t ultra_last_mm(void);

#endif
