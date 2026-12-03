#ifndef SIDE_H
#define SIDE_H
#include <stdint.h>

/* The two side-looking IR modules - the ones that turn junction detection from
 * a guess into a measurement.
 *
 * The 8-channel array points FORWARD and can only infer that a branch exists
 * from how much black sits under it, which cannot tell a real branch from a
 * thick line, from crossing a junction at an angle, or from meeting the line
 * diagonally after a recovery. Every junction bug in this firmware came from
 * that ambiguity. A sensor pointed at where a branch would be answers the
 * question directly.
 *
 * MOUNTING, and it matters more than the code:
 *
 *   fore/aft   From the wheel axis forward, never behind it. The robot creeps
 *              SIDE_CREEP_MS after a branch is seen so that the axis ends up
 *              on the junction before it pivots - set that to match.
 *   lateral    30 mm either side of the centre line on this 80 mm body. That
 *              is 20 mm clear of the main line's edge and still 10 mm inside
 *              the body, so there is something to screw them to.
 *   height     5-10 mm above the floor, the same as the TCRT5000s.
 *
 * Set each module's potentiometer so its indicator LED goes OUT over white
 * paint and comes ON over the tape, with the sensor at its working height. */

void    side_init(void);

/* Debounced: a branch has to be seen for SIDE_CONFIRM_MS before it counts, so
 * one noisy sample at speed cannot invent a junction. Call side_poll() once
 * per control cycle. */
void    side_poll(uint16_t elapsed_ms);
uint8_t side_left(void);
uint8_t side_right(void);

/* Forget the debounced state. Call after a manoeuvre, so a branch the sensors
 * were over mid-turn is not taken for a new junction. */
void    side_clear(void);

/* Raw, undebounced - for the 'i' readout while aiming the sensors. */
uint8_t side_left_raw(void);
uint8_t side_right_raw(void);

#endif
