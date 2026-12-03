#ifndef MOTORS_H
#define MOTORS_H
#include <stdint.h>

void motors_init(void);
/* Speeds are -255..255. Negative reverses that wheel. */
void motors_set(int16_t left, int16_t right);
void motors_stop(void);
/* Active short-brake for ms, then coast. motors_stop() only COASTS - the
 * bridge lets go and the robot rolls on under its own momentum, which is how
 * it overshot junctions and drifted forward into its dead-end turns. */
void motors_brake(uint16_t ms);

/* Extra duty given to a wheel driven backwards, so that +n/-n really rotates
 * on the spot instead of arcing. Live-tunable with J<n>; see REV_BOOST. */
void    motors_set_rev_boost(int16_t v);
int16_t motors_rev_boost(void);

#endif
