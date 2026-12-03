#ifndef IMU_H
#define IMU_H
#include <stdint.h>

/* MPU-6050 on the ATmega32's TWI, used for one thing only: how far the robot
 * has turned. Nothing here touches the accelerometer - heading comes from
 * integrating the Z gyro, which is what every manoeuvre in this firmware
 * actually needs.
 *
 * Every entry point is safe to call when no MPU-6050 is attached. imu_init()
 * returns 0, imu_ok() stays 0, and the callers fall back to their old
 * time-based behaviour rather than hanging on a bus with nothing on it. */

/* Probes WHO_AM_I, wakes the device, sets the gyro range. 1 = found. */
uint8_t imu_init(void);
/* 1 while the device is answering. Goes to 0 after repeated bus errors. */
uint8_t imu_ok(void);

/* Average the Z gyro while the robot is STILL, to find the zero offset.
 * Without this the heading walks away on its own at several degrees a second. */
void    imu_zero(void);

/* Sample and integrate. Call it often - the integral is only as good as the
 * sampling, and each call uses the real elapsed time rather than assuming a
 * fixed interval, so an uneven call rate costs accuracy but not correctness. */
void    imu_update(void);

/* Heading since the last imu_reset_heading(), in degrees.
 * POSITIVE IS A RIGHT TURN (clockwise seen from above), matching
 * motors_set(+turn, -turn). Flip IMU_YAW_SIGN in config.h if yours reads
 * backwards - there is a 'g' key that prints it so you can check. */
void    imu_reset_heading(void);
int16_t imu_heading_deg(void);
int32_t imu_heading_mdeg(void);

/* Raw Z rate in degrees per second, for the 'g' readout. */
int16_t imu_rate_dps(void);

/* ---- vibration, as a stand-in for "is it actually moving" ----
 *
 * An accelerometer cannot answer that question directly: acceleration is zero
 * at a steady speed and zero when stopped. What separates the two is that a
 * robot rolling over a surface SHAKES and a stalled one goes quiet, so this
 * tracks how much the vertical reading is moving about rather than what it
 * reads. Small means still; the threshold is track-dependent and lives in
 * config.h as STALL_QUIET.
 *
 * imu_poll_motion() does one accelerometer read and is separate from
 * imu_update() on purpose - the follow loop wants this occasionally and the
 * gyro not at all, and on the software bus every read costs 6 ms. */
void    imu_poll_motion(void);
int16_t imu_activity(void);

#endif
