#ifndef SENSORS_H
#define SENSORS_H
#include <stdint.h>

/* One snapshot of the array. Everything is in LOGICAL order: index/bit 0 is
 * the robot's LEFTMOST sensor, whatever the board's wiring order. */
typedef struct {
    uint8_t mask;          /* bit i set = sensor i is over the line          */
    uint8_t count;
    uint8_t on_line;
    int16_t position;      /* tenths of a mm from the chassis centre         */
    uint8_t left_branch;   /* black reaches the left edge                    */
    uint8_t right_branch;
    uint8_t all_dark;      /* every channel dark - a lost floor, not a line  */
} line_t;

void    sensors_init(void);
/* No calibration. A raw reading past LINE_THRESHOLD is the line, and
 * DISABLED_CHANNELS decides which channels are in play. sensors_report()
 * prints the live raw value of every channel, which is what you want when
 * checking whether a channel's white reading has crept over the threshold. */
void    sensors_report(void);
void    sensors_read(line_t *out);
/* Swap the array left-for-right. With nothing calibrated per channel this
 * is just a different channel order. */
void    sensors_mirror(void);
uint8_t sensors_a0_on_left(void);
uint8_t sensors_enabled_count(void);

#endif
