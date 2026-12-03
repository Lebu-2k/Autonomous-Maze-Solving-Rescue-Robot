#include "config.h"
#include "side.h"

/* These modules pull OUT LOW when they see a strong reflection, which is white
 * paint, and let it go HIGH over black where little comes back. Same sense as
 * the TCRT array: black reads HIGH. SIDE_ACTIVE_HIGH flips it if a particular
 * module is wired the other way round. */
static uint8_t raw(uint8_t pin_bits, uint8_t bit) {
    uint8_t hi = (uint8_t)((pin_bits >> bit) & 1u);
#if SIDE_ACTIVE_HIGH
    return hi;
#else
    return (uint8_t)!hi;
#endif
}

uint8_t side_left_raw(void)  { return raw(SIDE_L_PINR, SIDE_L_BIT); }
uint8_t side_right_raw(void) { return raw(SIDE_R_PINR, SIDE_R_BIT); }

static uint16_t l_ms, r_ms;
static uint8_t  l_state, r_state;

void side_init(void) {
    SIDE_L_DDR  &= (uint8_t)~(1 << SIDE_L_BIT);     /* input  */
    SIDE_L_PORT |=  (uint8_t)(1 << SIDE_L_BIT);     /* pull-up, harmless on a
                                                       module that drives the
                                                       line both ways */
    SIDE_R_DDR  &= (uint8_t)~(1 << SIDE_R_BIT);
    SIDE_R_PORT |=  (uint8_t)(1 << SIDE_R_BIT);
    side_clear();
}

void side_clear(void) {
    l_ms = r_ms = 0;
    l_state = r_state = 0;
}

/* A branch must be seen continuously for SIDE_CONFIRM_MS, and lost for the
 * same, before the state changes. The robot crosses a 20 mm branch in about
 * 60 ms at base speed, so the confirm time has to stay well under that. */
static void debounce(uint8_t now, uint16_t ms, uint16_t *acc, uint8_t *state) {
    if (now == *state) { *acc = 0; return; }
    *acc = (uint16_t)(*acc + ms);
    if (*acc >= SIDE_CONFIRM_MS) { *state = now; *acc = 0; }
}

void side_poll(uint16_t elapsed_ms) {
    debounce(side_left_raw(),  elapsed_ms, &l_ms, &l_state);
    debounce(side_right_raw(), elapsed_ms, &r_ms, &r_state);
}

uint8_t side_left(void)  { return l_state; }
uint8_t side_right(void) { return r_state; }
