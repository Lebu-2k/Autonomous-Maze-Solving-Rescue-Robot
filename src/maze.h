#ifndef MAZE_H
#define MAZE_H
#include <stdint.h>

/* Every junction taken costs one character; dead-end collapsing removes three
 * and adds one, so a correctly-solved maze settles well under this. A path
 * that fills up is telling you junctions are being invented, not that the
 * maze is large - 64 L's in a row is not a maze, it is a robot turning in
 * circles. Raised anyway, because RAM is no longer scarce now that the
 * strings live in flash. */
#define PATH_MAX 128

void    maze_reset(void);
/* Record a turn taken at a junction: 'L', 'S', 'R' or 'B' (dead end).
 * Collapses any dead-end detour as soon as it is complete. */
void    maze_record(char turn);
uint8_t maze_len(void);
char    maze_at(uint8_t i);
void    maze_print(void);

#endif
