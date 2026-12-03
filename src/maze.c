#include "maze.h"
#include "uart.h"

static char    path[PATH_MAX];
static uint8_t path_len;

void maze_reset(void) { path_len = 0; }

uint8_t maze_len(void)        { return path_len; }
char    maze_at(uint8_t i)    { return (i < path_len) ? path[i] : 0; }

/* Heading change contributed by each move, clockwise from straight-on. */
static int16_t turn_angle(char c) {
    switch (c) {
        case 'L': return 270;
        case 'S': return 0;
        case 'R': return 90;
        case 'B': return 180;
        default:  return 0;
    }
}

/* Left-hand-rule maze solving leaves dead-end detours in the path. Any
 * three-move run whose middle move is a U-turn can be replaced by the single
 * move with the same net heading change.
 *
 * The reference implementation hard-codes six string substitutions
 * (LBL->S, LBS->R, LBR->B, RBL->B, SBL->R, SBS->B). Summing the angles is
 * equivalent for those six and also covers RBR->S, RBS->L and SBR->L, which
 * that list misses. */
static void simplify(void) {
    if (path_len < 3) return;
    if (path[path_len - 2] != 'B') return;

    int16_t total = turn_angle(path[path_len - 3])
                  + turn_angle('B')
                  + turn_angle(path[path_len - 1]);
    total %= 360;

    char c;
    switch (total) {
        case 0:   c = 'S'; break;
        case 90:  c = 'R'; break;
        case 180: c = 'B'; break;
        case 270: c = 'L'; break;
        default:  return;
    }

    path_len = (uint8_t)(path_len - 3);
    path[path_len++] = c;
}

void maze_record(char turn) {
    if (path_len >= PATH_MAX) {
        uart_puts("PATH OVERFLOW - maze longer than PATH_MAX\r\n");
        return;
    }
    path[path_len++] = turn;
    simplify();
}

void maze_print(void) {
    uart_puts("PATH[");
    uart_print_num(path_len);
    uart_puts("] = ");
    if (!path_len) uart_puts("(empty)");
    for (uint8_t i = 0; i < path_len; i++) uart_putc(path[i]);
    uart_puts("\r\n");
}
