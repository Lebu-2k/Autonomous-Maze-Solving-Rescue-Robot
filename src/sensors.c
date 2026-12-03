#include "config.h"
#include "sensors.h"
#include "uart.h"
#include "util.h"

/* A junction is a wide black region reaching an edge, not the line merely
 * drifting off centre - so require several channels dark at once. */
#define BRANCH_MIN_COUNT 4
#define ALL_DARK_COUNT   7

const int16_t SENSOR_MM10[NUM_SENSORS] = {
    -550,   /* idx0  A7 */
    -400,   /* idx1  A6 */
    -250,   /* idx2  A5 */
    -100,   /* idx3  A4 */
      80,   /* idx4  A3 */
     230,   /* idx5  A2 */
     380,   /* idx6  A1 */
     530    /* idx7  A0 */
};

static uint8_t enabled_count;
static uint8_t a0_on_left = A0_ON_LEFT_INIT;

uint8_t sensors_a0_on_left(void)  { return a0_on_left; }
uint8_t sensors_enabled_count(void) { return enabled_count; }

static void count_enabled(void) {
    enabled_count = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++)
        if (!((DISABLED_CHANNELS >> i) & 1u)) enabled_count++;
}

static uint8_t chan_of(uint8_t i) {
    return a0_on_left ? i : (uint8_t)(NUM_SENSORS - 1 - i);
}

void sensors_init(void) {
    DDRA  = 0x00;                 /* ADC0..7 inputs */
    PORTA = 0x00;                 /* pull-ups off   */
    ADMUX  = (1 << REFS0);
    ADCSRA = (1 << ADEN) | ADC_PRESCALER_BITS;

    /* Mirror jumper: PC6 to GND flips the array. Input with the internal
     * pull-up, so an unconnected pin reads high and leaves the default. */
    MIRROR_DDR  &= (uint8_t)~(1 << MIRROR_PIN);
    MIRROR_PORT |=  (1 << MIRROR_PIN);
    delay_ms_var(2);                          /* let the pull-up settle */
    if (!(MIRROR_PINR & (1 << MIRROR_PIN))) a0_on_left = !a0_on_left;

    count_enabled();
}

static uint16_t adc_read(uint8_t channel) {
    ADMUX = (1 << REFS0) | (channel & 0x0F);
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

/* With no calibration there is nothing per-channel to carry across, and the
 * mask follows the ADC channel rather than the logical index, so mirroring is
 * now just a different channel order. */
void sensors_mirror(void) { a0_on_left = !a0_on_left; }

/* Which channels are in play. Derived from DISABLED_CHANNELS on the ADC
 * channel number, so it follows the array round automatically when the logical
 * order is mirrored - nothing to swap in sensors_mirror. */
static uint8_t chan_disabled(uint8_t adc_ch) {
    return (uint8_t)((DISABLED_CHANNELS >> adc_ch) & 1u);
}

void sensors_report(void) {
    uart_puts("\r\n  idx ch    raw   pos(mm)  use\r\n");
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        uint8_t ch = chan_of(i);
        uart_puts("   ");   uart_print_num(i);
        uart_puts("   ");   uart_print_num(ch);
        uart_puts("    ");  uart_print_num((int16_t)adc_read(ch));
        uart_puts("     "); uart_print_num(SENSOR_MM10[i] / 10);
        if (chan_disabled(ch)) uart_puts("     MASKED\r\n");
        else                   uart_puts("     yes\r\n");
    }
    uart_puts("  threshold "); uart_print_num(LINE_THRESHOLD);
    uart_puts(", active ");    uart_print_num(sensors_enabled_count());
    uart_puts(" of ");         uart_print_num(NUM_SENSORS);
    uart_puts("\r\n");
}

void sensors_read(line_t *out) {
    int32_t weighted = 0, total = 0;
    uint8_t mask = 0, count = 0;

    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        uint8_t ch = chan_of(i);
        if (chan_disabled(ch)) continue;

        int16_t raw = (int16_t)adc_read(ch);
#if BLACK_READS_HIGH
        if (raw <= LINE_THRESHOLD) continue;                 /* white */
        int16_t w = (int16_t)(raw - LINE_THRESHOLD);
#else
        if (raw >= LINE_THRESHOLD) continue;                 /* white */
        int16_t w = (int16_t)(LINE_THRESHOLD - raw);
#endif
        /* Weight by how far past the threshold it reads, so a sensor half over
         * the line pulls half as hard and the position stays continuous. */
        weighted += (int32_t)w * SENSOR_MM10[i];
        total    += w;
        mask |= (uint8_t)(1u << i);
        count++;
    }

    out->mask     = mask;
    out->count    = count;
    out->on_line  = (count > 0);
    out->position = total ? (int16_t)(weighted / total) : 0;

    /* The array is 108 mm wide and the tape under 20 mm, so every channel dark
     * is not a line. On a board where black reads HIGH, "no IR came back"
     * looks identical to black, so a lifted or tilted array reports solid
     * black with a centroid near centre - and would drive on blind. */
    out->all_dark     = (count >= sensors_enabled_count());
    /* Bit 7 is A0 and permanently masked, so the right-hand test cannot use
     * it. Bits 1-2 and 5-6 keep the two sides at a comparable distance out
     * instead of reaching 15 mm further on the left than on the right. */
    out->left_branch  = ((mask & 0x06) != 0) && (count >= BRANCH_MIN_COUNT);
    out->right_branch = ((mask & 0x60) != 0) && (count >= BRANCH_MIN_COUNT);
}
