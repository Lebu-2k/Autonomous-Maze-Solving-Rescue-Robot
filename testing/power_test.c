/*
 * power_test.c - measure VCC while the motors load the battery.
 *
 *   make TARGET=power_test
 *   make flash TARGET=power_test
 *
 * Needs no multimeter. The ATmega32 can route its internal 1.22 V bandgap
 * reference into the ADC and measure it against AVCC, so VCC = 1.22 * 1024 / n.
 *
 * Why this matters: 8N1 serial tolerates only about +-2% total clock error, and
 * the internal RC oscillator is +-3% at 5.0 V and drifts further as VCC falls.
 * A battery sagging under motor load therefore walks the baud rate out of spec
 * and turns clean telemetry into garbage - clean before the motors run, corrupt
 * after. This tool shows whether that is what is happening.
 *
 * Put the car ON THE FLOOR, not on a box: a free-spinning wheel draws a
 * fraction of what a loaded one does, and the sag only appears under real load.
 *
 * Reading it:
 *   VCC steady within ~0.1 V as duty rises -> power is fine, look elsewhere
 *   VCC falling below ~4.5 V under load     -> that is your corruption
 *   VCC below 4.0 V                         -> the MCU is near its brown-out
 *
 * Absolute accuracy is only about +-10% - the bandgap is 1.15-1.35 V across
 * parts - but the CHANGE under load is what matters and that is reliable.
 *
 * Keys: r ramp again   h hold at the current duty   s stop
 */

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif
#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

#if   F_CPU >= 12000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0))
#elif F_CPU >= 6000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS1))
#elif F_CPU >= 3000000UL
#  define ADC_PRESCALER ((1 << ADPS2) | (1 << ADPS0))
#elif F_CPU >= 1500000UL
#  define ADC_PRESCALER  (1 << ADPS2)
#else
#  define ADC_PRESCALER ((1 << ADPS1) | (1 << ADPS0))
#endif

#if F_CPU >= 8000000UL
#  define PWM_CS_T0 ((1 << CS01) | (1 << CS00))
#  define PWM_CS_T1 ((1 << CS11) | (1 << CS10))
#else
#  define PWM_CS_T0  (1 << CS01)
#  define PWM_CS_T1  (1 << CS11)
#endif

#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define IN4 PD4

/* ATmega32 ADC input 0b11110 is the 1.22 V bandgap. */
#define MUX_BANDGAP 0x1E
#define BANDGAP_MV  1220UL

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts(b); }
static uint8_t key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

static void adc_init(void) { ADCSRA = (1 << ADEN) | ADC_PRESCALER; }

static uint16_t read_vcc_mv(void) {
    ADMUX = (1 << REFS0) | MUX_BANDGAP;   /* AVCC reference, bandgap input */
    _delay_ms(2);                          /* the bandgap needs to settle */
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));   /* discard first */
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    uint16_t n = ADC;
    if (n == 0) return 0;
    return (uint16_t)((BANDGAP_MV * 1024UL) / n);
}

static void motors_init(void) {
    DDRB |= (1 << IN1) | (1 << IN2) | (1 << IN3) | (1 << PB3);
    DDRD |= (1 << IN4) | (1 << PD5);
    TCCR0  = (1 << WGM00) | (1 << WGM01) | (1 << COM01) | PWM_CS_T0;
    TCCR1A = (1 << WGM10) | (1 << COM1A1);
    TCCR1B = (1 << WGM12) | PWM_CS_T1;
    OCR0 = 0; OCR1A = 0;
}
static void motors_both(uint8_t duty) {
    PORTB |= (1 << IN1); PORTB &= (uint8_t)~(1 << IN2);
    PORTB |= (1 << IN3); PORTD &= (uint8_t)~(1 << IN4);
    OCR0 = duty; OCR1A = duty;
}

static void report(uint8_t duty, uint16_t idle_mv) {
    uint16_t mv = read_vcc_mv();
    int16_t  drop = (int16_t)((int32_t)idle_mv - (int32_t)mv);

    uart_puts("  duty="); if (duty < 100) uart_putc(' '); if (duty < 10) uart_putc(' ');
    uart_num(duty);
    uart_puts("   VCC="); uart_num(mv / 1000); uart_putc('.');
    uart_num((mv / 100) % 10); uart_num((mv / 10) % 10);
    uart_puts(" V   sag=");
    if (drop >= 0) uart_putc('-');
    uart_num(drop < 0 ? -drop : drop);
    uart_puts(" mV");

    if      (mv < 4000) uart_puts("   *** BROWN-OUT RANGE ***");
    else if (mv < 4500) uart_puts("   *** too low, expect UART garbage ***");
    else if (drop > 300) uart_puts("   (sagging)");
    uart_puts("\r\n");
}

int main(void) {
    uart_init();
    adc_init();
    motors_init();
    motors_both(0);

    uart_puts("\r\n=== supply voltage under motor load ===\r\n");
    uart_puts("F_CPU="); uart_num(F_CPU); uart_puts("\r\n");
    uart_puts("PUT THE CAR ON THE FLOOR - loaded wheels draw far more than\r\n"
              "free-spinning ones, and the sag only shows under real load.\r\n");
    _delay_ms(2500);

    for (;;) {
        uint16_t idle_mv = read_vcc_mv();
        uart_puts("\r\nidle VCC = ");
        uart_num(idle_mv / 1000); uart_putc('.');
        uart_num((idle_mv / 100) % 10); uart_num((idle_mv / 10) % 10);
        uart_puts(" V   (motors off)\r\n\r\n");

        for (int16_t d = 0; d <= 200; d += 20) {
            motors_both((uint8_t)d);
            _delay_ms(400);            /* let the rail settle */
            report((uint8_t)d, idle_mv);

            uint8_t k = key();
            if (k == 's' || k == 'S') { motors_both(0); uart_puts("stopped\r\n"); goto idle; }
            if (k == 'h' || k == 'H') {
                uart_puts("  holding - any key releases\r\n");
                while (!key()) { report((uint8_t)d, idle_mv); _delay_ms(500); }
            }
        }
        motors_both(0);
        uart_puts("\r\nramp done - 'r' repeats\r\n");

    idle:
        for (;;) {
            uint8_t k = key();
            if (k == 'r' || k == 'R') break;
            _delay_ms(50);
        }
    }
    return 0;
}
