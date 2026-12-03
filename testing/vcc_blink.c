/*
 * vcc_blink.c - report the supply voltage on an LED, with no serial involved.
 *
 *   make TARGET=vcc_blink
 *   make flash TARGET=vcc_blink
 *
 * Use this when the UART output cannot be trusted - which is the situation
 * whenever you suspect the supply, because a sagging or out-of-spec VCC drags
 * the internal RC oscillator off frequency and corrupts serial framing. An
 * instrument that reports through the very channel you are debugging is no
 * instrument at all.
 *
 * WIRING: LED anode -> PC7 (pin 29) through a 220 ohm resistor, cathode -> GND.
 *         Change LED_PIN below if PC7 is in use.
 *
 * IT BLINKS THE VOLTAGE:
 *   long flashes  = whole volts
 *   short flashes = tenths
 *   e.g. 4 long then 8 short = 4.8 V
 *   a rapid stutter before the count = VCC is above 5.5 V, which is out of
 *   spec for the ATmega32A and damaging it
 *
 * Press the count out twice with the motors off, then it runs the motors at a
 * moderate duty and reports again, so you can compare loaded against idle.
 * PUT THE CAR ON THE FLOOR for the loaded part - free-spinning wheels draw a
 * fraction of the current.
 */

#include <avr/io.h>
#include <util/delay.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

#define LED_DDR  DDRC
#define LED_PORT PORTC
#define LED_PIN  PC7

#define IN1 PB0
#define IN2 PB1
#define IN3 PB2
#define IN4 PD4

#define LOAD_DUTY 90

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

#define MUX_BANDGAP 0x1E

static void led(uint8_t on) {
    if (on) LED_PORT |=  (1 << LED_PIN);
    else    LED_PORT &= (uint8_t)~(1 << LED_PIN);
}
static void delay_var(uint16_t ms) { while (ms--) _delay_ms(1); }

static void flash(uint8_t n, uint16_t on_ms, uint16_t off_ms) {
    while (n--) { led(1); delay_var(on_ms); led(0); delay_var(off_ms); }
}

static uint16_t read_vcc_mv(void) {
    ADMUX = (1 << REFS0) | MUX_BANDGAP;
    _delay_ms(2);
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));   /* discard */
    ADCSRA |= (1 << ADSC); while (ADCSRA & (1 << ADSC));
    uint16_t n = ADC;
    return n ? (uint16_t)((1220UL * 1024UL) / n) : 0;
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

static void report_vcc(void) {
    uint16_t mv = read_vcc_mv();

    /* Over-voltage warning first: a fast stutter is unmistakable even if you
     * miscount the digits that follow. */
    if (mv > 5500) flash(10, 60, 60);

    delay_var(700);
    flash((uint8_t)(mv / 1000), 600, 400);     /* whole volts, long  */
    delay_var(900);
    flash((uint8_t)((mv / 100) % 10), 150, 250);  /* tenths, short   */
    delay_var(1800);
}

int main(void) {
    LED_DDR |= (1 << LED_PIN);
    ADCSRA = (1 << ADEN) | ADC_PRESCALER;
    motors_init();
    motors_both(0);

    /* three quick flashes on reset, so you know it is alive and running */
    flash(3, 80, 120);
    delay_var(1200);

    for (;;) {
        motors_both(0);
        report_vcc();
        report_vcc();

        /* long gap marks the switch to the loaded reading */
        delay_var(2500);
        motors_both(LOAD_DUTY);
        delay_var(600);            /* let the rail settle */
        report_vcc();
        report_vcc();
        motors_both(0);
        delay_var(2500);
    }
    return 0;
}
