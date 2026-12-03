/*
 * clockgen.c - rescue a chip whose CKSEL fuse points at a dead oscillator.
 *
 *   make flash TARGET=clockgen      <- onto a WORKING ATmega32
 *
 * THE PROBLEM. ISP programming is clocked by the target's own oscillator. Set
 * CKSEL to an external crystal that then fails to start and the chip has no
 * clock, so it cannot run the programming state machine, so the fuse cannot be
 * undone over ISP. The chip is not damaged - it is waiting for a clock that
 * never comes.
 *
 * THE FIX. Give it one. A crystal-mode CKSEL leaves XTAL1 as the oscillator
 * amplifier's input, and an external square wave on that pin drives it
 * perfectly well. With a clock present, ISP works again and the fuse can be
 * rewritten.
 *
 * This program turns a working ATmega32 into that square wave source:
 * Timer0 in CTC mode toggling OC0, which is PB3, DIP pin 4.
 *
 *   output = F_CPU / 2
 *   at F_CPU = 1 MHz that is 500 kHz, which is plenty - the target only has
 *   to be faster than four times the ISP SCK rate, and the makefile's
 *   BITCLOCK of 32 us is about 31 kHz.
 *
 * WIRING, rescuer -> victim:
 *
 *   rescuer PB3 (pin 4)  ------>  victim XTAL1 (pin 13)
 *   rescuer GND          ------>  victim GND          <- both grounds, always
 *
 *   victim also needs its own VCC (pin 10), GND (pin 11), AVCC (pin 30)
 *   and the USBasp on RESET/MOSI/MISO/SCK.
 *
 *   REMOVE the crystal and both 22 pF capacitors from the victim first. They
 *   load the injected clock and can stop it reaching the pin.
 *
 * THEN, with the USBasp on the victim:
 *
 *   make readfuses                 <- should now answer instead of timing out
 *   make fuses_internal            <- lfuse 0x21, back to the 1 MHz internal RC
 *
 * and the chip is yours again. Take the clock wire off afterwards.
 */

#include <avr/io.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

int main(void) {
    /* OC0 is PB3 on this package - DIP pin 4. */
    DDRB |= (1 << PB3);

    /* CTC, toggle OC0 on compare match, no prescaler. With OCR0 = 0 the timer
     * matches every clock, so the pin toggles every clock and the output is
     * F_CPU / 2. A square wave, 50% duty, which is what an oscillator input
     * wants. */
    OCR0  = 0;
    TCCR0 = (1 << WGM01) | (1 << COM00) | (1 << CS00);

    /* Nothing else to do - the timer drives the pin in hardware. */
    for (;;) { }
    return 0;
}
