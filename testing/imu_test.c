/*
 * imu_test.c - find out why the MPU-6050 is not answering.
 *
 *   make flash TARGET=imu_test
 *
 * Reports, in order:
 *   1. the resting voltage level of SDA and SCL, which says whether the bus
 *      is even idle-high before any transfer is attempted
 *   2. whether the internal pull-ups can lift them, which separates "no
 *      pull-up" from "something is holding the line down"
 *   3. a scan of every I2C address, with the TWI status code for each step
 *   4. WHO_AM_I and a live gyro reading if anything answered
 *
 * Wiring (ATmega32 DIP-40):
 *   SCL -> PC0 pin 22    SDA -> PC1 pin 23    AD0 -> GND    VCC -> 5V
 */

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/cpufunc.h>   /* _NOP */
#include <util/delay.h>
#include <stdlib.h>

#ifndef F_CPU
#  error "F_CPU comes from the makefile"
#endif

#define BAUD 9600UL
#define UBRR_VALUE ((F_CPU / (8UL * BAUD)) - 1UL)

static void uart_init(void) {
    UCSRA |= (1 << U2X);
    UBRRH = (uint8_t)(UBRR_VALUE >> 8);
    UBRRL = (uint8_t)(UBRR_VALUE);
    UCSRB = (1 << TXEN) | (1 << RXEN);
    UCSRC = (1 << URSEL) | (1 << UCSZ1) | (1 << UCSZ0);
}
static void uart_putc(char c) { while (!(UCSRA & (1 << UDRE))); UDR = c; }
/* Strings live in FLASH, not RAM. The ATmega32 has 2 KB of RAM and this file
 * carries well over that in diagnostic text alone - left in .data it does not
 * link, and if it did it would leave nothing for the stack. */
static void uart_puts_p(const char *s) {
    char c;
    while ((c = (char)pgm_read_byte(s++))) uart_putc(c);
}
#define uart_puts(lit) uart_puts_p(PSTR(lit))
/* ltoa writes into RAM, so this one needs the plain version. */
static void uart_puts_ram(const char *s) { while (*s) uart_putc(*s++); }
static void uart_num(int32_t n) { char b[12]; ltoa(n, b, 10); uart_puts_ram(b); }
static void uart_hex(uint8_t v) {
    const char *h = "0123456789ABCDEF";
    uart_putc(h[(v >> 4) & 0xF]); uart_putc(h[v & 0xF]);
}
static uint8_t key(void) { return (UCSRA & (1 << RXC)) ? UDR : 0; }

/* ---------------- raw pin state, TWI switched off ---------------- */
#define SCL_BIT PC0
#define SDA_BIT PC1

static void pins_release(void) {
    TWCR = 0;                                   /* TWI off, pins are GPIO */
    DDRC  &= (uint8_t)~((1 << SCL_BIT) | (1 << SDA_BIT));   /* inputs */
    PORTC &= (uint8_t)~((1 << SCL_BIT) | (1 << SDA_BIT));   /* pull-ups off */
    _delay_ms(2);
}
static void pins_pullup(void) {
    PORTC |= (1 << SCL_BIT) | (1 << SDA_BIT);
    _delay_ms(2);
}
static uint8_t scl_high(void) { return (PINC >> SCL_BIT) & 1u; }
static uint8_t sda_high(void) { return (PINC >> SDA_BIT) & 1u; }

/* ---------------- is anything actually on the end of these wires? ----------
 * Reading HIGH at rest does NOT prove a pull-up: a disconnected AVR input
 * floats and usually reads high as well. Driving the line LOW and then
 * releasing it tells the two apart. With a 4.7k pull-up the line is back up
 * within a microsecond, so a read taken immediately after releasing still sees
 * HIGH. With nothing attached there is only stray capacitance to charge, and
 * the line sits near zero for milliseconds - so the same read sees LOW. */

static void drive_low(uint8_t bit) {
    PORTC &= (uint8_t)~(1 << bit);
    DDRC  |=  (uint8_t)(1 << bit);      /* output, low */
}
static void release(uint8_t bit) {
    DDRC  &= (uint8_t)~(1 << bit);      /* input */
    PORTC &= (uint8_t)~(1 << bit);      /* pull-up OFF, so only an EXTERNAL
                                           pull-up can lift the line */
}

/* How many polls it takes for the line to come back up after being released.
 * 0 means it was already high on the first look. RISE_NEVER means it stayed
 * down for the whole window.
 *
 * Two mistakes in the earlier version of this, both of which made a healthy
 * line look dead:
 *
 * 1. It read PINC on the instruction right after writing DDRC and PORTC. The
 *    AVR's input synchroniser needs one to two clocks, so that read returns
 *    the value from BEFORE the pin was released - which is the low it was just
 *    driven to. The _NOP() below is what the datasheet asks for.
 * 2. It took a single sample, so a real but slow pull-up was indistinguishable
 *    from no pull-up at all. Counting polls tells them apart, and the count is
 *    worth seeing: a 4.7k pull-up is up before the first look, while something
 *    much weaker takes a measurable while and will not clock reliably even if
 *    it eventually reaches 3.3 V on a meter. */
#define RISE_LIMIT 2000
#define RISE_NEVER 0xFFFF

static uint16_t rise_polls(uint8_t bit) {
    drive_low(bit);
    _delay_us(500);
    release(bit);
    _NOP();                             /* input synchroniser, per the datasheet */
    for (uint16_t n = 0; n < RISE_LIMIT; n++) {
        if ((PINC >> bit) & 1u) return n;
    }
    return RISE_NEVER;
}

/* ---------------- bit-banged I2C, as a second opinion ----------------
 * Same wires, same module, none of the hardware TWI. If this finds the chip
 * and the TWI does not, the fault is in how the peripheral is set up. If
 * neither finds it, the peripheral is exonerated and the module is not
 * answering anybody. */

#define BB_DELAY() _delay_us(50)        /* about 10 kHz */

/* This one turns the AVR's internal pull-up ON, unlike release() above. The
 * pull-up test needs it off to measure what is out there; the bit-bang wants
 * every chance of working, and a 20-50k internal pull-up is weak but fine at
 * 10 kHz. */
static void bb_release(uint8_t bit) {
    DDRC  &= (uint8_t)~(1 << bit);
    PORTC |=  (uint8_t)(1 << bit);
}

static void bb_init(void) {
    TWCR = 0;                           /* hardware TWI off, pins are GPIO */
    bb_release(SCL_BIT);
    bb_release(SDA_BIT);
    BB_DELAY();
}
static void bb_start(void) {
    bb_release(SDA_BIT); bb_release(SCL_BIT); BB_DELAY();
    drive_low(SDA_BIT); BB_DELAY();
    drive_low(SCL_BIT); BB_DELAY();
}
static void bb_stop(void) {
    drive_low(SDA_BIT);  BB_DELAY();
    bb_release(SCL_BIT); BB_DELAY();
    bb_release(SDA_BIT); BB_DELAY();
}
/* Returns 1 if the slave pulled SDA down for the ack bit. */
static uint8_t bb_write(uint8_t b) {
    for (uint8_t i = 0; i < 8; i++) {
        if (b & 0x80) bb_release(SDA_BIT); else drive_low(SDA_BIT);
        b = (uint8_t)(b << 1);
        BB_DELAY();
        bb_release(SCL_BIT); BB_DELAY();
        drive_low(SCL_BIT);  BB_DELAY();
    }
    bb_release(SDA_BIT); BB_DELAY();    /* let the slave answer */
    bb_release(SCL_BIT); BB_DELAY();
    uint8_t ack = (uint8_t)(((PINC >> SDA_BIT) & 1u) == 0);
    drive_low(SCL_BIT); BB_DELAY();
    return ack;
}

/* ---------------- TWI ---------------- */
#define TWI_TIMEOUT 3000

static uint8_t twi_wait(void) {
    uint16_t n = TWI_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) if (--n == 0) return 0;
    return 1;
}
static void twi_on(void) {
    TWSR = 0;
    TWBR = 10;                  /* the master-mode minimum; ~28 kHz at 1 MHz */
    TWCR = (1 << TWEN);
}
static void twi_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t n = TWI_TIMEOUT;
    while ((TWCR & (1 << TWSTO)) && --n) { }
}

/* Returns the TWI status, or 0xFF if the hardware never raised TWINT. */
static uint8_t twi_start_status(void) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait()) return 0xFF;
    return (uint8_t)(TWSR & 0xF8);
}
static uint8_t twi_send_status(uint8_t b) {
    TWDR = b;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait()) return 0xFF;
    return (uint8_t)(TWSR & 0xF8);
}
static uint8_t twi_read_byte(uint8_t ack, uint8_t *out) {
    TWCR = ack ? ((1 << TWINT) | (1 << TWEN) | (1 << TWEA))
               : ((1 << TWINT) | (1 << TWEN));
    if (!twi_wait()) return 0;
    *out = TWDR;
    return 1;
}

/* One address probe. 1 = something acknowledged. */
static uint8_t probe(uint8_t addr7) {
    uint8_t st = twi_start_status();
    if (st != 0x08 && st != 0x10) { twi_stop(); return 0; }
    st = twi_send_status((uint8_t)(addr7 << 1));
    twi_stop();
    return (st == 0x18);                        /* SLA+W acknowledged */
}

static uint8_t reg_read(uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t n) {
    if (twi_start_status() != 0x08) { twi_stop(); return 0; }
    if (twi_send_status((uint8_t)(addr7 << 1)) != 0x18) { twi_stop(); return 0; }
    if (twi_send_status(reg) != 0x28) { twi_stop(); return 0; }
    uint8_t st = twi_start_status();
    if (st != 0x10 && st != 0x08) { twi_stop(); return 0; }
    if (twi_send_status((uint8_t)((addr7 << 1) | 1)) != 0x40) { twi_stop(); return 0; }
    for (uint8_t i = 0; i < n; i++)
        if (!twi_read_byte(i < (uint8_t)(n - 1), &buf[i])) { twi_stop(); return 0; }
    twi_stop();
    return 1;
}
static uint8_t reg_write(uint8_t addr7, uint8_t reg, uint8_t val) {
    if (twi_start_status() != 0x08) { twi_stop(); return 0; }
    if (twi_send_status((uint8_t)(addr7 << 1)) != 0x18) { twi_stop(); return 0; }
    if (twi_send_status(reg) != 0x28) { twi_stop(); return 0; }
    if (twi_send_status(val) != 0x28) { twi_stop(); return 0; }
    twi_stop();
    return 1;
}

/* One full pass of the diagnostic. Returns the address that answered, or 0.
 *
 * This REPEATS rather than reporting once and halting. Over Bluetooth the link
 * takes seconds to come up, so a report printed at power-up is always already
 * gone by the time anyone is watching - which looks exactly like the program
 * doing nothing at all. */
static uint8_t one_pass(uint16_t pass) {
    uart_puts("\r\n=== MPU-6050 / I2C bus test  (pass ");
    uart_num(pass);
    uart_puts(") ===\r\n");
    uart_puts("SCL = PC0 (pin 22), SDA = PC1 (pin 23)\r\n\r\n");

    /* ---- 0. can the AVR drive its own pins? ----
     * Independent of the module and of any wiring: drive each pin as a
     * push-pull output and read it back. A pin that cannot be driven HIGH is
     * damaged, or shorted to ground somewhere on the board. A pin that drives
     * both ways is healthy, and anything found later is outside the chip. */
    uart_puts("0. AVR pin drive test:\r\n");
    {
        uint8_t bad = 0;
        const uint8_t bits[2] = { SCL_BIT, SDA_BIT };
        for (uint8_t i = 0; i < 2; i++) {
            uint8_t b = bits[i];
            DDRC  |= (uint8_t)(1 << b);
            PORTC |= (uint8_t)(1 << b);         /* drive high */
            _delay_us(200); _NOP();
            uint8_t hi = (uint8_t)((PINC >> b) & 1u);
            PORTC &= (uint8_t)~(1 << b);        /* drive low */
            _delay_us(200); _NOP();
            uint8_t lo = (uint8_t)((PINC >> b) & 1u);
            DDRC  &= (uint8_t)~(1 << b);

            if (i == 0) uart_puts("     PC0/SCL  "); else uart_puts("     PC1/SDA  ");
            if (hi && !lo) {
                uart_puts("drives both ways - the pin is fine\r\n");
            } else if (!hi) {
                uart_puts("CANNOT be driven HIGH - the pin is damaged or\r\n");
                uart_puts("                shorted to ground on the board\r\n");
                bad++;
            } else {
                uart_puts("CANNOT be driven LOW - unexpected\r\n");
                bad++;
            }
        }
        if (!bad) uart_puts("     Both pins work, so anything below is outside the chip.\r\n");
    }
    uart_puts("\r\n");

    /* ---- 1. the lines at rest ---- */
    pins_release();
    uint8_t s0 = scl_high(), d0 = sda_high();
    uart_puts("1. At rest, no internal pull-ups:\r\n");
    uart_puts("     SCL reads "); if (s0) uart_puts("HIGH"); else uart_puts("LOW");
    uart_puts("    SDA reads ");  if (d0) uart_puts("HIGH"); else uart_puts("LOW");
    uart_puts("\r\n");
    if (s0 && d0) {
        uart_puts("     Good - the module is pulling both lines up.\r\n\r\n");
    } else {
        uart_puts("     BAD. An idle I2C bus sits HIGH. A line stuck LOW means\r\n");
        uart_puts("     that wire is shorted to ground, in the wrong hole, or\r\n");
        uart_puts("     the module has no pull-up on it.\r\n\r\n");
    }

    /* ---- 2. can the internal pull-ups lift them? ---- */
    pins_pullup();
    uint8_t s1 = scl_high(), d1 = sda_high();
    uart_puts("2. With the AVR's own pull-ups on:\r\n");
    uart_puts("     SCL reads "); if (s1) uart_puts("HIGH"); else uart_puts("LOW");
    uart_puts("    SDA reads ");  if (d1) uart_puts("HIGH"); else uart_puts("LOW");
    uart_puts("\r\n");
    if (!s1 || !d1) {
        uart_puts("     Still low with a 20-50k pull-up fighting it, so the\r\n");
        uart_puts("     line is genuinely shorted to ground somewhere.\r\n");
    } else if (!s0 || !d0) {
        uart_puts("     They rise now, so nothing is shorted - the module just\r\n");
        uart_puts("     is not pulling them up. Check its VCC, or add 4.7k from\r\n");
        uart_puts("     each line to +5V.\r\n");
    } else {
        uart_puts("     As expected.\r\n");
    }
    uart_puts("\r\n");

    /* ---- 2b. is a pull-up really there, and how strong? ---- */
    pins_release();
    uint16_t r_scl = rise_polls(SCL_BIT);
    pins_release();
    uint16_t r_sda = rise_polls(SDA_BIT);
    pins_release();
    uint8_t pu_scl = (r_scl != RISE_NEVER);
    uint8_t pu_sda = (r_sda != RISE_NEVER);

    uart_puts("2b. Pull-up test - drive low, release, time the rise:\r\n");
    uart_puts("     SCL  ");
    if (!pu_scl) uart_puts("never came back up in the window");
    else { uart_puts("up after "); uart_num(r_scl); uart_puts(" polls"); }
    uart_puts("\r\n     SDA  ");
    if (!pu_sda) uart_puts("never came back up in the window");
    else { uart_puts("up after "); uart_num(r_sda); uart_puts(" polls"); }
    uart_puts("\r\n     (0-2 polls = a normal 4.7k pull-up. A large count means\r\n");
    uart_puts("      the line does rise but far too slowly to clock data.)\r\n");
    if (!pu_scl || !pu_sda) {
        uart_puts("     A line that never rises is not connected to a pull-up.\r\n");
        uart_puts("     It read high at rest only because a disconnected input\r\n");
        uart_puts("     floats high - that reading proves nothing on its own.\r\n");
        uart_puts("     SCL is PC0 pin 22, SDA is PC1 pin 23.\r\n");
        uart_puts("     If stage 0 said that pin is fine, the break is in the\r\n");
        uart_puts("     WIRE or the module's header, not the chip. Power off,\r\n");
        uart_puts("     meter on continuity, one probe on the AVR leg and one on\r\n");
        uart_puts("     the module pin: no beep means you have found it.\r\n");
        uart_puts("     Measuring VOLTAGE at the module end cannot see this - the\r\n");
        uart_puts("     module's own pull-up reads 3.3 V on its side of a break.\r\n");
        uart_puts("     Everything below this line is meaningless until it is\r\n");
        uart_puts("     fixed - one open line breaks the whole bus.\r\n");
    }
    /* A short between the two lines: pulling one down drags the other.
     *
     * SDA's INTERNAL pull-up stays on for this. The obvious version - release
     * SDA and see if it follows - gives a false SHORTED on any unconnected
     * line, because the pull-up test just above leaves that line driven low
     * and then floating, and a floating pin holds its charge. It reads low
     * because nothing is lifting it, not because SCL is dragging it. Against
     * a 20-50k internal pull-up, only a real short can hold it down. */
    DDRC  &= (uint8_t)~(1 << SDA_BIT);
    PORTC |=  (uint8_t)(1 << SDA_BIT);          /* internal pull-up ON */
    _delay_us(500);                             /* let it charge */
    uint8_t sda_idle = (uint8_t)((PINC >> SDA_BIT) & 1u);
    drive_low(SCL_BIT);
    _delay_us(200);
    uint8_t sda_follows = (uint8_t)(((PINC >> SDA_BIT) & 1u) == 0);
    pins_release();
    if (sda_idle && sda_follows)
        uart_puts("     SDA follows SCL down - the two wires are SHORTED.\r\n");
    uart_puts("\r\n");

    /* ---- 3. scan every address ---- */
    twi_on();
    uart_puts("3. Scanning 0x08 to 0x77...\r\n");
    uint8_t found = 0, first = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (probe(a)) {
            uart_puts("     ACK from 0x"); uart_hex(a);
            if (a == 0x68) uart_puts("   <- MPU-6050, AD0 low");
            if (a == 0x69) uart_puts("   <- MPU-6050, AD0 HIGH (tie it to GND)");
            uart_puts("\r\n");
            if (!found) first = a;
            found++;
        }
    }
    if (!found) {
        uart_puts("     Nothing answered.\r\n");
        uint8_t st = twi_start_status();
        twi_stop();
        uart_puts("     START gave status 0x"); uart_hex(st);
        if (st == 0xFF)      uart_puts("  - the TWI never finished. Bus held low.\r\n");
        else if (st == 0x08) uart_puts("  - START works, so the bus is alive and\r\n"
                                       "       no chip is acknowledging. SDA/SCL swapped,\r\n"
                                       "       a bad breadboard contact, or no power to the\r\n"
                                       "       module are the usual three.\r\n");
        else                 uart_puts("  - unexpected.\r\n");

        /* ---- 3b. try again without the hardware TWI ---- */
        uart_puts("\r\n3b. Second opinion: bit-banged I2C on the same wires.\r\n");
        bb_init();
        uint8_t bb_found = 0;
        for (uint8_t a = 0x08; a <= 0x77; a++) {
            bb_start();
            uint8_t ack = bb_write((uint8_t)(a << 1));
            bb_stop();
            if (ack) {
                uart_puts("     ACK from 0x"); uart_hex(a); uart_puts("\r\n");
                bb_found++;
            }
        }
        if (bb_found) {
            uart_puts("     Bit-bang FOUND something the hardware TWI did not.\r\n");
            uart_puts("     The wiring and the module are fine; the TWI peripheral\r\n");
            uart_puts("     setup is the problem.\r\n");
        } else {
            uart_puts("     Nothing here either. Two independent implementations\r\n");
            uart_puts("     on the same wires both get silence, so the ATmega's TWI\r\n");
            uart_puts("     is not the fault. With a pull-up confirmed above, that\r\n");
            uart_puts("     leaves the module itself not responding.\r\n");
        }
        return 0;
    }

    /* ---- 4. talk to it ---- */
    uart_puts("\r\n4. Talking to 0x"); uart_hex(first); uart_puts("\r\n");
    uint8_t who = 0;
    if (!reg_read(first, 0x75, &who, 1)) {
        uart_puts("     WHO_AM_I read failed.\r\n");
        return 0;
    }
    uart_puts("     WHO_AM_I = 0x"); uart_hex(who);
    if (who == 0x68) uart_puts("  (genuine MPU-6050)\r\n");
    else             uart_puts("  (a clone, but it answers)\r\n");

    reg_write(first, 0x6B, 0x01);        /* wake, gyro X PLL clock */
    _delay_ms(20);
    reg_write(first, 0x1B, (1 << 3));    /* FS_SEL 1, +-500 dps */

    return first;
}

int main(void) {
    uart_init();
    uint16_t pass = 0;

    for (;;) {
        uint8_t addr = one_pass(++pass);

        if (!addr) {
            uart_puts("\r\n   retrying in 3 s - fix the wiring and it will "
                      "pick it up\r\n");
            for (uint8_t i = 0; i < 30; i++) _delay_ms(100);
            continue;
        }

        /* Found it. Stream the gyro so the mounting sign can be checked, and
         * come back round to the full report every so often in case someone
         * connects late and wants to see the header again. */
        uart_puts("\r\n5. Live Z gyro. Turn the robot and watch it move.\r\n");
        uart_puts("   Turning RIGHT must give a NEGATIVE raw value.\r\n");
        uart_puts("   Any key reruns the whole test.\r\n");

        for (uint8_t n = 0; n < 60; n++) {          /* about 12 s */
            uint8_t b[2];
            if (reg_read(addr, 0x47, b, 2)) {
                int16_t gz = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
                uart_puts("   gz raw="); uart_num(gz);
                uart_puts("   = ");      uart_num(((int32_t)gz * 10) / 655);
                uart_puts(" dps\r\n");
            } else {
                uart_puts("   read FAILED - it answered a moment ago, so this "
                          "is an intermittent contact\r\n");
                break;
            }
            if (key()) break;
            _delay_ms(200);
        }
    }
    return 0;
}
