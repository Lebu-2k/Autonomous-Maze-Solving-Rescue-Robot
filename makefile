# ==========================================================
# Makefile for ATmega32A + USBasp
# ==========================================================

# MCU
MCU = atmega32a

# Firmware name (output .elf/.hex) and its sources.
TARGET = maze
SRCS = $(wildcard src/*.c)
OBJS = $(SRCS:.c=.o)
# CPU Frequency - must match the fuses actually set on the chip.
# Nothing in the sources assumes a value - baud rates, the ADC prescaler and
# both PWM prescalers are all derived from it. It must MATCH THE FUSES:
#   lfuse 0x21 -> 1000000UL   (internal RC, make fuses_bod on the main branch)
#   lfuse 0x24 -> 8000000UL   (internal RC, make fuses_8mhz)
# Set the fuse first, then this, then reflash. A mismatch gives garbage serial
# and useless sensor readings rather than an error.
F_CPU = 8000000UL

# Tools
CC = avr-gcc
OBJCOPY = avr-objcopy
AVRDUDE = avrdude

# Programmer
PROGRAMMER = usbasp

# ISP clock. SCK must stay below F_CPU/4, so an 8 MHz target can take up to
# 2 MHz and 32 us (~31 kHz) is far slower than it needs - harmless, just a
# slow flash. Drop it to 4 if you want the programming to finish quicker; put
# it back to 32 before setting a fuse that returns the chip to 1 MHz, or the
# next `make fuses` cannot reach it.
# -B takes a period in microseconds: 32 us = ~31 kHz.
# NOTE: many USBasp clones ship with firmware that cannot set SCK in software.
# avrdude then says "cannot set sck period" and falls back to its fixed
# ~375 kHz, which a 1 MHz target cannot answer. Fitting the slow-SCK jumper
# (JP3) on the USBasp is the fix for that, not this value.
BITCLOCK = 32

# Compiler flags. F_CPU is defined here and ONLY here - the sources derive
# every baud rate, ADC prescaler and timer prescaler from it.
CFLAGS = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Os -Wall -Wextra -std=gnu99 \
         -ffunction-sections -fdata-sections
LDFLAGS = -mmcu=$(MCU) -Wl,--gc-sections

# ==========================================================
# Build
# ==========================================================

all: $(TARGET).hex

# The makefile itself is a prerequisite. F_CPU lives here, and every baud
# rate, ADC prescaler and timer prescaler is derived from it - so a change to
# this file changes the object code even though no .c file was touched.
# Without this line, editing F_CPU and running `make flash` silently reflashes
# the PREVIOUS build, and the chip ends up running a 1 MHz image on an 8 MHz
# clock: serial at eight times the baud, and an ADC clock five times over
# spec. Headers are listed for the same reason.
HEADERS = $(wildcard src/*.h)

%.o: %.c $(HEADERS) $(MAKEFILE_LIST)
	$(CC) $(CFLAGS) -c -o $@ $<

$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) -o $@ $(OBJS)

$(TARGET).hex: $(TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@
# ==========================================================
# The standalone bring-up and diagnostic programs, in testing/
# ==========================================================
# One program per file, each a complete firmware on its own - they do NOT link
# against src/. Build and flash one with:
#
#   make test_flash TEST=pin_test        build testing/pin_test.c and flash it
#   make test TEST=sensor_test           build only
#
# NOTE: `make TARGET=pin_test flash` does NOT do this, and is worse than an
# error because it looks like it works: TARGET only renames the output, so it
# links src/*.o and flashes THE MAZE FIRMWARE under the name pin_test. Use the
# targets below, which compile the single file named by TEST.
TEST_DIR = testing
TEST     = line_follow

test:
	$(CC) $(CFLAGS) $(LDFLAGS) -o $(TEST).elf $(TEST_DIR)/$(TEST).c
	$(OBJCOPY) -O ihex -R .eeprom $(TEST).elf $(TEST).hex

test_flash: test
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U flash:w:$(TEST).hex:i

# Kept so older notes that say `make legacy LEGACY=<name>` still work.
LEGACY = $(TEST)
legacy:
	$(MAKE) test TEST=$(LEGACY)

# ==========================================================
# Flash
# ==========================================================

flash: $(TARGET).hex
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U flash:w:$(TARGET).hex:i

# ==========================================================
# Connection test - reads the device signature, writes nothing.
# Run this before flash when the programmer is misbehaving.
# ==========================================================

ping:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK)

# ==========================================================
# Read Fuses
# ==========================================================

readfuses:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:r:-:h \
	-U hfuse:r:-:h

# ==========================================================
# Enable brown-out detection at 4.0 V
# ==========================================================
# Factory lfuse 0xE1 has BODEN unprogrammed, so brown-out detection is OFF and
# a supply dip leaves the chip running with corrupted state instead of
# resetting - garbage on the UART, motors driven from nonsense. 0x21 programs
# BODEN and sets BODLEVEL to 4.0 V.
#
# SAFE: CKSEL (clock) and SPIEN (ISP) are untouched, so this cannot lock you
# out of the chip. Run `make readfuses` first and check you actually read 0xE1.
#
# AFTER THIS the board will RESET rather than misbehave when VCC dips below
# 4.0 V. If it starts resetting constantly, that is the answer, not a new bug.

fuses_bod:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:w:0x21:m

# ==========================================================
# 8 MHz internal RC - eight times the compute, no parts
# ==========================================================
# lfuse 0x24 = CKSEL 0100 (internal RC, 8 MHz), SUT 10, BODEN on, BODLEVEL
# 4.0 V. The only change from fuses_bod (0x21) is CKSEL.
#
# This is the cheapest speed-up available: the ATmega32's internal oscillator
# runs at 8 MHz as happily as at 1, and nothing needs soldering. Every .c file
# here derives UBRR, the ADC prescaler and both PWM prescalers from F_CPU, so
# no source changes are needed either - only the F_CPU line above.
#
# SAFE, unlike fuses_xtal: the clock source is still internal, so a wrong guess
# cannot leave the chip without one. If it misbehaves, fuses_bod goes back.
#
# ORDER
#   1. make fuses_8mhz
#   2. edit F_CPU above to 8000000UL
#   3. make flash TARGET=follow
# Between 2 and 3 the chip runs the old 1 MHz build at 8 MHz, so the serial
# output is garbage. Expected, not a failure.
#
# AFTERWARDS the ISP can go much faster - SCK must stay under F_CPU/4, which
# is now 2 MHz rather than 250 kHz. Drop BITCLOCK to 1 and take the slow-SCK
# jumper (JP3) off the USBasp.

fuses_8mhz:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:w:0x24:m

# ==========================================================
# Disable JTAG - frees PC2, PC3, PC4, PC5 (pins 24-27)
# ==========================================================
# hfuse 0xD9: the same as the current 0x99 with JTAGEN unprogrammed.
#
# With JTAGEN programmed - the factory default, and what this chip has - the
# JTAG interface owns PC2 to PC5 and they cannot be used as GPIO at all. Four
# pins, on a board that has been short of them all project.
#
# SAFE: SPIEN is a separate bit and is untouched, so ISP programming keeps
# working and this cannot lock you out. It is also reversible at any time.
#
# Nothing in the firmware needs to change - the pins simply start answering.

fuses_nojtag:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U hfuse:w:0xD9:m

# ==========================================================
# External crystal
# ==========================================================
# lfuse 0x3F = CKSEL 1111 (external crystal), SUT 11 (16K CK + 64 ms, the
# longest and safest start-up), BODEN programmed, BODLEVEL 4.0 V.
#
# DANGEROUS, unlike fuses_bod: this one changes CKSEL. Once written, the chip
# runs from whatever is on XTAL1/XTAL2 (pins 13 and 12). If nothing oscillates
# there - no crystal, a cold joint, missing load capacitors - the chip has NO
# CLOCK, and a clockless AVR cannot be programmed, so you cannot undo this over
# ISP. Recovery then means feeding a square wave into XTAL1 from another board.
#
# So: solder the crystal and both capacitors FIRST, check continuity, and only
# then run this.
#
# ORDER OF OPERATIONS
#   1. wire the crystal
#   2. make fuses_xtal            <- chip is still on internal RC while this runs
#   3. edit F_CPU above to match the crystal, e.g. 11059200UL or 16000000UL
#   4. make flash TARGET=follow
# Between 2 and 4 the chip runs the old 1 MHz build at crystal speed, so the
# serial output is garbage. That is expected and not a failure.
#
# AFTERWARDS the ISP can go much faster - SCK must stay below F_CPU/4, and
# F_CPU is now 8-16 MHz rather than 1 MHz. Drop BITCLOCK to 1 and take the
# slow-SCK jumper (JP3) off the USBasp.

fuses_xtal:
	@echo "Crystal and both load capacitors soldered? This cannot be undone over ISP."
	@echo "Reading the current fuses first:"
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:r:-:h -U hfuse:r:-:h
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:w:0x3F:m

# Back to the internal 1 MHz RC, with brown-out detection left on. Useful if
# the crystal turns out to be bad - but it only works while the chip still has
# a clock, so run it BEFORE removing a crystal that is currently oscillating.
fuses_internal:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) \
	-U lfuse:w:0x21:m


# ==========================================================
# Chip Erase
# ==========================================================

erase:
	$(AVRDUDE) -c $(PROGRAMMER) -p m32 -B $(BITCLOCK) -e
# ==========================================================
# Clean
# ==========================================================

clean:
	rm -f *.elf *.hex *.o src/*.o

# ==========================================================
# Flash/RAM usage
# ==========================================================

size: $(TARGET).elf
	avr-size $(TARGET).elf

.PHONY: all flash clean erase readfuses size ping test test_flash legacy \
        fuses_bod fuses_8mhz fuses_nojtag fuses_xtal fuses_internal
