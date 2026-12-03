#include "config.h"
#include <util/delay.h>
#include "imu.h"
#include "uart.h"
#include "util.h"

/* ================= the bus =================
 * Two implementations behind one pair of entry points: mpu_write() and
 * mpu_read(). Which one is compiled in is IMU_USE_SOFT_I2C in config.h.
 * Every wait is bounded either way - an unbounded `while (!(TWCR & TWINT))`
 * is the classic way to hang a robot forever on a bus with nothing on it. */

#if IMU_USE_SOFT_I2C

/* ---- software I2C, on any two pins ----
 * Open-drain is emulated the way it has to be: a line is pulled LOW by making
 * it an output, and released by making it an input again. Never driven high,
 * or two masters would fight. The internal pull-up is left on so the line
 * still rises without external resistors, which the MPU-6050 module provides
 * anyway but a bare chip might not. */

#define SI2C_WAIT() _delay_us(SI2C_DELAY_US)

/* The two lines get their own accessors rather than sharing one port, so SCL
 * and SDA can live wherever there is a working pin. */
static void scl_low(void) {
    SI2C_SCL_PORT &= (uint8_t)~(1 << SI2C_SCL_BIT);
    SI2C_SCL_DDR  |=  (uint8_t)(1 << SI2C_SCL_BIT);
}
static void scl_release(void) {
    SI2C_SCL_DDR  &= (uint8_t)~(1 << SI2C_SCL_BIT);
    SI2C_SCL_PORT |=  (uint8_t)(1 << SI2C_SCL_BIT);   /* internal pull-up */
}
static uint8_t scl_read(void) {
    return (uint8_t)((SI2C_SCL_PIN >> SI2C_SCL_BIT) & 1u);
}
static void sda_low(void) {
    SI2C_SDA_PORT &= (uint8_t)~(1 << SI2C_SDA_BIT);
    SI2C_SDA_DDR  |=  (uint8_t)(1 << SI2C_SDA_BIT);
}
static void sda_release(void) {
    SI2C_SDA_DDR  &= (uint8_t)~(1 << SI2C_SDA_BIT);
    SI2C_SDA_PORT |=  (uint8_t)(1 << SI2C_SDA_BIT);
}
static uint8_t sda_read(void) {
    return (uint8_t)((SI2C_SDA_PIN >> SI2C_SDA_BIT) & 1u);
}

/* Clock stretching: the slave may hold SCL down. Bounded, so a line stuck low
 * costs a few hundred microseconds rather than the rest of the run. */
static uint8_t si_scl_high(void) {
    scl_release();
    for (uint8_t n = 0; n < 200; n++) {
        if (scl_read()) { SI2C_WAIT(); return 1; }
        _delay_us(2);
    }
    return 0;
}

static void bus_init(void) {
    scl_release();
    sda_release();
    SI2C_WAIT();
}
static uint8_t bus_start(void) {
    sda_release();
    if (!si_scl_high()) return 0;
    sda_low(); SI2C_WAIT();
    scl_low(); SI2C_WAIT();
    return 1;
}
static void bus_stop(void) {
    sda_low(); SI2C_WAIT();
    si_scl_high();
    sda_release(); SI2C_WAIT();
}
static uint8_t bus_write(uint8_t b) {
    for (uint8_t i = 0; i < 8; i++) {
        if (b & 0x80) sda_release(); else sda_low();
        b = (uint8_t)(b << 1);
        SI2C_WAIT();
        if (!si_scl_high()) return 0;
        scl_low(); SI2C_WAIT();
    }
    sda_release(); SI2C_WAIT();             /* let the slave answer */
    if (!si_scl_high()) return 0;
    uint8_t ack = (uint8_t)(sda_read() == 0);
    scl_low(); SI2C_WAIT();
    return ack;
}
static uint8_t bus_read(uint8_t ack, uint8_t *out) {
    uint8_t v = 0;
    sda_release();
    for (uint8_t i = 0; i < 8; i++) {
        v = (uint8_t)(v << 1);
        if (!si_scl_high()) return 0;
        if (sda_read()) v |= 1u;
        scl_low(); SI2C_WAIT();
    }
    if (ack) sda_low(); else sda_release();
    SI2C_WAIT();
    if (!si_scl_high()) return 0;
    scl_low(); SI2C_WAIT();
    sda_release();
    *out = v;
    return 1;
}

#else   /* ---- hardware TWI, fixed to PC0 and PC1 ---- */

#define TWI_TIMEOUT 2000        /* loop iterations, not microseconds */

static uint8_t twi_wait(void) {
    uint16_t n = TWI_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--n == 0) return 0;
    }
    return 1;
}
static uint8_t bus_start(void) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    return twi_wait();
}
static void bus_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t n = TWI_TIMEOUT;
    while ((TWCR & (1 << TWSTO)) && --n) { }
}
static uint8_t bus_write(uint8_t b) {
    TWDR = b;
    TWCR = (1 << TWINT) | (1 << TWEN);
    return twi_wait();
}
static uint8_t bus_read(uint8_t ack, uint8_t *out) {
    TWCR = ack ? ((1 << TWINT) | (1 << TWEN) | (1 << TWEA))
               : ((1 << TWINT) | (1 << TWEN));
    if (!twi_wait()) return 0;
    *out = TWDR;
    return 1;
}
static void bus_init(void) {
    /* SCL = F_CPU / (16 + 2*TWBR*4^TWPS). The datasheet requires TWBR >= 10 in
     * master mode, which at 1 MHz caps SCL at about 28 kHz - well under the
     * MPU-6050's 400 kHz limit, and only a concern because each register read
     * then costs a couple of milliseconds. That is why the IMU is sampled
     * during manoeuvres rather than inside the line-following loop. */
    TWSR = 0;                                   /* prescaler 1 */
#if F_CPU >= 8000000UL
    TWBR = (uint8_t)(((F_CPU / 100000UL) - 16) / 2);   /* 100 kHz */
#else
    TWBR = 10;                                  /* the master-mode minimum */
#endif
    TWCR = (1 << TWEN);
}

#endif  /* IMU_USE_SOFT_I2C */

/* ================= MPU-6050 ================= */
#define MPU_ADDR_W   ((MPU_ADDR << 1) | 0)
#define MPU_ADDR_R   ((MPU_ADDR << 1) | 1)
#define REG_SMPLRT   0x19
#define REG_CONFIG   0x1A
#define REG_GYRO_CFG 0x1B
#define REG_ACCEL_ZH 0x3F
#define REG_GYRO_ZH  0x47
#define REG_PWR1     0x6B
#define REG_WHOAMI   0x75

static uint8_t ok;
static int32_t bias_milli;          /* gyro zero, in milli-LSB */
static int32_t heading_mdeg;
static int16_t last_rate_dps;
static uint32_t last_us_tick;

uint8_t imu_ok(void) { return ok; }

static uint8_t mpu_write(uint8_t reg, uint8_t val) {
    if (!bus_start())            { bus_stop(); return 0; }
    if (!bus_write(MPU_ADDR_W))  { bus_stop(); return 0; }
    if (!bus_write(reg))         { bus_stop(); return 0; }
    if (!bus_write(val))         { bus_stop(); return 0; }
    bus_stop();
    return 1;
}

static uint8_t mpu_read(uint8_t reg, uint8_t *buf, uint8_t n) {
    if (!bus_start())           { bus_stop(); return 0; }
    if (!bus_write(MPU_ADDR_W)) { bus_stop(); return 0; }
    if (!bus_write(reg))        { bus_stop(); return 0; }
    if (!bus_start())           { bus_stop(); return 0; }   /* repeated start */
    if (!bus_write(MPU_ADDR_R)) { bus_stop(); return 0; }
    for (uint8_t i = 0; i < n; i++) {
        if (!bus_read(i < (uint8_t)(n - 1), &buf[i])) { bus_stop(); return 0; }
    }
    bus_stop();
    return 1;
}

uint8_t imu_init(void) {
    uint8_t who = 0;

    bus_init();
    ok = 0;

    if (!mpu_read(REG_WHOAMI, &who, 1)) return 0;
    /* 0x68 is the MPU-6050; some clones report 0x72 or 0x70. Accept anything
     * that answered at all rather than refusing a working part over its ID. */
    if (who == 0xFF || who == 0x00) return 0;

    /* Out of sleep, and clocked from the gyro X PLL rather than the internal
     * oscillator - the datasheet's own recommendation, and noticeably less
     * drift. */
    if (!mpu_write(REG_PWR1, 0x01)) return 0;
    delay_ms_var(10);
    /* DLPF 42 Hz: the chassis vibrates and a robot's turn is nowhere near that
     * fast, so there is nothing to lose by filtering hard. */
    if (!mpu_write(REG_CONFIG, 0x03)) return 0;
    if (!mpu_write(REG_SMPLRT, 0x04)) return 0;         /* 200 Hz */
    if (!mpu_write(REG_GYRO_CFG, IMU_FS_BITS)) return 0;

    ok = 1;
    heading_mdeg = 0;
    last_us_tick = millis();
    uart_puts("IMU: MPU-6050 found (WHO_AM_I=0x");
    uart_print_hex(who);
    uart_puts(")\r\n");
    return 1;
}

static int16_t read_gz(void) {
    uint8_t b[2];
    if (!mpu_read(REG_GYRO_ZH, b, 2)) { ok = 0; return 0; }
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

void imu_zero(void) {
    if (!ok) return;
    int32_t sum = 0;
    const uint8_t N = 64;
    for (uint8_t i = 0; i < N; i++) {
        sum += read_gz();
        delay_ms_var(5);
        if (!ok) return;
    }
    /* Kept in milli-LSB so the average does not lose its fractional part -
     * a third of an LSB of bias is about 1.5 degrees a minute of drift. */
    bias_milli = (sum * 1000) / N;
    heading_mdeg = 0;
    last_us_tick = millis();

    uart_puts("IMU: gyro zero = ");
    uart_print_num(bias_milli / 1000);
    uart_puts(".");
    int32_t frac = bias_milli % 1000; if (frac < 0) frac = -frac;
    uart_print_num(frac);
    uart_puts(" LSB\r\n");
}

void imu_reset_heading(void) {
    heading_mdeg = 0;
    last_us_tick = millis();
}

void imu_update(void) {
    if (!ok) return;

    uint32_t now = millis();
    uint32_t dt  = now - last_us_tick;
    if (dt == 0) return;                /* nothing new to integrate yet */
    if (dt > 200) dt = 200;             /* a long gap is not a long rotation */
    last_us_tick = now;

    int32_t raw = (int32_t)read_gz() * 1000 - bias_milli;   /* milli-LSB */
    if (!ok) return;

    /* milli-LSB -> milli-degrees per second, then * dt(ms) / 1000.
     * IMU_LSB_PER_DPS is scaled by 10 so the ranges divide exactly. */
    int32_t mdps = (raw * 10) / IMU_LSB_PER_DPS_X10;
    last_rate_dps = (int16_t)(mdps / 1000);

    heading_mdeg += (int32_t)IMU_YAW_SIGN * ((mdps * (int32_t)dt) / 1000);
}

/* ---- vibration ---- */
static int16_t az_prev;
static int16_t activity;
static uint8_t az_seeded;

void imu_poll_motion(void) {
    if (!ok) return;
    uint8_t b[2];
    if (!mpu_read(REG_ACCEL_ZH, b, 2)) { ok = 0; return; }
    int16_t az = (int16_t)(((uint16_t)b[0] << 8) | b[1]);

    if (!az_seeded) { az_prev = az; az_seeded = 1; return; }

    int32_t d = (int32_t)az - (int32_t)az_prev;
    az_prev = az;
    if (d < 0) d = -d;
    if (d > 32000) d = 32000;

    /* Smoothed, because a single sample of a vibrating chassis says nothing.
     * Scaled down so the number is readable rather than in raw LSB. */
    activity = (int16_t)(((int32_t)activity * 7 + (d / 8)) / 8);
}

int16_t imu_activity(void) { return activity; }

int32_t imu_heading_mdeg(void) { return heading_mdeg; }
int16_t imu_heading_deg(void)  { return (int16_t)(heading_mdeg / 1000); }
int16_t imu_rate_dps(void)     { return (int16_t)(IMU_YAW_SIGN * last_rate_dps); }
