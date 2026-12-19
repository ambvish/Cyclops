#include "imu.h"
#include "Timer.h"

// bno055 on the baseboard imu socket: I2C1, SCL PA6, SDA PA7
#define CHIP_ID 0x00 // reads 0xA0
#define PAGE_ID 0x07
#define HEADING 0x1A // 16 counts per degree, clockwise +
#define OPR_MODE 0x3D
#define PWR_MODE 0x3E
#define CONFIG_MODE 0x00
#define IMU_MODE 0x08 // gyro + accel fusion, no compass (motors upset it)

#define START 0x02
#define STOP 0x04
#define RUN 0x01
#define ACK 0x08
#define BUSY 0x01
#define ERROR 0x02
#define WAIT_MS 5

static int addr; // 0x28 or 0x29, 0 if not found
static double last_heading;

static int wait_done(void) {
    unsigned int started = timer_getMillis();
    volatile int i;

    for (i = 0; i < 20; i++) {} // busy bit sets a moment after a command
    while (I2C1_MCS_R & BUSY) {
        if (timer_getMillis() - started > WAIT_MS) {
            return 0;
        }
    }
    if (I2C1_MCS_R & ERROR) {
        I2C1_MCS_R = STOP;
        return 0;
    }
    return 1;
}

static int write_reg(int reg, int value) {
    I2C1_MSA_R = addr << 1;
    I2C1_MDR_R = reg;
    I2C1_MCS_R = START | RUN;
    if (!wait_done()) return 0;
    I2C1_MDR_R = value;
    I2C1_MCS_R = RUN | STOP;
    return wait_done();
}

static int read_regs(int reg, unsigned char *data, int count) {
    int i;

    I2C1_MSA_R = addr << 1;
    I2C1_MDR_R = reg;
    I2C1_MCS_R = START | RUN;
    if (!wait_done()) return 0;

    I2C1_MSA_R = (addr << 1) | 1;
    for (i = 0; i < count; i++) {
        if (count == 1) {
            I2C1_MCS_R = START | RUN | STOP;
        } else if (i == 0) {
            I2C1_MCS_R = START | RUN | ACK;
        } else if (i == count - 1) {
            I2C1_MCS_R = RUN | STOP;
        } else {
            I2C1_MCS_R = RUN | ACK;
        }
        if (!wait_done()) return 0;
        data[i] = I2C1_MDR_R;
    }
    return 1;
}

static int read_heading(double *deg) {
    unsigned char raw[2];

    if (!read_regs(HEADING, raw, 2)) {
        return 0;
    }
    *deg = (short)(raw[0] | (raw[1] << 8)) / 16.0;
    return 1;
}

int imu_init(void) {
    unsigned char id = 0;
    int tries[2] = {0x28, 0x29};
    int i;

    SYSCTL_RCGCI2C_R |= 0x02; // i2c1
    SYSCTL_RCGCGPIO_R |= 0x01; // port a
    while ((SYSCTL_PRGPIO_R & 0x01) == 0) {};
    while ((SYSCTL_PRI2C_R & 0x02) == 0) {};

    GPIO_PORTA_AFSEL_R |= 0xC0;
    GPIO_PORTA_ODR_R |= 0x80; // sda open drain
    GPIO_PORTA_PUR_R |= 0xC0; // weak pull ups in case the board has none
    GPIO_PORTA_DEN_R |= 0xC0;
    GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & 0x00FFFFFF) | 0x33000000;

    I2C1_MCR_R = 0x10; // master
    I2C1_MTPR_R = 7; // 100 kHz at 16 MHz

    addr = 0;
    for (i = 0; i < 2 && !addr; i++) {
        addr = tries[i];
        if (!read_regs(CHIP_ID, &id, 1) || id != 0xA0) {
            addr = 0;
        }
    }
    if (!addr) {
        return 0;
    }

    write_reg(OPR_MODE, CONFIG_MODE);
    timer_waitMillis(25);
    write_reg(PWR_MODE, 0x00); // normal power
    write_reg(PAGE_ID, 0);
    write_reg(OPR_MODE, IMU_MODE);
    timer_waitMillis(25);

    if (!read_heading(&last_heading)) {
        addr = 0;
    }
    return addr != 0;
}

// turn since the last call in degrees, ccw + like the roomba angle
int imu_turn(double *deg) {
    double now, change;

    if (!addr || !read_heading(&now)) {
        return 0;
    }
    change = last_heading - now; // imu heading grows clockwise
    last_heading = now;
    while (change > 180) change -= 360;
    while (change < -180) change += 360;
    *deg = change;
    return 1;
}
