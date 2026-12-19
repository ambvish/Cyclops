#include "Timer.h"
#include "lcd.h"
#include "uart.h"
#include "adc.h"
#include "ping.h"
#include "servo.h"
#include "open_interface.h"
#include "movement.h"
#include "cliff.h"
#include "scan.h"
#include "sound.h"
#include "led.h"
#include "imu.h"
#include <stdio.h>

static void send(const char *text) {
    uart_sendStr(text);
    uart_sendStr("\r\n");
}

static oi_t base;
static int imu_ok;

static void send_pose(void) {
    char line[80];
    int x, y, h;

    movement_pose(&x, &y, &h);
    sprintf(line, "P %d %d %d %d %d %d %d %d %d %d", x, y, h, movement_state(),
            base.bumpLeft, base.bumpRight, base.cliffLeftSignal,
            base.cliffFrontLeftSignal, base.cliffFrontRightSignal, base.cliffRightSignal);
    send(line);
}

static void send_floor(void) {
    char line[64];
    int hole[4], edge[4];

    cliff_limits(hole, edge);
    sprintf(line, "F %d %d %d %d %d %d %d %d", hole[0], hole[1], hole[2], hole[3],
            edge[0], edge[1], edge[2], edge[3]);
    send(line);
    send(imu_ok ? "I IMU OK" : "I IMU OFF");
}

int poll_stop(void) {
    led_update(movement_state() == PARKED ? PARKED : DRIVING); // red blinks while scanning
    return uart_receive() == 'x';
}

static void ready_screen(void) {
    if (movement_state() == PARKED) {
        lcd_printf("Cyclops Courier\n\nPARKED\nReady for pickup");
    } else {
        lcd_printf("Cyclops ready\nw a s d: drive\nm: scan  x: stop\ng: start  p: park");
    }
}

static void park(void) {
    movement_park(1);
    sound_play(SOUND_PARKED);
    ready_screen();
    send("I PARKED");
}

static void start(void) {
    movement_park(0);
    sound_play(SOUND_START);
    ready_screen();
    send("I STARTED");
}

static void scan(void) {
    char line[48];
    int x, y, h, finished;

    movement_stop();
    movement_pose(&x, &y, &h);
    sprintf(line, "SB %d %d %d", x, y, h);
    send(line);
    lcd_printf("Cyclops\nscanning...");

    finished = scan_run(2);

    send(finished ? "SE done" : "SE cancel");
    ready_screen();
}

int main(void) {
    unsigned int now, last_pose = 0;
    int command, moved;

    timer_init();
    IntMasterEnable();
    lcd_init();
    led_init();
    led_test();
    uart_init();
    adc_init();
    ping_init();
    servo_init();
    servo_calibrate(); // set 0, 90 and 180 with the lcd buttons first

    oi_init(&base); // full mode: cyclops handles the hole itself
    oi_setWheels(0, 0);
    sound_init();
    imu_ok = imu_init();
    movement_init(&base);

    ready_screen();
    send("I READY");
    send_floor();

    while (1) {
        command = uart_receive();
        switch (command) {
        case 'w':
        case 'a':
        case 's':
        case 'd':
            movement_drive(command);
            break;
        case ' ':
            movement_release();
            break;
        case 'x':
            movement_stop();
            break;
        case 'm':
            scan();
            break;
        case 'g':
            start();
            break;
        case 'p':
            park();
            break;
        case 'r':
            movement_stop();
            movement_reset();
            send("I POSE RESET");
            break;
        case '?':
            send("I READY");
            send_floor();
            break;
        }

        moved = movement_update();
        led_update(movement_state());

        now = timer_getMillis();
        if (moved || movement_state() != IDLE || now - last_pose >= 200) {
            send_pose();
            last_pose = now;
        }
    }
}
