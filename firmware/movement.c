#include "movement.h"
#include "cliff.h"
#include "sound.h"
#include "imu.h"
#include "Timer.h"
#include "uart.h"
#include <stdio.h>
#include <math.h>

#define DRIVE_SPEED 150 // mm/s
#define TURN_SPEED 80
#define HOLD_MS 300 // stop if the gui stops sending the key
#define BACK_MM 50
#define SIDE_DEG 45
#define BOTH_DEG 90
#define FRONT_DEG 180
#define DIST_SCALE 1.0 // floor cm / reported cm, set from the 1 tile test
#define TURN_SCALE 1.0 // real deg / reported deg, set from the 360 deg test
#define HOLD_GAIN 3.0 // mm/s of wheel trim per degree off course
#define HOLD_MAX 40 // most trim allowed, mm/s
#define PI 3.14159265358979

enum { NONE, BACKING, TURNING };

static oi_t *base;
static double pose_x, pose_y, pose_h = 90; // mm, mm, deg (ccw +, 90 = up)
static char key;
static unsigned int deadline;
static int avoid, latch, parked;
static double avoid_done, avoid_turn, hold_heading;
static contact_t last;

static void send(const char *text) {
    uart_sendStr(text);
    uart_sendStr("\r\n");
}

void movement_init(oi_t *sensor) {
    base = sensor;
    last = cliff_read(base);
}

// keep the heading from when w or s was pressed, one wheel is a bit faster
static int trim(void) {
    double error = hold_heading - pose_h;

    while (error > 180) error -= 360;
    while (error < -180) error += 360;
    error *= HOLD_GAIN;
    if (error > HOLD_MAX) return HOLD_MAX;
    if (error < -HOLD_MAX) return -HOLD_MAX;
    return (int)error;
}

static void set_wheels(void) {
    if (key == 'w') oi_setWheels(DRIVE_SPEED + trim(), DRIVE_SPEED - trim());
    if (key == 's') oi_setWheels(-DRIVE_SPEED + trim(), -DRIVE_SPEED - trim());
    if (key == 'a') oi_setWheels(TURN_SPEED, -TURN_SPEED);
    if (key == 'd') oi_setWheels(-TURN_SPEED, TURN_SPEED);
}

void movement_drive(char new_key) {
    if (parked || avoid || latch) {
        return; // finish avoiding, then wait for the key release
    }
    if (new_key != key) {
        key = new_key;
        hold_heading = pose_h;
        set_wheels();
    }
    deadline = timer_getMillis() + HOLD_MS;
}

// key let go: stop driving, but let an avoid finish
void movement_release(void) {
    latch = 0;
    if (!avoid) {
        oi_setWheels(0, 0);
        key = 0;
    }
}

void movement_stop(void) {
    oi_setWheels(0, 0);
    key = 0;
    avoid = NONE;
    latch = 0;
}

int movement_state(void) {
    if (parked) return PARKED;
    if (avoid) return AVOIDING;
    return key ? DRIVING : IDLE;
}

// parked: stop and ignore w a s d until started again
void movement_park(int on) {
    movement_stop();
    parked = on;
}

void movement_reset(void) {
    pose_x = 0;
    pose_y = 0;
    pose_h = 90;
}

void movement_pose(int *x_mm, int *y_mm, int *h_tenths) {
    *x_mm = (int)floor(pose_x + 0.5);
    *y_mm = (int)floor(pose_y + 0.5);
    *h_tenths = (int)floor(pose_h * 10 + 0.5);
}

static void report(const char *kind, int mask) {
    char line[48];
    int x, y, h;

    if (!mask) {
        return;
    }
    movement_pose(&x, &y, &h);
    sprintf(line, "H %s %d %d %d %d", kind, mask, x, y, h);
    send(line);
}

// front -> 180, both sides -> 90, one side -> 45 away (ccw +)
static double turn_away(contact_t c) {
    int left = (c.hole & 0x3) || (c.bump & 1);
    int right = (c.hole & 0xC) || (c.bump & 2);

    if (c.hole & 0x6) return -FRONT_DEG;
    if (left && right) return -BOTH_DEG;
    if (left) return -SIDE_DEG;
    return SIDE_DEG;
}

// white tape under the front: stop and wait, the driver steers away
static void stop_at_tape(void) {
    oi_setWheels(0, 0);
    key = 0;
    latch = 1;
    send("I BOUNDARY STOP");
}

static void start_avoid(contact_t c) {
    oi_setWheels(0, 0);
    key = 0;
    latch = 1;
    avoid = BACKING;
    avoid_done = 0;
    avoid_turn = turn_away(c);
    oi_setWheels(-DRIVE_SPEED, -DRIVE_SPEED);
    send("I AVOID");
}

static void update_avoid(void) {
    int sign;

    if (avoid == BACKING) {
        avoid_done += -base->distance * DIST_SCALE;
        if (avoid_done < BACK_MM) {
            oi_setWheels(-DRIVE_SPEED, -DRIVE_SPEED);
            return;
        }
        avoid = TURNING;
        avoid_done = 0;
    }

    avoid_done += fabs(base->angle * TURN_SCALE);
    if (avoid_done >= fabs(avoid_turn) - 1) {
        oi_setWheels(0, 0);
        avoid = NONE;
        send("I AVOID DONE");
        return;
    }
    sign = avoid_turn > 0 ? 1 : -1;
    oi_setWheels(sign * TURN_SPEED, -sign * TURN_SPEED);
}

static void check_hazards(void) {
    contact_t c = cliff_read(base);
    int fresh_hole = c.hole & ~last.hole;
    int fresh_edge = c.edge & ~last.edge;
    int fresh_bump = c.bump & ~last.bump;
    int forward = key == 'w';
    int turning = key == 'a' || key == 'd' || avoid == TURNING;

    last = c;
    report("HOLE", fresh_hole);
    report("EDGE", fresh_edge);
    report("BUMP", fresh_bump);
    if (fresh_hole) sound_play(SOUND_HOLE);
    else if (fresh_bump) sound_play(SOUND_BUMP);
    else if (fresh_edge) sound_play(SOUND_BOUNDARY);

    if (forward && (fresh_edge || (c.edge & 0x6))) {
        stop_at_tape(); // never drive further onto the boundary
        return;
    }
    if (!forward && !turning) {
        return; // backing up never runs into the front sensors
    }
    if (!(fresh_hole || fresh_bump) &&
        !(forward && (c.bump || (c.hole & 0x6)))) {
        return;
    }

    if (avoid == TURNING) {
        oi_setWheels(0, 0);
        avoid = NONE;
        send("I AVOID STOP"); // hit something while turning away, let the user drive
        return;
    }
    start_avoid(c);
}

// returns 1 if the bot moved since the last call
int movement_update(void) {
    double mid, dist, turn, imu_deg;
    int imu_ok;

    if (oi_update(base) < 0) {
        base->distance = 0;
        base->angle = 0;
    }

    dist = base->distance * DIST_SCALE;
    turn = base->angle * TURN_SCALE;
    imu_ok = imu_turn(&imu_deg); // read every time so the next turn starts fresh
    if (imu_ok && !avoid && (key == 'a' || key == 'd')) {
        turn = imu_deg; // a and d turns come from the imu
    }
    mid = (pose_h + turn / 2) * PI / 180;
    pose_x += dist * cos(mid);
    pose_y += dist * sin(mid);
    pose_h += turn;
    if (pose_h >= 360) {
        pose_h -= 360;
    } else if (pose_h < 0) {
        pose_h += 360;
    }

    if (avoid) {
        update_avoid();
    } else if (key && (int)(timer_getMillis() - deadline) > 0) {
        oi_setWheels(0, 0); // key released or link lost
        key = 0;
    } else if (key) {
        set_wheels(); // oi_update stops the wheels on a bad packet
    }

    check_hazards();
    return base->distance != 0 || base->angle != 0;
}
