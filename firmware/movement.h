#ifndef MOVEMENT_H_
#define MOVEMENT_H_

#include "open_interface.h"

enum { IDLE, DRIVING, AVOIDING, PARKED };

void movement_init(oi_t *sensor);
void movement_drive(char key);
void movement_stop(void);
void movement_release(void);
void movement_park(int on);
int movement_update(void);
void movement_reset(void);
void movement_pose(int *x_mm, int *y_mm, int *h_tenths);
int movement_state(void);

#endif
