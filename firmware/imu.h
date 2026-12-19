#ifndef IMU_H_
#define IMU_H_

#include <inc/tm4c123gh6pm.h>

int imu_init(void);
int imu_turn(double *deg);

#endif
