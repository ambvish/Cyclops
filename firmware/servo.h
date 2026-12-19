#ifndef SERVO_H_
#define SERVO_H_

void servo_init(void);
int servo_move(float degrees);
void servo_calibrate(void);

#endif
