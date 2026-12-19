#ifndef LED_H_
#define LED_H_

#include <inc/tm4c123gh6pm.h>

void led_init(void);
void led_test(void);
void led_update(int state);

#endif
