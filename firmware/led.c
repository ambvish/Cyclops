#include "led.h"
#include "Timer.h"
#include "movement.h"

// one wire PE5 -> arduino A0, the arduino drives the red and green leds
// low: idle (both off), high: parked (green), switching every 0.5 s: moving (red blinks)
#define SIGNAL 0x20 // PE5
#define BLINK_MS 500

static int moving;
static unsigned int move_start;

static void signal_set(int high) {
    if (high) {
        GPIO_PORTE_DATA_R |= SIGNAL;
    } else {
        GPIO_PORTE_DATA_R &= ~SIGNAL;
    }
}

void led_init(void) {
    SYSCTL_RCGCGPIO_R |= 0x10; // port e clock
    while ((SYSCTL_PRGPIO_R & 0x10) == 0) {};
    GPIO_PORTE_AFSEL_R &= ~SIGNAL;
    GPIO_PORTE_AMSEL_R &= ~SIGNAL;
    GPIO_PORTE_DIR_R |= SIGNAL; // output, buttons on PE0-PE3 stay inputs
    GPIO_PORTE_DEN_R |= SIGNAL;
    signal_set(0);
}

// power on wiring check: green on, then red blinks once
void led_test(void) {
    signal_set(1);
    timer_waitMillis(1200);
    signal_set(0);
}

void led_update(int state) {
    if (state == DRIVING || state == AVOIDING) {
        if (!moving) {
            moving = 1;
            move_start = timer_getMillis();
        }
        signal_set(((timer_getMillis() - move_start) / BLINK_MS) % 2 == 0);
    } else {
        moving = 0;
        signal_set(state == PARKED);
    }
}
