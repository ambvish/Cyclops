#include "ping.h"
#include "Timer.h"
#include <inc/tm4c123gh6pm.h>

volatile unsigned int rising, falling;
volatile int state = 0;
unsigned int overflows = 0;

void TIMER3B_Handler(void)
{
    unsigned int captured;

    if (TIMER3_MIS_R & 0x400)
    {
        captured = TIMER3_TBR_R;
        TIMER3_ICR_R = 0x400; // clear edge interrupt

        if (state == 0 && (GPIO_PORTB_DATA_R & 0x08))
        {
            rising = captured;
            state = 1;
        }
        else if (state == 1 && !(GPIO_PORTB_DATA_R & 0x08))
        {
            falling = captured;
            state = 2;
            TIMER3_IMR_R &= ~0x400;
        }
    }
}

void ping_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02;
    SYSCTL_RCGCTIMER_R |= 0x08; // timer 3 clock
    timer_waitMillis(1);

    GPIO_PORTB_AMSEL_R &= ~0x08;
    GPIO_PORTB_DEN_R |= 0x08;
    GPIO_PORTB_DIR_R &= ~0x08;
    GPIO_PORTB_PCTL_R &= ~0x0000F000;
    GPIO_PORTB_PCTL_R |= 0x00007000; // pb3 is t3ccp1
    GPIO_PORTB_AFSEL_R |= 0x08;

    TIMER3_CTL_R &= ~0x101;
    TIMER3_CFG_R = 0x04; // split timers
    TIMER3_TBMR_R = 0x07; // edge-time, count down
    TIMER3_TBILR_R = 0xFFFF;
    TIMER3_TBPR_R = 0xFF; // extend to 24 bits
    TIMER3_CTL_R |= 0x0C00; // capture both edges
    TIMER3_IMR_R = 0;
    TIMER3_ICR_R = 0x400;
    overflows = 0;
    IntRegister(INT_TIMER3B, TIMER3B_Handler);
    NVIC_EN1_R |= 0x10; // irq 36
    TIMER3_CTL_R |= 0x100; // start timer b
}

int ping_read(void)
{
    unsigned int started;
    int cycles;

    TIMER3_IMR_R &= ~0x400;
    state = 0;
    GPIO_PORTB_AFSEL_R &= ~0x08; // gpio output
    GPIO_PORTB_DATA_R &= ~0x08;
    GPIO_PORTB_DIR_R |= 0x08;
    timer_waitMicros(5);
    GPIO_PORTB_DATA_R |= 0x08;
    timer_waitMicros(5);
    GPIO_PORTB_DATA_R &= ~0x08;

    GPIO_PORTB_DIR_R &= ~0x08;
    GPIO_PORTB_AFSEL_R |= 0x08; // timer input
    TIMER3_ICR_R = 0x400;
    TIMER3_IMR_R |= 0x400;

    started = timer_getMillis();
    while (state != 2)
    {
        if (timer_getMillis() - started >= 30)
        {
            TIMER3_IMR_R &= ~0x400;
            return -1; // missing echo
        }
    }

    cycles = (int)rising - (int)falling;
    if (cycles < 0)
    {
        cycles += 0x1000000; // fix 24-bit rollover
        overflows++;
    }
    return cycles;
}
