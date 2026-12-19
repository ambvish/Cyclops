#include "button.h"
#include "Timer.h"

volatile int button_event;
volatile int button_num;

void button_init()
{
    static uint8_t initialized = 0;

    if (initialized)
    {
        return;
    }

    SYSCTL_RCGCGPIO_R |= 0x10; // port e clock
    timer_waitMillis(1);
    GPIO_PORTE_DIR_R &= ~0x0F; // button inputs
    GPIO_PORTE_DEN_R |= 0x0F; // digital inputs

    initialized = 1;
}

void init_button_interrupts()
{
    GPIO_PORTE_IM_R &= ~0x0F; // mask buttons
    GPIO_PORTE_IS_R &= ~0x0F; // edge sensing
    GPIO_PORTE_IBE_R |= 0x0F; // both edges

    IntRegister(INT_GPIOE, gpioe_handler);

    GPIO_PORTE_ICR_R = 0x0F; // clear flags
    GPIO_PORTE_IM_R |= 0x0F; // unmask buttons
    NVIC_EN0_R |= 0x10; // port e interrupt
}

void gpioe_handler()
{
    GPIO_PORTE_ICR_R = 0x0F; // clear flags
    button_num = button_getButton();
    button_event = 1;
}

uint8_t button_getButton()
{
    uint8_t buttons = GPIO_PORTE_DATA_R & 0x0F;

    if ((buttons & 0x08) == 0)
    {
        return 4;
    }
    if ((buttons & 0x04) == 0)
    {
        return 3;
    }
    if ((buttons & 0x02) == 0)
    {
        return 2;
    }
    if ((buttons & 0x01) == 0)
    {
        return 1;
    }

    return 0;
}
