#include "servo.h"
#include "Timer.h"
#include "lcd.h"
#include "button.h"

static const unsigned int start = 319999;
static int match_at[3] = {311999, 298799, 285951}; // 0, 90, 180 deg (calibrated)
static float last_angle;

void servo_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02;
    SYSCTL_RCGCTIMER_R |= 0x02;
    timer_waitMillis(1);

    GPIO_PORTB_AMSEL_R &= ~0x20;
    GPIO_PORTB_PCTL_R &= ~0x00F00000;
    GPIO_PORTB_PCTL_R |= 0x00700000; // pb5 is t1ccp1
    GPIO_PORTB_DIR_R |= 0x20;
    GPIO_PORTB_AFSEL_R |= 0x20;
    GPIO_PORTB_DEN_R |= 0x20;

    TIMER1_CTL_R &= ~0x4101;
    TIMER1_CFG_R = 0x04;
    TIMER1_TBMR_R = 0x40A;
    TIMER1_TBPR_R = start >> 16;
    TIMER1_TBILR_R = start & 0xFFFF;
    last_angle = -1;
}

static void set_match(unsigned int match)
{
    TIMER1_TBPMR_R = match >> 16;
    TIMER1_TBMATCHR_R = match & 0xFFFF;
    TIMER1_CTL_R |= 0x100;
}

int servo_move(float degrees)
{
    unsigned int match;
    float change;

    if (!(degrees >= 0 && degrees <= 180))
    {
        return 0;
    }

    if (degrees <= 90.0f)
    {
        match = (unsigned int)(match_at[0] +
                (match_at[1] - match_at[0]) * degrees / 90.0f + 0.5f);
    }
    else
    {
        match = (unsigned int)(match_at[1] +
                (match_at[2] - match_at[1]) * (degrees - 90.0f) / 90.0f + 0.5f);
    }
    set_match(match);

    change = degrees - last_angle;
    if (last_angle < 0)
    {
        change = 180;
    }
    else if (change < 0)
    {
        change = -change;
    }
    timer_waitMillis(30 + (unsigned int)(4 * change)); // settle after moving
    last_angle = degrees;
    return 1;
}

static int wait_button(void)
{
    int pressed;

    while ((pressed = button_getButton()) == 0)
    {
    }
    timer_waitMillis(20);
    while (button_getButton() != 0)
    {
    }
    timer_waitMillis(20);
    return pressed;
}

// align 0, 90 and 180 deg with the lcd buttons
void servo_calibrate(void)
{
    int stage = 0, step = 400, key; // 400 cycles = 25 us

    button_init();
    while (stage < 3)
    {
        set_match(match_at[stage]);
        lcd_printf("Servo %d deg\n1 -   2 +\n3 step %d us\n4 save",
                   stage * 90, step / 16);
        key = wait_button();

        if (key == 1)
        {
            match_at[stage] += step; // shorter pulse
        }
        else if (key == 2)
        {
            match_at[stage] -= step; // longer pulse
        }
        else if (key == 3)
        {
            step = step == 400 ? 80 : 400;
        }
        else if (key == 4)
        {
            stage++;
        }
    }
    last_angle = -1;
    servo_move(90);
}
