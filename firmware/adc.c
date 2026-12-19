#include "adc.h"
#include "Timer.h"

void adc_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02; // port b clock
    SYSCTL_RCGCADC_R |= 0x01; // adc0 clock
    timer_waitMillis(1);

    GPIO_PORTB_DIR_R &= ~0x10; // pb4 input
    GPIO_PORTB_AFSEL_R |= 0x10;
    GPIO_PORTB_DEN_R &= ~0x10; // disable digital
    GPIO_PORTB_AMSEL_R |= 0x10; // enable analog
    GPIO_PORTB_ADCCTL_R &= ~0x10;

    ADC0_ACTSS_R &= ~0x02; // disable ss1
    ADC0_CC_R = 0x00;
    ADC0_EMUX_R &= ~0xF0; // software trigger
    ADC0_SSMUX1_R = 0x0A; // ain10
    ADC0_SSCTL1_R = 0x06;
    ADC0_IM_R &= ~0x02; // polling
    ADC0_SAC_R = 0x04; // average 16 samples
    ADC0_ISC_R = 0x02;
    ADC0_ACTSS_R |= 0x02; // enable ss1
}

int adc_read(void)
{
    int raw;

    ADC0_PSSI_R = 0x02;
    while ((ADC0_RIS_R & 0x02) == 0)
    {
    }

    raw = ADC0_SSFIFO1_R & 0xFFF;
    ADC0_ISC_R = 0x02;
    return raw;
}