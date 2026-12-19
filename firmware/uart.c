#include "uart.h"

void uart_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x02; // port b clock
    SYSCTL_RCGCUART_R |= 0x02; // uart1 clock
    timer_waitMillis(1);

    GPIO_PORTB_AFSEL_R |= 0x03;
    GPIO_PORTB_PCTL_R &= ~0xFF;
    GPIO_PORTB_PCTL_R |= 0x11; // pb0 rx and pb1 tx
    GPIO_PORTB_DEN_R |= 0x03;
    GPIO_PORTB_AMSEL_R &= ~0x03;
    GPIO_PORTB_DIR_R &= ~0x01; // pb0 input
    GPIO_PORTB_DIR_R |= 0x02; // pb1 output

    UART1_CTL_R &= ~0x01; // disable uart
    UART1_IM_R = 0; // no uart interrupts
    UART1_IBRD_R = 8;
    UART1_FBRD_R = 44;
    UART1_LCRH_R = 0x70; // 8n1, fifo on
    UART1_CC_R = 0; // system clock
    UART1_CTL_R = 0x301; // enable uart, rx and tx
}

void uart_sendChar(char data)
{
    while (UART1_FR_R & 0x20)
    {
    }

    UART1_DR_R = (unsigned char)data;
}

int uart_receive(void)
{
    if (UART1_FR_R & 0x10)
    {
        return -1; // no byte available
    }

    return UART1_DR_R & 0xFF;
}

void uart_sendStr(const char *text)
{
    while (*text)
    {
        uart_sendChar(*text++);
    }
}
