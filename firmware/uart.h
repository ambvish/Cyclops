#ifndef UART_H_
#define UART_H_

#include "Timer.h"
#include <inc/tm4c123gh6pm.h>

void uart_init(void);
void uart_sendChar(char data);
void uart_sendStr(const char *text);
int uart_receive(void);

#endif