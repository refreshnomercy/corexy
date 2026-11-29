/* 三子棋业务后端：对接串口屏 HMI_ChessBind 与 K230 (USART3 115200) 抓放联调。 */
#ifndef __CHESS_H
#define __CHESS_H

#include "main.h"

void Chess_Init(void);
void Chess_Poll(void);
void Chess_Usart3Irq(void);
void Chess_UartRxCallback(UART_HandleTypeDef *huart);
void Chess_UartErrorCallback(UART_HandleTypeDef *huart);

#endif
