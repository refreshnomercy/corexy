#ifndef MAGNET_H
#define MAGNET_H

#include "main.h"

void Magnet_Init(void);
void Magnet_Set(uint8_t on);
/* 读取 PA1 的电平。CN1 的输出电压需用万用表测量。 */
uint8_t Magnet_IsOn(void);

#endif
