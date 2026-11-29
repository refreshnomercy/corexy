/* 普通定位任务：两点连线；运动中仅保留最后一个待执行目标。 */
#ifndef __MOTION_H
#define __MOTION_H
#include "main.h"

void Motion_Init(void);
void Motion_Poll(void);
uint8_t Motion_IsBusy(void);
void Motion_SetJogVelocity(float vx, float vy); /* mm/s，连续摇杆；不进入定位队列 */
uint8_t Motion_SubmitXY(float x, float y, float feed, const char *source);
uint8_t Motion_SubmitRelative(float dx, float dy, float feed, const char *source);
uint8_t Motion_JogMotor(uint8_t motor, int32_t pulse, uint16_t rpm);
void Motion_Stop(void); /* 清任务和待执行点击，中途停止会撤销标定 */
uint8_t Motion_PathPending(void);
uint8_t Motion_PathRunning(void);
void Motion_PathBegin(uint16_t count, float feed, float acceleration,uint8_t end_pen);
void Motion_PathPoint(uint16_t index, uint16_t x100, uint16_t y100);
void Motion_PathCommit(uint16_t checksum);
void Motion_PathTravel(uint16_t x100,uint16_t y100,float feed,float acceleration,uint8_t end_pen);
#endif
