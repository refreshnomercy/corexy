#ifndef TRAVEL_STORE_H
#define TRAVEL_STORE_H
#include "main.h"
/* Only travel is persistent. A valid record never establishes a live origin. */
uint8_t TravelStore_Load(float *x_max, float *y_max);
HAL_StatusTypeDef TravelStore_Save(float x_max, float y_max);
#endif
